/**
 * Assisted manual driving: the stick asks for a speed and a turn (curvature) instead of raw
 * PWM, and this turns it into throttle and steering on the truck side of the link, so the speed
 * holds whatever the ESC's curve, and the body never drives into what the lidar and ToFs see.
 *
 * Runs in the brain on the phone (stick intents arrive over the relay as `drive` messages) and
 * in the cockpit's self-contained simulator.
 */

import { steeringForCurvature, curvatureForSteering, throttleForSpeed, maxSpeed, DEFAULT_VEHICLE } from './navigation.js';
import { freeDistance, clearances } from './proximity.js';

export const ASSIST = {
  brakeDecel: 0.8,   // m/s² the truck can be assumed to stop at with the ESC at neutral (drag brake)
  reactS: 0.12,      // control latency on the truck side (tick + BLE + firmware + ESC)
  stopMargin: 0.03,  // m kept between the body and an obstacle
  maxLook: 0.8,      // m of arc checked ahead
  creep: 0.03,       // m/s allowed toward something closer than the margin (to nose up deliberately)
  sideRangeM: 0.20, // begin the gentle side-wall steering influence here
  sideTouchM: 0.025,
  sideMaxSteer: 0.18, // fraction of stick authority, before the driver's override fade
  sideTauS: 0.15,
};

/** Smooth lateral pressure, positive away from the left side. Uses fresh body points only. */
export function sidePressure(points) {
  const sides = clearances(points || []);
  const pressure = d => {
    if (!Number.isFinite(d)) return 0;
    const x = Math.max(0, Math.min(1, (ASSIST.sideRangeM-d)/(ASSIST.sideRangeM-ASSIST.sideTouchM)));
    return x*x*(3-2*x);
  };
  return pressure(sides.left)-pressure(sides.right);
}

/** Stick (−1..1 each; steering + = right, throttle + = forward) → speed and curvature request. */
export function intentFromStick(steering, throttle, crawl, veh = DEFAULT_VEHICLE) {
  const t = Math.abs(throttle) < 0.04 ? 0 : throttle;
  return { v: t * maxSpeed(crawl, veh), k: curvatureForSteering(steering, veh), steering };
}

export class AssistDriver {
  constructor(veh = DEFAULT_VEHICLE) {
    this.veh = veh;
    this._i = 0;
    this._t = 0;
    this._track = [];
    this._sidePush = 0;
    this.last = { steering: 0, throttle: 0, vAllowed: 0, free: Infinity, limited: false };
  }

  /**
   * Speed from how far the (lidar-anchored) pose moved along its heading over the last ~0.5 s.
   * The filter's own speed state leans on visual odometry, which reads low at crawl speeds;
   * the position doesn't, because scan matching keeps correcting it.
   */
  _trackSpeed(pose, fallback, dt) {
    this._t += dt;
    if (!pose) return fallback;
    const tr = this._track;
    tr.push({ t: this._t, x: pose.x, y: pose.y });
    while (tr.length > 2 && this._t - tr[1].t >= 0.5) tr.shift();
    const a = tr[0];
    const span = this._t - a.t;
    if (span < 0.3) return fallback;
    const d = (pose.x - a.x) * Math.cos(pose.theta) + (pose.y - a.y) * Math.sin(pose.theta);
    return d / span;
  }

  /**
   * One control step.
   *   intent: { v (m/s, signed), k (curvature, CCW +), steering (optional raw stick) }
   *   ctx:    { vMeas (m/s, signed, SLAM speed), pose (SLAM pose, for the measured speed),
   *             points (body frame, proximity.js), crawl, dt }
   * Returns { steering, throttle, vAllowed, free, limited }.
   */
  step(intent, { vMeas: vSlam = 0, pose = null, points = null, crawl = true, dt = 0.033 } = {}) {
    const veh = this.veh;
    const vMeas = this._trackSpeed(pose, vSlam, dt);
    const vReq = intent?.v || 0;
    let k = intent?.k || 0;
    const requested = Math.max(-1, Math.min(1, Number.isFinite(intent?.steering) ? intent.steering : steeringForCurvature(k, veh)));
    let steering = requested;
    if (Math.abs(vReq) < 0.005) {
      this._i = 0;
      this._sidePush = 0;
      return (this.last = { steering, steeringPush: 0, throttle: 0, vAllowed: 0, free: Infinity, limited: false });
    }
    const dir = vReq > 0 ? 1 : -1;
    const target = dir * ASSIST.sideMaxSteer * sidePressure(points);
    if (!points?.length) this._sidePush = 0;
    else this._sidePush += (target-this._sidePush)*(1-Math.exp(-Math.max(0,Math.min(.05,dt))/ASSIST.sideTauS));
    // A small counter-steer wins; full stick always retains the complete steering range.
    const steeringPush = this._sidePush * (1-Math.abs(requested))**2;
    steering = Math.max(-1,Math.min(1,requested+steeringPush));
    if (steeringPush !== 0) k = curvatureForSteering(steering, veh);
    // Speed that can still stop short of the first obstacle on this arc
    let free = Infinity;
    let vAllow = Math.abs(vReq);
    if (points && points.length) {
      free = freeDistance(points, k, dir, ASSIST.maxLook);
      const room = free - ASSIST.stopMargin;
      const a = ASSIST.brakeDecel;
      const t = ASSIST.reactS;
      // v·t + v²/2a ≤ room  →  v = a(−t + √(t² + 2·room/a))
      const vStop = room > 0 ? a * (-t + Math.sqrt(t * t + (2 * room) / a)) : 0;
      vAllow = Math.min(vAllow, Math.max(free > 0.005 ? ASSIST.creep : 0, vStop));
      if (free <= 0.005) vAllow = 0;
    }
    const limited = vAllow < Math.abs(vReq) - 0.005;
    const speed = dir * vMeas; // along the requested direction
    if (vAllow < 0.005 || (limited && speed > vAllow + 0.06)) {
      // Blocked, or going much faster than can stop in time: neutral (drag brake), no integrator
      this._i = 0;
      return (this.last = { steering, steeringPush, throttle: 0, vAllowed: vAllow, free, limited: true });
    }
    // Feed-forward through the (learned) ESC curve + PI on the SLAM speed
    const err = vAllow - speed;
    // The integrator has the authority to cross the ESC's dead band if the curve isn't learned yet
    this._i = Math.max(-0.12, Math.min(0.12, this._i + err * dt));
    let thr = throttleForSpeed(vAllow, crawl, veh, dir) + 1.2 * err + 2.5 * this._i;
    thr = Math.max(0, Math.min(1, thr));
    return (this.last = { steering, steeringPush, throttle: dir * thr, vAllowed: vAllow, free, limited });
  }
}
