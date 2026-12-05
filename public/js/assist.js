/**
 * Assisted manual driving: the stick asks for a speed and a turn (curvature) instead of raw
 * PWM, and this turns it into throttle and steering on the truck side of the link, so the speed
 * holds whatever the ESC's curve, and the body never drives into what the lidar and ToFs see.
 *
 * Runs in the brain on the phone (stick intents arrive over the relay as `drive` messages) and
 * in the cockpit's self-contained simulator.
 */

import { steeringForCurvature, curvatureForSteering, throttleForSpeed, speedForThrottle, maxSpeed, DEFAULT_VEHICLE } from './navigation.js';
import { freeDistance, clearances } from './proximity.js';
import { TRAILER, ReverseHold, steadyCurvature } from './trailer.js';

export const ASSIST = {
  brakeDecel: 0.8,   // m/s² the truck can be assumed to stop at with the ESC at neutral (drag brake)
  reactS: 0.12,      // control latency on the truck side (tick + BLE + firmware + ESC)
  stopMargin: 0.03,  // m kept between the body and an obstacle
  maxLook: 0.8,      // m of arc checked ahead
  creep: 0.03,       // m/s always allowed at full stick, even against something (no hard stops)
  creepStick: 0.6,   // stick travel that earns the full creep (less push, proportionally less)
  slowRiseS: 0.15,   // the limit comes down as the evidence persists (a one-off stray barely dents it)
  slowFallS: 0.25,   // and recovers once clear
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

/**
 * Stick (−1..1 each; steering + = right, throttle + = forward) → speed and curvature request,
 * plus the stick itself. hold: the speed is held by feedback (else the stick throttle goes through
 * as unassisted, and only obstacles cut it).
 */
export function intentFromStick(steering, throttle, crawl, veh = DEFAULT_VEHICLE, hold = false) {
  const t = Math.abs(throttle) < 0.002 ? 0 : throttle;   // the dead zone is the input's (gamepad.js)
  return { v: t * maxSpeed(crawl, veh), k: curvatureForSteering(steering, veh), steering, throttle: t, hold };
}

/** Speed held by feedback (the "Hold speed" option), else the stick's throttle goes through. */
const holdMode = (intent) => !Number.isFinite(intent?.throttle) || Boolean(intent.hold);

export class AssistDriver {
  constructor(veh = DEFAULT_VEHICLE) {
    this.veh = veh;
    this._rev = new ReverseHold();   // the trailer controller reversing (integral state)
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
   *             points (body frame, proximity.js), crawl, dt,
   *             trailer: null, or { phi (rad), fresh, jackknife } with a trailer hitched }
   * Returns { steering, throttle, vAllowed, free, limited, trailerHold? }.
   *
   * With a trailer, reversing steers the trailer: the stick's curvature becomes the angle the
   * trailer is held at (trailer.js), so it goes where the stick points instead of folding up.
   * Without a fresh angle, or past the angle reversing recovers from, it warns (trailerHold) and
   * hands the wheels to the stick rather than refusing (slower without an angle).
   */
  step(intent, { vMeas: vSlam = 0, pose = null, points = null, crawl = true, dt = 0.033, trailer = null, traverse = null } = {}) {
    const veh = this.veh;
    const vMeas = this._trackSpeed(pose, vSlam, dt);
    const vReq = intent?.v || 0;
    let k = intent?.k || 0;
    const requested = Math.max(-1, Math.min(1, Number.isFinite(intent?.steering) ? intent.steering : steeringForCurvature(k, veh)));
    let steering = requested;
    if (Math.abs(vReq) < 0.005) {
      this._i = 0;
      this._lim = null;
      this._rev.reset();
      this._sidePush = 0;
      return (this.last = { steering, steeringPush: 0, throttle: 0, vAllowed: 0, free: Infinity, limited: false });
    }
    const dir = vReq > 0 ? 1 : -1;
    const trav = traverse;   // (dir) → body-frame point → {c, vPass} (traverse.js), or null
    this._travC = 0;
    if (!(trailer && dir < 0)) this._rev.reset();
    if (trailer && dir < 0) return this._trailerReverse(intent, k, vReq, vMeas, { pose, points, crawl, dt, trailer, trav: trav?.(dir) });
    const travQ = trav?.(dir);
    const target = dir * ASSIST.sideMaxSteer * sidePressure(points);
    if (!points?.length) this._sidePush = 0;
    else this._sidePush += (target-this._sidePush)*(1-Math.exp(-Math.max(0,Math.min(.05,dt))/ASSIST.sideTauS));
    // A small counter-steer wins; full stick always retains the complete steering range.
    const steeringPush = this._sidePush * (1-Math.abs(requested))**2;
    steering = Math.max(-1,Math.min(1,requested+steeringPush));
    if (steeringPush !== 0) k = curvatureForSteering(steering, veh);
    // Speed that can still stop short of the first obstacle on this arc. Stick mode: nothing else
    // caps it (the stick's own speed is only compared, in _throttle, against what obstacles allow)
    let free = Infinity;
    let vAllow = holdMode(intent) ? Math.abs(vReq) : Infinity;
    if (points && points.length) {
      free = freeDistance(points, k, dir, ASSIST.maxLook, 0.02, 0.01, trailer);
      const room = free - ASSIST.stopMargin;
      const a = ASSIST.brakeDecel;
      const t = ASSIST.reactS + ASSIST.slowRiseS;   // + the soft limit's own lag
      // v·t + v²/2a ≤ room  →  v = a(−t + √(t² + 2·room/a))
      let vStop = room > 0 ? a * (-t + Math.sqrt(t * t + (2 * room) / a)) : 0;
      vStop = this._traversable(vStop, free, points, (pts) => freeDistance(pts, k, dir, ASSIST.maxLook, 0.02, 0.01, trailer), travQ);
      vAllow = this._softLimit(vAllow, vStop, intent, dt);
    }
    const thr = this._throttle(intent, dir, vReq, vAllow, dir * vMeas, crawl, dt);
    return (this.last = { steering, steeringPush, throttle: dir * thr.thr, vAllowed: vAllow, free, limited: thr.limited, trav: this._travC });
  }

  /**
   * Throttle magnitude toward dir, never letting the speed past vAllow (what can still stop short).
   * Stick mode (default): the stick's throttle as is, like unassisted driving, until it would go
   * faster than vAllow; then capped at the ESC curve's throttle for vAllow, trimmed by feedback on
   * the measured speed. Hold mode (intent.hold): always that feedback, toward min(asked, vAllow).
   */
  _throttle(intent, dir, vReq, vAllow, speed, crawl, dt) {
    const veh = this.veh;
    const stick = Number.isFinite(intent?.throttle) && !intent.hold ? Math.min(1, Math.abs(intent.throttle)) : null;
    const vWant = stick !== null ? Math.abs(speedForThrottle(dir * stick, crawl, veh)) : Math.abs(vReq);
    const limited = vAllow < vWant - 0.005;
    if (stick !== null && limited && vAllow >= 0.005 && Math.abs(vWant - vAllow) < 0.02) {
      // Just over the cap (the learned curve's bumps, sensor noise): trim the stick, don't swap it
      return { thr: Math.min(stick, Math.max(0, Math.min(1, throttleForSpeed(vAllow, crawl, veh, dir)))), limited: true };
    }
    if (vAllow < 0.005 || (limited && speed > vAllow + 0.06)) {
      // Blocked, or going much faster than can stop in time: neutral (drag brake), no integrator
      this._i = 0;
      return { thr: 0, limited: true };
    }
    if (stick !== null && !limited) { this._i = 0; return { thr: stick, limited: false }; }
    // Feed-forward through the (learned) ESC curve + PI on the SLAM speed
    const err = vAllow - speed;
    // The integrator has the authority to cross the ESC's dead band if the curve isn't learned yet
    this._i = Math.max(-0.12, Math.min(0.12, this._i + err * dt));
    let thr = Math.max(0, Math.min(1, throttleForSpeed(vAllow, crawl, veh, dir) + 1.2 * err + 2.5 * this._i));
    if (stick !== null) thr = Math.min(thr, stick);
    return { thr, limited };
  }

  /**
   * No hard stops: the speed obstacles allow (vStop) is followed smoothly (down over slowRiseS as
   * the evidence persists, up over slowFallS), and never below a creep that scales with how hard
   * the stick is pushed, so the driver can still nose up to something on purpose.
   */
  _softLimit(vTop, vStop, intent, dt) {
    const target = Math.min(vTop, Math.max(0, vStop));
    const h = Math.max(0, Math.min(0.1, dt));
    if (this._lim === null || this._lim === undefined || !Number.isFinite(this._lim)) this._lim = Number.isFinite(vTop) ? vTop : Math.max(target, 1);
    const tau = target < this._lim ? ASSIST.slowRiseS : ASSIST.slowFallS;
    this._lim += (target - this._lim) * (1 - Math.exp(-h / tau));
    const push = Math.min(1, Math.abs(Number.isFinite(intent?.throttle) ? intent.throttle : (intent?.v || 0) / 0.3) / ASSIST.creepStick);
    return Math.min(vTop, Math.max(ASSIST.creep * push, this._lim));
  }

  /**
   * How much the obstacle that limits the speed has proven traversable (traverse.js: driven over
   * before, scored by how that went), applied to its stop speed continuously: confident → eased
   * towards the speed that worked there (never past what the next obstacle allows); contrary
   * evidence → slower than for an unknown obstacle. The creep floor stays either way.
   */
  _traversable(vStop, free, points, freeFor, q) {
    const hit = freeDistance.hit;
    if (!q || !hit || !Number.isFinite(free)) return vStop;
    const { c, vPass } = q(hit.x, hit.y);
    if (!(Math.abs(c) >= 0.02)) return vStop;
    this._travC = +c.toFixed(2);
    if (c < 0) return vStop * (1 + 0.5 * c);
    // What's beyond it: the obstacles that haven't proven traversable
    const freeHard = freeFor(points.filter((p) => q(p[0], p[1]).c < 0.3));
    freeDistance.hit = hit;
    const room = freeHard - ASSIST.stopMargin, a = ASSIST.brakeDecel, t = ASSIST.reactS + ASSIST.slowRiseS;
    const vHard = room > 0 ? a * (-t + Math.sqrt(t * t + (2 * room) / a)) : 0;
    const vSoft = Math.min(vHard, Math.max(ASSIST.creep * 2, (vPass || 0.1) * 1.15));
    return vStop + c * Math.max(0, vSoft - vStop);
  }

  /** Reversing with the trailer: the trailer controller steers, the trailer's sweep limits speed. */
  _trailerReverse(intent, kReq, vReq, vMeas, { points, crawl, dt, trailer, trav }) {
    const veh = this.veh;
    this._sidePush = 0;
    // The stick steers the wheels directly (a warning, not a stop; obstacles still count) only
    // past the angle reversing can recover from, or with no angle (slower then). Otherwise the
    // trailer controller holds the trailer at the angle the stick asks for (assist off: □).
    const stick = Number.isFinite(intent?.steering) ? intent.steering : steeringForCurvature(kReq, veh);
    const hold = !trailer.fresh ? 'no-angle' : trailer.jackknife ? 'jackknife' : null;
    const steering = hold ? Math.max(-1, Math.min(1, stick)) : null;
    const vTop = hold === 'no-angle' ? TRAILER.reverseSpeed * 0.6 : TRAILER.reverseSpeed;
    let vAllow = holdMode(intent) ? Math.min(Math.abs(vReq), vTop) : vTop;
    // The stick's whole travel asks for trailer angles from straight to the widest it can hold,
    // eased out (aggressive): half stick is already 75% of the widest, full stick the widest
    const u = Math.min(1, Math.abs(stick));
    const kTrailer = Number.isFinite(intent?.steering)
      ? Math.sign(kReq) * steadyCurvature(TRAILER.maxRefRad * (1 - (1 - u) * (1 - u)))
      : kReq;
    if (hold) this._rev.reset();
    const kCmd = hold ? kReq : this._rev.step(trailer.phi, kTrailer, Math.abs(vMeas) * dt);
    const steerOut = hold ? steering : steeringForCurvature(kCmd, veh);
    let free = Infinity;
    if (points && points.length) {
      // Steered directly the trailer does what the geometry makes it (folds); controlled, it heads
      // for the angle asked for
      free = freeDistance(points, kCmd, -1, ASSIST.maxLook, 0.02, 0.01, !trailer.fresh ? null : hold ? { ...trailer, open: true } : { ...trailer, kRef: kTrailer });
      const room = free - ASSIST.stopMargin, a = ASSIST.brakeDecel, t = ASSIST.reactS + ASSIST.slowRiseS;
      let vStop = room > 0 ? a * (-t + Math.sqrt(t * t + (2 * room) / a)) : 0;
      const tr = !trailer.fresh ? null : hold ? { ...trailer, open: true } : { ...trailer, kRef: kTrailer };
      vStop = this._traversable(vStop, free, points, (pts) => freeDistance(pts, kCmd, -1, ASSIST.maxLook, 0.02, 0.01, tr), trav);
      vAllow = this._softLimit(vAllow, vStop, intent, dt);
    }
    const thr = this._throttle(intent, -1, vReq, vAllow, -vMeas, crawl, dt);
    const hit = freeDistance.hit;
    return (this.last = { steering: steerOut, steeringPush: 0, throttle: -thr.thr, vAllowed: vAllow, free, limited: thr.limited, trav: this._travC, ...(hold ? { trailerHold: hold } : { trailerSteer: true }),
      hit: hit && free < 0.3 ? { x: +hit.x.toFixed(3), y: +hit.y.toFixed(3), by: hit.by, phiDeg: +(hit.phi * 180 / Math.PI).toFixed(1), ...(hit.t0 !== undefined ? { t0: +hit.t0.toFixed(3) } : {}) } : null });
  }
}
