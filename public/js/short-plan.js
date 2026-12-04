/**
 * The next ~0.4 s of autonomy commands, sent to the phone with every command so a brain hiccup
 * (WebView stall, a long SLAM step) follows the path and eases to a stop, instead of the phone
 * holding the last command frozen. Rolled out with the driving model along the path being driven;
 * cut short where the last scan leaves no room. The last steps always ease the throttle to 0.
 */

import { steeringForCurvature, curvatureForSteering, speedForThrottle } from './navigation.js';
import { freeDistance } from './proximity.js';
import { LIVE, arcEnd } from './live-avoid.js';
import { SPEC } from './vehicle-spec.js';

export const PLAN_STEP_S = 0.05;
export const PLAN_STEPS = 8;       // 0.4 s
const FADE_STEPS = 3;              // the last ones ease off
const ROOM_M = 0.04;

/**
 * [{steering, throttle}] for t = 1..PLAN_STEPS × PLAN_STEP_S after now, or null when there is
 * nothing to follow (not driving along a path): the phone then holds as before.
 *   vslam: pose, vehicle, navPlan, navSeg, navIdx, maneuverState, lastCmd*, _steerEst
 *   body: live obstacle points in the body frame now
 */
export function shortPlan(vslam, { crawl = true, body = [] } = {}) {
  const seg = vslam.navPlan?.segments?.[vslam.navSeg];
  const st = vslam.maneuverState;
  const thr0 = vslam.lastCmdThrottle || 0;
  if (!vslam.autonomyActive) return null;
  const hold = () => Array.from({ length: PLAN_STEPS }, () => ({ steering: vslam.lastCmdSteering || 0, throttle: 0 }));
  // Only plain path driving is continued; a manoeuvre (cusp, bump, escape) or a stop just stops
  if (!seg || (st !== 'FORWARD' && st !== 'REVERSE') || Math.abs(thr0) < 1e-3 || Math.sign(thr0) !== seg.dir) return hold();
  const veh = vslam.vehicle;
  const dir = seg.dir;
  // Reversing with a trailer, the steering comes from the trailer angle (trailer.js), which this
  // roll-out can't predict: a late command just stops
  if (dir < 0 && vslam.trailer) return hold();
  const tau = (veh.motion ? veh.motion.taus().down : 0.18) + (veh.latencyS || 0);
  let v = vslam.pose.v || 0;
  let pose = { x: vslam.pose.x, y: vslam.pose.y, theta: vslam.pose.theta };
  let steerEst = vslam._steerEst || 0;
  const vss = speedForThrottle(thr0, crawl, veh);
  let gone = 0;
  let i = vslam.navIdx;
  const out = [];
  let stopped = false;
  for (let n = 0; n < PLAN_STEPS; n++) {
    // Pure pursuit on the path from where it will be
    while (i + 1 < seg.pts.length && Math.hypot(seg.pts[i + 1].x - pose.x, seg.pts[i + 1].y - pose.y) <= Math.hypot(seg.pts[i].x - pose.x, seg.pts[i].y - pose.y)) i++;
    const Ld = Math.max(0.1, Math.min(0.26, 0.1 + 0.6 * Math.abs(v)));
    let j = i;
    while (j + 1 < seg.pts.length && Math.hypot(seg.pts[j].x - pose.x, seg.pts[j].y - pose.y) < Ld) j++;
    const dx = seg.pts[j].x - pose.x;
    const dy = seg.pts[j].y - pose.y;
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    const xb = c * dx + s * dy;
    const yb = -s * dx + c * dy;
    const steering = n === 0 ? vslam.lastCmdSteering : steeringForCurvature((2 * yb) / Math.max(1e-4, xb * xb + yb * yb), veh);
    const left = seg.length - seg.s[i];
    const brake = Math.abs(v) * tau;
    const free = body.length ? freeDistance(body, curvatureForSteering(steering, veh), dir, 0.5, LIVE.bodyMargin, 0.02) : 0.5;
    if (left < brake + 0.02 || free - gone < brake + ROOM_M) stopped = true;
    const fade = Math.min(1, Math.max(0, (PLAN_STEPS - 1 - n) / FADE_STEPS));
    const throttle = stopped ? 0 : thr0 * fade;
    out.push({ steering, throttle });
    // Roll the model on
    steerEst += (steering - steerEst) * (1 - Math.exp(-PLAN_STEP_S / (veh.steerTauS || 0.08)));
    const vT = stopped ? 0 : vss * fade;
    v += (vT - v) * (1 - Math.exp(-PLAN_STEP_S / tau));
    const d = v * PLAN_STEP_S;
    pose = arcEnd(pose, curvatureForSteering(steerEst, veh), d, SPEC.wheelbaseM / 2);
    gone += Math.abs(d);
  }
  return out;
}
