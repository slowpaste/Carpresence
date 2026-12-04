/**
 * Live avoidance for autonomy: reacts to what the lidar and ToFs see now, between the planner's
 * looks at the map. Steers around first, slows in proportion to the room left, and stops only
 * when no drivable arc is free. Switch: vslam.driveConfig.liveAvoid (false = off).
 *
 * Points are world-frame obstacle points from the last scan (vslam.js _updateLive: obstacle band
 * only, floor and overhang returns already out). A "surprise" is a point the current plan's
 * clearance field doesn't know about; only surprises change the steering or force a replan, so
 * the walls a plan already passes close to never make the truck twitch. All points limit speed.
 */

import { freeDistance } from './proximity.js';

export const LIVE = {
  keepS: 0.35,        // points older than this are dropped
  rangeM: 1.2,        // only points this close matter
  surpriseM: 0.08,    // farther than this from anything in the plan's clearance field
  lookM: 0.6,         // arc length checked
  swerveM: 0.35,      // a surprise within this much arc: look for a better one
  swerveGainM: 0.04,  // a different arc must gain this much room (no twitching for noise)
  arcs: 6,            // candidate arcs each side of the planned one
  arcStep: 0.28,      // steering between candidates (of full lock)
  steerPenalty: 0.10, // m of free arc one full lock of deviation is worth
  stopMargin: 0.03,   // m kept from the body
  swerveMargin: 0.03, // clearance candidate arcs are compared at: the roomier side wins
  bodyMargin: 0.01,   // clearance at which an arc counts as blocked
  reactS: 0.10,       // scan age when acted on
  creep: 0.03,        // m/s: still allowed while anything at all is free ahead
  replanS: 0.3,       // between replans a scan can cause
  blockedReplanS: 0.4,
  blockedBackS: 1.2,
};

/** World points → body frame of `pose`, within reach. */
export function toBody(points, pose, reach = LIVE.rangeM) {
  const c = Math.cos(pose.theta);
  const s = Math.sin(pose.theta);
  const out = [];
  for (const p of points) {
    const dx = p[0] - pose.x;
    const dy = p[1] - pose.y;
    if (dx * dx + dy * dy > reach * reach) continue;
    out.push([c * dx + s * dy, -s * dx + c * dy]);
  }
  return out;
}

/** Points the plan's clearance field doesn't account for. */
export function surprises(points, field) {
  return points.filter((p) => field.at(p[0], p[1]) > LIVE.surpriseM);
}

/** Does a surprise come within `need` of the path's next `aheadM`? (pts: [{x, y}], s: arc lengths) */
export function pathBlocked(pts, s, i0, surprise, need, aheadM = 1.0) {
  if (!surprise.length) return false;
  const n2 = need * need;
  for (let i = i0; i < pts.length && s[i] - s[i0] <= aheadM; i += 2) {
    for (const p of surprise) {
      const dx = p[0] - pts[i].x;
      const dy = p[1] - pts[i].y;
      if (dx * dx + dy * dy < n2) return true;
    }
  }
  return false;
}

/** Speed (m/s) that can still stop in `free` metres with a first-order slow-down of `tau` s. */
export function speedForRoom(free, tau) {
  if (free <= 0.005) return 0;
  return Math.max(LIVE.creep, (free - LIVE.stopMargin) / (tau + LIVE.reactS));
}

/**
 * Steering and speed limit for one control step.
 *   steer, dir: what the path tracker wants (−1..1, ±1); curvature(cmd) → 1/m; speed (m/s)
 *   body, bodySurprise: points in the body frame; tau: slow-down time (s) incl. link delay
 * Returns { steer, vMax, free, swerved }.
 */
export function avoid({ steer, dir, curvature, body, bodySurprise, tau }) {
  if (!body.length) return { steer, vMax: Infinity, free: LIVE.lookM, swerved: false };
  const freeOf = (s, pts, margin = LIVE.bodyMargin) => freeDistance(pts, curvature(s), dir, LIVE.lookM, margin, 0.02);
  let free = freeOf(steer, body);
  let best = steer;
  if (bodySurprise.length && freeOf(steer, bodySurprise) < LIVE.swerveM) {
    const free0 = freeOf(steer, body, LIVE.swerveMargin);
    let bestScore = Math.min(free0, 0.45);
    let bestFree = free0;
    for (let j = -LIVE.arcs; j <= LIVE.arcs; j++) {
      if (j === 0) continue;
      const s = Math.max(-1, Math.min(1, steer + j * LIVE.arcStep));
      if (Math.abs(s - steer) < 0.02) continue;
      const f = freeOf(s, body, LIVE.swerveMargin);
      const score = Math.min(f, 0.45) - LIVE.steerPenalty * Math.abs(s - steer);
      if (score > bestScore + 1e-6) { bestScore = score; best = s; bestFree = f; }
    }
    if (bestFree > free0 + LIVE.swerveGainM) free = freeOf(best, body); else best = steer;
  }
  // Nothing within the look-ahead: no limit from here (the planner's own profile applies)
  const vMax = free >= LIVE.lookM - 0.021 ? Infinity : speedForRoom(free, tau);
  return { steer: best, vMax, free, swerved: best !== steer };
}

/** Body-centre pose after `dist` m (signed) along an arc about the rear axle. */
export function arcEnd(pose, k, dist, pivot) {
  const th = k * dist;
  const rx = Math.abs(k) < 1e-6 ? dist : Math.sin(th) / k;
  const ry = Math.abs(k) < 1e-6 ? 0 : (1 - Math.cos(th)) / k;
  const bx = -pivot + rx + pivot * Math.cos(th);
  const by = ry + pivot * Math.sin(th);
  const c = Math.cos(pose.theta);
  const s = Math.sin(pose.theta);
  return { x: pose.x + c * bx - s * by, y: pose.y + s * bx + c * by, theta: pose.theta + th };
}

/**
 * Way out of a spot too tight to plan from: the short arc, either gear, that gains the most
 * clearance without the body touching any point. Returns { dir, steer, dist, gain } or null.
 * dirs: the gears allowed ([1] = forward only, e.g. with a trailer hitched).
 */
export function escapeArc({ pose, body, clearance, curvature, pivot, maxDist = 0.18, dirs = [1, -1] }) {
  const c0 = clearance(pose.x, pose.y);
  let best = null;
  for (const dir of dirs) {
    for (let j = -3; j <= 3; j++) {
      const steer = j / 3;
      const k = curvature(steer);
      const room = freeDistance(body, k, dir, maxDist + 0.03, LIVE.bodyMargin) - 0.02;
      for (let d = 0.06; d <= Math.min(maxDist, room) + 1e-9; d += 0.04) {
        const e = arcEnd(pose, k, dir * d, pivot);
        const gain = clearance(e.x, e.y) - c0;
        const score = gain - 0.02 * d;
        if (gain > 0.01 && (!best || score > best.score)) best = { dir, steer, dist: d, gain, score };
      }
    }
  }
  return best;
}
