/**
 * Close-range awareness around the truck's body, shared by the brain (on the phone), the cockpit
 * and the simulator: one set of obstacle points from the D500 and the side/rear TOF400Cs,
 * clearances from the body outline (for the camera-view warning glow), and how far the body can
 * sweep along an arc before it touches something (for assisted manual driving).
 *
 * Frames: body x forward, y left, origin under the wheelbase midpoint (vehicle-spec.js).
 * Points are kept in the world frame with the pose they were seen at, so they stay put while
 * the truck moves between scans (10 Hz lidar, 10 Hz ToF telemetry).
 */

import { SPEC, LAYOUT } from './vehicle-spec.js';
import { advanceMidpoint, MIDPOINT_OFFSET_M } from './vehicle-kinematics.js';
import { propagatePhi, phiRate, trailerBoxDistance } from './trailer.js';

export const BODY_HALF_LENGTH = SPEC.lengthM / 2;
export const BODY_HALF_WIDTH = SPEC.widthM / 2;

// Perimeter ToFs (measured: left +60°, right −60°, rear 180°, front 0°, lenses 38-44 mm up). Their raw readings
// below ~40 mm are not trustworthy (VL53L1X minimum range).
export const TOF_MOUNTS = Object.fromEntries(
  Object.entries(LAYOUT.tofs).map(([k, m]) => [k, { x: m.x, y: m.y, a: m.yawRad }]),
); // measured (vehicle-spec.js); the front board's floor echoes are filtered on the ESP32
const TOF_MAX_M = 1.2;     // beyond this a reading says nothing about "close"
const LIDAR_MAX_M = 1.5;
const POINT_TTL_MS = 350;  // a scan / reading older than this is dropped

/** Signed distance from a body-frame point to the body box (negative inside). */
export function boxDistance(x, y, hl = BODY_HALF_LENGTH, hw = BODY_HALF_WIDTH) {
  const dx = Math.abs(x) - hl;
  const dy = Math.abs(y) - hw;
  if (dx <= 0 && dy <= 0) return Math.max(dx, dy);
  return Math.hypot(Math.max(dx, 0), Math.max(dy, 0));
}

/**
 * Obstacle points near the truck, in the world frame. Feed lidar revolutions and ToF readings
 * with the pose they were taken at; read back body-frame points for the current pose.
 */
export class ObstacleField {
  constructor() {
    this.lidar = { pts: [], ms: -Infinity };
    this.tof = { pts: [], ms: -Infinity, raw: null };
  }

  /** D500 rays ({relAngle, distM, hit}, relative to the lidar) seen at `pose` (world). */
  setLidar(rays, pose, nowMs) {
    const pts = [];
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    const lx = LAYOUT.d500Centre[0];
    for (const r of rays || []) {
      if (r.hit === false || !(r.distM > 0.02) || r.distM > LIDAR_MAX_M) continue;
      const bx = lx + r.distM * Math.cos(r.relAngle);
      const by = r.distM * Math.sin(r.relAngle);
      if (boxDistance(bx, by) < -0.01) continue; // inside the body outline: the truck itself
      pts.push([pose.x + c * bx - s * by, pose.y + s * bx + c * by]);
    }
    this.lidar = { pts, ms: nowMs };
  }

  /**
   * Perimeter ToF readings in metres ({left, right, rear}; null / Infinity = nothing in range)
   * taken at `pose`.
   */
  setToF(m, pose, nowMs) {
    const pts = [];
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    for (const key of Object.keys(TOF_MOUNTS)) {
      const d = m?.[key];
      if (!(d > 0) || d > TOF_MAX_M) continue;
      const mt = TOF_MOUNTS[key];
      const bx = mt.x + Math.max(0.03, d) * Math.cos(mt.a);
      const by = mt.y + Math.max(0.03, d) * Math.sin(mt.a);
      pts.push([pose.x + c * bx - s * by, pose.y + s * bx + c * by, key]);
    }
    this.tof = { pts, ms: nowMs, raw: m };
  }

  /** All fresh points in the body frame of `pose`: [[x, y, source]] (source 'lidar' or a ToF key). */
  bodyPoints(pose, nowMs) {
    const out = [];
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    const add = (set, src) => {
      if (nowMs - set.ms > POINT_TTL_MS) return;
      for (const p of set.pts) {
        const dx = p[0] - pose.x;
        const dy = p[1] - pose.y;
        out.push([c * dx + s * dy, -s * dx + c * dy, p[2] || src]);
      }
    };
    add(this.lidar, 'lidar');
    add(this.tof, 'tof');
    return out;
  }

  hasData(nowMs) {
    return nowMs - this.lidar.ms <= POINT_TTL_MS || nowMs - this.tof.ms <= POINT_TTL_MS;
  }
}

/** Telemetry centimetres (255 = nothing / not fitted) → metres or null. */
export function tofFromTelemetry(t) {
  if (!t) return null;
  const m = (cm) => (Number.isFinite(cm) && cm > 0 && cm < 250 ? cm / 100 : null);
  return { left: m(t.leftCm), right: m(t.rightCm), rear: m(t.rearCm), front: m(t.frontCm) };
}

/** Simulator samplePerimeterToF3() → metres or null. */
export function tofFromSim(p) {
  if (!p) return null;
  const m = (r) => (r && r.hit ? r.distM : null);
  return { left: m(p.left), right: m(p.right), rear: m(p.rear) };
}

/**
 * Clearance (m) from the body outline to the nearest point on each side: { front, left, right,
 * rear }, Infinity where nothing is within range. Sides count what is beside the body (within
 * 2 cm past either end, and more beside than ahead); front and rear count what is ahead of or
 * behind it (within 3 cm past either side). So a wall straight ahead lights only the front, and
 * a post at a corner lights the side it is on once the body is next to it.
 */
export function clearances(points) {
  const c = { front: Infinity, left: Infinity, right: Infinity, rear: Infinity };
  for (const [x, y] of points) {
    const d0 = boxDistance(x, y);
    if (d0 < -0.02 || d0 > 0.6) continue; // deep inside: noise / the truck itself
    const d = Math.max(0, d0);              // touching (or a hair inside) counts as 0
    const ox = Math.max(0, Math.abs(x) - BODY_HALF_LENGTH);
    const oy = Math.max(0, Math.abs(y) - BODY_HALF_WIDTH);
    if (ox <= 0.02 && oy >= 2 * ox && (oy > 0 || ox === 0)) {
      const k = y > 0 ? 'left' : 'right';
      if (d < c[k]) c[k] = d;
    }
    if (ox > 0 && oy <= 0.03) {
      const k = x > 0 ? 'front' : 'rear';
      if (d < c[k]) c[k] = d;
    }
  }
  return c;
}

/**
 * How far (m, ≥ 0) the body can travel along an arc of curvature `kappa` (dθ/ds, CCW +) in
 * direction `dir` (+1 forward, −1 reverse) before it comes within `margin` of a point, up to
 * `maxDist`. Points already inside the margin only count once the motion pushes the body further
 * into them, so the truck is never locked in place by something it is already brushing.
 * With `trailer` ({ phi }, trailer.js), the trailer's box is swept too, its angle evolving as it
 * would along the arc (reversing: as the trailer controller holds it).
 * The arc is the rear axle's; the body swings about it (the nose sweeps outward).
 */
/** The trailer angle after `travel` (signed) at a fixed truck curvature, nothing steering it. */
function openPhi(phi, k, travel) {
  const n = Math.max(1, Math.ceil(Math.abs(travel) / 0.005)), ds = travel / n;
  for (let i = 0; i < n; i++) phi = Math.max(-FOLD_MAX_RAD, Math.min(FOLD_MAX_RAD, phi + phiRate(phi, k) * ds));
  return phi;
}
const FOLD_MAX_RAD = 95 * Math.PI / 180;  // how far it folds before the trailer meets the truck (approx.)

export function freeDistance(points, kappa, dir, maxDist = 0.8, margin = 0.02, step = 0.01, trailer = null) {
  freeDistance.hit = null;   // what limited the last call (diagnostics): body-frame point, truck or trailer
  const nextPose = [0,0,0];
  const reach = maxDist + BODY_HALF_LENGTH + (trailer ? 0.3 : 0.1);
  const near = [];
  for (const p of points) {
    if (Math.abs(p[0]) > reach || Math.abs(p[1]) > reach) continue;
    near.push([p[0], p[1], boxDistance(p[0], p[1]), trailer ? trailerBoxDistance(p[0], p[1], trailer.phi) : Infinity]);
  }
  if (!near.length) return maxDist;
  for (let u = step; u <= maxDist + 1e-9; u += step) {
    const s = dir * u;
    const th = kappa * s;
    const [px,py] = advanceMidpoint(0,0,0,s,th,MIDPOINT_OFFSET_M,nextPose);
    const c = Math.cos(th);
    const sn = Math.sin(th);
    // Reversing, the trailer controller steers toward the angle asked for (trailer.kRef, the
    // stick's curve), not toward the counter-steer it uses to get there (kappa): predicting with
    // that would swing the trailer across at wide angles and stop for obstacles it never nears
    // Steered directly (trailer.open), reversing follows the plain kinematics: it folds
    const phi = !trailer ? 0 : trailer.open && dir < 0 ? openPhi(trailer.phi, kappa, s)
      : propagatePhi(trailer.phi, dir < 0 && Number.isFinite(trailer.kRef) ? trailer.kRef : kappa, s);
    for (const [x, y, d0, t0] of near) {
      const dx = x - px;
      const dy = y - py;
      const bx = c * dx + sn * dy, by = -sn * dx + c * dy;
      const d = boxDistance(bx, by);
      if (d < margin && d < d0 - 0.003) { freeDistance.hit = { x, y, by: 'truck', phi }; return Math.max(0, u - step); }
      if (trailer) {
        const dt = trailerBoxDistance(bx, by, phi);
        if (dt < margin && dt < t0 - 0.003) { freeDistance.hit = { x, y, by: 'trailer', phi, t0 }; return Math.max(0, u - step); }
      }
    }
  }
  return maxDist;
}

/**
 * Warning-glow strengths 0..1 for the camera view's edges from clearances, emphasising the side
 * the truck is steering toward and the end it is driving toward.
 *   steering: −1..1, + = right (servo convention);  v: m/s (+ forward)
 */
export function glowLevels(c, steering = 0, v = 0, near = 0.15, touch = 0.04) {
  const lvl = (d) => (Number.isFinite(d) ? Math.max(0, Math.min(1, (near - d) / (near - touch))) : 0);
  const turnR = Math.max(0, steering);
  const turnL = Math.max(0, -steering);
  const fwd = v > 0.02 ? 1 : 0;
  const rev = v < -0.02 ? 1 : 0;
  return {
    left: lvl(c.left) * (0.65 + 0.35 * Math.min(1, turnL * 2.5)),
    right: lvl(c.right) * (0.65 + 0.35 * Math.min(1, turnR * 2.5)),
    front: lvl(c.front) * (0.6 + 0.4 * fwd),
    rear: lvl(c.rear) * (0.5 + 0.5 * rev),
  };
}

/** Smooths glow levels: fast attack, slower release, so a flicker can't hide or fake a warning. */
export class GlowSmoother {
  constructor() { this.v = { left: 0, right: 0, front: 0, rear: 0 }; }
  step(target, dt) {
    for (const k of Object.keys(this.v)) {
      const t = target?.[k] || 0;
      const tau = t > this.v[k] ? 0.08 : 0.45;
      this.v[k] += (t - this.v[k]) * (1 - Math.exp(-dt / tau));
      if (this.v[k] < 0.01) this.v[k] = 0;
    }
    return this.v;
  }
}
