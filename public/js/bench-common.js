/**
 * Shared simulator/benchmark helpers: deterministic noise, ground-truth geometry of the
 * living-room + annex scene, and range-sensor perturbation.
 */

import { ARENA_HALF_SIZE, ANNEX_NORTH_Y, DOORWAY_X_MIN, DOORWAY_X_MAX, VEHICLE_RADIUS } from './sim-world.js';
import { roomBoxClearance } from './sim-room.js';

// Scripted survey route: waypoints avoid the book stack, box and sofa footprint.
// This is test driving only, not information supplied to navigation or SLAM.
export const MAPPING_ROUTE = [
  [-0.6, -1.44], [0.45, -1.5], [0.9, -1.43], [1.43, -1.2], [1.43, 0.2], [1.5, 1.5], [0.4, 1.55],
  [-0.95, 1.5], [-0.95, 2.6], [-1.4, 3.6], [-0.9, 4.15], [0.3, 4.15], [1.5, 4.1],
  [1.5, 2.6], [0.3, 2.5], [-0.95, 2.45], [-0.95, 1.45], [-1.72, 1.2], [-1.72, -0.6], [-1.2, -1.25],
];

// Deterministic gaussian noise for sensor perturbation (identical across code versions)
let seed = 987654321;
export function reseed(s) { seed = s >>> 0; }
export function rand() {
  seed = (seed * 1664525 + 1013904223) >>> 0;
  return seed / 4294967296;
}
export function gauss() {
  const u = Math.max(1e-9, rand());
  const v = rand();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

// Distance from (x, y) to the nearest real surface (walls, partition, rocks, sofa); used for map scoring
export function gtSurfaceDistance(sim, x, y) {
  const S = ARENA_HALF_SIZE;
  const NY = ANNEX_NORTH_Y;
  let d = Infinity;
  const seg = (x0, y0, x1, y1) => {
    const vx = x1 - x0;
    const vy = y1 - y0;
    const t = Math.max(0, Math.min(1, ((x - x0) * vx + (y - y0) * vy) / (vx * vx + vy * vy)));
    d = Math.min(d, Math.hypot(x - (x0 + t * vx), y - (y0 + t * vy)));
  };
  seg(-S, -S, S, -S);
  seg(S, -S, S, NY);
  seg(S, NY, -S, NY);
  seg(-S, NY, -S, -S);
  seg(-S, S, DOORWAY_X_MIN, S);
  seg(DOORWAY_X_MAX, S, S, S);
  for (const o of sim.obstacles) {
    d = Math.min(d, Math.max(0, Math.hypot(x - o.x, y - o.y) - o.radius * 0.92));
  }
  for (const b of sim.groundRoomSolids || []) d = Math.min(d, Math.max(0, roomBoxClearance(b, x, y)));
  return d;
}

/**
 * Clearance of the truck's centre to the simulator's *collision* model (circle of VEHICLE_RADIUS
 * against walls, partition and rocks). <= 0 means the simulator reports contact.
 */
export function gtCollisionClearance(sim, x, y) {
  const S = ARENA_HALF_SIZE;
  const r = VEHICLE_RADIUS;
  let d = Math.min(S - 0.04 - r - Math.abs(x), S - 0.04 - r + y, ANNEX_NORTH_Y - 0.04 - r - y);
  // Partition at y = S, half thickness 0.05 (+ r); open where DOORWAY_X_MIN + r < x < DOORWAY_X_MAX - r
  const half = 0.05 + r;
  const box = (x0, x1) => {
    const dx = Math.max(x0 - x, 0, x - x1);
    const dy = Math.max(Math.abs(y - S) - half, 0);
    if (dx === 0 && dy === 0) return -Math.min(x - x0, x1 - x, half - Math.abs(y - S));
    return Math.hypot(dx, dy);
  };
  d = Math.min(d, box(-S - 1, DOORWAY_X_MIN + r), box(DOORWAY_X_MAX - r, S + 1));
  for (const o of sim.obstacles) d = Math.min(d, Math.hypot(x - o.x, y - o.y) - o.radius - r);
  for (const b of sim.groundRoomSolids || []) d = Math.min(d, roomBoxClearance(b, x, y, r));
  return d;
}

export function perturbScans(d500, perim, tof, enabled = true, gaussian = gauss) {
  if (!enabled) return;

  if (d500) {
    for (const r of d500) {
      if (r.hit) r.distM = Math.max(0.03, r.distM + gaussian() * (0.008 + 0.004 * r.distM));
    }
  }
  if (perim) {
    for (const k of Object.keys(perim)) {
      const b = perim[k];
      if (b.hit) b.distM = Math.max(0.03, b.distM + gaussian() * 0.012);
    }
  }
  if (tof) {
    for (const z of tof) z.distM = Math.max(0.03, z.distM + gaussian() * 0.01);
  }
}


/**
 * A D500 revolution as the real one behaves, for benchmarking the lidar preparation
 * (lidar-prep.js): the head turns clockwise over `dur` while the truck moves (points sampled from
 * the truck's pose at their own moment, from `hist` = [{t, x, y, z, theta, pitch, roll, R}]),
 * the scan reaches SLAM `lagS` after its last point, edges give "mixed" ghost points between
 * the near and far surface, some returns are weak and noisy (low intensity), a few drop out, and
 * now and then a batch of packets is lost (a gap). Rays in measurement order, with tOff and i;
 * rays.t = when the last point was measured (hist clock), rays.count = points sent.
 */
export function realisticD500(sim, hist, t, { n = 450, dur = 0.1, lagS = 0.05, rand = Math.random, gaussian = gauss, off = [] } = {}) {
  if (off.includes('lag')) lagS = 0;
  if (off.includes('sweep')) dur = 0;
  const flaw = (k) => !off.includes(k);
  const v = sim.vehicle;
  const keep = { x: v.x, y: v.y, z: v.z, theta: v.theta, pitch: v.pitch, roll: v.roll, R: v.R };
  const tEnd = t - lagS;
  const poseAt = (tm) => {
    let k = hist.length - 1;
    while (k > 0 && hist[k].t > tm) k--;
    const a = hist[k], b = hist[Math.min(hist.length - 1, k + 1)];
    const u = b.t > a.t ? Math.max(0, Math.min(1, (tm - a.t) / (b.t - a.t))) : 0;
    let dth = b.theta - a.theta;
    dth = Math.atan2(Math.sin(dth), Math.cos(dth));
    return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, z: a.z + (b.z - a.z) * u, theta: a.theta + dth * u,
      pitch: a.pitch + (b.pitch - a.pitch) * u, roll: a.roll + (b.roll - a.roll) * u, R: u < 0.5 ? a.R : b.R };
  };
  const CH = 15, per = Math.ceil(n / CH);
  const out = [];
  // Clockwise: measurement goes from high to low relAngle index
  for (let c = 0; c < CH; c++) {
    const hi = n - c * per, lo = Math.max(0, hi - per);
    if (hi <= 0) break;
    const tm = tEnd - dur * (1 - (c + 0.5) / CH);
    Object.assign(v, poseAt(tm));
    const part = sim.sampleD500Lidar360(n, lo, hi);
    for (let j = part.length - 1; j >= 0; j--) out.push(part[j]);
  }
  Object.assign(v, keep);
  // Edge ghosts: a beam straddling a near and a far surface reads somewhere in between
  const byAngle = out.slice().sort((a, b) => a.relAngle - b.relAngle);
  for (let k = 1; k < byAngle.length; k++) {
    const p = byAngle[k - 1], q = byAngle[k];
    if (!flaw('ghost') || !p.hit || !q.hit || Math.abs(p.distM - q.distM) < 0.2 || rand() > 0.55) continue;
    const far = p.distM > q.distM ? p : q, near = far === p ? q : p;
    far.distM = near.distM + (far.distM - near.distM) * (0.2 + 0.6 * rand());
    far.hitType = 'ghost';
  }
  const rays = [];
  const N = out.length;
  // A lost batch now and then: 40° missing
  const gapAt = flaw('gap') && rand() < 0.03 ? rand() * N : -1, gapLen = Math.round(N * (40 / 360));
  for (let j = 0; j < N; j++) {
    const r = out[j];
    if (gapAt >= 0 && j >= gapAt && j < gapAt + gapLen) continue;
    if (flaw('drop') && r.hit && rand() < 0.015) continue; // no return
    r.tOff = -dur * (1 - (j + 1) / N);
    if (r.hit) {
      if (flaw('weak') && rand() < 0.03) { r.i = 2 + Math.floor(rand() * 6); r.distM = Math.max(0.05, r.distM + gaussian() * 0.25); }
      else r.i = Math.max(20, Math.round(220 - 25 * r.distM + gaussian() * 15));
    }
    rays.push(r);
  }
  rays.t = tEnd;
  rays.count = N;
  return rays;
}
