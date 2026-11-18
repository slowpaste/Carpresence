/**
 * Shared helpers for the headless benches: deterministic noise, ground-truth geometry of the
 * living-room + annex scene, and range-sensor perturbation.
 */

import { ARENA_HALF_SIZE, ANNEX_NORTH_Y, DOORWAY_X_MIN, DOORWAY_X_MAX, VEHICLE_RADIUS } from './sim-world.js';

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
  if (sim.preset === 'living_room') {
    const dx = Math.max(1.58 - x, 0, x - 1.96);
    const dy = Math.max(-0.88 - y, 0, y - 0.68);
    d = Math.min(d, Math.hypot(dx, dy));
  }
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
  return d;
}

export function perturbScans(d500, perim, tof, enabled = true) {
  if (!enabled) return;

  if (d500) {
    for (const r of d500) {
      if (r.hit) r.distM = Math.max(0.03, r.distM + gauss() * (0.008 + 0.004 * r.distM));
    }
  }
  if (perim) {
    for (const k of Object.keys(perim)) {
      const b = perim[k];
      if (b.hit) b.distM = Math.max(0.03, b.distM + gauss() * 0.012);
    }
  }
  if (tof) {
    for (const z of tof) z.distM = Math.max(0.03, z.distM + gauss() * 0.01);
  }
}

