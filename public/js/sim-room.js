// The simulator's rooms: every wall and piece of furniture as an axis-aligned cuboid, shared by
// rendering, the range sensors (mesh and analytic), collision and the MuJoCo world. These are
// simulator geometry only; never supplied to SLAM/navigation.
//
// Two layouts (SyntheticSCX30World({ room })); a box with solid: false is only drawn.
//  - 'livingroom' (the default, the cockpit's simulator): the living room and kitchen the truck
//    drives in, measured from its Gaussian splat scan (livingroom_20261208-173127.ply, as placed on
//    the truck's map, squared to its walls and centred): 5.3 m x 6.2 m, open plan. Living area to
//    the north (sofa facing the TV console on the north wall, ottoman, plant, armchair, bookcase on
//    the west wall, window in the east wall), an L of kitchen counters 0.93 m high to the south-east
//    with a peninsula, a dining table (the truck fits under it) and a sideboard to the south-west.
//  - 'legacy': the earlier 4 m x 4 m room with a north annex through a doorway, rocks and crawler
//    terrain. The benches (bench.js, navbench.js), physicstest.js and splataligntest.html use it:
//    their routes and tasks are laid out in it.

const box = ([id, x0, x1, y0, y1, z0, z1, colour]) => ({ id, x0, x1, y0, y1, z0, z1, colour });

// ---------------- legacy: 4 x 4 m room + north annex ----------------
export const LEGACY = { arenaHalf: 2.0, annexNorthY: 4.6, doorXMin: -1.45, doorXMax: -0.45 };

/** The legacy room's furniture, trims and fittings (not its walls). */
export function roomSolids({ arenaHalf: S, annexNorthY: NY, doorXMin, doorXMax } = LEGACY) {
  return [
    ['trim-part-w', -S, doorXMin, S - 0.055, S + 0.05, 0, 0.09, [0.96, 0.96, 0.95]],
    ['trim-part-e', doorXMax, S, S - 0.055, S + 0.05, 0, 0.09, [0.96, 0.96, 0.95]],
    ['trim-n', -S, S, NY - 0.025, NY, 0, 0.09, [0.96, 0.96, 0.95]],
    ['trim-s', -S, S, -S, -S + 0.025, 0, 0.09, [0.96, 0.96, 0.95]],
    ['trim-e', S - 0.025, S, -S, NY, 0, 0.09, [0.96, 0.96, 0.95]],
    ['trim-w', -S, -S + 0.025, -S, NY, 0, 0.09, [0.96, 0.96, 0.95]],
    ['window', -0.15, 1.35, S - 0.055, S - 0.02, 0.38, 1.18, [0.88, 0.94, 1.0]],
    ['window-sill', -0.19, 1.39, S - 0.065, S - 0.03, 0.35, 0.39, [0.95, 0.95, 0.94]],
    ['window-mullion', 0.58, 0.62, S - 0.06, S - 0.02, 0.38, 1.18, [0.92, 0.92, 0.9]],
    ['door', -S + 0.01, -S + 0.04, 0.65, 1.45, 0, 1.22, [0.54, 0.36, 0.22]],
    ['door-handle', -S + 0.04, -S + 0.08, 0.72, 0.76, 0.56, 0.6, [0.88, 0.72, 0.32]],
    ['sofa-seat', 1.58, 1.96, -0.85, 0.65, 0.06, 0.34, [0.28, 0.34, 0.42]],
    ['sofa-back', 1.82, 1.98, -0.85, 0.65, 0.34, 0.68, [0.25, 0.3, 0.38]],
    ['sofa-arm-s', 1.56, 1.98, -0.92, -0.8, 0.06, 0.46, [0.24, 0.29, 0.36]],
    ['sofa-arm-n', 1.56, 1.98, 0.6, 0.72, 0.06, 0.46, [0.24, 0.29, 0.36]],
    ['cardboard-box', -0.85, -0.42, -1.94, -1.58, 0, 0.28, [0.74, 0.56, 0.38]],
    ['book-red', 0.65, 1.02, -1.92, -1.64, 0, 0.07, [0.72, 0.18, 0.18]],
    ['book-blue', 0.68, 0.99, -1.9, -1.66, 0.07, 0.13, [0.16, 0.42, 0.64]],
  ].map(box);
}

function legacyRoom() {
  const { arenaHalf: S, annexNorthY: NY, doorXMin: D0, doorXMax: D1 } = LEGACY;
  const H = 1.35, t = 0.05, wall = [0.92, 0.91, 0.88], jamb = [0.58, 0.39, 0.24];
  const walls = [
    ['wall-s', -S - t, S + t, -S - t, -S, 0, H, [0.90, 0.89, 0.86]],
    ['wall-n', -S - t, S + t, NY, NY + t, 0, H, [0.95, 0.94, 0.90]],
    ['wall-w', -S - t, -S, -S, NY, 0, H, [0.88, 0.87, 0.84]],
    ['wall-e', S, S + t, -S, NY, 0, H, wall],
    // partition at y = S with an open doorway (lintel above 0.92 m, wooden jambs)
    ['part-w', -S, D0, S - 0.04, S + 0.04, 0, H, [0.94, 0.93, 0.89]],
    ['part-e', D1, S, S - 0.04, S + 0.04, 0, H, [0.94, 0.93, 0.89]],
    ['lintel', D0, D1, S - 0.045, S + 0.045, 0.92, H, [0.94, 0.93, 0.89]],
    ['jamb-w', D0 - 0.03, D0 + 0.02, S - 0.055, S + 0.055, 0, 0.94, jamb],
    ['jamb-e', D1 - 0.02, D1 + 0.03, S - 0.055, S + 0.055, 0, 0.94, jamb],
  ].map((b) => ({ ...box(b), wall: true, solid: !b[0].startsWith('jamb') }));   // the jambs only show (as they always did)
  return {
    name: 'legacy', bounds: { x0: -S, x1: S, y0: -S, y1: NY }, wallH: H,
    walls, solids: roomSolids(LEGACY), start: { x: -1.18, y: -1.05, theta: 0.58 },
    rocks: [
      { id: 'rock-1', x: -0.42, y: -0.22, radius: 0.22, height: 0.085, color: [0.95, 0.92, 0.88], seed: 101 }, // low 8.5 cm (under the D500)
      { id: 'rock-2', x: 0.45, y: 0.18, radius: 0.25, height: 0.28, color: [0.88, 0.86, 0.84], seed: 202 },
      { id: 'rock-3', x: -0.15, y: 0.88, radius: 0.24, height: 0.25, color: [0.96, 0.90, 0.82], seed: 303 },
      { id: 'rock-4', x: 1.05, y: -0.58, radius: 0.23, height: 0.11, color: [0.84, 0.84, 0.86], seed: 404 }, // mid 11 cm
      { id: 'rock-5', x: -1.08, y: 0.55, radius: 0.22, height: 0.22, color: [0.92, 0.87, 0.80], seed: 505 },
      { id: 'rock-6', x: 1.12, y: 0.92, radius: 0.24, height: 0.30, color: [0.90, 0.88, 0.84], seed: 606 },
      { id: 'rock-7', x: 0.18, y: -1.12, radius: 0.21, height: 0.075, color: [0.94, 0.89, 0.82], seed: 707 }, // low 7.5 cm
      { id: 'rock-8', x: -1.35, y: -0.12, radius: 0.19, height: 0.20, color: [0.86, 0.83, 0.79], seed: 808 },
      { id: 'rock-9', x: -0.25, y: 3.15, radius: 0.23, height: 0.26, color: [0.92, 0.88, 0.82], seed: 909 },   // annex
      { id: 'rock-10', x: 0.88, y: 3.55, radius: 0.25, height: 0.28, color: [0.87, 0.85, 0.81], seed: 1010 },
    ],
    terrain: true,   // crawlerTerrain() (sim-terrain.js): rugs, the doorway threshold, a ramp in the annex
    rug: { x0: -1.15, x1: 1.15, y0: -0.95, y1: 0.95 },   // drawn when the crawler terrain is off
    bumps: [
      { x: -0.65, y: -0.68, radius: 0.28, height: 0.025 },
      { x: 0.12, y: 0.42, radius: 0.30, height: 0.028 },
      { x: 0.72, y: -0.15, radius: 0.26, height: 0.024 },
      { x: -0.55, y: 1.18, radius: 0.30, height: 0.026 },
    ],
  };
}

// ---------------- livingroom: from the splat scan ----------------
// Inner wall faces (m): west x = -2.67, east x = 1.95 (living area, y > -0.55) and 2.65 (kitchen),
// north y = 3.12, south y = -3.12. Heights from the scan: counters 0.93, sofa seat 0.45 / back 0.8,
// table 0.75, sideboard 0.78, console 0.5, bookcase 2.0, ceiling 2.74.
function livingRoom() {
  const X0 = -2.67, X1 = 1.95, XK = 2.65, Y0 = -3.12, Y1 = 3.12, YK = -0.55, H = 2.6, t = 0.1;
  const wallC = [0.93, 0.92, 0.89];
  const walls = [
    ['wall-w', X0 - t, X0, Y0 - t, Y1 + t, 0, H, [0.9, 0.89, 0.86]],
    ['wall-n', X0 - t, X1 + t, Y1, Y1 + t, 0, H, [0.95, 0.94, 0.9]],
    ['wall-s', X0 - t, XK + t, Y0 - t, Y0, 0, H, [0.9, 0.89, 0.86]],
    ['wall-k', XK, XK + t, Y0 - t, YK + t, 0, H, wallC],             // kitchen, east
    ['wall-kn', X1, XK + t, YK, YK + t, 0, H, wallC],                // the step between the two east walls
    // east wall of the living area, with a window (sill 0.9 m, head 2.1 m) at y 1.85..2.70
    ['wall-e-s', X1, X1 + t, YK, 1.85, 0, H, wallC],
    ['wall-e-n', X1, X1 + t, 2.7, Y1 + t, 0, H, wallC],
    ['wall-e-sill', X1, X1 + t, 1.85, 2.7, 0, 0.9, wallC],
    ['wall-e-head', X1, X1 + t, 1.85, 2.7, 2.1, H, wallC],
    ['window', X1 + 0.04, X1 + 0.06, 1.85, 2.7, 0.9, 2.1, [0.82, 0.9, 0.98]],
  ].map((b) => ({ ...box(b), wall: true }));
  const wood = [0.55, 0.38, 0.24], cab = [0.86, 0.85, 0.82], top = [0.35, 0.34, 0.33], sofa = [0.42, 0.45, 0.5];
  const leaf = [0.24, 0.45, 0.22], pot = [0.62, 0.42, 0.3];
  const tl = (id, x, y) => [id, x - 0.02, x + 0.02, y - 0.02, y + 0.02, 0, 0.71, wood];
  const solids = [
    // living area
    ['tv-console', -1.85, 0.05, 2.7, 3.1, 0, 0.5, wood],
    ['speaker', 0.1, 0.4, 2.55, 3.05, 0, 0.8, [0.2, 0.2, 0.22]],
    ['bookcase', -2.67, -2.35, 1.25, 2.85, 0, 2.0, [0.6, 0.5, 0.38]],
    ['armchair-seat', -2.45, -1.65, 0.2, 1.05, 0, 0.45, [0.55, 0.5, 0.42]],
    ['armchair-back', -2.45, -2.25, 0.2, 1.05, 0.45, 0.85, [0.52, 0.47, 0.4]],
    ['sofa-base', -1.0, 0.85, 0.25, 1.25, 0, 0.45, sofa],
    ['sofa-back', -1.0, 0.85, 0.25, 0.45, 0.45, 0.8, [0.38, 0.41, 0.46]],
    ['sofa-arm-w', -1.0, -0.82, 0.45, 1.25, 0.45, 0.62, [0.38, 0.41, 0.46]],
    ['sofa-arm-e', 0.67, 0.85, 0.45, 1.25, 0.45, 0.62, [0.38, 0.41, 0.46]],
    ['ottoman', 0.15, 0.7, 1.3, 1.9, 0, 0.44, [0.78, 0.72, 0.55]],
    ['plant-pot', 0.9, 1.25, 0.5, 1.15, 0, 0.45, pot],
    ['plant', 0.85, 1.3, 0.4, 1.25, 0.45, 1.3, leaf],
    // dining area
    ['table-top', -2.25, -1.4, -2.2, -1.15, 0.71, 0.76, wood],
    tl('table-leg-sw', -2.2, -2.15), tl('table-leg-se', -1.45, -2.15), tl('table-leg-nw', -2.2, -1.2), tl('table-leg-ne', -1.45, -1.2),
    ['pouf', -2.55, -2.3, -2.65, -2.35, 0, 0.42, [0.7, 0.62, 0.5]],
    ['sideboard', -2.65, -0.7, -3.1, -2.85, 0, 0.78, wood],
    ['planter', -0.25, 0.05, -1.35, -0.5, 0, 0.6, pot],
    ['planter-plant', -0.25, 0.05, -1.35, -0.5, 0.6, 1.4, leaf],
    // kitchen: the peninsula, the east run and the south run with the sink, worktops 0.93 m
    ['peninsula', 0.1, XK, -1.25, -0.55, 0, 0.89, cab],
    ['peninsula-top', 0.08, XK, -1.27, -0.55, 0.89, 0.93, top],
    ['counter-e', 2.25, XK, -2.55, -1.25, 0, 0.89, cab],
    ['counter-e-top', 2.23, XK, -2.55, -1.25, 0.89, 0.93, top],
    ['counter-s', 0.1, XK, Y0, -2.55, 0, 0.89, cab],
    ['counter-s-top', 0.08, XK, Y0, -2.53, 0.89, 0.93, top],
    ['sink', 1.6, 2.1, -3.05, -2.65, 0.93, 0.94, [0.7, 0.72, 0.75]],
  ].map(box);
  return {
    name: 'livingroom', bounds: { x0: X0, x1: XK, y0: Y0, y1: Y1 }, wallH: H,
    walls, solids, start: { x: -1.3, y: -0.45, theta: Math.PI / 2 },
    rocks: [], terrain: false, rug: null, bumps: [],
  };
}

/** A room by name ('livingroom' or 'legacy'): {name, bounds, wallH, walls, solids, start, rocks, terrain, rug, bumps}. */
export function roomLayout(name = 'livingroom') {
  return name === 'legacy' ? legacyRoom() : livingRoom();
}

/** Every cuboid of a room: walls, then furniture. */
export function roomBoxes(room) {
  return [...room.walls, ...room.solids];
}

/** Signed distance to an XY box, minus the circular navigation footprint. */
export function roomBoxClearance(box, x, y, radius = 0) {
  const dx = Math.max(box.x0 - x, 0, x - box.x1);
  const dy = Math.max(box.y0 - y, 0, y - box.y1);
  return (dx || dy ? Math.hypot(dx, dy) : -Math.min(x - box.x0, box.x1 - x, y - box.y0, box.y1 - y)) - radius;
}

/** Conservative planar collision proxy; elevated window/handle geometry is overhead. */
export function groundRoomSolids(solids) {
  return solids.filter((b) => b.z0 < 0.16 && b.z1 > 0.025);
}

/**
 * A ray against the room's cuboids (analytic sensors): the nearest entry in (minT, maxT), as
 * {distance, kind: 'wall' | 'furniture'} or null.
 */
export function traceRoomBoxes(boxes, o, d, minT, maxT) {
  let best = maxT, kind = null;
  for (const b of boxes) {
    let t0 = -Infinity, t1 = Infinity, ok = true;
    const lo = [b.x0, b.y0, b.z0], hi = [b.x1, b.y1, b.z1];
    for (let k = 0; k < 3; k++) {
      if (Math.abs(d[k]) < 1e-12) { if (o[k] < lo[k] || o[k] > hi[k]) { ok = false; break; } continue; }
      let a = (lo[k] - o[k]) / d[k], c = (hi[k] - o[k]) / d[k];
      if (a > c) { const s = a; a = c; c = s; }
      if (a > t0) t0 = a;
      if (c < t1) t1 = c;
      if (t0 > t1) { ok = false; break; }
    }
    if (ok && t0 > minT && t0 < best) { best = t0; kind = b.wall ? 'wall' : 'furniture'; }
  }
  return kind ? { distance: best, kind } : null;
}
