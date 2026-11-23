// Static room cuboids shared by rendering, range meshes and collision models.
// These are simulator geometry only; never supplied to SLAM/navigation.
export function roomSolids({ arenaHalf: S, annexNorthY: NY, doorXMin, doorXMax }) {
  const boxes = [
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
  ];
  return boxes.map(([id, x0, x1, y0, y1, z0, z1, colour]) => ({ id, x0, x1, y0, y1, z0, z1, colour }));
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
