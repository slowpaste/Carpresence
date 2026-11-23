/**
 * The truck's shape for the map views (cockpit 3D map in vslam.js, VR in vr-world.js), from
 * vehicle-spec.js: body (hood + cabin), the phone on the roof with the D500 on it, the camera
 * module, the front ranging board, the rear ToF on the spare-tyre holder, and four wheels; plus WheelMotion, which turns a pose stream
 * into a steering angle and a rolling angle for the wheels.
 *
 * Body frame: x forward, y left, z up, origin on the ground under the wheelbase midpoint.
 */

import { SPEC, BODY, LAYOUT, BODY_REAR_X } from './vehicle-spec.js';

export const TYRE_R = (SPEC.tyreDiameterM || 0.035) / 2;
export const TYRE_W = SPEC.tyreWidthM || 0.013;
export const WHEELBASE = SPEC.wheelbaseM || 0.099;
export const TRACK = (SPEC.widthM || 0.072) - TYRE_W;
export const MAX_STEER_RAD = SPEC.maxSteerRad || 0.56;
const STEER_SIGN = -1; // +steering command turns right (navigation.js steerSign)

/** Boxes: centre c, size s (x, y, z), colour (hex), edge colour; yaw (rad) turns a box about z;
 *  tof names the perimeter ToF it is (coloured by its proximity warning). */
export const TRUCK_BOXES = [
  { name: 'cabin', c: BODY.cabin.c, s: BODY.cabin.s, color: 0x1e3a5f, edge: 0x38bdf8 },
  { name: 'hood', c: BODY.hood.c, s: BODY.hood.s, color: 0x1e3a5f, edge: 0x38bdf8 },
  {
    name: 'phone', c: LAYOUT.phoneCentre, s: [SPEC.phone.sizeM[2], SPEC.phone.sizeM[1], SPEC.phone.sizeM[0]],
    color: 0x0f172a, edge: 0x94a3b8,
  },
  {
    name: 'd500', c: [LAYOUT.d500Centre[0], LAYOUT.d500Centre[1], LAYOUT.d500Centre[2]], s: [SPEC.d500.sizeM[0], SPEC.d500.sizeM[1], SPEC.d500.sizeM[2]],
    color: 0x334155, edge: 0xcbd5e1, round: true,
  },
  { name: 'camera', c: [LAYOUT.camera[0], LAYOUT.camera[1], LAYOUT.camera[2]], s: [0.008, 0.012, 0.012], color: 0xfacc15, edge: 0xfacc15 },
  // Perimeter ToFs (LAYOUT.tofs, measured): front on the hood, sides turned 60° forward of
  // straight out, rear on the spare-tyre holder. Thin along the beam.
  ...Object.entries(LAYOUT.tofs || {}).map(([k, m]) => ({
    name: `tof-${k}`, tof: k, c: [m.x, m.y, m.z], s: [0.004, 0.018, 0.011], yaw: m.yawRad, color: 0x22c55e, edge: 0x22c55e,
  })),
  // Spare-tyre holder on the tailgate, carrying the rear ToF where the spare was
  ...(() => {
    const r = LAYOUT.tofs?.rear;
    if (!r) return [];
    const x0 = BODY_REAR_X, x1 = r.x + 0.002;
    return [
      { name: 'spareHolder', c: [(x0 + x1) / 2, 0, r.z], s: [x0 - x1, 0.010, 0.010], color: 0x334155, edge: 0x94a3b8 },
    ];
  })(),
];

/** Outline of the truck's base on the ground (x, y loop, body frame): body footprint, holder tab at the back, a point at the nose. */
export function footprintOutline() {
  const hw = (SPEC.widthM || 0.072) / 2, xf = SPEC.lengthM / 2, xr = BODY_REAR_X;
  const tail = LAYOUT.tofs?.rear ? LAYOUT.tofs.rear.x : xr;
  return [
    [xf, 0.4 * hw], [xf + 0.012, 0], [xf, -0.4 * hw], // nose point: which way is forward
    [xf, -hw], [xr, -hw], [xr, -0.011], [tail, -0.011], [tail, 0.011], [xr, 0.011], [xr, hw], [xf, hw],
  ];
}

/** The perimeter ToFs: key, position, beam direction (body frame). */
export const TOF_SENSORS = Object.entries(LAYOUT.tofs || {}).map(([key, m]) => ({ key, x: m.x, y: m.y, z: m.z, yaw: m.yawRad }));

// Proximity warning, as the camera view's edge glow (proximity.js glowLevels): starts at NEAR_M
// clearance from the body, full at TOUCH_M
const NEAR_M = 0.15, TOUCH_M = 0.04;
const lerp = (a, b, t) => a + (b - a) * t;
/**
 * A side's warning from its clearance (m, Infinity / null = nothing near): level 0..1 and a colour
 * (green → amber → red); grey when there is no data at all.
 */
export function proximityWarning(clearM, haveData = true) {
  if (!haveData) return { level: 0, rgb: [100, 116, 139], hex: 0x64748b };
  const d = Number.isFinite(clearM) ? clearM : Infinity;
  const level = Math.max(0, Math.min(1, (NEAR_M - d) / (NEAR_M - TOUCH_M)));
  const rgb = level <= 0 ? [34, 197, 94]
    : level < 0.5 ? [lerp(250, 249, level * 2), lerp(204, 115, level * 2), lerp(21, 22, level * 2)]
      : [lerp(249, 244, (level - 0.5) * 2), lerp(115, 63, (level - 0.5) * 2), lerp(22, 94, (level - 0.5) * 2)];
  const r = Math.round(rgb[0]), g = Math.round(rgb[1]), b = Math.round(rgb[2]);
  return { level, rgb: [r, g, b], hex: (r << 16) | (g << 8) | b };
}

/** Rotates a body-frame offset (dx, dy) by yaw. */
export function yawOffset(dx, dy, yaw = 0) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [dx * c - dy * s, dx * s + dy * c];
}

/** Wheel centres (body frame) and whether they steer. */
export const WHEELS = [
  { x: WHEELBASE / 2, y: TRACK / 2, front: true },
  { x: WHEELBASE / 2, y: -TRACK / 2, front: true },
  { x: -WHEELBASE / 2, y: TRACK / 2, front: false },
  { x: -WHEELBASE / 2, y: -TRACK / 2, front: false },
];

/** Ackermann: the inner front wheel turns more than the outer one (for a bicycle angle `steer`). */
export function frontWheelAngles(steer) {
  if (Math.abs(steer) < 1e-4) return [steer, steer];
  const R = WHEELBASE / Math.tan(steer); // turn radius at the rear axle centre (+: left)
  const left = Math.atan(WHEELBASE / (R - TRACK / 2));
  const right = Math.atan(WHEELBASE / (R + TRACK / 2));
  return [left, right];
}

/**
 * Steering and rolling from a pose stream. Moving: steering from the path's curvature
 * (atan(wheelbase · yaw rate / speed)), so it shows what the truck actually did whoever drives;
 * standing or crawling: the last steering command, if known. Rolling: distance along the heading
 * over the tyre radius (backwards rolls back).
 */
export class WheelMotion {
  constructor() {
    this.prev = null;
    this.v = 0;
    this.omega = 0;
    this.steer = 0;     // bicycle-model angle, rad, + = left
    this.spin = 0;      // wheel rotation, rad
  }

  /** pose {x, y, theta}; tS seconds; cmd: last steering command (−1..1, + = right) or null. */
  update(pose, tS, cmd = null) {
    if (!pose) return this;
    const p = this.prev;
    this.prev = { x: pose.x, y: pose.y, theta: pose.theta, t: tS };
    if (!p) return this;
    const dt = tS - p.t;
    if (!(dt > 1e-4) || dt > 1) return this;
    const ds = (pose.x - p.x) * Math.cos(p.theta) + (pose.y - p.y) * Math.sin(p.theta);
    const dth = Math.atan2(Math.sin(pose.theta - p.theta), Math.cos(pose.theta - p.theta));
    this.spin += ds / TYRE_R;
    const a = Math.min(1, dt / 0.15);
    this.v += (ds / dt - this.v) * a;
    this.omega += (dth / dt - this.omega) * a;
    let target = null;
    if (Math.abs(this.v) > 0.03) target = Math.atan((WHEELBASE * this.omega) / this.v);
    else if (Number.isFinite(cmd)) target = STEER_SIGN * cmd * MAX_STEER_RAD;
    if (target !== null) {
      target = Math.max(-MAX_STEER_RAD, Math.min(MAX_STEER_RAD, target));
      this.steer += (target - this.steer) * Math.min(1, dt / 0.08);
    }
    return this;
  }
}
