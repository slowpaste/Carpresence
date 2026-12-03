/**
 * The driving camera: intrinsics (pinhole + OpenCV radial/tangential distortion) and where it is
 * mounted on the truck. Shared by visual odometry, colours/datasets and calibrate.html.
 *
 * Active simulator/phone streams can set a runtime override. Otherwise, first that exists:
 *   1. a calibration saved by calibrate.html in this browser (localStorage CAL_KEY);
 *   2. CAMERA_CAL in vehicle-spec.js (paste calibrate.html's result there to make it the default);
 *   3. the estimates in vehicle-spec.js (SPEC.cameraHfovDeg, LAYOUT.camera), no distortion.
 *
 * Intrinsics are for the frame size they were measured at (the stream the brain receives, e.g.
 * 640 × 400). Integer coordinates identify pixel centres, as in OpenCV/ImageData.
 * forFrame() preserves those centres when Canvas resizes the image.
 *
 * Mount: lens position in the body frame (x forward, y left, z up from the ground under the
 * wheelbase midpoint) and its rotation R = Rz(yaw) · Rpitch(pitchUp) · Rx(roll) applied to a camera
 * that looks straight ahead: fwd = R·x̂, left = R·ŷ, up = R·ẑ. pitchUp > 0 looks up; roll > 0
 * turns the picture's top toward the left; yaw > 0 looks left.
 */

import { SPEC, LAYOUT, CAMERA_CAL } from './vehicle-spec.js';

export const CAL_KEY = 'teleplisence.cameraCal.v1';
export const CAMERA_MODEL_VERSION = 'opencv-pixel-centres-v2';

/** The simulator's camera (what sim-world.js renders for world.cameraModel): 'ideal' = the
 * vehicle-spec.js estimates, no distortion; 'real' = the truck's calibration (CAMERA_CAL). */
export function simCameraCal(model = 'ideal') {
  if (model === 'real' && CAMERA_CAL) return { ...normalizeCameraCal(CAMERA_CAL), source: `simulator camera (${CAMERA_CAL.source})` };
  return { ...defaultCal(), source: 'simulator camera' };
}

function defaultCal() {
  const w = 640;
  const h = Math.round(w / (SPEC.cameraAspect || 1.6));
  const fx = (w * 0.5) / Math.tan((SPEC.cameraHfovDeg * Math.PI) / 360);
  return {
    source: 'estimate (vehicle-spec.js)',
    w, h,
    K: { fx, fy: fx, cx: (w-1) / 2, cy: (h-1) / 2 },
    dist: { k1: 0, k2: 0, p1: 0, p2: 0, k3: 0 },
    mount: { x: LAYOUT.camera[0], y: LAYOUT.camera[1], z: LAYOUT.camera[2], pitchUpRad: LAYOUT.cameraPitchUpRad || 0, rollRad: 0, yawRad: 0 },
  };
}

function valid(c) {
  return normalizeCameraCal(c) !== null;
}

/** Bounded, plain calibration for phone transport/persistence; reject malformed measurements. */
export function normalizeCameraCal(c) {
  if (!c || !Number.isInteger(c.w) || !Number.isInteger(c.h) || c.w < 16 || c.h < 16 || c.w > 16384 || c.h > 16384) return null;
  const k = c.K, m = c.mount;
  if (!k || !m || !['fx','fy','cx','cy'].every(key => Number.isFinite(k[key]))) return null;
  if (k.fx <= 1 || k.fy <= 1 || k.fx > 50*c.w || k.fy > 50*c.h ||
      k.cx < -.5*c.w || k.cx > 1.5*c.w || k.cy < -.5*c.h || k.cy > 1.5*c.h) return null;
  const dist = { k1:0,k2:0,k3:0,p1:0,p2:0, ...c.dist };
  if (!['k1','k2','k3','p1','p2'].every(key => Number.isFinite(dist[key]) && Math.abs(dist[key]) <= 2)) return null;
  const mount = { x:LAYOUT.camera[0],y:LAYOUT.camera[1],pitchUpRad:0,rollRad:0,yawRad:0,...m };
  if (!['x','y','z','pitchUpRad','rollRad','yawRad'].every(key => Number.isFinite(mount[key]))) return null;
  if (Math.abs(mount.x) > .5 || Math.abs(mount.y) > .5 || mount.z < .015 || mount.z > 1 ||
      ['pitchUpRad','rollRad','yawRad'].some(key => Math.abs(mount[key]) > Math.PI)) return null;
  return { source: typeof c.source === 'string' ? c.source.slice(0,120) : 'camera calibration',
    w:c.w,h:c.h,K:{fx:k.fx,fy:k.fy,cx:k.cx,cy:k.cy},
    dist:{k1:dist.k1,k2:dist.k2,k3:dist.k3,p1:dist.p1,p2:dist.p2},
    mount:{x:mount.x,y:mount.y,z:mount.z,pitchUpRad:mount.pitchUpRad,rollRad:mount.rollRad,yawRad:mount.yawRad} };
}

let cached = null;
/** The calibration in use (see the file comment for the order). */
export function cameraCal() {
  if (cached) return cached;
  let c = null;
  try {
    const s = globalThis.localStorage?.getItem(CAL_KEY);
    if (s) { c = JSON.parse(s); c.source = c.source || 'calibrate.html (this browser)'; }
  } catch { c = null; }
  if (!valid(c) && valid(CAMERA_CAL)) c = { ...CAMERA_CAL, source: `CAMERA_CAL in vehicle-spec.js (${CAMERA_CAL.source || 'calibrate.html'})` };
  if (!valid(c)) c = defaultCal();
  c = { ...c, ...normalizeCameraCal(c) };
  cached = c;
  return c;
}

export function saveCameraCal(c) {
  cached = null;
  globalThis.localStorage?.setItem(CAL_KEY, JSON.stringify(c));
}

export function clearCameraCal() {
  cached = null;
  globalThis.localStorage?.removeItem(CAL_KEY);
}

/** For tests: use this calibration (null: back to the normal lookup). */
export function setCameraCalOverride(c) { cached = c ? { ...c, dist: { k1: 0, k2: 0, p1: 0, p2: 0, k3: 0, ...(c.dist || {}) } } : null; }

/** Intrinsics + distortion for a frame drawn at w × h (scaled from the calibrated size). */
export function forFrame(cal, w, h) {
  const sx = w / cal.w, sy = h / cal.h;
  return { w, h, fx: cal.K.fx * sx, fy: cal.K.fy * sy,
    cx: (cal.K.cx+.5)*sx-.5, cy: (cal.K.cy+.5)*sy-.5, ...cal.dist };
}

/** COLMAP and our NeRF export measure from the image corner (first centre .5,.5). */
export function cornerIntrinsics(k) { return {...k,cx:k.cx+.5,cy:k.cy+.5}; }

/** Mount rotation: camera axes (fwd, left, up) in the body frame. */
export function mountAxes(m) {
  const cy = Math.cos(m.yawRad || 0), sy = Math.sin(m.yawRad || 0);
  const cp = Math.cos(m.pitchUpRad || 0), sp = Math.sin(m.pitchUpRad || 0);
  const cr = Math.cos(m.rollRad || 0), sr = Math.sin(m.rollRad || 0);
  // R = Rz(yaw) · P(pitchUp) · Rx(roll); P turns x̂ toward ẑ
  const Rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]];
  const P = [[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]];
  const Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]];
  const R = mul3(mul3(Rz, P), Rx);
  return { fwd: [R[0][0], R[1][0], R[2][0]], left: [R[0][1], R[1][1], R[2][1]], up: [R[0][2], R[1][2], R[2][2]] };
}

/**
 * Body point/direction → world, the way vslam levels its rays (roll about +x, then nose-up pitch
 * about +y, then yaw), origin at the pose (ground contact, pose.z).
 */
function bodyToWorld(bx, by, bz, theta, pitch, roll) {
  const cr = Math.cos(roll), sr = Math.sin(roll), cp = Math.cos(pitch), sp = Math.sin(pitch);
  const y1 = by * cr - bz * sr;
  const z1 = by * sr + bz * cr;
  const x2 = bx * cp - z1 * sp;
  const z2 = bx * sp + z1 * cp;
  const ct = Math.cos(theta), st = Math.sin(theta);
  return [x2 * ct - y1 * st, x2 * st + y1 * ct, z2];
}

/**
 * Camera pose in the world for a vehicle pose {x, y, z, theta} and attitude {pitch, roll}:
 * centre C and the camera axes in world coordinates (OpenCV: x right, y down, z forward).
 */
export function cameraPose(pose, attitude, mount = cameraCal().mount) {
  const th = pose.theta, p = attitude?.pitch || 0, r = attitude?.roll || 0;
  const o = bodyToWorld(mount.x, mount.y, mount.z, th, p, r);
  const ax = mountAxes(mount);
  const fwd = bodyToWorld(ax.fwd[0], ax.fwd[1], ax.fwd[2], th, p, r);
  const right = bodyToWorld(-ax.left[0], -ax.left[1], -ax.left[2], th, p, r);
  const down = bodyToWorld(-ax.up[0], -ax.up[1], -ax.up[2], th, p, r);
  return { C: [pose.x + o[0], pose.y + o[1], (pose.z || 0) + o[2]], right, down, fwd };
}

/** Inverse of mountAxes: yaw / pitchUp / roll from the camera axes in the body frame. */
export function mountAnglesFromAxes(fwd, left, up) {
  return {
    pitchUpRad: Math.asin(Math.max(-1, Math.min(1, fwd[2]))),
    yawRad: Math.atan2(fwd[1], fwd[0]),
    rollRad: Math.atan2(left[2], up[2]),
  };
}

function mul3(A, B) {
  return A.map((r) => [0, 1, 2].map((j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
}

/** Normalised camera coordinates (x right, y down, divided by depth) → distorted pixel. */
export function distortToPixel(x, y, k) {
  const r2 = x * x + y * y;
  const rad = 1 + r2 * (k.k1 + r2 * (k.k2 + r2 * (k.k3 || 0)));
  const xd = x * rad + 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x);
  const yd = y * rad + k.p1 * (r2 + 2 * y * y) + 2 * k.p2 * x * y;
  return [k.cx + k.fx * xd, k.cy + k.fy * yd];
}

/** Distorted pixel → normalised camera coordinates (fixed-point inverse, fine for mild lenses). */
export function pixelToNormalised(u, v, k) {
  const xd = (u - k.cx) / k.fx, yd = (v - k.cy) / k.fy;
  let x = xd, y = yd;
  for (let i = 0; i < 8; i++) {
    const r2 = x * x + y * y;
    const rad = 1 + r2 * (k.k1 + r2 * (k.k2 + r2 * (k.k3 || 0)));
    const dx = 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x);
    const dy = k.p1 * (r2 + 2 * y * y) + 2 * k.p2 * x * y;
    x = (xd - dx) / rad;
    y = (yd - dy) / rad;
  }
  return [x, y];
}

export function hasDistortion(k) {
  return Math.abs(k.k1) + Math.abs(k.k2) + Math.abs(k.p1) + Math.abs(k.p2) + Math.abs(k.k3 || 0) > 1e-9;
}

/**
 * Pinhole copy of a distorted frame (same fx, fy, cx, cy): for datasets, so trainers that only take
 * PINHOLE cameras see straight lines. src / dst: ImageData of the same size.
 */
export function undistortImage(src, dst, k) {
  const w = src.width, h = src.height, s = src.data, d = dst.data;
  for (let v = 0; v < h; v++) {
    for (let u = 0; u < w; u++) {
      const [su, sv] = distortToPixel((u - k.cx) / k.fx, (v - k.cy) / k.fy, k);
      const x = Math.min(w - 1, Math.max(0, su));
      const y = Math.min(h - 1, Math.max(0, sv));
      const x0 = x | 0, y0 = y | 0, fx = x - x0, fy = y - y0;
      const x1=Math.min(w-1,x0+1),y1=Math.min(h-1,y0+1);
      const i00 = (y0 * w + x0) * 4, i10 = (y0*w+x1)*4, i01 = (y1*w+x0)*4, i11 = (y1*w+x1)*4;
      const o = (v * w + u) * 4;
      for (let c = 0; c < 3; c++) {
        d[o + c] = (s[i00 + c] * (1 - fx) + s[i10 + c] * fx) * (1 - fy) + (s[i01 + c] * (1 - fx) + s[i11 + c] * fx) * fy;
      }
      d[o + 3] = 255;
    }
  }
}
