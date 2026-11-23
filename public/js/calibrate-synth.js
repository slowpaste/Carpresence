/**
 * Synthetic camera for testing calibrate.html without the truck: renders what a camera with
 * known intrinsics, distortion and pose sees of the ChArUco board on a screen (white margin
 * around the board, dark bezel beyond, a little sensor noise).
 */

import { pixelToNormalised, mountAxes } from './camera-model.js';
import { boardAxesInBody } from './calibrate-core.js';

/**
 * board: {img: ImageData, pxPerSquare, squareM}; K: intrinsics + distortion (camera-model forFrame
 * shape) at w × h; pose: {R: rows cam←board, t: board origin in the camera (m)}.
 */
export function renderView(board, K, w, h, pose, { noise = 3, seed = 1, marginSquares = 0.6 } = {}) {
  const out = new ImageData(w, h);
  const d = out.data;
  const { img, pxPerSquare, squareM } = board;
  const bw = img.width, bh = img.height, bd = img.data;
  const R = pose.R, t = pose.t;
  // board ← camera
  const Rt = [0, 1, 2].map((i) => [0, 1, 2].map((j) => R[j][i]));
  const C = [0, 1, 2].map((i) => -(Rt[i][0] * t[0] + Rt[i][1] * t[1] + Rt[i][2] * t[2]));
  let s = seed >>> 0 || 1;
  const rnd = () => { s ^= s << 13; s >>>= 0; s ^= s >>> 17; s ^= s << 5; s >>>= 0; return s / 4294967296; };
  const marginM = marginSquares * squareM;
  const boardWm = (bw / pxPerSquare) * squareM, boardHm = (bh / pxPerSquare) * squareM;
  for (let v = 0; v < h; v++) {
    for (let u = 0; u < w; u++) {
      const [x, y] = pixelToNormalised(u, v, K); // OpenCV: pixel centres on whole numbers
      const D = [0, 1, 2].map((i) => Rt[i][0] * x + Rt[i][1] * y + Rt[i][2]);
      let val = 60; // room behind the screen
      if (Math.abs(D[2]) > 1e-9) {
        const sHit = -C[2] / D[2];
        if (sHit > 0) {
          const bx = C[0] + sHit * D[0], by = C[1] + sHit * D[1];
          if (bx >= -marginM && by >= -marginM && bx <= boardWm + marginM && by <= boardHm + marginM) {
            val = 235; // screen white around the board
            const px = (bx / squareM) * pxPerSquare - 0.5, py = (by / squareM) * pxPerSquare - 0.5;
            if (px >= 0 && py >= 0 && px < bw - 1 && py < bh - 1) {
              const x0 = px | 0, y0 = py | 0, fx = px - x0, fy = py - y0;
              const i00 = (y0 * bw + x0) * 4;
              const a = bd[i00] * (1 - fx) + bd[i00 + 4] * fx;
              const b = bd[i00 + bw * 4] * (1 - fx) + bd[i00 + bw * 4 + 4] * fx;
              val = 20 + ((a * (1 - fy) + b * fy) / 255) * 215; // screen black is not black
            }
          } else if (bx >= -marginM - 0.02 && by >= -marginM - 0.02 && bx <= boardWm + marginM + 0.02 && by <= boardHm + marginM + 0.02) {
            val = 25; // bezel
          }
        }
      }
      val += (rnd() - 0.5) * 2 * noise;
      const o = (v * w + u) * 4;
      d[o] = d[o + 1] = d[o + 2] = val;
      d[o + 3] = 255;
    }
  }
  return out;
}

/** A random lens-calibration view: board somewhere in the picture, tilted, 0.22–0.55 m away. */
export function randomBoardPose(board, rnd) {
  const { img, pxPerSquare, squareM } = board;
  const bwm = (img.width / pxPerSquare) * squareM, bhm = (img.height / pxPerSquare) * squareM;
  const a = (rnd() - 0.5) * 1.3, b = (rnd() - 0.5) * 1.3, c = (rnd() - 0.5) * 0.6;
  const R = mul(mul(rotX(a), rotY(b)), rotZ(c));
  const dist = 0.22 + rnd() * 0.33;
  const centre = [(rnd() - 0.5) * dist * 0.7, (rnd() - 0.5) * dist * 0.45, dist];
  const half = [bwm / 2, bhm / 2, 0];
  const Rh = R.map((r) => r[0] * half[0] + r[1] * half[1] + r[2] * half[2]);
  return { R, t: [centre[0] - Rh[0], centre[1] - Rh[1], centre[2] - Rh[2]] };
}

/**
 * The mount set-up: truck on a level desk facing the screen; board origin at P0 (body frame, m),
 * screen top leaning away by tiltRad; camera at mount (camera-model mount shape).
 */
export function mountBoardPose(mount, P0, tiltRad) {
  const ax = mountAxes(mount);
  const right = ax.left.map((v) => -v), down = ax.up.map((v) => -v), fwd = ax.fwd;
  const camRows = [right, down, fwd]; // cam ← body
  const [xb, yb, zb] = boardAxesInBody(tiltRad);
  const R = camRows.map((r) => [xb, yb, zb].map((c) => r[0] * c[0] + r[1] * c[1] + r[2] * c[2]));
  const rel = [P0[0] - mount.x, P0[1] - mount.y, P0[2] - mount.z];
  const t = camRows.map((r) => r[0] * rel[0] + r[1] * rel[1] + r[2] * rel[2]);
  return { R, t };
}

function rotX(a) { const c = Math.cos(a), s = Math.sin(a); return [[1, 0, 0], [0, c, -s], [0, s, c]]; }
function rotY(a) { const c = Math.cos(a), s = Math.sin(a); return [[c, 0, s], [0, 1, 0], [-s, 0, c]]; }
function rotZ(a) { const c = Math.cos(a), s = Math.sin(a); return [[c, -s, 0], [s, c, 0], [0, 0, 1]]; }
function mul(A, B) { return A.map((r) => [0, 1, 2].map((j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j])); }
