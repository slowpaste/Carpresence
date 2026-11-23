/**
 * Camera calibration maths for calibrate.html, on OpenCV.js (loaded from the OpenCV docs CDN).
 *
 *   ChArUco board: a checkerboard with ArUco markers in the white squares. Corners are found even
 *   when part of the board is out of view, and each one knows which corner it is.
 *   Lens: Zhang's method (cv.calibrateCameraExtended) over many views of the board: focal length,
 *   image centre and distortion (k1, k2, p1, p2; k3 held at 0).
 *   Mount: one view of the board with the truck on a level surface, facing the screen. The screen's
 *   tilt (top leaning away from the truck, from a level app) is entered; the board's pose then gives
 *   the camera's pitch, roll and yaw on the truck (see mountFromBoardPose).
 *
 * Board coordinates: origin at the board's top-left square corner, x right, y down (on the screen),
 * z into the screen, metres.
 */

import { mountAnglesFromAxes } from './camera-model.js';

const OPENCV_URLS = [
  'https://docs.opencv.org/4.10.0/opencv.js',
  'https://cdn.jsdelivr.net/npm/@techstark/opencv-js@4.10.0-release.1/dist/opencv.js',
];

let cvReady = null;
/** Loads OpenCV.js once; resolves to the cv namespace. */
export function loadOpenCv() {
  if (cvReady) return cvReady;
  cvReady = new Promise((resolve, reject) => {
    let i = 0;
    const tryNext = () => {
      if (i >= OPENCV_URLS.length) { reject(new Error('could not load OpenCV.js (needs internet)')); return; }
      const url = OPENCV_URLS[i++];
      // The cv object is an Emscripten module with its own then(): handing it to resolve() as it
      // is would wait on itself forever, so it goes without then()
      let settled = false;
      const done = () => {
        const cv = globalThis.cv;
        if (settled || !cv?.Mat) return;
        settled = true;
        delete cv.then;
        resolve(cv);
      };
      globalThis.Module = { onRuntimeInitialized: () => setTimeout(done, 0) };
      const s = document.createElement('script');
      s.src = url;
      s.async = true;
      s.onload = () => {
        const cv = globalThis.cv;
        if (cv?.Mat) done();
        else if (cv) {
          const prev = cv.onRuntimeInitialized;
          cv.onRuntimeInitialized = () => { prev?.(); setTimeout(done, 0); };
        }
      };
      s.onerror = () => { s.remove(); tryNext(); };
      document.head.appendChild(s);
    };
    tryNext();
  });
  return cvReady;
}

export class Charuco {
  constructor(cv, { squaresX = 7, squaresY = 5, markerRatio = 0.72, dict = 'DICT_5X5_100' } = {}) {
    this.cv = cv;
    this.sx = squaresX;
    this.sy = squaresY;
    this.dict = cv.getPredefinedDictionary(cv[dict]);
    // Board in "square units": real sizes come from the screen scale (squareM)
    this.board = new cv.aruco_CharucoBoard(new cv.Size(squaresX, squaresY), 1, markerRatio, this.dict, new cv.Mat());
    this.detector = new cv.aruco_CharucoDetector(this.board, new cv.aruco_CharucoParameters(),
      new cv.aruco_DetectorParameters(), new cv.aruco_RefineParameters(10, 3, true));
    this.corners = (squaresX - 1) * (squaresY - 1);
  }

  /** The board as ImageData, pxPerSquare pixels per square, no margin. */
  image(pxPerSquare) {
    const cv = this.cv;
    const w = this.sx * pxPerSquare, h = this.sy * pxPerSquare;
    const g = new cv.Mat();
    this.board.generateImage(new cv.Size(w, h), g, 0, 1);
    const rgba = new cv.Mat();
    cv.cvtColor(g, rgba, cv.COLOR_GRAY2RGBA);
    const img = new ImageData(new Uint8ClampedArray(rgba.data), w, h);
    g.delete(); rgba.delete();
    return img;
  }

  /** Board corners in an image (ImageData): {ids: Int32Array, pts: Float32Array [u0, v0, u1, …]} or null. */
  detect(imageData) {
    const cv = this.cv;
    const src = cv.matFromImageData(imageData);
    const gray = new cv.Mat();
    cv.cvtColor(src, gray, cv.COLOR_RGBA2GRAY);
    const cc = new cv.Mat(), ci = new cv.Mat(), mc = new cv.MatVector(), mi = new cv.Mat();
    let out = null;
    try {
      this.detector.detectBoard(gray, cc, ci, mc, mi);
      if (ci.rows >= 6) out = { ids: Int32Array.from(ci.data32S), pts: Float32Array.from(cc.data32F) };
    } finally {
      src.delete(); gray.delete(); cc.delete(); ci.delete(); mc.delete(); mi.delete();
    }
    return out;
  }

  /** Board coordinates (metres) of the given corner ids. Corner k sits at square corner (k % (sx−1) + 1, ⌊k / (sx−1)⌋ + 1). */
  objectPoints(ids, squareM) {
    const n = this.sx - 1;
    const out = new Float32Array(ids.length * 3);
    ids.forEach((k, i) => {
      out[i * 3] = ((k % n) + 1) * squareM;
      out[i * 3 + 1] = (Math.floor(k / n) + 1) * squareM;
      out[i * 3 + 2] = 0;
    });
    return out;
  }
}

function matF32(cv, rows, cols, type, data) {
  const m = new cv.Mat(rows, cols, type);
  m.data32F.set(data);
  return m;
}

function cameraMat(cv, K) {
  return cv.matFromArray(3, 3, cv.CV_64F, [K.fx, 0, K.cx, 0, K.fy, K.cy, 0, 0, 1]);
}

function distMat(cv, d) {
  return cv.matFromArray(1, 5, cv.CV_64F, [d.k1, d.k2, d.p1, d.p2, d.k3 || 0]);
}

/**
 * Lens calibration from views [{ids, pts}] of a board with squareM squares, frames w × h.
 * Returns {rms, K, dist, perView: [px], used: [view index]}.
 */
export function calibrateLens(cv, board, views, w, h, squareM, { dropOutliers = true } = {}) {
  const run = (vs) => {
    const obj = new cv.MatVector(), img = new cv.MatVector();
    for (const v of vs) {
      const n = v.ids.length;
      const o = matF32(cv, n, 1, cv.CV_32FC3, board.objectPoints(v.ids, squareM));
      const p = matF32(cv, n, 1, cv.CV_32FC2, v.pts);
      obj.push_back(o); img.push_back(p);
      o.delete(); p.delete();
    }
    const K = new cv.Mat(), D = new cv.Mat(), rv = new cv.MatVector(), tv = new cv.MatVector();
    const sdI = new cv.Mat(), sdE = new cv.Mat(), pve = new cv.Mat();
    const crit = new cv.TermCriteria((cv.TermCriteria_COUNT ?? 1) + (cv.TermCriteria_EPS ?? 2), 100, 1e-10);
    let rms;
    try {
      // 128 = CALIB_FIX_K3 (OpenCV.js 4.10 exports CALIB_FIX_K3 as 64, which is FIX_K2)
      rms = cv.calibrateCameraExtended(obj, img, new cv.Size(w, h), K, D, rv, tv, sdI, sdE, pve, 128, crit);
      const k = K.data64F, d = D.data64F;
      return {
        rms,
        K: { fx: k[0], fy: k[4], cx: k[2], cy: k[5] },
        dist: { k1: d[0], k2: d[1], p1: d[2], p2: d[3], k3: 0 },
        perView: Array.from(pve.data64F),
      };
    } finally {
      obj.delete(); img.delete(); K.delete(); D.delete(); rv.delete(); tv.delete(); sdI.delete(); sdE.delete(); pve.delete();
    }
  };
  let idx = views.map((_, i) => i);
  let r = run(views);
  if (dropOutliers && views.length >= 10) {
    const med = [...r.perView].sort((a, b) => a - b)[Math.floor(r.perView.length / 2)];
    const keep = idx.filter((i) => r.perView[i] <= Math.max(3 * med, 0.5));
    if (keep.length >= 8 && keep.length < idx.length) {
      idx = keep;
      r = run(keep.map((i) => views[i]));
    }
  }
  return { ...r, used: idx };
}

/** Board pose in the camera: {R: rows of cam←board, t (m), rms (px)} for one view, or null. */
export function boardPose(cv, board, view, K, dist, squareM) {
  const n = view.ids.length;
  if (n < 6) return null;
  const o = matF32(cv, n, 1, cv.CV_32FC3, board.objectPoints(view.ids, squareM));
  const p = matF32(cv, n, 1, cv.CV_32FC2, view.pts);
  const Km = cameraMat(cv, K), Dm = distMat(cv, dist);
  const rv = new cv.Mat(), tv = new cv.Mat(), Rm = new cv.Mat(), proj = new cv.Mat();
  try {
    if (!cv.solvePnP(o, p, Km, Dm, rv, tv, false, cv.SOLVEPNP_ITERATIVE)) return null;
    cv.Rodrigues(rv, Rm);
    cv.projectPoints(o, rv, tv, Km, Dm, proj);
    const pd = proj.type() === cv.CV_64FC2 ? proj.data64F : proj.data32F;
    let e2 = 0;
    for (let i = 0; i < n; i++) e2 += (pd[i * 2] - view.pts[i * 2]) ** 2 + (pd[i * 2 + 1] - view.pts[i * 2 + 1]) ** 2;
    const r = Rm.data64F;
    return { R: [[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]], t: Array.from(tv.data64F), rms: Math.sqrt(e2 / n) };
  } finally {
    o.delete(); p.delete(); Km.delete(); Dm.delete(); rv.delete(); tv.delete(); Rm.delete(); proj.delete();
  }
}

/**
 * Board axes in the truck's body frame (x forward, y left, z up) when the truck sits on a level
 * surface facing the screen squarely and the screen's top leans away from it by tiltRad.
 * Columns: board x (right on the screen), board y (down the screen), board z (into the screen).
 */
export function boardAxesInBody(tiltRad = 0) {
  const c = Math.cos(tiltRad), s = Math.sin(tiltRad);
  const xb = [0, -1, 0];
  const yb = [-s, 0, -c];
  const zb = [c, 0, -s];
  return [xb, yb, zb];
}

/**
 * Camera mount angles from a board pose (see boardPose) for the set-up of boardAxesInBody.
 * Also returns where the camera is relative to the board, in the body frame (m), for sanity
 * checks (distance to the screen).
 */
export function mountFromBoardPose(pose, tiltRad = 0) {
  const [xb, yb, zb] = boardAxesInBody(tiltRad);
  const M = [[xb[0], yb[0], zb[0]], [xb[1], yb[1], zb[1]], [xb[2], yb[2], zb[2]]]; // body ← board
  const Rt = [0, 1, 2].map((i) => [0, 1, 2].map((j) => pose.R[j][i]));             // board ← cam
  const B = M.map((row) => [0, 1, 2].map((j) => row[0] * Rt[0][j] + row[1] * Rt[1][j] + row[2] * Rt[2][j])); // body ← cam
  const col = (j) => [B[0][j], B[1][j], B[2][j]];
  const right = col(0), down = col(1), fwd = col(2);
  const angles = mountAnglesFromAxes(fwd, right.map((v) => -v), down.map((v) => -v));
  // Camera centre in board coordinates, then in body axes
  const C = [0, 1, 2].map((i) => -(Rt[i][0] * pose.t[0] + Rt[i][1] * pose.t[1] + Rt[i][2] * pose.t[2]));
  const Cb = M.map((row) => row[0] * C[0] + row[1] * C[1] + row[2] * C[2]);
  return { ...angles, cameraFromBoardBody: Cb, distanceToScreenM: Math.abs(pose.t[2]) };
}
