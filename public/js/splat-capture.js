/**
 * Camera colours for the map, and Gaussian-splat datasets, from the driving camera.
 *
 * Runs wherever SLAM runs (the simulator in the cockpit, or desktop.html as the truck's brain on
 * a stronger machine). Each tick it gets the camera frame and the SLAM state right after
 * processFrame, and:
 *
 *   - colours this tick's range returns (vslam.lastScanWorld: D500, perimeter ToF, 8×8 zones) by
 *     projecting them into the frame. The truck pitches and rolls on its suspension, so the D500
 *     plane sweeps a band of heights near the floor, not just one ring.
 *   - paints the free floor around the truck the same way (2.5 cm cells on the SLAM ground height).
 *   - while recording, keeps the sharpest frame each time the truck has moved ~8 cm or turned ~8°
 *     (keyframes), with its camera pose.
 *
 * Everything is stored relative to the SLAM keyframe it was seen from (its "anchor"), as the map
 * itself is: when a loop closure moves keyframes, the colours and the camera poses move with them.
 *
 * Export (folder via the File System Access API, or a .zip): a dataset Brush, nerfstudio or
 * COLMAP-based trainers read directly:
 *   images/00001.jpg …
 *   sparse/0/cameras.bin, images.bin, points3D.bin   COLMAP (PINHOLE camera)
 *   transforms.json                                   nerfstudio / instant-ngp, ply_file_path below
 *   points3D.ply                                      coloured points (lidar + floor), splat init
 *
 * Camera model: camera-model.js (calibrate.html's result when there is one, else the estimates in
 * vehicle-spec.js). Colours are sampled through the lens distortion; keyframes are saved
 * undistorted, so the datasets are PINHOLE.
 */

import { GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { cameraCal, forFrame, mountAxes, distortToPixel, hasDistortion, undistortImage } from './camera-model.js';
import { PaintDepth, sampleColour } from './paint-depth.js';

const POINT_RES_M = 0.02;
const FLOOR_RES_M = 0.025;
const SAMPLE_W = 240;           // frames are sampled for colour at this width (aspect kept)
const COLOUR_EVERY_S = 0.1;     // colour at most 10× a second (each needs a pixel readback)
const MAX_RANGE_M = 2.5;        // farther returns are too few pixels to colour well
const FLOOR_RANGE_M = 1.4;
const EDGE_PX = 2;
const OCC_LO = 0.65;            // 2D occupancy log-odds that blocks the view (vslam's obstacle level)

/** Intrinsics (+ distortion) for a w×h frame of the driving camera. */
export function cameraIntrinsics(w, h, cal = cameraCal()) {
  return forFrame(cal, w, h);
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

/** Growable store of colour sums keyed by (anchor, local cell). */
class Accum {
  constructor(resM) {
    this.res = resM;
    this.index = new Map();
    this.n = 0;
    this.cap = 0;
    this._grow(4096);
  }

  _grow(cap) {
    const f64 = (old) => { const a = new Float64Array(cap); if (old) a.set(old); return a; };
    const i32 = (old) => { const a = new Int32Array(cap); if (old) a.set(old); return a; };
    this.lx = f64(this.lx); this.ly = f64(this.ly); this.z = f64(this.z);
    this.r = f64(this.r); this.g = f64(this.g); this.b = f64(this.b); this.w = f64(this.w);
    this.anchor = i32(this.anchor);
    this.cap = cap;
  }

  /** lx, ly: metres in the anchor's frame; z: world height. */
  add(a, lx, ly, z, r, g, b, w) {
    const res = this.res;
    const ix = Math.round(lx / res) + 1024;
    const iy = Math.round(ly / res) + 1024;
    const iz = Math.round(z / res) + 128;
    if (ix < 0 || ix > 2047 || iy < 0 || iy > 2047 || iz < 0 || iz > 255) return;
    const key = ((a * 2048 + ix) * 2048 + iy) * 256 + iz;
    let i = this.index.get(key);
    if (i === undefined) {
      if (this.n >= this.cap) this._grow(this.cap * 2);
      i = this.n++;
      this.index.set(key, i);
      this.anchor[i] = a;
    }
    // Bound observation history and downweight large colour disagreements at boundaries.
    // A single misprojected frame must not repaint a well observed surface.
    if (this.w[i] > 2) {
      const residual = Math.max(Math.abs(r - this.r[i] / this.w[i]), Math.abs(g - this.g[i] / this.w[i]), Math.abs(b - this.b[i] / this.w[i]));
      w *= Math.min(1, 45 / Math.max(1, residual));
    }
    if (this.w[i] > 12) {
      const f = 12 / this.w[i];
      for (const arr of [this.lx, this.ly, this.z, this.r, this.g, this.b, this.w]) arr[i] *= f;
    }
    this.lx[i] += lx * w; this.ly[i] += ly * w; this.z[i] += z * w;
    this.r[i] += r * w; this.g[i] += g * w; this.b[i] += b * w; this.w[i] += w;
  }

  clear() { this.index.clear(); this.n = 0; this.w.fill(0); this.lx.fill(0); this.ly.fill(0); this.z.fill(0); this.r.fill(0); this.g.fill(0); this.b.fill(0); }
}

export class SplatCapture {
  constructor(opts = {}) {
    this.opts = {
      keyMoveM: 0.08, keyTurnRad: (8 * Math.PI) / 180, keyWindowS: 0.3, jpegQuality: 0.92,
      metaEveryS: 10, ...opts,
    };
    this.points = new Accum(POINT_RES_M);
    this.floor = new Accum(FLOOR_RES_M);
    this.recording = false;
    this.keyframes = [];      // {name, blob|null, w, h, anchor, rel:{dx,dy,dth}, z, pitch, roll, t, sharp}
    this.dir = null;          // FileSystemDirectoryHandle while saving into a folder
    this.dirName = '';
    this._kfArr = null;       // vslam.keyframes this was built on (a map reset replaces it)
    this._anchors = [];       // anchor index → the vslam keyframe object
    this._anchorOf = new Map(); // vslam keyframe object → anchor index
    this._lastColourT = -1;
    this._lastKey = null;     // pose of the last keyframe kept
    this._cand = null;        // best frame in the current keyframe window
    this._io = Promise.resolve();
    this._pendingWrites = 0;
    this._lastMetaT = 0;
    this.lastError = null;
    this.stats = { colourTicks: 0, colouredHits: 0, tofHits: 0, sharpLast: 0 };
    this._sample = null;
    this._pending = [];       // x, y, z of range returns waiting for the next colour tick
    this._pendingSources = [];
    this.generation = 0;
    this._frameId = null;
  }

  // ---- State -----------------------------------------------------------------------------

  clear() {
    this.generation++;
    this._frameId = null;
    this._lastColourT = -1;
    this._pending = [];
    this._pendingSources = [];
    this.points.clear();
    this.floor.clear();
    this.keyframes = [];
    this._anchors = [];
    this._anchorOf = new Map();
    this._lastKey = null;
    this._cand = null;
  }

  start() { this.recording = true; this._lastKey = null; this._cand = null; }

  async stop() {
    this.recording = false;
    await this._commitCandidate();
    if (this.dir) await this.flush();
  }

  summary() {
    const shown = this.recording ? 'recording' : 'stopped';
    return {
      state: shown,
      keyframes: this.keyframes.length,
      points: this.points.n,
      floorCells: this.floor.n,
      folder: this.dirName || null,
      pendingWrites: this._pendingWrites,
      error: this.lastError,
      colourTicks: this.stats.colourTicks,
      colouredHits: this.stats.colouredHits,
      tofHits: this.stats.tofHits,
    };
  }

  // ---- Per tick ------------------------------------------------------------------------------

  /**
   * frame: canvas / ImageBitmap / video with the camera picture SLAM just processed.
   * t: seconds (any clock, monotonic). scanFresh: vslam.lastScanWorld holds this tick's returns.
   */
  update(frame, vslam, { t, scanFresh = true, frameId = null, frameAgeMs = 0 } = {}) {
    if (!frame || !vslam?.keyframes?.length) return;
    if (this._kfArr !== vslam.keyframes) {
      // Map cleared / SLAM reset: what was anchored to the old keyframes has nothing to sit on
      if (this._kfArr) this.clear();
      this._kfArr = vslam.keyframes;
    }
    // Range returns queue up between colour ticks (the lidar and the colouring run at different
    // rates); they are world points, so colouring them a few tens of ms later is fine
    if (scanFresh && vslam.lastScanWorld?.length) {
      const sw = vslam.lastScanWorld;
      for (let i = 0; i < sw.length && this._pending.length < 60000; i += 5) {
        this._pending.push(sw[i], sw[i + 1], sw[i + 2]); this._pendingSources.push(sw[i + 4]);
      }
    }
    // Keep range returns for the next fresh image, but never paint an old image at a new pose.
    if (frameAgeMs > 250 || (frameId !== null && frameId === this._frameId)) return;
    if (t - this._lastColourT < COLOUR_EVERY_S) return;
    this._lastColourT = t;
    this._frameId = frameId;
    const fw = frame.videoWidth || frame.width;
    const fh = frame.videoHeight || frame.height;
    if (!fw || !fh) return;

    const kfObj = vslam.keyframes[vslam.keyframes.length - 1];
    const a = this._anchorIndex(kfObj);
    const img = this._sampleFrame(frame, fw, fh);
    const K = cameraIntrinsics(img.w, img.h);
    const cam = cameraPose(vslam.pose, vslam.attitude);
    const sharp = sharpness(img);
    this.stats.sharpLast = sharp;
    this.stats.colourTicks++;

    const kc = Math.cos(kfObj.pose.theta), ks = Math.sin(kfObj.pose.theta);
    const toLocal = (wx, wy) => {
      const dx = wx - kfObj.pose.x, dy = wy - kfObj.pose.y;
      return [dx * kc + dy * ks, -dx * ks + dy * kc];
    };

    // Range returns since the last colour tick
    const pend = this._pending;
    this._depth = new PaintDepth(img.w, img.h);
    for (let i = 0; i < pend.length; i += 3) {
      const dx = pend[i] - cam.C[0], dy = pend[i + 1] - cam.C[1], dz = pend[i + 2] - cam.C[2];
      const z = dx * cam.fwd[0] + dy * cam.fwd[1] + dz * cam.fwd[2];
      if (z <= 0.06) continue;
      const [u, v] = distortToPixel((dx * cam.right[0] + dy * cam.right[1] + dz * cam.right[2]) / z,
        (dx * cam.down[0] + dy * cam.down[1] + dz * cam.down[2]) / z, K);
      this._depth.add(u, v, z);
    }
    for (let i = 0; i < pend.length; i += 3) {
      const c = this._colourAt(pend[i], pend[i + 1], pend[i + 2], cam, K, img, vslam, 0.06);
      if (!c) continue;
      const [lx, ly] = toLocal(pend[i], pend[i + 1]);
      this.points.add(a, lx, ly, pend[i + 2], c[0], c[1], c[2], c[3]);
      this.stats.colouredHits++;
      if (this._pendingSources[i / 3] === 2) this.stats.tofHits++;
    }
    pend.length = 0;
    this._pendingSources.length = 0;

    // Free floor in front of the camera
    this._paintFloor(a, vslam, cam, K, img, toLocal);

    if (this.recording) this._keyframeTick(frame, fw, fh, vslam, kfObj, a, t, sharp);
    if (this.dir && t - this._lastMetaT > this.opts.metaEveryS) {
      this._lastMetaT = t;
      this.flush();
    }
  }

  _anchorIndex(kfObj) {
    let a = this._anchorOf.get(kfObj);
    if (a === undefined) {
      a = this._anchors.length;
      this._anchors.push(kfObj);
      this._anchorOf.set(kfObj, a);
    }
    return a;
  }

  /** Current world transform of each anchor (null when SLAM dropped that keyframe). */
  _anchorPoses() {
    const live = new Set(this._kfArr || []);
    return this._anchors.map((kf) => (live.has(kf) ? { x: kf.pose.x, y: kf.pose.y, c: Math.cos(kf.pose.theta), s: Math.sin(kf.pose.theta), theta: kf.pose.theta } : null));
  }

  _sampleFrame(frame, fw, fh) {
    const w = SAMPLE_W;
    const h = Math.round((SAMPLE_W * fh) / fw);
    if (!this._sample || this._sample.w !== w || this._sample.h !== h) {
      const cv = makeCanvas(w, h);
      this._sample = { cv, ctx: cv.getContext('2d', { willReadFrequently: true }), w, h, data: null, gray: new Float32Array(w * h) };
    }
    const s = this._sample;
    s.ctx.drawImage(frame, 0, 0, w, h);
    s.data = s.ctx.getImageData(0, 0, w, h).data;
    const d = s.data, g = s.gray;
    for (let i = 0, p = 0; i < g.length; i++, p += 4) g[i] = 0.299 * d[p] + 0.587 * d[p + 1] + 0.114 * d[p + 2];
    return s;
  }

  /**
   * Colour of world point (wx, wy, wz) in this frame, or null if it is off the picture or hidden
   * behind something in the 2D map. stopShortM: how close to the point the view check stops (a
   * return sits on an obstacle cell itself). Returns [r, g, b, weight].
   */
  _colourAt(wx, wy, wz, cam, K, img, vslam, stopShortM) {
    const dx = wx - cam.C[0], dy = wy - cam.C[1], dz = wz - cam.C[2];
    const zc = dx * cam.fwd[0] + dy * cam.fwd[1] + dz * cam.fwd[2];
    if (zc < 0.06 || zc > MAX_RANGE_M) return null;
    const xc = dx * cam.right[0] + dy * cam.right[1] + dz * cam.right[2];
    const yc = dx * cam.down[0] + dy * cam.down[1] + dz * cam.down[2];
    const [u, v] = distortToPixel(xc / zc, yc / zc, K);
    if (u < EDGE_PX || v < EDGE_PX || u >= img.w - EDGE_PX || v >= img.h - EDGE_PX) return null;
    if (this._depth && !this._depth.visible(u, v, zc)) return null;
    if (occluded(vslam, cam.C, wx, wy, wz, stopShortM)) return null;
    const rgb = sampleColour(img, u, v);
    // Nearer and more central views count for more (finer pixels, less lens fall-off)
    const edge = Math.min(u, img.w - u, v, img.h - v) / (0.5 * img.h);
    const w = Math.min(1, edge * 2) / (0.25 + zc);
    return [...rgb, w];
  }

  _paintFloor(a, vslam, cam, K, img, toLocal) {
    const R = FLOOR_RANGE_M;
    const cx = cam.C[0] + cam.fwd[0] * R * 0.5;
    const cy = cam.C[1] + cam.fwd[1] * R * 0.5;
    const x0w = vslam.gridOriginX - MAP_HALF_M;
    const y0w = vslam.gridOriginY - MAP_HALF_M;
    const gx0 = Math.max(0, Math.floor((cx - R * 0.6 - x0w) / GRID_RES_M));
    const gx1 = Math.min(GRID_DIM - 1, Math.floor((cx + R * 0.6 - x0w) / GRID_RES_M));
    const gy0 = Math.max(0, Math.floor((cy - R * 0.6 - y0w) / GRID_RES_M));
    const gy1 = Math.min(GRID_DIM - 1, Math.floor((cy + R * 0.6 - y0w) / GRID_RES_M));
    const vm = vslam.voxelMap;
    const sub = GRID_RES_M / FLOOR_RES_M; // 2 × 2 floor samples per map cell
    for (let gy = gy0; gy <= gy1; gy++) {
      for (let gx = gx0; gx <= gx1; gx++) {
        const col = gy * GRID_DIM + gx;
        if (vslam.logOdds[col] >= -0.3) continue; // only floor the map has seen free
        const gz = vm.groundAt(col);
        for (let sy = 0; sy < sub; sy++) {
          for (let sx = 0; sx < sub; sx++) {
            const wx = x0w + gx * GRID_RES_M + (sx + 0.5) * FLOOR_RES_M;
            const wy = y0w + gy * GRID_RES_M + (sy + 0.5) * FLOOR_RES_M;
            const c = this._colourAt(wx, wy, gz, cam, K, img, vslam, 0);
            if (!c) continue;
            const [lx, ly] = toLocal(wx, wy);
            this.floor.add(a, lx, ly, gz, c[0], c[1], c[2], c[3]);
          }
        }
      }
    }
  }

  _keyframeTick(frame, fw, fh, vslam, kfObj, a, t, sharp) {
    const p = vslam.pose;
    const last = this._lastKey;
    const moved = !last || Math.hypot(p.x - last.x, p.y - last.y) >= this.opts.keyMoveM
      || Math.abs(wrap(p.theta - last.theta)) >= this.opts.keyTurnRad;
    if (!this._cand && !moved) return;
    if (!this._cand) this._cand = { t0: t, best: null };
    const c = this._cand;
    if (!c.best || sharp > c.best.sharp) {
      if (!c.canvas || c.canvas.width !== fw || c.canvas.height !== fh) c.canvas = makeCanvas(fw, fh);
      c.canvas.getContext('2d').drawImage(frame, 0, 0, fw, fh);
      const kc = Math.cos(kfObj.pose.theta), ks = Math.sin(kfObj.pose.theta);
      const dx = p.x - kfObj.pose.x, dy = p.y - kfObj.pose.y;
      c.best = {
        sharp, t, w: fw, h: fh, anchor: a,
        rel: { dx: dx * kc + dy * ks, dy: -dx * ks + dy * kc, dth: wrap(p.theta - kfObj.pose.theta) },
        z: p.z || 0, pitch: vslam.attitude?.pitch || 0, roll: vslam.attitude?.roll || 0,
        pose: { x: p.x, y: p.y, theta: p.theta },
      };
    }
    if (t - c.t0 >= this.opts.keyWindowS) this._commitCandidate();
  }

  _commitCandidate() {
    const c = this._cand;
    this._cand = null;
    if (!c?.best) return Promise.resolve();
    const k = c.best;
    this._lastKey = k.pose;
    const name = `images/${String(this.keyframes.length + 1).padStart(5, '0')}.jpg`;
    const entry = { ...k, name, blob: null };
    delete entry.pose;
    this.keyframes.push(entry);
    const canvas = c.canvas;
    // Datasets are PINHOLE: take the lens distortion out of the picture first
    const K = cameraIntrinsics(canvas.width, canvas.height);
    if (hasDistortion(K)) {
      const ctx = canvas.getContext('2d');
      const src = ctx.getImageData(0, 0, canvas.width, canvas.height);
      const dst = ctx.createImageData(canvas.width, canvas.height);
      undistortImage(src, dst, K);
      ctx.putImageData(dst, 0, 0);
    }
    const done = toJpeg(canvas, this.opts.jpegQuality).then((blob) => {
      entry.blob = blob;
      if (this.dir) return this._write(name, blob);
      return null;
    }).catch((err) => { this.lastError = String(err); });
    this._pendingWrites++;
    this._io = this._io.then(() => done).finally(() => { this._pendingWrites--; });
    return done;
  }

  // ---- Map view --------------------------------------------------------------------------

  /**
   * Calls cb(x, y, z, r, g, b, isFloor) for every coloured cell inside the box (world metres),
   * at its anchor's current pose.
   */
  forEachColoured(x0, y0, x1, y1, cb, { minW = 0.4 } = {}) {
    const poses = this._anchorPoses();
    for (const [acc, isFloor] of [[this.floor, true], [this.points, false]]) {
      for (let i = 0; i < acc.n; i++) {
        const w = acc.w[i];
        if (w < minW) continue;
        const ap = poses[acc.anchor[i]];
        if (!ap) continue;
        const lx = acc.lx[i] / w, ly = acc.ly[i] / w;
        const x = ap.x + lx * ap.c - ly * ap.s;
        const y = ap.y + lx * ap.s + ly * ap.c;
        if (x < x0 || x > x1 || y < y0 || y > y1) continue;
        cb(x, y, acc.z[i] / w, acc.r[i] / w, acc.g[i] / w, acc.b[i] / w, isFloor);
      }
    }
  }

  // ---- Export ----------------------------------------------------------------------------

  /** Camera poses of the kept keyframes at their anchors' current poses. */
  _framePoses() {
    const poses = this._anchorPoses();
    const out = [];
    for (const k of this.keyframes) {
      const ap = poses[k.anchor];
      if (!ap || !k.blob) continue;
      const pose = {
        x: ap.x + k.rel.dx * ap.c - k.rel.dy * ap.s,
        y: ap.y + k.rel.dx * ap.s + k.rel.dy * ap.c,
        z: k.z,
        theta: ap.theta + k.rel.dth,
      };
      out.push({ k, cam: cameraPose(pose, { pitch: k.pitch, roll: k.roll }) });
    }
    return out;
  }

  _pointList(maxPoints = 400000) {
    const pts = [];
    this.forEachColoured(-1e9, -1e9, 1e9, 1e9, (x, y, z, r, g, b) => pts.push(x, y, z, r, g, b), { minW: 0.4 });
    const n = pts.length / 6;
    if (n <= maxPoints) return pts;
    const step = n / maxPoints;
    const out = [];
    for (let i = 0; i < maxPoints; i++) {
      const j = Math.floor(i * step) * 6;
      out.push(pts[j], pts[j + 1], pts[j + 2], pts[j + 3], pts[j + 4], pts[j + 5]);
    }
    return out;
  }

  /** Bounded training snapshot. Measured returns and inferred floor remain distinguishable. */
  liveSnapshot(maxFrames = 160, maxPoints = 40000) {
    const ready = this._framePoses(), last = ready[ready.length - 1]?.k;
    // A stream resolution change must not mix incompatible intrinsics in one training batch.
    const all = ready.filter(({k}) => k.w === last.w && k.h === last.h);
    const selected = all.length <= maxFrames ? all : Array.from({ length: maxFrames }, (_, i) => all[Math.round(i * (all.length - 1) / (maxFrames - 1))]);
    const K = cameraIntrinsics(selected[0]?.k.w || 640, selected[0]?.k.h || 400);
    const transforms = nerfstudioTransforms(selected, K);
    // Floor is an inference, not a measured range return. Limit its share of the seed cloud.
    const measured = [], floor = [];
    this.forEachColoured(-1e9, -1e9, 1e9, 1e9, (x, y, z, r, g, b, isFloor) => {
      (isFloor ? floor : measured).push(x, y, z, r, g, b);
    }, { minW: 0.4 });
    const sample = (a, n) => {
      if (a.length / 6 <= n) return a;
      const out = [], step = a.length / 6 / n;
      for (let i = 0; i < n; i++) { const k = Math.floor(i * step) * 6; out.push(...a.slice(k, k + 6)); }
      return out;
    };
    return { generation: this.generation, transforms,
      anchors: this._anchorPoses().map(p => p ? [p.x, p.y, p.theta] : null),
      measured: sample(measured, Math.floor(maxPoints * 0.75)), floor: sample(floor, Math.floor(maxPoints * 0.25)),
      images: selected.map(({ k }) => ({ name: k.name, blob: k.blob })) };
  }

  /** The dataset's metadata files: [{name, data: Uint8Array}] (images are separate). */
  buildMeta() {
    const frames = this._framePoses();
    const pts = this._pointList();
    const w = frames[0]?.k.w || 640;
    const h = frames[0]?.k.h || 400;
    const K = cameraIntrinsics(w, h);
    return [
      { name: 'transforms.json', data: utf8(JSON.stringify(nerfstudioTransforms(frames, K), null, 1)) },
      { name: 'points3D.ply', data: plyBinary(pts) },
      { name: 'sparse/0/cameras.bin', data: colmapCameras(K) },
      { name: 'sparse/0/images.bin', data: colmapImages(frames) },
      { name: 'sparse/0/points3D.bin', data: colmapPoints(pts) },
      { name: 'capture.json', data: utf8(JSON.stringify({
        created: new Date().toISOString(),
        keyframes: frames.length,
        points: pts.length / 6,
        camera: { pinhole: { w: K.w, h: K.h, fx: K.fx, fy: K.fy, cx: K.cx, cy: K.cy }, images: 'undistorted', calibration: cameraCal() },
        frame: 'world: metres, z up (SLAM map frame)',
      }, null, 1)) },
    ];
  }

  /** Whole dataset as a .zip Blob. */
  async buildZip() {
    await this._io;
    const files = [];
    for (const k of this.keyframes) if (k.blob) files.push({ name: k.name, data: new Uint8Array(await k.blob.arrayBuffer()) });
    files.push(...this.buildMeta());
    return zipStore(files);
  }

  /** Save into a folder the user picks (Chrome / Edge). Writes what is captured so far, then keeps it current. */
  async chooseFolder() {
    if (!globalThis.showDirectoryPicker) throw new Error('this browser cannot save into a folder: use the .zip');
    const dir = await globalThis.showDirectoryPicker({ mode: 'readwrite', id: 'splat-capture' });
    this.dir = dir;
    this.dirName = dir.name;
    for (const k of this.keyframes) if (k.blob) await this._write(k.name, k.blob);
    await this.flush();
  }

  /** Rewrite the metadata files in the folder (poses move with loop closures). */
  flush() {
    if (!this.dir) return Promise.resolve();
    const meta = this.buildMeta();
    this._pendingWrites++;
    this._io = this._io.then(async () => {
      for (const f of meta) await this._writeNow(f.name, f.data);
    }).catch((err) => { this.lastError = String(err); }).finally(() => { this._pendingWrites--; });
    return this._io;
  }

  _write(name, data) {
    this._pendingWrites++;
    this._io = this._io.then(() => this._writeNow(name, data))
      .catch((err) => { this.lastError = String(err); }).finally(() => { this._pendingWrites--; });
    return this._io;
  }

  async _writeNow(path, data) {
    const parts = path.split('/');
    let d = this.dir;
    for (const p of parts.slice(0, -1)) d = await d.getDirectoryHandle(p, { create: true });
    const fh = await d.getFileHandle(parts[parts.length - 1], { create: true });
    const wr = await fh.createWritable();
    await wr.write(data);
    await wr.close();
  }
}

// ---- Helpers ---------------------------------------------------------------------------------

function wrap(a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

function makeCanvas(w, h) {
  if (typeof OffscreenCanvas !== 'undefined') return new OffscreenCanvas(w, h);
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  return c;
}

function toJpeg(canvas, q) {
  if (canvas.convertToBlob) return canvas.convertToBlob({ type: 'image/jpeg', quality: q });
  return new Promise((res, rej) => canvas.toBlob((b) => (b ? res(b) : rej(new Error('jpeg encode failed'))), 'image/jpeg', q));
}

/** Variance of the Laplacian of the sampled grey image: higher = sharper (less motion blur). */
function sharpness(img) {
  const { w, h, gray } = img;
  let s = 0, s2 = 0, n = 0;
  for (let y = 1; y < h - 1; y += 2) {
    for (let x = 1; x < w - 1; x += 2) {
      const i = y * w + x;
      const l = 4 * gray[i] - gray[i - 1] - gray[i + 1] - gray[i - w] - gray[i + w];
      s += l; s2 += l * l; n++;
    }
  }
  return n ? s2 / n - (s / n) ** 2 : 0;
}

/**
 * Is the view from camera centre C to (wx, wy, wz) blocked by an obstacle column in the 2D map
 * that stands taller than the sight line there? Stops stopShortM before the point.
 */
function occluded(vslam, C, wx, wy, wz, stopShortM) {
  const dx = wx - C[0], dy = wy - C[1];
  const len = Math.hypot(dx, dy);
  const end = len - stopShortM - GRID_RES_M * 0.75;
  if (end <= 0) return false;
  const x0w = vslam.gridOriginX - MAP_HALF_M;
  const y0w = vslam.gridOriginY - MAP_HALF_M;
  const step = GRID_RES_M * 0.5;
  const lo = vslam.logOdds;
  const top = vslam.maxHeightGrid;
  const vm = vslam.voxelMap;
  let lastCol = -1;
  for (let s = step; s < end; s += step) {
    const f = s / len;
    const gx = Math.floor((C[0] + dx * f - x0w) / GRID_RES_M);
    const gy = Math.floor((C[1] + dy * f - y0w) / GRID_RES_M);
    if (gx < 0 || gy < 0 || gx >= GRID_DIM || gy >= GRID_DIM) return false;
    const col = gy * GRID_DIM + gx;
    if (col === lastCol) continue;
    lastCol = col;
    if (lo[col] <= OCC_LO) continue;
    const rayZ = C[2] + (wz - C[2]) * f;
    if (vm.groundAt(col) + (top[col] || 0.05) >= rayZ) return true;
  }
  return false;
}

function utf8(s) { return new TextEncoder().encode(s); }

/** nerfstudio / instant-ngp transforms.json: camera-to-world in OpenGL axes (x right, y up, z back). */
function nerfstudioTransforms(frames, K) {
  return {
    camera_model: 'OPENCV',
    fl_x: K.fx, fl_y: K.fy, cx: K.cx, cy: K.cy, w: K.w, h: K.h,
    k1: 0, k2: 0, p1: 0, p2: 0,
    camera_angle_x: 2 * Math.atan(K.w / (2 * K.fx)),
    ply_file_path: 'points3D.ply',
    frames: frames.map(({ k, cam }) => ({
      file_path: k.name,
      transform_matrix: [
        [cam.right[0], -cam.down[0], -cam.fwd[0], cam.C[0]],
        [cam.right[1], -cam.down[1], -cam.fwd[1], cam.C[1]],
        [cam.right[2], -cam.down[2], -cam.fwd[2], cam.C[2]],
        [0, 0, 0, 1],
      ],
    })),
  };
}

function plyBinary(pts) {
  const n = pts.length / 6;
  const header = utf8(`ply\nformat binary_little_endian 1.0\nelement vertex ${n}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n`);
  const buf = new ArrayBuffer(header.length + n * 15);
  new Uint8Array(buf).set(header);
  const dv = new DataView(buf);
  let o = header.length;
  for (let i = 0; i < pts.length; i += 6) {
    dv.setFloat32(o, pts[i], true); dv.setFloat32(o + 4, pts[i + 1], true); dv.setFloat32(o + 8, pts[i + 2], true);
    dv.setUint8(o + 12, clamp255(pts[i + 3])); dv.setUint8(o + 13, clamp255(pts[i + 4])); dv.setUint8(o + 14, clamp255(pts[i + 5]));
    o += 15;
  }
  return new Uint8Array(buf);
}

function clamp255(v) { return Math.max(0, Math.min(255, Math.round(v))); }

/** Little binary writer for the COLMAP files. */
class Bin {
  constructor(size = 1024) { this.buf = new ArrayBuffer(size); this.dv = new DataView(this.buf); this.o = 0; }
  _need(n) {
    if (this.o + n <= this.buf.byteLength) return;
    let cap = this.buf.byteLength * 2;
    while (cap < this.o + n) cap *= 2;
    const nb = new ArrayBuffer(cap);
    new Uint8Array(nb).set(new Uint8Array(this.buf));
    this.buf = nb;
    this.dv = new DataView(nb);
  }
  u64(v) { this._need(8); this.dv.setBigUint64(this.o, BigInt(v), true); this.o += 8; }
  i32(v) { this._need(4); this.dv.setInt32(this.o, v, true); this.o += 4; }
  f64(v) { this._need(8); this.dv.setFloat64(this.o, v, true); this.o += 8; }
  u8(v) { this._need(1); this.dv.setUint8(this.o, v); this.o += 1; }
  str0(s) { const b = utf8(s); this._need(b.length + 1); new Uint8Array(this.buf, this.o, b.length).set(b); this.o += b.length; this.u8(0); }
  bytes() { return new Uint8Array(this.buf, 0, this.o).slice(); }
}

function colmapCameras(K) {
  const b = new Bin();
  b.u64(1);
  b.i32(1); b.i32(1); // camera 1, PINHOLE
  b.u64(K.w); b.u64(K.h);
  b.f64(K.fx); b.f64(K.fy); b.f64(K.cx); b.f64(K.cy);
  return b.bytes();
}

/** World-to-camera rotation (rows = camera axes) as a unit quaternion [w, x, y, z]. */
function quatFromRows(r) {
  const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = r;
  const tr = m00 + m11 + m22;
  let w, x, y, z;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    w = 0.25 * s; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    w = (m21 - m12) / s; x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    w = (m02 - m20) / s; x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s;
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s;
  }
  const n = Math.hypot(w, x, y, z);
  return w < 0 ? [-w / n, -x / n, -y / n, -z / n] : [w / n, x / n, y / n, z / n];
}

function colmapImages(frames) {
  const b = new Bin(frames.length * 128 + 64);
  b.u64(frames.length);
  frames.forEach(({ k, cam }, i) => {
    const R = [...cam.right, ...cam.down, ...cam.fwd]; // world → camera rows
    const q = quatFromRows(R);
    const t = [0, 1, 2].map((r) => -(R[r * 3] * cam.C[0] + R[r * 3 + 1] * cam.C[1] + R[r * 3 + 2] * cam.C[2]));
    b.i32(i + 1);
    q.forEach((v) => b.f64(v));
    t.forEach((v) => b.f64(v));
    b.i32(1);
    b.str0(k.name.replace(/^images\//, ''));
    b.u64(0); // no 2D observations
  });
  return b.bytes();
}

function colmapPoints(pts) {
  const n = pts.length / 6;
  const b = new Bin(n * 51 + 16);
  b.u64(n);
  for (let i = 0; i < n; i++) {
    const o = i * 6;
    b.u64(i + 1);
    b.f64(pts[o]); b.f64(pts[o + 1]); b.f64(pts[o + 2]);
    b.u8(clamp255(pts[o + 3])); b.u8(clamp255(pts[o + 4])); b.u8(clamp255(pts[o + 5]));
    b.f64(0); // reprojection error
    b.u64(0); // track length
  }
  return b.bytes();
}

// ---- Minimal .zip (stored, no compression: the JPEGs are compressed already) --------------------

const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    t[n] = c >>> 0;
  }
  return t;
})();

function crc32(data) {
  let c = 0xffffffff;
  for (let i = 0; i < data.length; i++) c = CRC_TABLE[(c ^ data[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

export function zipStore(files) {
  const parts = [];
  const central = [];
  let offset = 0;
  for (const f of files) {
    const name = utf8(f.name);
    const crc = crc32(f.data);
    const lh = new DataView(new ArrayBuffer(30));
    lh.setUint32(0, 0x04034b50, true); lh.setUint16(4, 20, true); lh.setUint16(6, 0x0800, true); lh.setUint16(8, 0, true);
    lh.setUint32(14, crc, true); lh.setUint32(18, f.data.length, true); lh.setUint32(22, f.data.length, true);
    lh.setUint16(26, name.length, true);
    parts.push(new Uint8Array(lh.buffer), name, f.data);
    const ch = new DataView(new ArrayBuffer(46));
    ch.setUint32(0, 0x02014b50, true); ch.setUint16(4, 20, true); ch.setUint16(6, 20, true); ch.setUint16(8, 0x0800, true);
    ch.setUint32(16, crc, true); ch.setUint32(20, f.data.length, true); ch.setUint32(24, f.data.length, true);
    ch.setUint16(28, name.length, true); ch.setUint32(42, offset, true);
    central.push(new Uint8Array(ch.buffer), name);
    offset += 30 + name.length + f.data.length;
  }
  const cdSize = central.reduce((s, p) => s + p.length, 0);
  const end = new DataView(new ArrayBuffer(22));
  end.setUint32(0, 0x06054b50, true); end.setUint16(8, files.length, true); end.setUint16(10, files.length, true);
  end.setUint32(12, cdSize, true); end.setUint32(16, offset, true);
  return new Blob([...parts, ...central, new Uint8Array(end.buffer)], { type: 'application/zip' });
}
