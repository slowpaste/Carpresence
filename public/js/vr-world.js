/**
 * VR view world content, all in the robot's world frame (x forward, y left, z up, metres): the
 * caller parents everything under one group rotated into three.js's y-up frame.
 *
 *   PointCloud      map voxels + free floor as round points (one draw call), height or accumulated
 *                   camera colours, optional live projective painting from the current frame
 *   TruckModel      box body + wheels + nose, posed by pose + attitude like vslam does
 *   CameraProjection the camera frame on an image plane inside the camera's frustum (lens distortion
 *                   undone by placing a vertex grid on the undistorted rays), at the true camera pose
 *   CameraColours   per-voxel colours accumulated from frames (z-buffered at low resolution)
 */

import * as THREE from 'three';
import { GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { HEIGHT_LUT_RGB, heightIndex } from './mapping.js';
import { forFrame, pixelToNormalised, distortToPixel } from './camera-model.js';
import { TRUCK_BOXES, WHEELS, TYRE_R, TYRE_W, WheelMotion, frontWheelAngles, footprintOutline, TOF_SENSORS, proximityWarning } from './truck-shape.js';

export const MAX_POINTS = 300000;
const FLOOR_RGB = [0.24, 0.29, 0.36];
const FLOOR_SIZE = 0.6;            // floor points smaller than obstacle voxels (less clutter up close)
const KEY_RES = 0.025;

const keyOf = (x, y, z) =>
  ((Math.round(x / KEY_RES) + 8192) * 16384 + (Math.round(y / KEY_RES) + 8192)) * 1024 + (Math.round(z / KEY_RES) + 512);

/** Rotation body → world as vslam/splat-capture use it: Rz(theta) · Ry(-pitch) · Rx(roll). */
export function attitudeQuaternion(theta, pitch, roll, out = new THREE.Quaternion()) {
  const qz = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), theta);
  const qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -pitch);
  const qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), roll);
  return out.copy(qz).multiply(qy).multiply(qx);
}

/** World → OpenCV camera matrix (rows right, down, fwd) for a cameraPose() result. */
export function worldToCamMatrix(cp, out = new THREE.Matrix4()) {
  const [r, d, f, C] = [cp.right, cp.down, cp.fwd, cp.C];
  const dot = (a) => a[0] * C[0] + a[1] * C[1] + a[2] * C[2];
  return out.set(
    r[0], r[1], r[2], -dot(r),
    d[0], d[1], d[2], -dot(d),
    f[0], f[1], f[2], -dot(f),
    0, 0, 0, 1,
  );
}

const POINT_VS = /* glsl */ `
  attribute vec3 aColor;
  attribute float aScale;
  uniform float uSize, uPxScale, uWorldScale, uPaint, uMaxRange;
  uniform mat4 uW2C;
  uniform vec4 uK;      // fx, fy, cx, cy as fractions of the frame width / height
  uniform vec4 uDist;   // k1, k2, p1, p2
  uniform float uK3;
  varying vec3 vColor;
  varying vec2 vUv;
  varying float vIn;
  void main() {
    vec4 mv = modelViewMatrix * vec4(position, 1.0);
    gl_Position = projectionMatrix * mv;
    gl_PointSize = clamp(aScale * uSize * uWorldScale * projectionMatrix[1][1] * uPxScale / max(-mv.z, 1e-3), 1.5, 26.0);
    vColor = aColor;
    vIn = 0.0;
    vUv = vec2(0.0);
    if (uPaint > 0.0) {
      vec4 c = uW2C * vec4(position, 1.0);
      if (c.z > 0.05 && c.z < uMaxRange) {
        vec2 n = c.xy / c.z;
        float r2 = dot(n, n);
        if (r2 < 1.5) {
          float rad = 1.0 + r2 * (uDist.x + r2 * (uDist.y + r2 * uK3));
          vec2 d = n * rad + vec2(2.0 * uDist.z * n.x * n.y + uDist.w * (r2 + 2.0 * n.x * n.x),
                                  uDist.z * (r2 + 2.0 * n.y * n.y) + 2.0 * uDist.w * n.x * n.y);
          vec2 px = vec2(uK.x * d.x + uK.z, uK.y * d.y + uK.w);
          if (px.x > 0.0 && px.x < 1.0 && px.y > 0.0 && px.y < 1.0) { vIn = 1.0; vUv = vec2(px.x, 1.0 - px.y); }
        }
      }
    }
  }`;

const POINT_FS = /* glsl */ `
  uniform sampler2D uTex;
  uniform float uPaint;
  varying vec3 vColor;
  varying vec2 vUv;
  varying float vIn;
  void main() {
    vec2 q = gl_PointCoord - 0.5;
    if (dot(q, q) > 0.25) discard;
    vec3 col = vColor;
    if (vIn > 0.5) col = mix(col, texture2D(uTex, vUv).rgb, uPaint);
    gl_FragColor = vec4(col, 1.0);
  }`;

export class PointCloud {
  constructor(frameTexture) {
    this.uniforms = {
      uSize: { value: 0.045 }, uPxScale: { value: 500 }, uWorldScale: { value: 1 },
      uPaint: { value: 0 }, uMaxRange: { value: 4 }, uW2C: { value: new THREE.Matrix4() },
      uK: { value: new THREE.Vector4(1, 1, 0.5, 0.5) }, uDist: { value: new THREE.Vector4() }, uK3: { value: 0 },
      uTex: { value: frameTexture },
    };
    this.material = new THREE.ShaderMaterial({ uniforms: this.uniforms, vertexShader: POINT_VS, fragmentShader: POINT_FS });
    this.geometry = new THREE.BufferGeometry();
    this.points = new THREE.Points(this.geometry, this.material);
    this.points.frustumCulled = false;
    this.n = 0;
    this.nVox = 0;
    this.nFloor = 0;
    this.pos = new Float32Array(0);
    this.base = new Float32Array(0);
    this.keys = new Float64Array(0);
    this.bounds = null;
  }

  /** Rebuild from the replica. opts: {floor, heightRange, colours (CameraColours|null)}. */
  rebuild(vslam, { floor = true, heightRange = null, colours = null } = {}) {
    const vm = vslam.voxelMap;
    const pos = [], base = [];
    let lo = heightRange?.lo, hi = heightRange?.hi;
    if (!Number.isFinite(lo) || !Number.isFinite(hi) || hi - lo < 0.05) {
      lo = Infinity; hi = -Infinity;
      vm.forEachOccupied(-1e9, -1e9, 1e9, 1e9, (x, y, z, l, g) => { if (!g) { lo = Math.min(lo, z); hi = Math.max(hi, z); } });
      if (!(hi > lo)) { lo = -0.02; hi = 0.3; }
    }
    const lut = HEIGHT_LUT_RGB;
    let nVox = 0;
    let bx0 = Infinity, bx1 = -Infinity, by0 = Infinity, by1 = -Infinity;
    vm.forEachOccupied(-1e9, -1e9, 1e9, 1e9, (x, y, z, l, isFloor) => {
      if (isFloor || nVox >= MAX_POINTS) return; // floor returns: the free-floor layer shows them
      const k = heightIndex(z, lo, hi) * 3;
      pos.push(x, y, z);
      base.push(lut[k] / 255, lut[k + 1] / 255, lut[k + 2] / 255);
      nVox++;
      if (x < bx0) bx0 = x; if (x > bx1) bx1 = x; if (y < by0) by0 = y; if (y > by1) by1 = y;
    });
    let nFloor = 0;
    if (floor && vslam.exploredBounds && vslam.logOdds) {
      const b = vslam.exploredBounds;
      const toG = (w, o) => Math.floor((w - o + MAP_HALF_M) / GRID_RES_M);
      const gx0 = Math.max(0, toG(b.minX - 0.5, vslam.gridOriginX)), gx1 = Math.min(GRID_DIM - 1, toG(b.maxX + 0.5, vslam.gridOriginX));
      const gy0 = Math.max(0, toG(b.minY - 0.5, vslam.gridOriginY)), gy1 = Math.min(GRID_DIM - 1, toG(b.maxY + 0.5, vslam.gridOriginY));
      const x0w = vslam.gridOriginX - MAP_HALF_M, y0w = vslam.gridOriginY - MAP_HALF_M;
      for (let gy = gy0; gy <= gy1; gy++) {
        for (let gx = gx0; gx <= gx1; gx++) {
          const col = gy * GRID_DIM + gx;
          if (vslam.logOdds[col] >= -0.3) continue;
          if (nVox + nFloor >= MAX_POINTS) break;
          const x = x0w + (gx + 0.5) * GRID_RES_M, y = y0w + (gy + 0.5) * GRID_RES_M;
          pos.push(x, y, vm.groundAt(col) - 0.005);
          base.push(...FLOOR_RGB);
          nFloor++;
          if (x < bx0) bx0 = x; if (x > bx1) bx1 = x; if (y < by0) by0 = y; if (y > by1) by1 = y;
        }
      }
    }
    this.n = nVox + nFloor;
    this.nVox = nVox;
    this.nFloor = nFloor;
    this.pos = new Float32Array(pos);
    this.base = new Float32Array(base);
    this.keys = new Float64Array(this.n);
    for (let i = 0; i < this.n; i++) this.keys[i] = keyOf(this.pos[i * 3], this.pos[i * 3 + 1], this.pos[i * 3 + 2]);
    this.bounds = this.n ? { minX: bx0, maxX: bx1, minY: by0, maxY: by1 } : null;
    this.heightRange = { lo, hi };
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(this.pos, 3));
    g.setAttribute('aColor', new THREE.BufferAttribute(new Float32Array(this.n * 3), 3));
    const sc = new Float32Array(this.n).fill(1);
    sc.fill(FLOOR_SIZE, nVox);
    g.setAttribute('aScale', new THREE.BufferAttribute(sc, 1));
    this.geometry.dispose();
    this.geometry = g;
    this.points.geometry = g;
    this.recolour(colours);
  }

  /** Height colours, or camera colours where the store has them (colours = CameraColours|null). */
  recolour(colours) {
    const attr = this.geometry.getAttribute('aColor');
    if (!attr) return 0;
    const c = attr.array;
    c.set(this.base);
    let hit = 0;
    if (colours) {
      for (let i = 0; i < this.n; i++) {
        const rgb = colours.get(this.keys[i]);
        if (rgb) { c[i * 3] = rgb[0]; c[i * 3 + 1] = rgb[1]; c[i * 3 + 2] = rgb[2]; hit++; }
        else { c[i * 3] *= 0.45; c[i * 3 + 1] *= 0.45; c[i * 3 + 2] *= 0.45; }
      }
    }
    attr.needsUpdate = true;
    this.coloured = hit;
    return hit;
  }

  /** Live projective painting from the frame shown (cp: cameraPose(), K: forFrame() of the frame). */
  setPaint(mix, cp, K) {
    this.uniforms.uPaint.value = cp && K ? mix : 0;
    if (!cp || !K) return;
    worldToCamMatrix(cp, this.uniforms.uW2C.value);
    this.uniforms.uK.value.set(K.fx / K.w, K.fy / K.h, K.cx / K.w, K.cy / K.h);
    this.uniforms.uDist.value.set(K.k1, K.k2, K.p1, K.p2);
    this.uniforms.uK3.value = K.k3 || 0;
  }
}

/**
 * Colours for map points from camera frames, keyed by 2.5 cm cell (so they survive map rebuilds).
 * Each accumulate() projects the current cloud into a small copy of the frame, keeps the nearest
 * point per pixel neighbourhood (occlusion) and averages the pixel colour into the visible points.
 */
export class CameraColours {
  constructor() {
    this.index = new Map();
    this.sum = new Float32Array(4 * 65536);
    this.n = 0;
    this.canvas = document.createElement('canvas');
    this.canvas.width = 160;
    this.canvas.height = 100;
    this.ctx = this.canvas.getContext('2d', { willReadFrequently: true });
  }

  clear() { this.index.clear(); this.n = 0; this.sum.fill(0); }

  get(key) {
    const i = this.index.get(key);
    if (i === undefined) return null;
    const s = this.sum, w = s[i * 4 + 3];
    return w > 0 ? [s[i * 4] / w, s[i * 4 + 1] / w, s[i * 4 + 2] / w] : null;
  }

  accumulate(cloud, bmp, cp, cal, maxRange = 3.5) {
    const W = this.canvas.width, H = Math.max(1, Math.round(W * bmp.height / bmp.width));
    if (this.canvas.height !== H) this.canvas.height = H;
    this.ctx.drawImage(bmp, 0, 0, W, H);
    const img = this.ctx.getImageData(0, 0, W, H).data;
    const K = forFrame(cal, W, H);
    const n = cloud.n, P = cloud.pos;
    const [r, d, f, C] = [cp.right, cp.down, cp.fwd, cp.C];
    const zbuf = new Float32Array(W * H).fill(1e9);
    const pix = new Int32Array(n).fill(-1);
    const depth = new Float32Array(n);
    for (let i = 0; i < n; i++) {
      const dx = P[i * 3] - C[0], dy = P[i * 3 + 1] - C[1], dz = P[i * 3 + 2] - C[2];
      const zc = dx * f[0] + dy * f[1] + dz * f[2];
      if (zc < 0.08 || zc > maxRange) continue;
      const xn = (dx * r[0] + dy * r[1] + dz * r[2]) / zc, yn = (dx * d[0] + dy * d[1] + dz * d[2]) / zc;
      if (xn * xn + yn * yn > 1.5) continue;
      const [u, v] = distortToPixel(xn, yn, K);
      const ui = Math.floor(u), vi = Math.floor(v);
      if (ui < 0 || vi < 0 || ui >= W || vi >= H) continue;
      pix[i] = vi * W + ui;
      depth[i] = zc;
      // Footprint about one 5 cm voxel wide, so nearer surfaces hide what is behind them
      const rad = Math.min(3, Math.floor((0.025 * K.fx) / zc));
      for (let yy = Math.max(0, vi - rad); yy <= Math.min(H - 1, vi + rad); yy++) {
        for (let xx = Math.max(0, ui - rad); xx <= Math.min(W - 1, ui + rad); xx++) {
          const j = yy * W + xx;
          if (zc < zbuf[j]) zbuf[j] = zc;
        }
      }
    }
    let added = 0;
    for (let i = 0; i < n; i++) {
      const j = pix[i];
      if (j < 0) continue;
      const zc = depth[i];
      if (zc > zbuf[j] + 0.04 + 0.03 * zc) continue;
      const key = cloud.keys[i];
      let k = this.index.get(key);
      if (k === undefined) {
        if (this.n * 4 >= this.sum.length) { const s = new Float32Array(this.sum.length * 2); s.set(this.sum); this.sum = s; }
        k = this.n++;
        this.index.set(key, k);
      }
      const w = 1 / (1 + zc);
      const s = this.sum;
      s[k * 4] += (img[j * 4] / 255) * w;
      s[k * 4 + 1] += (img[j * 4 + 1] / 255) * w;
      s[k * 4 + 2] += (img[j * 4 + 2] / 255) * w;
      s[k * 4 + 3] += w;
      added++;
    }
    return added;
  }
}

export class TruckModel {
  constructor() {
    this.group = new THREE.Group();
    this.group.matrixAutoUpdate = false;
    this.edgeMats = [];
    this.tofParts = {};
    // Body, phone, D500, camera, ToFs (truck-shape.js, from vehicle-spec.js)
    for (const b of TRUCK_BOXES) {
      const geo = b.round
        ? new THREE.CylinderGeometry(Math.min(b.s[0], b.s[1]) / 2, Math.min(b.s[0], b.s[1]) / 2, b.s[2], 20)
        : new THREE.BoxGeometry(b.s[0], b.s[1], b.s[2]);
      if (b.round) geo.rotateX(Math.PI / 2); // cylinder axis y → z (the D500 stands up)
      const mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: b.color, transparent: true, opacity: 0.7, depthWrite: false }));
      mesh.position.set(b.c[0], b.c[1], b.c[2]);
      mesh.rotation.z = b.yaw || 0;
      const em = new THREE.LineBasicMaterial({ color: b.edge, transparent: true, opacity: 0.95 });
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 30), em);
      edges.position.copy(mesh.position);
      edges.rotation.z = mesh.rotation.z;
      if (b.tof) { mesh.material.opacity = 0.95; this.tofParts[b.tof] = { mesh, em }; }
      if (b.edge === 0x38bdf8) this.edgeMats.push(em);
      this.group.add(mesh, edges);
    }
    // Wheels: a steering pivot (front) holding a rolling hub; tyre, rim and spokes so the rolling shows
    const tyreGeo = new THREE.CylinderGeometry(TYRE_R, TYRE_R, TYRE_W, 24, 1, true); // axis y = the axle
    const sideGeo = new THREE.RingGeometry(TYRE_R * 0.62, TYRE_R, 24);
    const rimGeo = new THREE.CircleGeometry(TYRE_R * 0.62, 20);
    const spokeGeo = new THREE.BoxGeometry(TYRE_R * 1.2, 0.0015, TYRE_R * 0.14);
    const tyreMat = new THREE.MeshBasicMaterial({ color: 0x1f2937, side: THREE.DoubleSide });
    const rimMat = new THREE.MeshBasicMaterial({ color: 0x94a3b8, side: THREE.DoubleSide });
    const spokeMat = new THREE.MeshBasicMaterial({ color: 0xf8fafc });
    const treadMat = new THREE.MeshBasicMaterial({ color: 0x475569 });
    this.wheels = WHEELS.map((w) => {
      const pivot = new THREE.Group();
      pivot.position.set(w.x, w.y, TYRE_R);
      const hub = new THREE.Group();
      hub.add(new THREE.Mesh(tyreGeo, tyreMat));
      const out = Math.sign(w.y) * (TYRE_W / 2 + 0.0004); // outer face
      for (const [geo, mat, y] of [[sideGeo, tyreMat, out], [rimGeo, rimMat, out]]) {
        const m = new THREE.Mesh(geo, mat);
        m.rotation.x = Math.PI / 2; // ring / circle in x-y → x-z (facing the axle)
        m.position.y = y;
        hub.add(m);
      }
      for (let k = 0; k < 3; k++) {
        const sp = new THREE.Mesh(spokeGeo, spokeMat);
        sp.rotation.y = (k * Math.PI) / 3;
        sp.position.y = out + Math.sign(w.y) * 0.0008;
        hub.add(sp);
      }
      // Tread blocks around the tyre
      for (let k = 0; k < 10; k++) {
        const a = (k / 10) * Math.PI * 2;
        const t = new THREE.Mesh(new THREE.BoxGeometry(0.003, TYRE_W * 1.02, 0.0025), treadMat);
        t.position.set(Math.sin(a) * TYRE_R, 0, Math.cos(a) * TYRE_R);
        t.rotation.y = a;
        hub.add(t);
      }
      pivot.add(hub);
      this.group.add(pivot);
      return { ...w, pivot, hub };
    });
    // A tall thin beacon so the truck can be found at tabletop scale
    const top = Math.max(...TRUCK_BOXES.map((b) => b.c[2] + b.s[2] / 2));
    const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.6, 6), new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.5 }));
    beacon.rotation.x = Math.PI / 2;
    beacon.position.set(0, 0, top + 0.3);
    this.beacon = beacon;
    this.group.add(beacon);
    this.motion = new WheelMotion();
    this._q = new THREE.Quaternion();
    // Driver views: only the base's outline on the ground (the body would sit in your face)
    this.footprint = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(footprintOutline().map(([x, y]) => new THREE.Vector3(x, y, 0.003))),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.9 }),
    );
    this.footprint.matrixAutoUpdate = false;
    this.footprint.visible = false;
    this.edgeMats.push(this.footprint.material);
    // ToF beams out to each reading, coloured by that side's warning (shown in every view)
    this.sensors = new THREE.Group();
    this.sensors.matrixAutoUpdate = false;
    this.beams = TOF_SENSORS.map((t) => {
      const mat = new THREE.LineDashedMaterial({ color: 0x22c55e, dashSize: 0.06, gapSize: 0.04, transparent: true, opacity: 0.9 });
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(1, 0, 0)]), mat);
      line.computeLineDistances(); // a unit line stretched to the reading: dashes are fractions of it
      line.position.set(t.x, t.y, t.z);
      line.rotation.z = t.yaw;
      const dot = new THREE.Mesh(new THREE.SphereGeometry(0.008, 10, 8), new THREE.MeshBasicMaterial({ color: 0x22c55e }));
      line.add(dot);
      line.visible = false;
      this.sensors.add(line);
      return { ...t, line, mat, dot };
    });
  }

  /**
   * Proximity: clear {front, left, right, rear} (m from the body; null / Infinity = nothing near;
   * null object = no data) colours each ToF; tof {left, ...} (m) draws its beam to the reading.
   */
  setProximity(clear, tof) {
    for (const [k, part] of Object.entries(this.tofParts)) {
      const d = clear ? clear[k] : undefined;
      const w = proximityWarning(d === null ? Infinity : d, Boolean(clear));
      part.mesh.material.color.setHex(w.hex);
      part.em.color.setHex(w.hex);
      const s = 1 + 0.6 * w.level;
      part.mesh.scale.set(s, s, s);
    }
    for (const b of this.beams) {
      const d = tof?.[b.key];
      b.line.visible = d > 0 && d <= 1.2;
      if (!b.line.visible) continue;
      const cd = clear ? clear[b.key] : undefined;
      const w = proximityWarning(cd === null ? Infinity : cd, Boolean(clear));
      b.line.scale.set(d, 1, 1);
      b.dot.scale.set(1 / d, 1, 1); // undo the line's stretch for the dot
      b.dot.position.set(1, 0, 0);
      b.mat.color.setHex(w.hex);
      b.dot.material.color.setHex(w.hex);
    }
  }

  /** 'full' (god view), 'outline' (driver views) or 'none'. */
  setLook(look) {
    for (const ch of this.group.children) ch.visible = look === 'full';
    this.footprint.visible = look === 'outline';
    this.sensors.visible = look !== 'none';
  }

  setPose(p) {
    if (!p) { this.group.visible = false; return; }
    this.group.visible = true;
    attitudeQuaternion(p.theta, p.pitch || 0, p.roll || 0, this._q);
    this.group.matrix.compose(new THREE.Vector3(p.x, p.y, p.z || 0), this._q, new THREE.Vector3(1, 1, 1));
    this.group.matrixWorldNeedsUpdate = true;
    this.sensors.matrix.copy(this.group.matrix);
    this.sensors.matrixWorldNeedsUpdate = true;
    // Outline: level, on the ground under the truck (heading only)
    this.footprint.matrix.compose(new THREE.Vector3(p.x, p.y, p.z || 0), new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), p.theta), new THREE.Vector3(1, 1, 1));
    this.footprint.matrixWorldNeedsUpdate = true;
  }

  /** Steer and roll the wheels from the pose stream (tS seconds; cmd: last steering command or null). */
  updateWheels(p, tS, cmd = null) {
    const m = this.motion.update(p, tS, cmd);
    const [fl, fr] = frontWheelAngles(m.steer);
    for (const w of this.wheels) {
      w.pivot.rotation.z = w.front ? (w.y > 0 ? fl : fr) : 0;
      w.hub.rotation.y = m.spin;
    }
    return m;
  }

  setCollision(on) { for (const m of this.edgeMats) m.color.setHex(on ? 0xf43f5e : 0x38bdf8); }
}

/** The camera frame on its image plane (unit depth, scaled by distance) plus the frustum edges. */
export class CameraProjection {
  constructor(frameTexture) {
    this.group = new THREE.Group();
    this.group.matrixAutoUpdate = false;
    this.material = new THREE.MeshBasicMaterial({ map: frameTexture, transparent: true, opacity: 0.6, side: THREE.DoubleSide, depthWrite: false });
    this.mesh = new THREE.Mesh(new THREE.BufferGeometry(), this.material);
    this.mesh.renderOrder = 2;
    this.lines = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.7 }));
    this.inner = new THREE.Group();
    this.inner.add(this.mesh, this.lines);
    this.group.add(this.inner);
    this._key = '';
    this.distance = 1;
  }

  /**
   * Rebuild the surface for frame size w×h and intrinsics K (forFrame) if they changed. Each vertex
   * sits on the undistorted ray of its pixel and keeps that pixel as its texture coordinate, so the
   * lens distortion is taken out by the mesh itself.
   */
  setIntrinsics(K) {
    const key = [K.w, K.h, K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.p1, K.p2, K.k3].join(',');
    if (key === this._key) return;
    this._key = key;
    const NX = 32, NY = 20;
    const pos = [], uv = [], idx = [];
    for (let j = 0; j <= NY; j++) {
      for (let i = 0; i <= NX; i++) {
        const u = (i / NX) * K.w, v = (j / NY) * K.h;
        const [xn, yn] = pixelToNormalised(u, v, K);
        pos.push(xn, yn, 1);
        uv.push(i / NX, 1 - j / NY);
      }
    }
    for (let j = 0; j < NY; j++) {
      for (let i = 0; i < NX; i++) {
        const a = j * (NX + 1) + i, b = a + 1, c = a + NX + 1, d = c + 1;
        idx.push(a, c, b, b, c, d);
      }
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
    g.setIndex(idx);
    this.mesh.geometry.dispose();
    this.mesh.geometry = g;
    // Frustum: centre to the four corners, plus the image border
    const at = (i, j) => pos.slice((j * (NX + 1) + i) * 3, (j * (NX + 1) + i) * 3 + 3);
    const border = [];
    for (let i = 0; i < NX; i++) border.push(at(i, 0), at(i + 1, 0), at(i, NY), at(i + 1, NY));
    for (let j = 0; j < NY; j++) border.push(at(0, j), at(0, j + 1), at(NX, j), at(NX, j + 1));
    const lp = [];
    for (const c of [at(0, 0), at(NX, 0), at(NX, NY), at(0, NY)]) lp.push(0, 0, 0, ...c);
    for (const p of border) lp.push(...p);
    this.lines.geometry.dispose();
    this.lines.geometry = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(lp, 3));
    // Unit-depth rays (the plane surface) to re-shape from for the floor surface
    this._rays = Float32Array.from(pos);
    this._lineRays = Float32Array.from(lp);
    this._surfaceKey = '';
  }

  /**
   * Where the picture is drawn, in the camera's frame (x right, y down, z forward):
   *   plane  every ray at depth 1, scaled by setDistance (a flat image plane)
   *   floor  rays that hit the ground within `radius` end there, the rest on a sphere of that
   *          radius around the camera: floor markings line up with the map's floor, and what
   *          stands above it shows on a dome around the truck.
   * groundUp: the world's up axis in camera coordinates; heightM: the camera above the ground.
   */
  setSurface(mode, { groundUp = null, heightM = 0, radius = 3 } = {}) {
    if (!this._rays) return;
    if (mode !== 'floor' || !groundUp) {
      if (this._surfaceKey === 'plane') return;
      this._surfaceKey = 'plane';
      this._reshape((x, y, z, out) => { out[0] = x; out[1] = y; out[2] = z; });
      this.inner.scale.setScalar(this.distance);
      return;
    }
    this._surfaceKey = 'floor';
    this.inner.scale.setScalar(1);
    const [nx, ny, nz] = groundUp, h = Math.max(0.005, heightM);
    this._reshape((x, y, z, out) => {
      const len = Math.hypot(x, y, z) || 1;
      if (len < 1e-6) { out[0] = out[1] = out[2] = 0; return; } // the frustum lines' apex
      const nd = nx * x + ny * y + nz * z;
      let s = radius / len;
      if (nd < -1e-6) s = Math.min(s, -h / nd);
      out[0] = x * s; out[1] = y * s; out[2] = z * s;
    });
  }

  _reshape(fn) {
    const o = [0, 0, 0];
    for (const [src, geo] of [[this._rays, this.mesh.geometry], [this._lineRays, this.lines.geometry]]) {
      const a = geo.attributes.position;
      for (let i = 0; i < src.length; i += 3) {
        fn(src[i], src[i + 1], src[i + 2], o);
        a.array[i] = o[0]; a.array[i + 1] = o[1]; a.array[i + 2] = o[2];
      }
      a.needsUpdate = true;
      geo.computeBoundingSphere();
    }
  }

  /** Place at a cameraPose() (world C + right/down/fwd axes). */
  setPose(cp) {
    const m = this.group.matrix;
    m.makeBasis(new THREE.Vector3(...cp.right), new THREE.Vector3(...cp.down), new THREE.Vector3(...cp.fwd));
    m.setPosition(cp.C[0], cp.C[1], cp.C[2]);
    this.group.matrixWorldNeedsUpdate = true;
  }

  setDistance(d) { this.distance = d; if (this._surfaceKey !== 'floor') this.inner.scale.setScalar(d); }
}

/** Polyline helper (trail, plan). */
export class Polyline {
  constructor(color, { dashed = false, opacity = 0.9 } = {}) {
    const mat = dashed
      ? new THREE.LineDashedMaterial({ color, dashSize: 0.06, gapSize: 0.04, transparent: true, opacity })
      : new THREE.LineBasicMaterial({ color, transparent: true, opacity });
    this.line = new THREE.Line(new THREE.BufferGeometry(), mat);
    this.line.frustumCulled = false;
    this.dashed = dashed;
  }

  set(points, zOff = 0.01) {
    const a = new Float32Array(points.length * 3);
    points.forEach((p, i) => { a[i * 3] = p.x; a[i * 3 + 1] = p.y; a[i * 3 + 2] = (p.z || 0) + zOff; });
    const g = new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(a, 3));
    this.line.geometry.dispose();
    this.line.geometry = g;
    if (this.dashed && points.length > 1) this.line.computeLineDistances();
    this.line.visible = points.length > 1;
  }
}
