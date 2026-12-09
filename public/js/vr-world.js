/**
 * VR view world content, all in the robot's world frame (x forward, y left, z up, metres): the
 * caller parents everything under one group rotated into three.js's y-up frame.
 *
 * Truck body, wheels, proximity beams, camera projection and path lines. The truck and trailer
 * are the solid, lit model the cockpit's 3D map shows (truck-model.js, models/truck-mesh.tms) once
 * it has loaded; the boxes from truck-shape.js until then, and for the ToF sides that warn.
 */

import * as THREE from 'three';
import { pixelToNormalised } from './camera-model.js';
import { TRUCK_BOXES, WHEELS, TYRE_R, TYRE_W, WheelMotion, frontWheelAngles, footprintOutline, TOF_SENSORS, proximityWarning } from './truck-shape.js';
import { parseTruckMesh, wheelMesh, gunzip } from './truck-model.js';

// Lit like the 3D map's model (truck-model.js): a key light from above and one from the eye
const SOLID_VS = `varying vec3 vC, vN, vP;
void main() {
  vC = color; vN = normalize(normalMatrix * normal);
  vec4 mv = modelViewMatrix * vec4(position, 1.0); vP = mv.xyz;
  gl_Position = projectionMatrix * mv;
}`;
const SOLID_FS = `varying vec3 vC, vN, vP;
void main() {
  vec3 n = normalize(vN), toEye = normalize(-vP);
  if (dot(n, toEye) < 0.0) n = -n;
  vec3 key = normalize((viewMatrix * vec4(0.35, 0.9, -0.25, 0.0)).xyz);   // world up is +y
  float diff = max(dot(n, key), 0.0), head = max(dot(n, toEye), 0.0);
  float spec = pow(max(dot(reflect(-key, n), toEye), 0.0), 24.0) * 0.18;
  gl_FragColor = vec4(min(vC * (0.30 + 0.50 * diff + 0.32 * head) + spec, vec3(1.0)), 1.0);
}`;
let solidMaterial = null;
const solidMat = () => (solidMaterial ||= new THREE.ShaderMaterial({ vertexShader: SOLID_VS, fragmentShader: SOLID_FS, vertexColors: true }));

/** A part of truck-mesh.tms (or wheelMesh) as a mesh in metres. */
export function solidMesh({ pos, nrm, col, idx }) {
  const g = new THREE.BufferGeometry();
  const packed = pos instanceof Int16Array;
  g.setAttribute('position', packed ? new THREE.InterleavedBufferAttribute(new THREE.InterleavedBuffer(pos, 4), 3, 0, false) : new THREE.BufferAttribute(pos, 3));
  g.setAttribute('normal', nrm instanceof Int8Array ? new THREE.InterleavedBufferAttribute(new THREE.InterleavedBuffer(nrm, 4), 3, 0, true) : new THREE.BufferAttribute(nrm, 3));
  g.setAttribute('color', new THREE.InterleavedBufferAttribute(new THREE.InterleavedBuffer(col, 4), 3, 0, true));
  g.setIndex(new THREE.BufferAttribute(idx, 1));
  const m = new THREE.Mesh(g, solidMat());
  if (packed) m.scale.setScalar(1e-4);   // 0.1 mm units
  m.frustumCulled = false;
  return m;
}

/** Rotation body → world as vslam/splat-capture use it: Rz(theta) · Ry(-pitch) · Rx(roll). */
export function attitudeQuaternion(theta, pitch, roll, out = new THREE.Quaternion()) {
  const qz = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), theta);
  const qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -pitch);
  const qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), roll);
  return out.copy(qz).multiply(qy).multiply(qx);
}

export class TruckModel {
  constructor() {
    this.group = new THREE.Group();
    this.group.matrixAutoUpdate = false;
    this.edgeMats = [];
    this.tofParts = {};
    this.boxParts = [];
    this.look = 'full';
    this.collision = false;
    this.solid = null;            // the loaded model's truck mesh
    // The trailer (solid model only), placed by setTrailer at its hitch; the caller adds it to the map
    this.trailer = new THREE.Group();
    this.trailer.matrixAutoUpdate = false;
    this.trailer.visible = false;
    this.trailerWheels = [];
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
      if (b.tof) { mesh.material.opacity = 0.95; this.tofParts[b.tof] = { mesh, em, edges, level: 0 }; }
      if (b.edge === 0x38bdf8) this.edgeMats.push(em);
      this.group.add(mesh, edges);
      this.boxParts.push({ mesh, edges, tof: b.tof || null, body: b.edge === 0x38bdf8 });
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
      return { ...w, pivot, hub, parts: [...hub.children] };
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
  setProximity(clear, tof, hideRear = false) {
    for (const [k, part] of Object.entries(this.tofParts)) {
      part.mesh.visible = !(hideRear && k === 'rear');
      const d = clear ? clear[k] : undefined;
      const w = proximityWarning(d === null ? Infinity : d, Boolean(clear));
      part.mesh.material.color.setHex(w.hex);
      part.em.color.setHex(w.hex);
      const s = 1 + 0.6 * w.level;
      part.mesh.scale.set(s, s, s);
      part.level = part.mesh.visible ? w.level : 0;
    }
    if (this.solid) this._applyLook();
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
    this.look = look;
    this._applyLook();
  }

  _applyLook() {
    const look = this.look, full = look === 'full';
    for (const ch of this.group.children) ch.visible = full;
    if (this.solid) {
      // Over the model: only a side that warns, and the body's edges when it has hit something
      for (const p of this.boxParts) {
        const warn = Boolean(p.tof && this.tofParts[p.tof].level > 0);   // (three.js hides only visible === false)
        p.mesh.visible = full && warn;
        p.edges.visible = full && (warn || (p.body && this.collision));
      }
      for (const w of this.wheels) for (const c of w.parts) c.visible = false;
    }
    this.trailer.visible = Boolean(this.trailer.userData.placed) && look !== 'none';
    this.footprint.visible = look === 'outline';
    this.sensors.visible = look !== 'none';
  }

  /** Loads the solid model (models/truck-mesh.tms) in place of the boxes; the trailer with it. */
  loadSolid(url) {
    if (this._loading || typeof DecompressionStream === 'undefined') return this._loading;
    this._loading = fetch(url)
      .then((r) => { if (!r.ok) throw new Error(`HTTP ${r.status}`); return r.arrayBuffer(); })
      .then(gunzip)
      .then((buf) => {
        const { meta, parts } = parseTruckMesh(buf);
        if (!parts.truck) throw new Error('no truck in the model');
        this.solid = solidMesh(parts.truck);
        this.group.add(this.solid);
        const wheel = wheelMesh(TYRE_R, TYRE_W);
        for (const w of this.wheels) w.hub.add(solidMesh(wheel));
        if (parts.trailer) {
          this.trailer.add(solidMesh(parts.trailer));
          const tw = meta.trailerWheel;
          if (tw) {
            const tm = wheelMesh(tw.r, tw.w);
            for (const sd of [-1, 1]) {
              const g = new THREE.Group();
              g.position.set(tw.x, sd * tw.y, tw.r);
              g.add(solidMesh(tm));
              this.trailer.add(g);
              this.trailerWheels.push(g);
            }
            this.trailerWheelR = tw.r;
          }
        }
        this._applyLook();
        return true;
      })
      .catch((err) => { console.warn('[vr truck model]', err); return false; });
    return this._loading;
  }

  /**
   * The trailer at o (vslam._trailerOutline: hitch, heading), on the floor at z0; spin: the truck's
   * wheels' roll (rad), the trailer's turn as far. null: no trailer.
   */
  setTrailer(o, z0 = 0, spin = 0) {
    const on = Boolean(o && this.solid && this.trailer.children.length);
    this.trailer.userData.placed = on;
    this.trailer.visible = on && this.look !== 'none';
    if (!on) return;
    this.trailer.matrix.compose(new THREE.Vector3(o.hitch[0], o.hitch[1], z0), new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), o.heading), new THREE.Vector3(1, 1, 1));
    this.trailer.matrixWorldNeedsUpdate = true;
    const s = this.trailerWheelR ? (spin * TYRE_R) / this.trailerWheelR : 0;
    for (const g of this.trailerWheels) g.rotation.y = s;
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

  setCollision(on) {
    for (const m of this.edgeMats) m.color.setHex(on ? 0xf43f5e : 0x38bdf8);
    if (on !== this.collision) { this.collision = on; if (this.solid) this._applyLook(); }
  }
}

/** The camera frame on its image plane (unit depth, scaled by distance) plus the frustum edges. */
export class CameraProjection {
  /**
   * Opaque (1): drawn before the splat and in depth, so it hides only the Gaussians behind it (as on
   * the 3D map); see-through: after it, over it.
   */
  setOpacity(v) {
    this.material.opacity = v;
    const solid = v >= 1;
    this.material.depthWrite = solid;
    this.mesh.renderOrder = solid ? 0 : 2;
  }

  constructor(frameTexture) {
    this.group = new THREE.Group();
    this.group.matrixAutoUpdate = false;
    this.material = new THREE.MeshBasicMaterial({ map: frameTexture, transparent: true, opacity: 1, side: THREE.DoubleSide, depthWrite: false });
    this.mesh = new THREE.Mesh(new THREE.BufferGeometry(), this.material);
    this.mesh.renderOrder = 2;
    this.setOpacity(1);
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
    if (mode === 'sphere') {
      const key=`sphere:${radius}`;if(this._surfaceKey===key)return;
      this._surfaceKey=key;this.inner.scale.setScalar(1);
      this._reshape((x,y,z,out)=>{const s=radius/Math.max(1e-9,Math.hypot(x,y,z));
        out[0]=x*s;out[1]=y*s;out[2]=z*s;});
      return;
    }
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
