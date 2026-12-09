/**
 * The truck and trailer as a solid model (tools/truck_mesh.py: the Bronco body, the NX1, the
 * D500 and the Flow 3 at their real sizes, the rest carved from the scan, coloured from the scan)
 * for the cockpit's 3D map in place of the wireframe. Lit triangles with a depth buffer; the
 * wheels are built here and drawn separately, so they steer and roll (vslam.js gives each part
 * its transform every frame).
 *
 * WebGL2 on its own canvas, composited into the map's 2D canvas by vslam.js. The camera is the
 * 3D map's own (vslam._project3D), as in splat-gl.js.
 *
 * Frames: truck as truck-shape.js (x forward, y left, z up, origin on the floor under the
 * wheelbase midpoint); trailer as trailer.js (origin at the hitch pin, x toward the truck);
 * a wheel: centred on its hub, axle along y.
 */

const VS = `#version 300 es
precision highp float;
uniform mat3 u_view;
uniform vec3 u_cam;
uniform float u_dist, u_focal;
uniform vec2 u_size;
uniform mat3 u_rot;
uniform vec3 u_trans;
uniform float u_unit;
in vec3 a_pos;
in vec3 a_nrm;
in vec4 a_col;
out vec3 v_col, v_nrm, v_world;
void main() {
  vec3 w = u_rot * (a_pos * u_unit) + u_trans;
  vec3 v = u_view * (w - u_cam);
  v.z += u_dist;
  v_col = a_col.rgb; v_nrm = u_rot * a_nrm; v_world = w;
  if (v.z < 0.05) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  float iz = 1.0 / v.z;
  vec2 p = vec2(0.5 * u_size.x + u_focal * v.x * iz, 0.5 * u_size.y - u_focal * v.y * iz);
  float z = clamp((v.z - 0.05) / 60.0, 0.0, 1.0) * 2.0 - 1.0;
  gl_Position = vec4(p.x / u_size.x * 2.0 - 1.0, 1.0 - p.y / u_size.y * 2.0, z, 1.0);
}`;

const FS = `#version 300 es
precision highp float;
uniform vec3 u_eye;
in vec3 v_col, v_nrm, v_world;
out vec4 o;
void main() {
  vec3 n = normalize(v_nrm);
  vec3 toEye = normalize(u_eye - v_world);
  if (dot(n, toEye) < 0.0) n = -n;                          // seen from inside (through a gap)
  vec3 key = normalize(vec3(0.35, 0.25, 0.9));              // light from above
  float diff = max(dot(n, key), 0.0), head = max(dot(n, toEye), 0.0);
  float spec = pow(max(dot(reflect(-key, n), toEye), 0.0), 24.0) * 0.18;
  vec3 c = v_col * (0.30 + 0.50 * diff + 0.32 * head) + spec;
  o = vec4(min(c, vec3(1.0)), 1.0);
}`;

/** Reads truck-mesh.tms (gzip): {meta, parts: {name: {pos: Int16Array (x y z pad), nrm: Int8Array, col: Uint8Array, idx: Uint32Array}}}. */
export function parseTruckMesh(buffer) {
  const dv = new DataView(buffer);
  if (String.fromCharCode(...new Uint8Array(buffer, 0, 4)) !== 'TMS1') throw new Error('not a truck mesh');
  const jl = dv.getUint32(4, true);
  const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 8, jl)));
  let o = 8 + jl;
  const parts = {};
  for (const { name, vertices: n, indices: m } of meta.parts) {
    const pos = new Int16Array(buffer, o, n * 4); o += n * 8;
    const nrm = new Int8Array(buffer, o, n * 4); o += n * 4;
    const col = new Uint8Array(buffer, o, n * 4); o += n * 4;
    const idx = new Uint32Array(buffer, o, m); o += m * 4;
    parts[name] = { pos, nrm, col, idx };
  }
  return { meta, parts };
}

export async function gunzip(buf) {
  const u8 = new Uint8Array(buf);
  if (u8[0] !== 0x1f || u8[1] !== 0x8b) return buf;
  const stream = new Blob([u8]).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Response(stream).arrayBuffer();
}

/**
 * A wheel as a mesh (metres, hub at the origin, axle along y): a dark tyre with tread blocks
 * round it, and a light five-spoke rim set into each face, so turning and rolling both show.
 */
export function wheelMesh(R, W) {
  const pos = [], nrm = [], col = [], idx = [];
  const TYRE = [34, 34, 37], TREAD = [56, 56, 60], RIM = [190, 192, 198], HOLE = [62, 64, 70], HUB = [120, 122, 128];
  const v = (p, n, c) => { pos.push(...p); nrm.push(...n); col.push(c[0], c[1], c[2], 255); return pos.length / 3 - 1; };
  const quad = (a, b, c, d) => idx.push(a, b, c, a, c, d);
  const N = 36, rimR = 0.62 * R, inset = Math.min(0.0012, W * 0.1), bev = Math.min(0.0015, W * 0.12);
  const at = (a, r, y) => [r * Math.sin(a), y, r * Math.cos(a)];
  for (let i = 0; i < N; i++) {
    const a0 = (i / N) * 2 * Math.PI, a1 = ((i + 1) / N) * 2 * Math.PI, am = (a0 + a1) / 2;
    const c = i % 2 ? TYRE : TREAD;
    const rad = (a) => [Math.sin(a), 0, Math.cos(a)];
    // tread, with a small bevel to each sidewall
    quad(v(at(a0, R, -W / 2 + bev), rad(a0), c), v(at(a0, R, W / 2 - bev), rad(a0), c), v(at(a1, R, W / 2 - bev), rad(a1), c), v(at(a1, R, -W / 2 + bev), rad(a1), c));
    for (const s of [-1, 1]) {
      const n = [0.7 * Math.sin(am), 0.7 * s, 0.7 * Math.cos(am)];
      quad(v(at(a0, R, s * (W / 2 - bev)), n, TYRE), v(at(a0, R - bev, s * W / 2), n, TYRE), v(at(a1, R - bev, s * W / 2), n, TYRE), v(at(a1, R, s * (W / 2 - bev)), n, TYRE));
      // sidewall out to the rim, the rim's lip, then the rim face (spokes / holes) and the hub
      const fn = [0, s, 0];
      quad(v(at(a0, R - bev, s * W / 2), fn, TYRE), v(at(a0, rimR, s * W / 2), fn, TYRE), v(at(a1, rimR, s * W / 2), fn, TYRE), v(at(a1, R - bev, s * W / 2), fn, TYRE));
      const ln = [-Math.sin(am), 0, -Math.cos(am)];
      quad(v(at(a0, rimR, s * W / 2), ln, RIM), v(at(a0, rimR, s * (W / 2 - inset)), ln, RIM), v(at(a1, rimR, s * (W / 2 - inset)), ln, RIM), v(at(a1, rimR, s * W / 2), ln, RIM));
      const spoke = Math.abs(((am * 5) / (2 * Math.PI)) % 1 - 0.5) > 0.28;
      const y = s * (W / 2 - inset);
      quad(v(at(a0, rimR, y), fn, RIM), v(at(a0, 0.85 * rimR, y), fn, RIM), v(at(a1, 0.85 * rimR, y), fn, RIM), v(at(a1, rimR, y), fn, RIM));
      const fc = spoke ? RIM : HOLE;
      quad(v(at(a0, 0.85 * rimR, y), fn, fc), v(at(a0, 0.3 * rimR, y), fn, fc), v(at(a1, 0.3 * rimR, y), fn, fc), v(at(a1, 0.85 * rimR, y), fn, fc));
      const hub = v([0, y, 0], fn, HUB);
      idx.push(hub, v(at(a0, 0.3 * rimR, y), fn, HUB), v(at(a1, 0.3 * rimR, y), fn, HUB));
    }
  }
  return { pos: new Float32Array(pos), nrm: new Float32Array(nrm), col: new Uint8Array(col), idx: new Uint32Array(idx) };
}

export class TruckModelView {
  constructor() {
    this.canvas = document.createElement('canvas');
    this.gl = this.canvas.getContext('webgl2', { alpha: true, premultipliedAlpha: true, preserveDrawingBuffer: true, antialias: true, depth: true });
    this.sets = {};
    this.meta = null;
    this.ok = !!this.gl && typeof DecompressionStream !== 'undefined' && this._init();
  }

  _init() {
    const gl = this.gl;
    const sh = (type, src) => {
      const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      return s;
    };
    try {
      const p = gl.createProgram();
      gl.attachShader(p, sh(gl.VERTEX_SHADER, VS)); gl.attachShader(p, sh(gl.FRAGMENT_SHADER, FS));
      gl.linkProgram(p);
      if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
      this.prog = p;
    } catch (err) {
      console.warn('[truck-model]', err);
      return false;
    }
    this.u = Object.fromEntries(['u_view', 'u_cam', 'u_dist', 'u_focal', 'u_size', 'u_rot', 'u_trans', 'u_unit', 'u_eye'].map((n) => [n, gl.getUniformLocation(this.prog, n)]));
    this.aPos = gl.getAttribLocation(this.prog, 'a_pos');
    this.aNrm = gl.getAttribLocation(this.prog, 'a_nrm');
    this.aCol = gl.getAttribLocation(this.prog, 'a_col');
    return true;
  }

  /** pos: Int16Array (x y z pad, 0.1 mm) or Float32Array (x y z, m); nrm: Int8Array (x y z pad) or Float32Array. */
  _upload(name, { pos, nrm, col, idx }) {
    const gl = this.gl;
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const buf = (data, loc, size, type, norm, stride) => {
      const b = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, b);
      gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc, size, type, norm, stride, 0);
    };
    const packed = pos instanceof Int16Array;
    buf(pos, this.aPos, 3, packed ? gl.SHORT : gl.FLOAT, false, packed ? 8 : 12);
    buf(nrm, this.aNrm, 3, nrm instanceof Int8Array ? gl.BYTE : gl.FLOAT, nrm instanceof Int8Array, nrm instanceof Int8Array ? 4 : 12);
    buf(col, this.aCol, 4, gl.UNSIGNED_BYTE, true, 4);
    const ib = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idx, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    this.sets[name] = { vao, count: idx.length, unit: packed ? 1e-4 : 1 };
  }

  /** Loads the model (once); the truck's wheels (tyre radius / width) are built here. */
  load(url, truckWheel) {
    if (!this.ok) return Promise.resolve(false);
    if (!this._loading) {
      this._loading = fetch(url)
        .then((r) => { if (!r.ok) throw new Error(`truck model: HTTP ${r.status}`); return r.arrayBuffer(); })
        .then(gunzip)
        .then((buf) => {
          const { meta, parts } = parseTruckMesh(buf);
          for (const [name, p] of Object.entries(parts)) this._upload(name, p);
          this._upload('wheel', wheelMesh(truckWheel.r, truckWheel.w));
          const tw = meta.trailerWheel;
          if (tw) this._upload('trailerWheel', wheelMesh(tw.r, tw.w));
          this.meta = meta;
          return true;
        })
        .catch((err) => { console.warn('[truck-model]', err); this.failed = true; return false; });
    }
    return this._loading;
  }

  get ready() { return this.ok && !!this.meta; }

  /**
   * Draws for the 3D map's camera (vslam._get3DCameraParams). draws: [{set, rot: 9 numbers
   * (column-major: part frame -> map), trans: [x, y, z]}]. Returns the canvas to composite.
   */
  render(cam, W, H, draws) {
    const gl = this.gl;
    if (this.canvas.width !== W || this.canvas.height !== H) { this.canvas.width = W; this.canvas.height = H; }
    gl.viewport(0, 0, W, H);
    gl.clearColor(0, 0, 0, 0);
    gl.clearDepth(1);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.disable(gl.CULL_FACE);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    if (!this.ready) return this.canvas;
    const { cosY, sinY, cosP, sinP } = cam;
    gl.useProgram(this.prog);
    // view rows x = (cosY, sinY, 0), y = (-sinY sinP, cosY sinP, cosP), z = (-sinY cosP, cosY cosP, -sinP); column-major
    gl.uniformMatrix3fv(this.u.u_view, false, [cosY, -sinY * sinP, -sinY * cosP, sinY, cosY * sinP, cosY * cosP, 0, cosP, -sinP]);
    const cz = cam.cz || 0;
    gl.uniform3f(this.u.u_cam, cam.cx, cam.cy, cz);
    gl.uniform3f(this.u.u_eye, cam.cx + sinY * cosP * cam.dist, cam.cy - cosY * cosP * cam.dist, cz + sinP * cam.dist);
    gl.uniform1f(this.u.u_dist, cam.dist);
    gl.uniform1f(this.u.u_focal, cam.focalPx);
    gl.uniform2f(this.u.u_size, W, H);
    for (const d of draws) {
      const s = this.sets[d.set];
      if (!s) continue;
      gl.uniform1f(this.u.u_unit, s.unit);
      gl.uniformMatrix3fv(this.u.u_rot, false, d.rot);
      gl.uniform3f(this.u.u_trans, d.trans[0], d.trans[1], d.trans[2]);
      gl.bindVertexArray(s.vao);
      gl.drawElements(gl.TRIANGLES, s.count, gl.UNSIGNED_INT, 0);
    }
    gl.bindVertexArray(null);
    return this.canvas;
  }
}

/** 3x3 helpers (column-major arrays of 9). */
export const mat3 = {
  mul(a, b) {
    const o = new Array(9);
    for (let c = 0; c < 3; c++) for (let r = 0; r < 3; r++) o[c * 3 + r] = a[r] * b[c * 3] + a[3 + r] * b[c * 3 + 1] + a[6 + r] * b[c * 3 + 2];
    return o;
  },
  apply(m, v) { return [m[0] * v[0] + m[3] * v[1] + m[6] * v[2], m[1] * v[0] + m[4] * v[1] + m[7] * v[2], m[2] * v[0] + m[5] * v[1] + m[8] * v[2]]; },
  rotZ(a) { const c = Math.cos(a), s = Math.sin(a); return [c, s, 0, -s, c, 0, 0, 0, 1]; },
  // about the axle (y): the top of the wheel moves forward (+x) as a grows
  rotY(a) { const c = Math.cos(a), s = Math.sin(a); return [c, 0, -s, 0, 1, 0, s, 0, c]; },
};
