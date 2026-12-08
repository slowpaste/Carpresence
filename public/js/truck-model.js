/**
 * The truck and trailer as scanned (tools/truck_model.py: a Scaniverse point cloud cut out,
 * cleaned and set in each one's frame), for the cockpit's 3D map in place of the wireframe.
 * Every point is drawn as a small round dot the size it covers on the real truck, with a depth
 * buffer so near parts hide far ones; the scanned wheels were cut out and these wheels are drawn
 * instead, which steer and roll (vslam.js gives each part its transform every frame).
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
uniform float u_dist, u_focal, u_rad;
uniform vec2 u_size;
uniform mat3 u_rot;
uniform vec3 u_trans;
in vec3 a_pos;      // 0.1 mm
in vec4 a_col;
out vec3 v_col;
void main() {
  vec3 w = u_rot * (a_pos * 1e-4) + u_trans;
  vec3 v = u_view * (w - u_cam);
  v.z += u_dist;
  if (v.z < 0.05) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  float iz = 1.0 / v.z;
  vec2 p = vec2(0.5 * u_size.x + u_focal * v.x * iz, 0.5 * u_size.y - u_focal * v.y * iz);
  float z = clamp((v.z - 0.05) / 60.0, 0.0, 1.0) * 2.0 - 1.0;
  gl_Position = vec4(p.x / u_size.x * 2.0 - 1.0, 1.0 - p.y / u_size.y * 2.0, z, 1.0);
  gl_PointSize = clamp(2.0 * u_rad * u_focal * iz, 1.5, 28.0);
  v_col = a_col.rgb;
}`;

const FS = `#version 300 es
precision highp float;
in vec3 v_col;
out vec4 o;
void main() {
  vec2 c = gl_PointCoord * 2.0 - 1.0;
  float r2 = dot(c, c);
  if (r2 > 1.0) discard;
  o = vec4(v_col * (0.82 + 0.18 * sqrt(1.0 - r2)), 1.0);   // a little rounding, so dots read as solid
}`;

/** Parses truck-model.bin: {meta, parts: {name: {pos: Int16Array (xyz), col: Uint8Array (rgba)}}}. */
export function parseTruckModel(buffer) {
  const dv = new DataView(buffer);
  if (String.fromCharCode(...new Uint8Array(buffer, 0, 4)) !== 'TPC1') throw new Error('not a truck model');
  const jl = dv.getUint32(4, true);
  const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 8, jl)));
  let o = 8 + jl;
  const parts = {};
  for (const { name, count } of meta.parts) {
    const pos = new Int16Array(buffer, o, count * 3);
    o += Math.ceil((count * 6) / 4) * 4;
    const col = new Uint8Array(buffer, o, count * 4);
    o += count * 4;
    parts[name] = { pos, col, count };
  }
  return { meta, parts };
}

/**
 * A wheel as points (0.1 mm units, hub at the origin, axle along y): dark tyre with tread blocks,
 * a light five-spoke rim on both faces, so turning and rolling both show.
 */
export function wheelPoints(R, W, step = 0.0006) {
  const pos = [], col = [];
  const add = (x, y, z, c) => { pos.push(Math.round(x * 1e4), Math.round(y * 1e4), Math.round(z * 1e4)); col.push(c[0], c[1], c[2], 255); };
  const TYRE = [34, 34, 37], TREAD = [58, 58, 62], RIM = [196, 198, 204], HOLE = [70, 72, 78], HUB = [120, 122, 128];
  const rimR = 0.62 * R;
  // tread: blocks every 20°
  const na = Math.ceil((2 * Math.PI * R) / step), nw = Math.max(2, Math.ceil(W / step));
  for (let i = 0; i < na; i++) {
    const a = (i / na) * 2 * Math.PI, block = Math.floor((a / (2 * Math.PI)) * 18) % 2 === 0;
    for (let j = 0; j <= nw; j++) {
      const y = -W / 2 + (j / nw) * W;
      add(R * Math.sin(a), y, R * Math.cos(a), block ? TREAD : TYRE);
    }
  }
  // faces: sidewall ring, then the rim with five spokes
  for (const side of [-1, 1]) {
    for (let r = step / 2; r < R; r += step) {
      const n = Math.max(6, Math.ceil((2 * Math.PI * r) / step));
      for (let i = 0; i < n; i++) {
        const a = (i / n) * 2 * Math.PI;
        let c = TYRE;
        if (r < rimR) {
          const spoke = Math.abs(((a * 5) / (2 * Math.PI)) % 1 - 0.5) > 0.3;   // ~40% of the turn is spoke
          c = r < 0.18 * R ? HUB : r > rimR - 0.12 * R || spoke ? RIM : HOLE;
        }
        add(r * Math.sin(a), side * W / 2, r * Math.cos(a), c);
      }
    }
  }
  return { pos: new Int16Array(pos), col: new Uint8Array(col), count: pos.length / 3 };
}

export class TruckModelView {
  constructor() {
    this.canvas = document.createElement('canvas');
    this.gl = this.canvas.getContext('webgl2', { alpha: true, premultipliedAlpha: true, preserveDrawingBuffer: true, antialias: true, depth: true });
    this.sets = {};
    this.meta = null;
    this.ok = !!this.gl && this._init();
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
    this.u = Object.fromEntries(['u_view', 'u_cam', 'u_dist', 'u_focal', 'u_rad', 'u_size', 'u_rot', 'u_trans'].map((n) => [n, gl.getUniformLocation(this.prog, n)]));
    this.aPos = gl.getAttribLocation(this.prog, 'a_pos');
    this.aCol = gl.getAttribLocation(this.prog, 'a_col');
    return true;
  }

  _upload(name, { pos, col, count }, rad) {
    const gl = this.gl;
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const pb = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, pb);
    gl.bufferData(gl.ARRAY_BUFFER, pos, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(this.aPos);
    gl.vertexAttribPointer(this.aPos, 3, gl.SHORT, false, 0, 0);
    const cb = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, cb);
    gl.bufferData(gl.ARRAY_BUFFER, col, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(this.aCol);
    gl.vertexAttribPointer(this.aCol, 4, gl.UNSIGNED_BYTE, true, 0, 0);
    gl.bindVertexArray(null);
    this.sets[name] = { vao, count, rad };
  }

  /** Loads the scan (once); wheels for the truck (tyre radius / width) are built here. */
  load(url, truckWheel) {
    if (!this.ok) return Promise.resolve(false);
    if (!this._loading) {
      this._loading = fetch(url)
        .then((r) => { if (!r.ok) throw new Error(`truck model: HTTP ${r.status}`); return r.arrayBuffer(); })
        .then((buf) => {
          const { meta, parts } = parseTruckModel(buf);
          const rad = meta.pointRadiusM || 0.0016;
          for (const [name, p] of Object.entries(parts)) this._upload(name, p, rad);
          this._upload('wheel', wheelPoints(truckWheel.r, truckWheel.w), 0.0005);
          const tw = meta.trailerWheel;
          if (tw) this._upload('trailerWheel', wheelPoints(tw.r, tw.w), 0.0005);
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
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    if (!this.ready) return this.canvas;
    const { cosY, sinY, cosP, sinP } = cam;
    gl.useProgram(this.prog);
    // view rows x = (cosY, sinY, 0), y = (-sinY sinP, cosY sinP, cosP), z = (-sinY cosP, cosY cosP, -sinP); column-major
    gl.uniformMatrix3fv(this.u.u_view, false, [cosY, -sinY * sinP, -sinY * cosP, sinY, cosY * sinP, cosY * cosP, 0, cosP, -sinP]);
    gl.uniform3f(this.u.u_cam, cam.cx, cam.cy, cam.cz || 0);
    gl.uniform1f(this.u.u_dist, cam.dist);
    gl.uniform1f(this.u.u_focal, cam.focalPx);
    gl.uniform2f(this.u.u_size, W, H);
    for (const d of draws) {
      const s = this.sets[d.set];
      if (!s) continue;
      gl.uniform1f(this.u.u_rad, s.rad);
      gl.uniformMatrix3fv(this.u.u_rot, false, d.rot);
      gl.uniform3f(this.u.u_trans, d.trans[0], d.trans[1], d.trans[2]);
      gl.bindVertexArray(s.vao);
      gl.drawArrays(gl.POINTS, 0, s.count);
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
