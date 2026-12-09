/**
 * Photographic view of a splat in the 3D map: every Gaussian drawn as the soft, stretched ellipse
 * it projects to, blended back to front, as a 3DGS viewer does, with its view-dependent colour
 * (spherical harmonics up to degree 3) when the splat has it: shiny surfaces change as the view orbits.
 *
 * WebGL2 on its own canvas, composited into the map's 2D canvas by splat-ui.js. The camera is the
 * 3D map's own (vslam.js _project3D: orbit target cx,cy,cz, yaw, pitch, distance, focal length), so
 * the splat sits exactly where the map's points and walls are drawn. Gaussians come from
 * splat-gauss.js placeGaussians (map metres, covariance in dm^2), the order from sortByDepth.
 */

import { GHOST_ALPHA_GAUSS, WALL_FADE_M } from './map-cutaway.js';
import { TRUCK_GLSL, boxUniforms } from './truck-occlusion.js';

const VS = `#version 300 es
precision highp float;
precision highp int;
uniform highp usampler2D u_tex;
uniform mat3 u_view;          // world offset -> camera (x right, y up, z forward)
uniform vec3 u_cam;           // orbit target
uniform float u_dist, u_focal;
uniform vec2 u_size;
uniform highp usampler2D u_sh;  // view-dependent colour: three texels a Gaussian (splat-gauss.js)
uniform int u_shK;            // coefficients a channel (0: none, 3, 8, 15)
uniform vec3 u_shScale;       // per band
uniform vec3 u_eye;           // camera position (map)
uniform mat3 u_toSplat;       // map direction -> the splat's own frame (where its colours were trained)
uniform vec4 u_cut;           // cutaway (map-cutaway.js): strength, height, depth where it starts, where it's full
uniform vec4 u_cone;          // the low cut: truck's screen position (view x, y over depth), radius full and faded out
uniform float u_cutLow;       // the low cut's height
uniform vec4 u_cutFloor;      // the cut above the height: truck x, y (map), radius on the floor round it, full and faded out
uniform float u_cutFz;        // the floor's height
uniform float u_cutWall;      // the high walls' cut height
uniform sampler2D u_tall;     // tall columns (map-cutaway.js tallColumns): r = 1 where tall
uniform vec4 u_tallGrid;      // its x0, y0, cell size, and 1 when there is one
uniform float u_ghost;        // how much of a cut-away Gaussian shows
uniform int u_pass;           // around the truck (truck-occlusion.js): 0 all, 1 what isn't in front of it, 2 what is
${TRUCK_GLSL}
in vec2 a_quad;
in uint a_index;
out vec4 v_col;
out vec2 v_pos;
void main() {
  ivec2 tc = ivec2(int(a_index & 1023u) * 2, int(a_index >> 10));
  uvec4 t0 = texelFetch(u_tex, tc, 0);
  if (u_nBox > 0) {   // the truck: nothing inside its space (a floor floating over it); in front of it or not
    vec3 wp = uintBitsToFloat(t0.xyz);
    bool hide = insideTruck(wp);
    if (!hide && u_pass > 0) { bool nearT = inFrontOfTruck(u_eye, wp); hide = u_pass == 1 ? nearT : !nearT; }
    if (hide) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  }
  vec3 v = u_view * (uintBitsToFloat(t0.xyz) - u_cam);
  v.z += u_dist;
  if (v.z < 0.15) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  float iz = 1.0 / v.z, f = u_focal;
  vec2 c = vec2(0.5 * u_size.x + f * v.x * iz, 0.5 * u_size.y - f * v.y * iz);
  if (c.x < -0.3 * u_size.x || c.x > 1.3 * u_size.x || c.y < -0.3 * u_size.y || c.y > 1.3 * u_size.y) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  uvec4 t1 = texelFetch(u_tex, tc + ivec2(1, 0), 0);
  vec2 h1 = unpackHalf2x16(t1.x), h2 = unpackHalf2x16(t1.y), h3 = unpackHalf2x16(t1.z);
  mat3 S = mat3(h1.x, h1.y, h2.x,  h1.y, h2.y, h3.x,  h2.x, h3.x, h3.y) * 0.01;   // dm^2 -> m^2
  mat3 J = mat3(f * iz, 0.0, 0.0,  0.0, -f * iz, 0.0,  -f * v.x * iz * iz, f * v.y * iz * iz, 0.0);
  mat3 C = J * u_view * S * transpose(u_view) * transpose(J);
  float a = C[0][0] + 0.3, b = C[0][1], d = C[1][1] + 0.3;
  float mid = 0.5 * (a + d), rad = length(vec2(0.5 * (a - d), b));
  float l1 = mid + rad, l2 = max(mid - rad, 0.1);
  vec2 dir = abs(b) > 1e-9 ? normalize(vec2(b, l1 - a)) : (a >= d ? vec2(1.0, 0.0) : vec2(0.0, 1.0));
  vec2 major = min(sqrt(2.0 * l1), 1024.0) * dir, minor = min(sqrt(2.0 * l2), 1024.0) * vec2(dir.y, -dir.x);
  vec2 p = c + a_quad.x * major + a_quad.y * minor;
  gl_Position = vec4(p.x / u_size.x * 2.0 - 1.0, 1.0 - p.y / u_size.y * 2.0, 0.0, 1.0);
  uint rgba = t0.w;
  v_col = vec4(float(rgba & 255u), float((rgba >> 8) & 255u), float((rgba >> 16) & 255u), float(rgba >> 24)) / 255.0;
  if (u_cut.x > 0.0) {   // between the camera and the truck, above the cut: faint
    float wz = uintBitsToFloat(t0.z);
    float rs = length(vec2(v.x, v.y) * iz - u_cone.xy);
    // above the cut: only what hides the floor round the truck (its line of sight lands there)
    float dh = u_eye.z - wz, rf = 1e9;
    if (dh > 1e-6) { vec3 wp3 = uintBitsToFloat(t0.xyz); rf = length(u_eye.xy + (u_eye.z - u_cutFz) / dh * (wp3.xy - u_eye.xy) - u_cutFloor.xy); }
    float tallC = 0.0;   // in a tall column (a wall): cut whatever the floor rule says
    if (u_tallGrid.w > 0.0) {
      vec2 wxy = uintBitsToFloat(t0.xy);
      ivec2 tsz = textureSize(u_tall, 0), tc2 = ivec2(floor((wxy - u_tallGrid.xy) / u_tallGrid.z));
      if (tc2.x >= 0 && tc2.y >= 0 && tc2.x < tsz.x && tc2.y < tsz.y) tallC = texelFetch(u_tall, tc2, 0).r;
    }
    float hi = smoothstep(u_cut.y, u_cut.y + 0.05, wz) * max(1.0 - smoothstep(u_cutFloor.z, u_cutFloor.w, rf), step(0.5, tallC));
    hi = max(hi, smoothstep(u_cutWall, u_cutWall + ${WALL_FADE_M.toFixed(3)}, wz));   // high walls, anywhere in view
    float cone = (1.0 - smoothstep(u_cone.z, u_cone.w, rs)) * smoothstep(u_cutLow, u_cutLow + 0.05, wz);
    float cutA = u_cut.x * (1.0 - smoothstep(u_cut.w, u_cut.z, v.z)) * max(hi, cone);
    v_col.a *= 1.0 - cutA * (1.0 - u_ghost);
  }
  if (u_shK > 0) {
    int j = int(a_index);
    ivec2 sc = ivec2((j % 682) * 3, j / 682);
    uvec4 s0 = texelFetch(u_sh, sc, 0), s1 = texelFetch(u_sh, sc + ivec2(1, 0), 0), s2 = texelFetch(u_sh, sc + ivec2(2, 0), 0);
    uint w[12] = uint[12](s0.x, s0.y, s0.z, s0.w, s1.x, s1.y, s1.z, s1.w, s2.x, s2.y, s2.z, s2.w);
    vec3 d = normalize(u_toSplat * (uintBitsToFloat(t0.xyz) - u_eye));
    float x = d.x, y = d.y, z = d.z, xx = x * x, yy = y * y, zz = z * z;
    float B[15] = float[15](
      -0.4886025 * y, 0.4886025 * z, -0.4886025 * x,
      1.0925484 * x * y, -1.0925484 * y * z, 0.3153916 * (2.0 * zz - xx - yy), -1.0925484 * x * z, 0.5462742 * (xx - yy),
      -0.5900436 * y * (3.0 * xx - yy), 2.8906114 * x * y * z, -0.4570458 * y * (4.0 * zz - xx - yy),
      0.3731763 * z * (2.0 * zz - 3.0 * xx - 3.0 * yy), -0.4570458 * x * (4.0 * zz - xx - yy),
      1.4453057 * z * (xx - yy), -0.5900436 * x * (xx - 3.0 * yy));
    vec3 sum = vec3(0.0);
    for (int k = 0; k < 15; k++) {
      if (k >= u_shK) break;
      float scl = (k < 3 ? u_shScale.x : k < 8 ? u_shScale.y : u_shScale.z) / 127.5;
      vec3 c;
      for (int ch = 0; ch < 3; ch++) {
        int b = k * 3 + ch;
        c[ch] = (float((w[b >> 2] >> uint((b & 3) * 8)) & 255u) - 127.5) * scl;
      }
      sum += B[k] * c;
    }
    v_col.rgb = clamp(v_col.rgb + sum, 0.0, 1.0);
  }
  v_pos = a_quad;
}`;

const FS = `#version 300 es
precision highp float;
in vec4 v_col;
in vec2 v_pos;
out vec4 o;
void main() {
  float A = -dot(v_pos, v_pos);
  if (A < -4.0) discard;
  float B = exp(A) * v_col.a;
  o = vec4(B * v_col.rgb, B);
}`;

export class GaussianView {
  constructor() {
    this.canvas = document.createElement('canvas');
    this.gl = this.canvas.getContext('webgl2', { alpha: true, premultipliedAlpha: true, preserveDrawingBuffer: true, antialias: false, depth: false });
    this.count = 0;
    this.ordered = 0;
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
      console.warn('[splat-gl]', err);
      return false;
    }
    gl.useProgram(this.prog);
    this.u = Object.fromEntries(['u_tex', 'u_view', 'u_cam', 'u_dist', 'u_focal', 'u_size', 'u_sh', 'u_shK', 'u_shScale', 'u_eye', 'u_toSplat', 'u_cut', 'u_cone', 'u_cutFloor', 'u_cutFz', 'u_cutWall', 'u_tall', 'u_tallGrid', 'u_cutLow', 'u_ghost', 'u_pass', 'u_nBox', 'u_boxC', 'u_boxCS', 'u_boxH'].map((n) => [n, gl.getUniformLocation(this.prog, n)]));
    this.vao = gl.createVertexArray();
    gl.bindVertexArray(this.vao);
    const quad = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, quad);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-2, -2, 2, -2, -2, 2, 2, 2]), gl.STATIC_DRAW);
    const aq = gl.getAttribLocation(this.prog, 'a_quad');
    gl.enableVertexAttribArray(aq);
    gl.vertexAttribPointer(aq, 2, gl.FLOAT, false, 0, 0);
    this.indexBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, this.indexBuf);
    const ai = gl.getAttribLocation(this.prog, 'a_index');
    gl.enableVertexAttribArray(ai);
    gl.vertexAttribIPointer(ai, 1, gl.UNSIGNED_INT, 0, 0);
    gl.vertexAttribDivisor(ai, 1);
    this.tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    this.shTex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.shTex);
    for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.NEAREST], [gl.TEXTURE_MAG_FILTER, gl.NEAREST], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA32UI, 1, 1, 0, gl.RGBA_INTEGER, gl.UNSIGNED_INT, new Uint32Array(4));
    this.tallTex = gl.createTexture();   // tall columns (walls) for the cutaway
    gl.bindTexture(gl.TEXTURE_2D, this.tallTex);
    for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.NEAREST], [gl.TEXTURE_MAG_FILTER, gl.NEAREST], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.R8, 1, 1, 0, gl.RED, gl.UNSIGNED_BYTE, new Uint8Array(1));
    this.tallGrid = null;
    this.shK = 0;
    this.toSplat = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    gl.disable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);   // premultiplied, back to front
    this.maxTex = gl.getParameter(gl.MAX_TEXTURE_SIZE);
    return true;
  }

  /**
   * Gaussians placed on the map (splat-gauss.js placeGaussians), and T (splat -> map) for the
   * view-dependent colour's directions.
   */
  /**
   * New Gaussians (placeGaussians). While a set is showing, the new one waits until its order
   * comes (setOrder with sortCount entries) and both go in together: uploading at once left nothing
   * to draw until the sort was back, and the view blinked out at every refit of the placement.
   */
  setData(data, T) {
    if (!this.ok) return;
    if (this.ready) { this.pending = { data, T }; return; }
    this.pending = null;
    this._upload(data, T);
  }

  /** How many entries the next setOrder needs: the waiting set's, or the shown one's. */
  get sortCount() { return this.pending ? this.pending.data.count : this.count; }

  _upload({ tex, texW, texH, count, shTex, shW, shH, shK, shScale, tall }, T) {
    const gl = this.gl;
    this.tallGrid = null;
    if (tall && tall.w <= this.maxTex && tall.h <= this.maxTex) {
      gl.bindTexture(gl.TEXTURE_2D, this.tallTex);
      gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.R8, tall.w, tall.h, 0, gl.RED, gl.UNSIGNED_BYTE, tall.data.map((v) => v * 255));
      gl.pixelStorei(gl.UNPACK_ALIGNMENT, 4);
      this.tallGrid = { x0: tall.x0, y0: tall.y0, res: tall.res };
    }
    if (texH > this.maxTex) throw new Error(`too many Gaussians for this GPU (${count})`);
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA32UI, texW, texH, 0, gl.RGBA_INTEGER, gl.UNSIGNED_INT, tex);
    this.shK = 0;
    if (shTex && T && shH <= this.maxTex) {
      gl.bindTexture(gl.TEXTURE_2D, this.shTex);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA32UI, shW, shH, 0, gl.RGBA_INTEGER, gl.UNSIGNED_INT, shTex);
      this.shK = shK;
      this.shScale = [shScale[0] || 0, shScale[1] || 0, shScale[2] || 0];
      // map -> splat directions: the transpose of T's rotation (T = scale x rotation); its column-major
      // upload is T's rotation rows in order
      const s = Math.hypot(T[8], T[9], T[10]) || 1;
      this.toSplat = [T[0], T[1], T[2], T[4], T[5], T[6], T[8], T[9], T[10]].map((v) => v / s);
    }
    this.count = count;
    this.ordered = 0;
  }

  /** Back-to-front order for the current camera. */
  setOrder(order) {
    if (!this.ok) return;
    if (this.pending && order.length === this.pending.data.count) { const p = this.pending; this.pending = null; this._upload(p.data, p.T); }
    if (order.length !== this.count) return;
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.indexBuf);
    gl.bufferData(gl.ARRAY_BUFFER, order, gl.DYNAMIC_DRAW);
    this.ordered = order.length;
  }

  static supported() {
    if (GaussianView._supported === undefined) {
      try { GaussianView._supported = !!document.createElement('canvas').getContext('webgl2'); } catch { GaussianView._supported = false; }
    }
    return GaussianView._supported;
  }

  get ready() { return this.ok && this.count > 0 && this.ordered === this.count; }

  /** The camera's rows as the sort wants them (depth = zRow . (p - target) + dist). */
  static rows(cam) {
    const { cosY, sinY, cosP, sinP } = cam;
    return { x: [cosY, sinY, 0], y: [-sinY * sinP, cosY * sinP, cosP], z: [-sinY * cosP, cosY * cosP, -sinP] };
  }

  /**
   * Draw for the 3D map's camera (vslam._get3DCameraParams); returns the canvas to composite.
   * pass (with cam.truckBoxes): 0 everything, 1 what isn't in front of the truck, 2 what is.
   */
  render(cam, W, H, pass = 0) {
    const gl = this.gl;
    if (this.canvas.width !== W || this.canvas.height !== H) { this.canvas.width = W; this.canvas.height = H; }
    gl.viewport(0, 0, W, H);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (!this.ready) return this.canvas;
    const r = GaussianView.rows(cam);
    gl.useProgram(this.prog);
    gl.bindVertexArray(this.vao);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    gl.uniform1i(this.u.u_tex, 0);
    // column-major: column j = (x[j], y[j], z[j])
    gl.uniformMatrix3fv(this.u.u_view, false, [r.x[0], r.y[0], r.z[0], r.x[1], r.y[1], r.z[1], r.x[2], r.y[2], r.z[2]]);
    gl.uniform3f(this.u.u_cam, cam.cx, cam.cy, cam.cz);
    gl.uniform1f(this.u.u_dist, cam.dist);
    gl.uniform1f(this.u.u_focal, cam.focalPx);
    gl.uniform2f(this.u.u_size, W, H);
    const cut = cam.cut;
    gl.uniform4f(this.u.u_cut, cut ? cut.k : 0, cut ? cut.z : 0, cut ? cut.d0 : 0, cut ? cut.d1 : -1);
    gl.uniform4f(this.u.u_cone, cut ? cut.tx : 0, cut ? cut.ty : 0, cut ? cut.r0 : 0, cut ? cut.r1 : 1);
    gl.uniform1f(this.u.u_cutLow, cut ? cut.zLow : 1e9);
    gl.uniform4f(this.u.u_cutFloor, cut ? cut.wx : 0, cut ? cut.wy : 0, cut ? cut.R0 : 0, cut ? cut.R1 : 1);
    gl.uniform1f(this.u.u_cutFz, cut ? cut.fz : 0);
    gl.uniform1f(this.u.u_cutWall, cut ? cut.zWall : 1e9);
    gl.activeTexture(gl.TEXTURE2);
    gl.bindTexture(gl.TEXTURE_2D, this.tallTex);
    gl.uniform1i(this.u.u_tall, 2);
    const tg = this.tallGrid;
    gl.uniform4f(this.u.u_tallGrid, tg ? tg.x0 : 0, tg ? tg.y0 : 0, tg ? tg.res : 1, tg ? 1 : 0);
    gl.uniform1f(this.u.u_ghost, GHOST_ALPHA_GAUSS);
    const tb = boxUniforms(cam.truckBoxes);
    gl.uniform1i(this.u.u_nBox, tb.n);
    gl.uniform3fv(this.u.u_boxC, tb.c);
    gl.uniform2fv(this.u.u_boxCS, tb.cs);
    gl.uniform3fv(this.u.u_boxH, tb.h);
    gl.uniform1i(this.u.u_pass, tb.n ? pass : 0);
    gl.uniform3f(this.u.u_eye, cam.cx - r.z[0] * cam.dist, cam.cy - r.z[1] * cam.dist, cam.cz - r.z[2] * cam.dist);
    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, this.shTex);
    gl.uniform1i(this.u.u_sh, 1);
    gl.uniform1i(this.u.u_shK, this.shK);
    if (this.shK) {
      gl.uniform3fv(this.u.u_shScale, this.shScale);
      gl.uniformMatrix3fv(this.u.u_toSplat, false, this.toSplat);
    }
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.count);
    return this.canvas;
  }
}
