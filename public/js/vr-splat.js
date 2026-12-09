/**
 * The splat's Gaussians in the VR view (vr.js), as the cockpit's 3D map shows them (splat-gl.js):
 * every Gaussian the soft, stretched ellipse it projects to, blended back to front. A three.js
 * layer in the map frame, so it sits with the point cloud and the truck, behind them in depth.
 *
 * Which splat and where: in the cockpit (shared) the one it shows, at its current placement; on
 * vr.html the one this device chose (or the server's only one), at its saved placement. Its own
 * worker (splat-gauss-worker.js) places and sorts them, with a smaller budget than the map (a
 * headset draws two views at 72-90 Hz), and without the view-dependent colour.
 *
 * Sorted along the head's view from its position, again when the head has turned or moved; a new
 * set (a refit of the placement) is shown only once it is sorted, so the view never blinks out.
 * Gaussians inside the truck's space aren't drawn (a scan's floating floor there), and what stands
 * between the head and the truck is cut away as on the map (map-cutaway.js; VR_CUT_GLSL, also used
 * for the point cloud).
 */
import * as THREE from 'three';
import { cutawayFor, GHOST_ALPHA_GAUSS, WALL_FADE_M } from './map-cutaway.js';
import { TRUCK_GLSL, boxUniforms, MAX_BOXES } from './truck-occlusion.js';

const SELECTED_KEY = 'carpresence.splat.selected.v1';   // as splat-ui.js
const NONE = 'none';
const SHOW_KEY = 'carpresence.splat.show.v1';
const OPACITY_KEY = 'carpresence.splat.opacity.v1';
const HEADSET = /OculusBrowser|Quest|Pico|Wolvic/i.test(navigator.userAgent);
// (tests without a GPU set a small budget: carpresence.vr.gaussBudget)
export const VR_GAUSS_BUDGET = +localStorage.getItem('carpresence.vr.gaussBudget') || (HEADSET ? 400_000 : 1_000_000);
const SORT_TURN = Math.cos((2 * Math.PI) / 180);        // re-sort past 2° of turn
const CHECK_MS = 2000;

/**
 * The cutaway in a VR view: what lies between the head (uEye, map frame) and the truck, by depth
 * along the head's view (uFwd), with the screen position over that depth (uRight, uUp). The same
 * rule as map-cutaway.js cutAmount; tall: 1 when the point stands in a tall column (a wall).
 */
export const VR_CUT_GLSL = `
uniform vec4 uCut;        // strength, cut height, depth where it starts, where it's full
uniform vec4 uCone;       // the low cut: the truck on screen (right, up over depth), radius full and faded out
uniform float uCutLow;
uniform vec4 uCutFloor;   // truck x, y (map), radius on the floor round it, full and faded out
uniform float uCutFz;
uniform float uCutWall;
uniform vec3 uEye;
uniform vec3 uFwd;
uniform vec3 uRight;
uniform vec3 uUp;
float vrCut(vec3 p, float tall) {
  if (uCut.x <= 0.0) return 0.0;
  vec3 o = p - uEye;
  float d = dot(o, uFwd);
  if (d <= 1e-4 || d >= uCut.z || p.z <= uCutLow) return 0.0;
  float above = smoothstep(uCut.y, uCut.y + 0.05, p.z), a = 0.0;
  if (above > 0.0) {
    float dh = uEye.z - p.z, rf = 1e9;
    if (dh > 1e-6) rf = length(uEye.xy + (uEye.z - uCutFz) / dh * (p.xy - uEye.xy) - uCutFloor.xy);
    a = above * max(1.0 - smoothstep(uCutFloor.z, uCutFloor.w, rf), step(0.5, tall));
  }
  a = max(a, smoothstep(uCutWall, uCutWall + ${WALL_FADE_M.toFixed(3)}, p.z));
  float rs = length(vec2(dot(o, uRight), dot(o, uUp)) / d - uCone.xy);
  a = max(a, (1.0 - smoothstep(uCone.z, uCone.w, rs)) * smoothstep(uCutLow, uCutLow + 0.05, p.z));
  return uCut.x * (1.0 - smoothstep(uCut.w, uCut.z, d)) * a;
}
`;

/** Uniforms for VR_CUT_GLSL (shared by every material that cuts; setVrCut fills them). */
export function vrCutUniforms() {
  return {
    uCut: { value: new THREE.Vector4(0, 0, 0, -1) }, uCone: { value: new THREE.Vector4(0, 0, 0, 1) },
    uCutLow: { value: 1e9 }, uCutFloor: { value: new THREE.Vector4(0, 0, 0, 1) }, uCutFz: { value: 0 }, uCutWall: { value: 1e9 },
    uEye: { value: new THREE.Vector3() }, uFwd: { value: new THREE.Vector3(0, 1, 0) },
    uRight: { value: new THREE.Vector3(1, 0, 0) }, uUp: { value: new THREE.Vector3(0, 0, 1) },
  };
}

/**
 * The cut for this frame. head: {eye, fwd, right, up} (map frame, unit axes), pose: the truck's
 * (or null), on: the setting. Returns the cutawayFor result (or null) after filling u.
 */
export function setVrCut(u, head, pose, on) {
  let cut = null;
  if (on && head && pose) {
    const { eye, fwd, right, up } = head;
    const o = [pose.x - eye[0], pose.y - eye[1], (pose.z || 0) + 0.06 - eye[2]];
    const d = o[0] * fwd[0] + o[1] * fwd[1] + o[2] * fwd[2];
    if (d > 0.3) {
      const tx = (o[0] * right[0] + o[1] * right[1] + o[2] * right[2]) / d, ty = (o[0] * up[0] + o[1] * up[1] + o[2] * up[2]) / d;
      // only with the truck in view; looking down steeply nothing is in the way (cutawayFor)
      if (Math.abs(tx) < 1.5 && Math.abs(ty) < 1.5) cut = cutawayFor(true, Math.asin(Math.max(-1, Math.min(1, -fwd[2]))), d, pose.z || 0, tx, ty, eye, [pose.x, pose.y]);
    }
    u.uEye.value.set(...eye); u.uFwd.value.set(...fwd); u.uRight.value.set(...right); u.uUp.value.set(...up);
  }
  u.uCut.value.set(cut ? cut.k : 0, cut ? cut.z : 0, cut ? cut.d0 : 0, cut ? cut.d1 : -1);
  u.uCone.value.set(cut ? cut.tx : 0, cut ? cut.ty : 0, cut ? cut.r0 : 0, cut ? cut.r1 : 1);
  u.uCutLow.value = cut ? cut.zLow : 1e9;
  u.uCutFloor.value.set(cut ? cut.wx : 0, cut ? cut.wy : 0, cut ? cut.R0 : 0, cut ? cut.R1 : 1);
  u.uCutFz.value = cut ? cut.fz : 0;
  u.uCutWall.value = cut ? cut.zWall : 1e9;
  return cut;
}

const VS = `
precision highp usampler2D;
uniform highp usampler2D uTex;
uniform sampler2D uTall;
uniform vec4 uTallGrid;   // tall columns: x0, y0, cell, 1 when there is a grid
uniform vec2 uVp;         // one view's size, px
uniform float uGhost, uOpacity;
${VR_CUT_GLSL}
${TRUCK_GLSL}
in float aIndex;
out vec4 vCol;
out vec2 vPos;
void main() {
  int j = int(aIndex + 0.5);
  ivec2 tc = ivec2((j & 1023) * 2, j >> 10);
  uvec4 t0 = texelFetch(uTex, tc, 0);
  vec3 wp = uintBitsToFloat(t0.xyz);
  if (u_nBox > 0 && insideTruck(wp)) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  vec4 mv = modelViewMatrix * vec4(wp, 1.0);
  float d = -mv.z;
  if (d < 0.02) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  vec4 clip = projectionMatrix * mv;
  vec2 ndc = clip.xy / clip.w;
  if (abs(ndc.x) > 1.3 || abs(ndc.y) > 1.3) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  uvec4 t1 = texelFetch(uTex, tc + ivec2(1, 0), 0);
  vec2 h1 = unpackHalf2x16(t1.x), h2 = unpackHalf2x16(t1.y), h3 = unpackHalf2x16(t1.z);
  mat3 S = mat3(h1.x, h1.y, h2.x,  h1.y, h2.y, h3.x,  h2.x, h3.x, h3.y) * 0.01;   // dm^2 -> m^2
  mat3 Wv = mat3(modelViewMatrix);                                               // map -> view (with the world's scale)
  float fx = projectionMatrix[0][0] * 0.5 * uVp.x, fy = projectionMatrix[1][1] * 0.5 * uVp.y;
  mat3 J = mat3(fx / d, 0.0, 0.0,  0.0, fy / d, 0.0,  fx * mv.x / (d * d), fy * mv.y / (d * d), 0.0);
  mat3 C = J * Wv * S * transpose(Wv) * transpose(J);
  float a = C[0][0] + 0.3, b = C[0][1], e = C[1][1] + 0.3;
  float mid = 0.5 * (a + e), rad = length(vec2(0.5 * (a - e), b));
  float l1 = mid + rad, l2 = max(mid - rad, 0.1);
  vec2 dir = abs(b) > 1e-9 ? normalize(vec2(b, l1 - a)) : (a >= e ? vec2(1.0, 0.0) : vec2(0.0, 1.0));
  vec2 major = min(sqrt(2.0 * l1), 1024.0) * dir, minor = min(sqrt(2.0 * l2), 1024.0) * vec2(dir.y, -dir.x);
  vec2 off = position.x * major + position.y * minor;                           // px, y up
  clip.xy += off * 2.0 / uVp * clip.w;
  gl_Position = clip;
  uint rgba = t0.w;
  vCol = vec4(float(rgba & 255u), float((rgba >> 8) & 255u), float((rgba >> 16) & 255u), float(rgba >> 24)) / 255.0;
  vCol.a *= uOpacity;
  if (uCut.x > 0.0) {
    float tall = 0.0;
    if (uTallGrid.w > 0.0) {
      ivec2 tsz = textureSize(uTall, 0), c2 = ivec2(floor((wp.xy - uTallGrid.xy) / uTallGrid.z));
      if (c2.x >= 0 && c2.y >= 0 && c2.x < tsz.x && c2.y < tsz.y) tall = texelFetch(uTall, c2, 0).r;
    }
    vCol.a *= 1.0 - vrCut(wp, tall) * (1.0 - uGhost);
  }
  vPos = position.xy;
}`;

const FS = `
in vec4 vCol;
in vec2 vPos;
out vec4 fragColor;
void main() {
  float A = -dot(vPos, vPos);
  if (A < -4.0) discard;
  float B = exp(A) * vCol.a;
  fragColor = vec4(B * vCol.rgb, B);
}`;

export class VrSplat {
  /** shared: the cockpit's SplatLayer (splat-ui.js), or null on vr.html; cut: vrCutUniforms (shared with the cloud). */
  constructor({ shared = null, cut = null } = {}) {
    this.shared = shared;
    this.note = '';
    this.want = null;             // { id, T } being shown or loaded
    this.loadedId = null;
    this.placedT = null;
    this.busy = false;
    this.sorting = false;
    this.sortAt = null;           // { fwd, eye } of the shown order
    this.pending = null;          // a placed set waiting for its order
    this.count = 0;
    this.gen = 0;
    this.lastCheck = -1e9;
    this.rid = 0;
    this.calls = new Map();
    this.worker = new Worker(new URL('./splat-gauss-worker.js', import.meta.url), { type: 'module' });
    this.worker.onmessage = (e) => {
      const p = this.calls.get(e.data.rid);
      if (!p) return;
      this.calls.delete(e.data.rid);
      e.data.ok ? p.resolve(e.data) : p.reject(new Error(e.data.error));
    };
    this.worker.onerror = (e) => { for (const [rid, p] of this.calls) { this.calls.delete(rid); p.reject(new Error(e.message || 'splat worker failed')); } };

    const dummyU = new THREE.DataTexture(new Uint32Array(4), 1, 1, THREE.RGBAIntegerFormat, THREE.UnsignedIntType);
    dummyU.internalFormat = 'RGBA32UI'; dummyU.needsUpdate = true;
    const dummyT = new THREE.DataTexture(new Uint8Array(1), 1, 1, THREE.RedFormat, THREE.UnsignedByteType);
    dummyT.needsUpdate = true;
    this.cut = cut || vrCutUniforms();
    this.uniforms = {
      uTex: { value: dummyU }, uTall: { value: dummyT }, uTallGrid: { value: new THREE.Vector4(0, 0, 1, 0) },
      uVp: { value: new THREE.Vector2(1, 1) }, uGhost: { value: GHOST_ALPHA_GAUSS }, uOpacity: { value: 1 },
      u_nBox: { value: 0 }, u_boxC: { value: Array.from({ length: MAX_BOXES }, () => new THREE.Vector3()) },
      u_boxCS: { value: Array.from({ length: MAX_BOXES }, () => new THREE.Vector2(1, 0)) },
      u_boxH: { value: Array.from({ length: MAX_BOXES }, () => new THREE.Vector3()) },
      ...this.cut,
    };
    this.material = new THREE.ShaderMaterial({
      glslVersion: THREE.GLSL3, uniforms: this.uniforms, vertexShader: VS, fragmentShader: FS,
      transparent: true, depthWrite: false, depthTest: true, side: THREE.DoubleSide,   // (the axes can mirror the quad)
      blending: THREE.CustomBlending, blendEquation: THREE.AddEquation, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor,
    });
    const g = new THREE.InstancedBufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute([-2, -2, 0, 2, -2, 0, -2, 2, 0, 2, 2, 0], 3));
    g.setIndex([0, 1, 2, 2, 1, 3]);
    g.setAttribute('aIndex', new THREE.InstancedBufferAttribute(new Float32Array(1), 1));
    g.instanceCount = 0;
    this.mesh = new THREE.Mesh(g, this.material);
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 1;    // after the cloud and the truck: blended over them, hidden behind them
    this.mesh.visible = false;
  }

  call(op, data = {}, transfer = []) {
    const rid = ++this.rid;
    return new Promise((resolve, reject) => { this.calls.set(rid, { resolve, reject }); this.worker.postMessage({ rid, op, ...data }, transfer); });
  }

  get show() { return this.shared ? this.shared.show : localStorage.getItem(SHOW_KEY) !== '0'; }

  /** On / off, as the cockpit's "Show" checkbox (the same setting on this device). */
  setShow(on) {
    localStorage.setItem(SHOW_KEY, on ? '1' : '0');
    if (this.shared) {
      this.shared.show = on;
      const el = document.getElementById('chk-splat-show');
      if (el) el.checked = on;
    }
    if (on) this.lastCheck = -1e9;
  }

  /** Which splat to show and where ({id, T, zMax}), or null; note says why not. */
  async _target() {
    const s = this.shared;
    if (s) {
      const r = s.result?.ok ? s.result : null;
      if (!s.active?.id) { this.note = 'No splat loaded in the cockpit.'; return null; }
      if (!r) { this.note = 'The splat is not placed on the map yet.'; return null; }
      return { id: s.active.id, T: r.T, zMax: r.plan?.hasCeil ? 0.8 * r.plan.heightM : 1.8, entry: s.list.find((e) => e.id === s.active.id) };
    }
    let list = [];
    try { const r = await fetch('/api/splats', { cache: 'no-store' }); if (r.ok) list = await r.json(); } catch { /* offline */ }
    const id = localStorage.getItem(SELECTED_KEY);
    const entry = (id && list.find((e) => e.id === id)) || (id !== NONE && list.length === 1 ? list[0] : null);
    if (!entry) { this.note = list.length ? 'No splat chosen (choose one in the cockpit).' : 'No splat on the server.'; return null; }
    if (!entry.align?.T) { this.note = `${entry.name}: not placed yet (open it in the cockpit once).`; return null; }
    return { id: entry.id, T: entry.align.T, zMax: 1.8, entry };
  }

  /** Every frame: follows the chosen splat and its placement (every CHECK_MS), and re-sorts for the head. */
  async tick(now, head) {
    this.uniforms.uOpacity.value = this.shared ? this.shared.opacity : +(localStorage.getItem(OPACITY_KEY) || 0.7);
    if (now - this.lastCheck > CHECK_MS && !this.busy) {
      this.lastCheck = now;
      this._follow().catch((err) => { this.note = `Splat not shown (${err.message}).`; this.busy = false; });
    }
    this.mesh.visible = this.show && this.count > 0;
    if (head && (this.count || this.pending) && !this.sorting) this._sort(head);
  }

  async _follow() {
    if (!this.show) return;
    const t = await this._target();
    if (!t) { this.count = 0; this.mesh.geometry.instanceCount = 0; this.loadedId = null; return; }
    if (t.id === this.loadedId && this.placedT && t.T.every((v, i) => Math.abs(v - this.placedT[i]) < 0.003)) return;
    this.busy = true;
    const gen = ++this.gen;
    try {
      if (t.id !== this.loadedId) {
        if (!t.entry?.gaussians) { this.note = 'This splat was saved without its Gaussians: not shown.'; return; }
        this.note = `Downloading the splat (${(t.entry.gaussians.bytes / 1e6).toFixed(0)} MB)…`;
        const r = await fetch(`/api/splats/${t.id}/gaussians`);
        if (!r.ok) throw new Error(`HTTP ${r.status}`);
        const buf = await r.arrayBuffer();
        if (gen !== this.gen) return;
        await this.call('set', { buf }, [buf]);
        this.loadedId = t.id;
      }
      const res = await this.call('place', { T: t.T, zMin: -0.15, zMax: t.zMax, budget: VR_GAUSS_BUDGET, withSH: false });
      if (gen !== this.gen) return;
      this.placedT = t.T;
      this.pending = res;         // shown with its first order
      this.sortAt = null;
      this.note = `${res.count.toLocaleString()} Gaussians.`;
    } finally {
      this.busy = false;
    }
  }

  /** head: {eye, fwd} (map frame), mapPerM: map metres per metre of the user's (1 / the world's scale). */
  _sort(head) {
    const { eye, fwd } = head;
    const a = this.sortAt, step = 0.03 * (head.mapPerM || 1);
    const moved = !a || a.fwd[0] * fwd[0] + a.fwd[1] * fwd[1] + a.fwd[2] * fwd[2] < SORT_TURN
      || Math.hypot(eye[0] - a.eye[0], eye[1] - a.eye[1], eye[2] - a.eye[2]) > step;
    if (!moved && !this.pending) return;
    this.sorting = true;
    const gen = this.gen, pending = this.pending;
    this.call('sort', { zRow: fwd, cam: eye, dist: 0 })
      .then(({ order }) => {
        if (gen !== this.gen) return;
        if (pending && this.pending === pending) { this._upload(pending); this.pending = null; }
        if (order.length !== this.count) return;
        this._order(order);
        this.sortAt = { fwd: fwd.slice(), eye: eye.slice() };
      })
      .catch(() => {})
      .finally(() => { this.sorting = false; });
  }

  _upload({ tex, texW, texH, count, tall }) {
    const t = new THREE.DataTexture(tex, texW, texH, THREE.RGBAIntegerFormat, THREE.UnsignedIntType);
    t.internalFormat = 'RGBA32UI';
    t.minFilter = t.magFilter = THREE.NearestFilter;
    t.generateMipmaps = false;
    t.needsUpdate = true;
    this.uniforms.uTex.value.dispose();
    this.uniforms.uTex.value = t;
    if (tall) {
      const tt = new THREE.DataTexture(tall.data.map((v) => v * 255), tall.w, tall.h, THREE.RedFormat, THREE.UnsignedByteType);
      tt.unpackAlignment = 1;
      tt.minFilter = tt.magFilter = THREE.NearestFilter;
      tt.generateMipmaps = false;
      tt.needsUpdate = true;
      this.uniforms.uTall.value.dispose();
      this.uniforms.uTall.value = tt;
      this.uniforms.uTallGrid.value.set(tall.x0, tall.y0, tall.res, 1);
    } else this.uniforms.uTallGrid.value.set(0, 0, 1, 0);
    this.count = count;
    this.mesh.geometry.instanceCount = 0;
  }

  _order(order) {
    const g = this.mesh.geometry;
    let a = g.getAttribute('aIndex');
    if (a.array.length < order.length) {
      a = new THREE.InstancedBufferAttribute(new Float32Array(order.length), 1);
      a.setUsage(THREE.DynamicDrawUsage);
      g.setAttribute('aIndex', a);
    }
    a.array.set(order);
    a.clearUpdateRanges();
    a.addUpdateRange(0, order.length);
    a.needsUpdate = true;
    g.instanceCount = order.length;
  }

  /** Per frame: one view's size in px, the truck's boxes (vslam.truckBoxes), the cut (setVrCut on this.cut). */
  setFrame(vpW, vpH, boxes) {
    this.uniforms.uVp.value.set(vpW, vpH);
    const b = boxUniforms(boxes);
    this.uniforms.u_nBox.value = b.n;
    for (let i = 0; i < MAX_BOXES; i++) {
      this.uniforms.u_boxC.value[i].set(b.c[i * 3], b.c[i * 3 + 1], b.c[i * 3 + 2]);
      this.uniforms.u_boxCS.value[i].set(b.cs[i * 2], b.cs[i * 2 + 1]);
      this.uniforms.u_boxH.value[i].set(b.h[i * 3], b.h[i * 3 + 1], b.h[i * 3 + 2]);
    }
  }
}
