/**
 * The full Gaussians of a splat, for the photographic view (splat-gl.js): every Gaussian's position,
 * size, rotation, colour and opacity, as the trainer made it (the view-dependent colour is left out).
 *
 * Stored on the relay next to the compact copy ("GSP1", little-endian, about 17 bytes a Gaussian):
 *   u32 magic 'GSP1'  u32 version (1)  u32 n  u32 json length
 *   json { name, format, original, lo[3], hi[3], sLo, sHi }       (padded to 4 bytes)
 *   u16 x,y,z * n    position in the box lo..hi
 *   u8 sx,sy,sz * n  log size between sLo and sHi
 *   u8 w,x,y,z * n   rotation (unit quaternion, w >= 0), (q + 1) * 127.5
 *   u8 r,g,b,a * n   colour and opacity
 *
 * View-dependent colour (spherical harmonics past the base colour), in its own file because it is
 * the larger part ("GSH1": u32 magic, version, n, shK; f32 scale per band x3; then n * shK * 3 bytes,
 * coefficient-major, byte b = (b - 127.5) / 127.5 * scale[band]), Gaussian for Gaussian in the same
 * order as the GSP1 set.
 *
 * Placing (placeGaussians): with the splat-to-map transform each Gaussian becomes a position and a 3x3
 * covariance in map metres, packed two RGBA32UI texels a Gaussian for the shader; the ceiling and
 * what lies under the floor are left out so the room can be seen from above. Sorting
 * (sortByDepth): back to front for the 3D map's camera, a 16-bit counting sort.
 */

export const MAX_GAUSSIANS = 2_000_000;
export const TEX_SPLATS_PER_ROW = 1024;           // two texels each: 2048 wide
export const SH_SPLATS_PER_ROW = 682;             // three texels each (48 bytes hold 45): 2046 wide
const MIN_ALPHA = 3;                               // of 255: invisible ones go

/** The Gaussians worth keeping from a file's full set (see splat-file.js readSplatFile .full). */
export function keepGaussians(full) {
  const ok = (i) => full.rgba[i * 4 + 3] >= MIN_ALPHA && Number.isFinite(full.pos[i * 3]) && Number.isFinite(full.pos[i * 3 + 1]) &&
    Number.isFinite(full.pos[i * 3 + 2]) && Number.isFinite(full.scale[i * 3]) && Number.isFinite(full.scale[i * 3 + 1]) && Number.isFinite(full.scale[i * 3 + 2]);
  let kept = 0, alphaSum = 0;
  for (let i = 0; i < full.n; i++) if (ok(i)) { kept++; alphaSum += full.rgba[i * 4 + 3]; }
  const k = kept > MAX_GAUSSIANS ? MAX_GAUSSIANS / alphaSum : Infinity;
  let rnd = 0x2545f491;
  const rand = () => { rnd ^= rnd << 13; rnd ^= rnd >>> 17; rnd ^= rnd << 5; return (rnd >>> 0) / 4294967296; };
  const idx = [];
  for (let i = 0; i < full.n && idx.length < MAX_GAUSSIANS; i++) if (ok(i) && (k === Infinity || rand() <= k * full.rgba[i * 4 + 3])) idx.push(i);
  const n = idx.length;
  const out = { n, pos: new Float32Array(n * 3), scale: new Float32Array(n * 3), rot: new Float32Array(n * 4), rgba: new Uint8Array(n * 4), format: full.format, original: full.original,
    shK: full.sh ? full.shK : 0, shScale: full.sh ? full.shScale : null, sh: full.sh ? new Uint8Array(n * full.shK * 3) : null };
  const shLen = out.shK * 3;
  idx.forEach((i, j) => {
    for (let c = 0; c < 3; c++) { out.pos[j * 3 + c] = full.pos[i * 3 + c]; out.scale[j * 3 + c] = full.scale[i * 3 + c]; }
    let w = full.rot[i * 4], x = full.rot[i * 4 + 1], y = full.rot[i * 4 + 2], z = full.rot[i * 4 + 3];
    const l = Math.hypot(w, x, y, z) || 1;
    if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
    out.rot[j * 4] = w / l; out.rot[j * 4 + 1] = x / l; out.rot[j * 4 + 2] = y / l; out.rot[j * 4 + 3] = z / l;
    out.rgba.set(full.rgba.subarray(i * 4, i * 4 + 4), j * 4);
    if (shLen) out.sh.set(full.sh.subarray(i * shLen, (i + 1) * shLen), j * shLen);
  });
  return out;
}

export function encodeSH(g) {
  if (!g.sh) return null;
  const out = new ArrayBuffer(28 + g.sh.length);
  const dv = new DataView(out);
  dv.setUint8(0, 0x47); dv.setUint8(1, 0x53); dv.setUint8(2, 0x48); dv.setUint8(3, 0x31);   // GSH1
  dv.setUint32(4, 1, true); dv.setUint32(8, g.n, true); dv.setUint32(12, g.shK, true);
  for (let b = 0; b < 3; b++) dv.setFloat32(16 + b * 4, g.shScale[b] || 0, true);
  new Uint8Array(out, 28).set(g.sh);
  return out;
}

export function decodeSH(buffer) {
  const dv = new DataView(buffer);
  if (dv.getUint32(0, false) !== 0x47534831) throw new Error('Not a view-dependent colour set');
  const n = dv.getUint32(8, true), shK = dv.getUint32(12, true);
  return { n, shK, shScale: [0, 1, 2].map((b) => dv.getFloat32(16 + b * 4, true)), sh: new Uint8Array(buffer, 28, n * shK * 3) };
}

export function encodeGaussians(g, meta = {}) {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  let sLo = Infinity, sHi = -Infinity;
  for (let i = 0; i < g.n; i++) {
    for (let c = 0; c < 3; c++) {
      const p = g.pos[i * 3 + c]; if (p < lo[c]) lo[c] = p; if (p > hi[c]) hi[c] = p;
      const s = Math.log(Math.max(1e-9, g.scale[i * 3 + c])); if (s < sLo) sLo = s; if (s > sHi) sHi = s;
    }
  }
  if (!(sHi > sLo)) sHi = sLo + 1;
  const json = new TextEncoder().encode(JSON.stringify({ ...meta, format: g.format, original: g.original, lo, hi, sLo, sHi }));
  const posOff = (16 + json.length + 3) & ~3;
  const sOff = posOff + g.n * 6, rOff = sOff + g.n * 3, cOff = rOff + g.n * 4;
  const out = new ArrayBuffer(cOff + g.n * 4);
  const dv = new DataView(out);
  dv.setUint8(0, 0x47); dv.setUint8(1, 0x53); dv.setUint8(2, 0x50); dv.setUint8(3, 0x31);   // GSP1
  dv.setUint32(4, 1, true); dv.setUint32(8, g.n, true); dv.setUint32(12, json.length, true);
  new Uint8Array(out, 16, json.length).set(json);
  const P = new Uint16Array(out, posOff, g.n * 3), S = new Uint8Array(out, sOff, g.n * 3), R = new Uint8Array(out, rOff, g.n * 4);
  for (let i = 0; i < g.n; i++) {
    for (let c = 0; c < 3; c++) {
      const span = hi[c] - lo[c] || 1;
      P[i * 3 + c] = Math.round((g.pos[i * 3 + c] - lo[c]) / span * 65535);
      S[i * 3 + c] = Math.round((Math.log(Math.max(1e-9, g.scale[i * 3 + c])) - sLo) / (sHi - sLo) * 255);
    }
    for (let c = 0; c < 4; c++) R[i * 4 + c] = Math.round((g.rot[i * 4 + c] + 1) * 127.5);
  }
  new Uint8Array(out, cOff, g.n * 4).set(g.rgba);
  return out;
}

export function decodeGaussians(buffer) {
  const dv = new DataView(buffer);
  if (dv.getUint32(0, false) !== 0x47535031) throw new Error('Not a Gaussian set');
  const n = dv.getUint32(8, true), jl = dv.getUint32(12, true);
  const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 16, jl)));
  const posOff = (16 + jl + 3) & ~3, sOff = posOff + n * 6, rOff = sOff + n * 3, cOff = rOff + n * 4;
  const P = new Uint16Array(buffer, posOff, n * 3), S = new Uint8Array(buffer, sOff, n * 3), R = new Uint8Array(buffer, rOff, n * 4);
  const g = { n, meta, pos: new Float32Array(n * 3), scale: new Float32Array(n * 3), rot: new Float32Array(n * 4), rgba: new Uint8Array(buffer.slice(cOff, cOff + n * 4)) };
  const { lo, hi, sLo, sHi } = meta;
  for (let i = 0; i < n * 3; i++) {
    const c = i % 3;
    g.pos[i] = lo[c] + P[i] / 65535 * (hi[c] - lo[c]);
    g.scale[i] = Math.exp(sLo + S[i] / 255 * (sHi - sLo));
  }
  for (let i = 0; i < n; i++) {
    const w = R[i * 4] / 127.5 - 1, x = R[i * 4 + 1] / 127.5 - 1, y = R[i * 4 + 2] / 127.5 - 1, z = R[i * 4 + 3] / 127.5 - 1;
    const l = Math.hypot(w, x, y, z) || 1;
    g.rot[i * 4] = w / l; g.rot[i * 4 + 1] = x / l; g.rot[i * 4 + 2] = y / l; g.rot[i * 4 + 3] = z / l;
  }
  return g;
}

// float32 -> float16 bits (round to nearest; small values to subnormals)
const f32 = new Float32Array(1), u32 = new Uint32Array(f32.buffer);
function half(v) {
  f32[0] = v;
  const x = u32[0], sign = (x >>> 16) & 0x8000;
  let e = ((x >>> 23) & 0xff) - 127 + 15, m = x & 0x7fffff;
  if (e >= 31) return sign | 0x7bff;
  if (e <= 0) {
    if (e < -10) return sign;
    m = (m | 0x800000) >>> (1 - e);
    return sign | ((m + 0x1000) >>> 13);
  }
  return sign | (e << 10) | ((m + 0x1000) >>> 13);
}

/**
 * Gaussians in map metres for the shader. T: splat -> map (3x4, row-major, scale included).
 * Keeps those between zMin and zMax (m above the floor) and, past `budget`, the most visible ones
 * (opacity x size). Returns { tex: Uint32Array, texW, texH, count, world: Float32Array(3 count) },
 * and with view-dependent colour (sh: decodeSH's result, same order as g) { shTex, shW, shH, shK, shScale }.
 */
export function placeGaussians(g, T, { zMin = -0.2, zMax = 1.8, budget = MAX_GAUSSIANS } = {}, sh = null) {
  const keep = [];
  const imp = [];
  for (let i = 0; i < g.n; i++) {
    const px = g.pos[i * 3], py = g.pos[i * 3 + 1], pz = g.pos[i * 3 + 2];
    const z = T[8] * px + T[9] * py + T[10] * pz + T[11];
    if (z < zMin || z > zMax) continue;
    keep.push(i);
    imp.push(g.rgba[i * 4 + 3] * Math.cbrt(g.scale[i * 3] * g.scale[i * 3 + 1] * g.scale[i * 3 + 2]));
  }
  let idx = keep;
  if (keep.length > budget) {
    const sorted = Float64Array.from(imp).sort();
    const cut = sorted[keep.length - budget];
    idx = keep.filter((_, j) => imp[j] >= cut).slice(0, budget);
  }
  const count = idx.length;
  const texW = TEX_SPLATS_PER_ROW * 2, texH = Math.max(1, Math.ceil(count / TEX_SPLATS_PER_ROW));
  const buf = new ArrayBuffer(texW * texH * 16);
  const tex = new Uint32Array(buf), texF = new Float32Array(buf);
  const world = new Float32Array(count * 3);
  const M = [T[0], T[1], T[2], T[4], T[5], T[6], T[8], T[9], T[10]];
  for (let j = 0; j < count; j++) {
    const i = idx[j];
    const px = g.pos[i * 3], py = g.pos[i * 3 + 1], pz = g.pos[i * 3 + 2];
    const wx = T[0] * px + T[1] * py + T[2] * pz + T[3], wy = T[4] * px + T[5] * py + T[6] * pz + T[7], wz = T[8] * px + T[9] * py + T[10] * pz + T[11];
    world[j * 3] = wx; world[j * 3 + 1] = wy; world[j * 3 + 2] = wz;
    // A = M R S; covariance = A A^T (map metres squared)
    const w = g.rot[i * 4], x = g.rot[i * 4 + 1], y = g.rot[i * 4 + 2], z = g.rot[i * 4 + 3];
    const R = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
      2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
      2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
    const sx = g.scale[i * 3], sy = g.scale[i * 3 + 1], sz = g.scale[i * 3 + 2];
    const A = new Array(9);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
      const sc = c === 0 ? sx : c === 1 ? sy : sz;
      A[r * 3 + c] = (M[r * 3] * R[c] + M[r * 3 + 1] * R[3 + c] + M[r * 3 + 2] * R[6 + c]) * sc;
    }
    const cxx = A[0] * A[0] + A[1] * A[1] + A[2] * A[2], cxy = A[0] * A[3] + A[1] * A[4] + A[2] * A[5], cxz = A[0] * A[6] + A[1] * A[7] + A[2] * A[8];
    const cyy = A[3] * A[3] + A[4] * A[4] + A[5] * A[5], cyz = A[3] * A[6] + A[4] * A[7] + A[5] * A[8], czz = A[6] * A[6] + A[7] * A[7] + A[8] * A[8];
    const t = ((j % TEX_SPLATS_PER_ROW) * 2 + Math.floor(j / TEX_SPLATS_PER_ROW) * texW) * 4;
    texF[t] = wx; texF[t + 1] = wy; texF[t + 2] = wz;
    tex[t + 3] = (g.rgba[i * 4] | (g.rgba[i * 4 + 1] << 8) | (g.rgba[i * 4 + 2] << 16) | (g.rgba[i * 4 + 3] << 24)) >>> 0;
    const K = 100;                               // stored in dm^2: room-sized splats stay inside half range
    tex[t + 4] = (half(cxx * K) | (half(cxy * K) << 16)) >>> 0;
    tex[t + 5] = (half(cxz * K) | (half(cyy * K) << 16)) >>> 0;
    tex[t + 6] = (half(cyz * K) | (half(czz * K) << 16)) >>> 0;
    tex[t + 7] = 0;
  }
  const out = { tex, texW, texH, count, world };
  if (sh && sh.n === g.n && sh.shK) {
    const len = sh.shK * 3;
    const shW = SH_SPLATS_PER_ROW * 3, shH = Math.max(1, Math.ceil(count / SH_SPLATS_PER_ROW));
    const shTex = new Uint32Array(shW * shH * 4), bytes = new Uint8Array(shTex.buffer);
    for (let j = 0; j < count; j++) {
      const i = idx[j];
      const at = ((j % SH_SPLATS_PER_ROW) * 3 + Math.floor(j / SH_SPLATS_PER_ROW) * shW) * 16;
      bytes.set(sh.sh.subarray(i * len, (i + 1) * len), at);
    }
    Object.assign(out, { shTex, shW, shH, shK: sh.shK, shScale: sh.shScale });
  }
  return out;
}

/** Indices back to front for the 3D map's camera (depth = zRow . (p - cam) + dist). */
export function sortByDepth(world, count, zRow, cam, dist) {
  const depth = new Float32Array(count);
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < count; i++) {
    const d = zRow[0] * (world[i * 3] - cam[0]) + zRow[1] * (world[i * 3 + 1] - cam[1]) + zRow[2] * (world[i * 3 + 2] - cam[2]) + dist;
    depth[i] = d;
    if (d < lo) lo = d; if (d > hi) hi = d;
  }
  const B = 65536, counts = new Uint32Array(B), key = new Uint16Array(count);
  const k = hi > lo ? (B - 1) / (hi - lo) : 0;
  for (let i = 0; i < count; i++) { const b = (B - 1) - Math.floor((depth[i] - lo) * k); key[i] = b; counts[b]++; }   // far first
  for (let b = 1; b < B; b++) counts[b] += counts[b - 1];
  const order = new Uint32Array(count);
  for (let i = count - 1; i >= 0; i--) order[--counts[key[i]]] = i;
  return order;
}
