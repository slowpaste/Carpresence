/**
 * Gaussian-splat files (Spirula Studio and other 3DGS trainers) read in the browser, and the compact
 * copy the relay keeps for every device (relay/relay.py SplatStore).
 *
 * Read: 3DGS .ply (binary little-endian: x y z, f_dc_0..2 or red/green/blue, opacity; laser-scan
 * .ply point clouds too), .splat (32-byte records) and .spz (gzip; Niantic's open format). Only
 * where each Gaussian sits, its colour and how opaque it is matter here: matching to the map and
 * drawing it on the map, not rendering the full splat.
 *
 * Compact copy ("CPS1", little-endian):
 *   u32 magic 'CPS1'  u32 version (1)  u32 n  u32 json length  json (name, format, original count)
 *   f32 x,y,z * n  u8 r,g,b,a * n          (padded so the floats start 4-byte aligned)
 * At most MAX_POINTS points: faint Gaussians (floaters, haze) go first, then a random thinning
 * weighted by opacity.
 */

export const MAX_POINTS = 600_000;
const MIN_ALPHA = 0.08;
const SH_C0 = 0.28209479177387814;

const sigmoid = (x) => 1 / (1 + Math.exp(-x));
const clamp255 = (v) => (v <= 0 ? 0 : v >= 1 ? 255 : Math.round(v * 255));

/** Read a splat file. Returns { n, pos: Float32Array(3n), rgba: Uint8Array(4n), format, original }. */
export async function readSplatFile(buffer, name = '') {
  const u8 = new Uint8Array(buffer);
  const lower = name.toLowerCase();
  if (u8[0] === 0x70 && u8[1] === 0x6c && u8[2] === 0x79) return thin(readPly(buffer));       // "ply"
  if (u8[0] === 0x1f && u8[1] === 0x8b) return thin(await readSpz(buffer));                   // gzip
  if (lower.endsWith('.splat')) return thin(readDotSplat(buffer));
  if (lower.endsWith('.spz')) return thin(await readSpz(buffer));
  if (lower.endsWith('.sog') || lower.endsWith('.ksplat') || lower.endsWith('.zip')) {
    throw new Error('This format is not read yet: export a .ply (or .splat / .spz) instead');
  }
  throw new Error('Not a splat file this cockpit reads (.ply, .splat or .spz)');
}

function readPly(buffer) {
  const head = new TextDecoder('latin1').decode(new Uint8Array(buffer, 0, Math.min(buffer.byteLength, 65536)));
  const end = head.indexOf('end_header');
  if (end < 0) throw new Error('PLY header not found');
  const headerBytes = head.indexOf('\n', end) + 1;
  const lines = head.slice(0, end).split(/\r?\n/);
  const fmt = (lines.find((l) => l.startsWith('format ')) || '').split(/\s+/)[1];
  if (fmt !== 'binary_little_endian') throw new Error(`PLY format "${fmt}" is not read: export binary little-endian`);
  const SIZE = { char: 1, int8: 1, uchar: 1, uint8: 1, short: 2, int16: 2, ushort: 2, uint16: 2, int: 4, int32: 4, uint: 4, uint32: 4, float: 4, float32: 4, double: 8, float64: 8 };
  const elements = [];
  for (const l of lines) {
    const w = l.trim().split(/\s+/);
    if (w[0] === 'element') elements.push({ name: w[1], count: +w[2], props: [], stride: 0 });
    else if (w[0] === 'property' && elements.length) {
      const el = elements[elements.length - 1];
      if (w[1] === 'list') { el.hasList = true; continue; }
      el.props.push({ name: w[2], type: w[1], offset: el.stride });
      el.stride += SIZE[w[1]] || 0;
    }
  }
  if (elements.some((e) => e.name === 'chunk')) throw new Error('Compressed PLY (SuperSplat) is not read: export the standard .ply');
  let offset = headerBytes;
  for (const el of elements) {
    if (el.name === 'vertex') break;
    if (el.hasList) throw new Error('Unexpected PLY layout');
    offset += el.count * el.stride;
  }
  const v = elements.find((e) => e.name === 'vertex');
  if (!v || v.hasList) throw new Error('PLY has no vertices');
  const P = Object.fromEntries(v.props.map((p) => [p.name, p]));
  if (!P.x || !P.y || !P.z) throw new Error('PLY vertices have no x y z');
  const dv = new DataView(buffer);
  const reader = (p) => {
    if (!p) return null;
    const o = p.offset;
    switch (p.type) {
      case 'float': case 'float32': return (b) => dv.getFloat32(b + o, true);
      case 'double': case 'float64': return (b) => dv.getFloat64(b + o, true);
      case 'uchar': case 'uint8': return (b) => dv.getUint8(b + o) / 255;
      case 'char': case 'int8': return (b) => dv.getInt8(b + o);
      case 'ushort': case 'uint16': return (b) => dv.getUint16(b + o, true) / 65535;
      case 'short': case 'int16': return (b) => dv.getInt16(b + o, true);
      case 'int': case 'int32': return (b) => dv.getInt32(b + o, true);
      case 'uint': case 'uint32': return (b) => dv.getUint32(b + o, true);
      default: return null;
    }
  };
  const x = reader(P.x), y = reader(P.y), z = reader(P.z);
  const dc = [reader(P.f_dc_0), reader(P.f_dc_1), reader(P.f_dc_2)];
  const rgb = [reader(P.red), reader(P.green), reader(P.blue)];
  const op = reader(P.opacity), al = reader(P.alpha);
  const n = Math.min(v.count, Math.floor((buffer.byteLength - offset) / v.stride));
  const pos = new Float32Array(n * 3), rgba = new Uint8Array(n * 4);
  for (let i = 0; i < n; i++) {
    const b = offset + i * v.stride;
    pos[i * 3] = x(b); pos[i * 3 + 1] = y(b); pos[i * 3 + 2] = z(b);
    for (let c = 0; c < 3; c++) {
      rgba[i * 4 + c] = dc[c] ? clamp255(0.5 + SH_C0 * dc[c](b)) : rgb[c] ? clamp255(rgb[c](b)) : 200;
    }
    rgba[i * 4 + 3] = op ? clamp255(sigmoid(op(b))) : al ? clamp255(al(b)) : 255;
  }
  return { n, pos, rgba, format: dc[0] ? '3dgs-ply' : 'ply', original: v.count };
}

function readDotSplat(buffer) {
  const n = Math.floor(buffer.byteLength / 32);
  const f = new Float32Array(buffer, 0, n * 8);
  const b = new Uint8Array(buffer);
  const pos = new Float32Array(n * 3), rgba = new Uint8Array(n * 4);
  for (let i = 0; i < n; i++) {
    pos[i * 3] = f[i * 8]; pos[i * 3 + 1] = f[i * 8 + 1]; pos[i * 3 + 2] = f[i * 8 + 2];
    rgba.set(b.subarray(i * 32 + 24, i * 32 + 28), i * 4);
  }
  return { n, pos, rgba, format: 'splat', original: n };
}

async function readSpz(buffer) {
  const raw = new Uint8Array(await new Response(new Blob([buffer]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer());
  const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
  if (dv.getUint32(0, true) !== 0x5053474e) throw new Error('Not an .spz file');
  const n = dv.getUint32(8, true), frac = raw[13];
  const pos = new Float32Array(n * 3), rgba = new Uint8Array(n * 4);
  let o = 16;
  const scale = 1 / (1 << frac);
  for (let i = 0; i < n * 3; i++, o += 3) {
    let v = raw[o] | (raw[o + 1] << 8) | (raw[o + 2] << 16);
    if (v & 0x800000) v |= ~0xffffff;
    pos[i] = v * scale;
  }
  const aOff = o, cOff = o + n;
  for (let i = 0; i < n; i++) {
    rgba[i * 4 + 3] = raw[aOff + i];
    for (let c = 0; c < 3; c++) {
      const dc = (raw[cOff + i * 3 + c] / 255 - 0.5) / 0.15;
      rgba[i * 4 + c] = clamp255(0.5 + SH_C0 * dc);
    }
  }
  return { n, pos, rgba, format: 'spz', original: n };
}

/** Drop faint Gaussians and non-finite positions, then thin to MAX_POINTS (weighted by opacity). */
function thin(c) {
  const minA = Math.round(MIN_ALPHA * 255);
  let kept = 0, alphaSum = 0;
  for (let i = 0; i < c.n; i++) {
    const a = c.rgba[i * 4 + 3];
    if (a >= minA && Number.isFinite(c.pos[i * 3]) && Number.isFinite(c.pos[i * 3 + 1]) && Number.isFinite(c.pos[i * 3 + 2])) { kept++; alphaSum += a; }
  }
  if (!kept) throw new Error('The file has no visible points');
  const k = kept > MAX_POINTS ? MAX_POINTS / alphaSum : Infinity;   // keep probability = min(1, k * alpha)
  let rnd = 0x9e3779b9;
  const rand = () => { rnd ^= rnd << 13; rnd ^= rnd >>> 17; rnd ^= rnd << 5; return (rnd >>> 0) / 4294967296; };
  const pos = new Float32Array(Math.min(kept, MAX_POINTS + 1000) * 3), rgba = new Uint8Array(pos.length / 3 * 4);
  let m = 0;
  for (let i = 0; i < c.n && m < pos.length / 3; i++) {
    const a = c.rgba[i * 4 + 3];
    if (a < minA || !Number.isFinite(c.pos[i * 3]) || !Number.isFinite(c.pos[i * 3 + 1]) || !Number.isFinite(c.pos[i * 3 + 2])) continue;
    if (k !== Infinity && rand() > k * a) continue;
    pos[m * 3] = c.pos[i * 3]; pos[m * 3 + 1] = c.pos[i * 3 + 1]; pos[m * 3 + 2] = c.pos[i * 3 + 2];
    rgba.set(c.rgba.subarray(i * 4, i * 4 + 4), m * 4);
    m++;
  }
  return { n: m, pos: pos.slice(0, m * 3), rgba: rgba.slice(0, m * 4), format: c.format, original: c.original };
}

/** The compact copy the relay stores. */
export function encodeCompact(cloud, meta = {}) {
  const json = new TextEncoder().encode(JSON.stringify({ ...meta, format: cloud.format, original: cloud.original }));
  const headLen = 16 + json.length;
  const posOff = (headLen + 3) & ~3;
  const out = new ArrayBuffer(posOff + cloud.n * 16);
  const dv = new DataView(out);
  dv.setUint8(0, 0x43); dv.setUint8(1, 0x50); dv.setUint8(2, 0x53); dv.setUint8(3, 0x31);   // CPS1
  dv.setUint32(4, 1, true); dv.setUint32(8, cloud.n, true); dv.setUint32(12, json.length, true);
  new Uint8Array(out, 16, json.length).set(json);
  new Float32Array(out, posOff, cloud.n * 3).set(cloud.pos);
  new Uint8Array(out, posOff + cloud.n * 12, cloud.n * 4).set(cloud.rgba);
  return out;
}

export function decodeCompact(buffer) {
  const dv = new DataView(buffer);
  if (dv.getUint32(0, false) !== 0x43505331) throw new Error('Not a compact splat');
  const n = dv.getUint32(8, true), jl = dv.getUint32(12, true);
  const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 16, jl)));
  const posOff = (16 + jl + 3) & ~3;
  return { n, meta, format: meta.format, original: meta.original,
    pos: new Float32Array(buffer.slice(posOff, posOff + n * 12)),
    rgba: new Uint8Array(buffer.slice(posOff + n * 12, posOff + n * 16)) };
}
