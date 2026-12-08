/**
 * Gaussian-splat files (Spirula Studio and other 3DGS trainers) read in the browser, and the compact
 * copy the relay keeps for every device (relay/relay.py SplatStore).
 *
 * Read: 3DGS .ply (binary little-endian: x y z, f_dc_0..2 or red/green/blue, opacity; laser-scan
 * .ply point clouds too), .splat (32-byte records) and .spz (gzip; Niantic's open format). Where
 * each Gaussian sits, its colour and how opaque it is go into the compact copy (matching to the map,
 * the point view); with its size and rotation too, the full set goes to splat-gauss.js for the
 * photographic view.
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

/**
 * Read a splat file. Returns { n, pos: Float32Array(3n), rgba: Uint8Array(4n), format, original,
 * full } where full is every Gaussian with its shape ({ n, pos, rgba, scale (linear, 3n),
 * rot (w x y z, 4n), and when the file has view-dependent colour: shK coefficients a channel (3, 8
 * or 15), sh: Uint8Array(n * shK * 3) coefficient-major (k0 r g b, k1 r g b, ...), each band's
 * byte b meaning (b - 127.5) / 127.5 * shScale[band] }), or null for a plain point cloud.
 */
export async function readSplatFile(buffer, name = '') {
  const u8 = new Uint8Array(buffer);
  const lower = name.toLowerCase();
  const done = (c) => ({ ...thin(c), full: c.scale ? c : null });
  if (u8[0] === 0x70 && u8[1] === 0x6c && u8[2] === 0x79) return done(readPly(buffer));       // "ply"
  if (u8[0] === 0x1f && u8[1] === 0x8b) return done(await readSpz(buffer));                   // gzip
  if (lower.endsWith('.splat')) return done(readDotSplat(buffer));
  if (lower.endsWith('.spz')) return done(await readSpz(buffer));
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
  const sc = [reader(P.scale_0), reader(P.scale_1), reader(P.scale_2)];
  const ro = [reader(P.rot_0), reader(P.rot_1), reader(P.rot_2), reader(P.rot_3)];
  const shaped = sc.every(Boolean) && ro.every(Boolean);
  const n = Math.min(v.count, Math.floor((buffer.byteLength - offset) / v.stride));
  // View-dependent colour: f_rest_0.. channel-major (all of red's coefficients, then green's, blue's)
  let nRest = 0;
  while (P[`f_rest_${nRest}`]) nRest++;
  const shK = shaped && [9, 24, 45].includes(nRest) ? nRest / 3 : 0;
  let sh = null, shScale = null;
  if (shK) {
    const rest = Array.from({ length: nRest }, (_, j) => reader(P[`f_rest_${j}`]));
    // Each band's range from a sample (99.9th percentile of |value|), then straight to bytes
    const bands = [[0, 3], [3, 8], [8, 15]].filter(([a]) => a < shK);
    shScale = bands.map(([a, b]) => {
      const vals = [];
      const step = Math.max(1, Math.floor(n / 20000));
      for (let i = 0; i < n; i += step) for (let k = a; k < b; k++) for (let c = 0; c < 3; c++) vals.push(Math.abs(rest[c * shK + k](offset + i * v.stride)));
      vals.sort((x, y) => x - y);
      return vals[Math.floor(vals.length * 0.999)] || 1e-3;
    });
    sh = new Uint8Array(n * shK * 3);
    const bandOf = (k) => (k < 3 ? 0 : k < 8 ? 1 : 2);
    for (let i = 0; i < n; i++) {
      const b = offset + i * v.stride;
      for (let k = 0; k < shK; k++) {
        const inv = 127.5 / shScale[bandOf(k)];
        for (let c = 0; c < 3; c++) {
          const q = Math.round(rest[c * shK + k](b) * inv + 127.5);
          sh[(i * shK + k) * 3 + c] = q < 0 ? 0 : q > 255 ? 255 : q;
        }
      }
    }
  }
  const pos = new Float32Array(n * 3), rgba = new Uint8Array(n * 4);
  const scale = shaped ? new Float32Array(n * 3) : null, rot = shaped ? new Float32Array(n * 4) : null;
  for (let i = 0; i < n; i++) {
    const b = offset + i * v.stride;
    pos[i * 3] = x(b); pos[i * 3 + 1] = y(b); pos[i * 3 + 2] = z(b);
    if (shaped) {
      for (let c = 0; c < 3; c++) scale[i * 3 + c] = Math.exp(sc[c](b));        // stored as log
      for (let c = 0; c < 4; c++) rot[i * 4 + c] = ro[c](b);                     // w x y z, normalised later
    }
    for (let c = 0; c < 3; c++) {
      rgba[i * 4 + c] = dc[c] ? clamp255(0.5 + SH_C0 * dc[c](b)) : rgb[c] ? clamp255(rgb[c](b)) : 200;
    }
    rgba[i * 4 + 3] = op ? clamp255(sigmoid(op(b))) : al ? clamp255(al(b)) : 255;
  }
  return { n, pos, rgba, scale, rot, sh, shK, shScale, format: dc[0] ? '3dgs-ply' : 'ply', original: v.count };
}

function readDotSplat(buffer) {
  const n = Math.floor(buffer.byteLength / 32);
  const f = new Float32Array(buffer, 0, n * 8);
  const b = new Uint8Array(buffer);
  const pos = new Float32Array(n * 3), rgba = new Uint8Array(n * 4), scale = new Float32Array(n * 3), rot = new Float32Array(n * 4);
  for (let i = 0; i < n; i++) {
    pos[i * 3] = f[i * 8]; pos[i * 3 + 1] = f[i * 8 + 1]; pos[i * 3 + 2] = f[i * 8 + 2];
    scale[i * 3] = f[i * 8 + 3]; scale[i * 3 + 1] = f[i * 8 + 4]; scale[i * 3 + 2] = f[i * 8 + 5];
    rgba.set(b.subarray(i * 32 + 24, i * 32 + 28), i * 4);
    for (let c = 0; c < 4; c++) rot[i * 4 + c] = (b[i * 32 + 28 + c] - 128) / 128;   // w x y z
  }
  return { n, pos, rgba, scale, rot, format: 'splat', original: n };
}

async function readSpz(buffer) {
  const raw = new Uint8Array(await new Response(new Blob([buffer]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer());
  const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
  if (dv.getUint32(0, true) !== 0x5053474e) throw new Error('Not an .spz file');
  const version = dv.getUint32(4, true), n = dv.getUint32(8, true), shDeg = raw[12], frac = raw[13];
  const pos = new Float32Array(n * 3), rgba = new Uint8Array(n * 4), scale = new Float32Array(n * 3), rot = new Float32Array(n * 4);
  let o = 16;
  const posScale = 1 / (1 << frac);
  for (let i = 0; i < n * 3; i++, o += 3) {
    let v = raw[o] | (raw[o + 1] << 8) | (raw[o + 2] << 16);
    if (v & 0x800000) v |= ~0xffffff;
    pos[i] = v * posScale;
  }
  const aOff = o, cOff = o + n;
  for (let i = 0; i < n; i++) {
    rgba[i * 4 + 3] = raw[aOff + i];
    for (let c = 0; c < 3; c++) {
      const dc = (raw[cOff + i * 3 + c] / 255 - 0.5) / 0.15;
      rgba[i * 4 + c] = clamp255(0.5 + SH_C0 * dc);
    }
  }
  const sOff = cOff + n * 3, rOff = sOff + n * 3, shOff = rOff + n * (version >= 3 ? 4 : 3);
  for (let i = 0; i < n * 3; i++) scale[i] = Math.exp(raw[sOff + i] / 16 - 10);
  for (let i = 0; i < n; i++) {
    let qx, qy, qz, qw;
    if (version >= 3) {                          // "smallest three": 2 bits which is largest, 3 x (9 bits + sign)
      const o4 = rOff + i * 4;
      let comp = (raw[o4] | (raw[o4 + 1] << 8) | (raw[o4 + 2] << 16) | (raw[o4 + 3] << 24)) >>> 0;
      const largest = comp >>> 30, q = [0, 0, 0, 0];
      let ss = 0;
      for (let k = 3; k >= 0; k--) {
        if (k === largest) continue;
        const mag = comp & 511, neg = (comp >>> 9) & 1;
        comp >>>= 10;
        q[k] = Math.SQRT1_2 * mag / 511 * (neg ? -1 : 1);
        ss += q[k] * q[k];
      }
      q[largest] = Math.sqrt(Math.max(0, 1 - ss));
      [qx, qy, qz, qw] = q;
    } else {
      const o3 = rOff + i * 3;
      qx = raw[o3] / 127.5 - 1; qy = raw[o3 + 1] / 127.5 - 1; qz = raw[o3 + 2] / 127.5 - 1;
      qw = Math.sqrt(Math.max(0, 1 - qx * qx - qy * qy - qz * qz));
    }
    rot[i * 4] = qw; rot[i * 4 + 1] = qx; rot[i * 4 + 2] = qy; rot[i * 4 + 3] = qz;
  }
  // View-dependent colour: already bytes, coefficient-major, (b - 128) / 128
  const shK = [0, 3, 8, 15][shDeg] || 0;
  const sh = shK && raw.length >= shOff + n * shK * 3 ? raw.slice(shOff, shOff + n * shK * 3) : null;
  const shScale = sh ? [1, 1, 1].slice(0, shK === 3 ? 1 : shK === 8 ? 2 : 3).map(() => 128 / 127.5) : null;
  return { n, pos, rgba, scale, rot, sh, shK: sh ? shK : 0, shScale, format: 'spz', original: n };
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
