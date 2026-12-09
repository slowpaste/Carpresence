/**
 * The lasting map's file: the brain's pose graph (vslam.js keyframes and links), so a map is
 * remembered across restarts and can be rebuilt, corrected or rolled back rather than being a
 * painted grid. Each keyframe keeps its scan in its own frame (rays as millimetres), its bump
 * stamps and the truck's footprints; links keep their measurement, so a loop closure found wrong
 * later can be switched off and the map rebuilt without it.
 *
 * Binary, little-endian:
 *   'LMP1' u32 version, u32 metaBytes, meta (UTF-8 JSON: sessions, saved, frame), u32 nKf, u32 nEdge
 *   keyframe: f32 x y theta z cumDist, u32 id, u8 flags (1 unreliable, 2 pruned), u16 session,
 *             u16 matchTries, u16 matchOk, u32 rayCount, u16 nStamps, u16 nFoot,
 *             rays × (i16 ox oy oz ex ey ez in mm, u8 flags, u8 count), stamps × f32 lx ly strength,
 *             footprints × f32 lx ly z dtheta
 *   edge: u32 i j, f32 zx zy zth info0 info1, u8 type (0 odom, 1 loop, 2 reloc), u8 flags (1 off, 2 proven)
 *
 * The keyframe ray layout is vslam.js KF_RAY_STRIDE (8): ox oy oz ex ey ez flags count.
 */

export const LASTING_MAGIC = 0x31504d4c;   // 'LMP1'
const STRIDE = 8;
const TYPES = ['odom', 'loop', 'reloc'];
const MM = 1000;
const q16 = (m) => Math.max(-32767, Math.min(32767, Math.round(m * MM)));

/**
 * graph: { keyframes: [{pose, z, cumDist, id, unreliable, pruned, session, matchTries, matchOk,
 * rays, rayCount, stamps: [{lx, ly, strength}], foot: [{lx, ly, z, dth}]}], edges: [...], meta }.
 * Returns an ArrayBuffer.
 */
export function encodeLastingMap(graph) {
  const kfs = graph.keyframes, edges = graph.edges;
  const meta = new TextEncoder().encode(JSON.stringify(graph.meta || {}));
  let size = 4 + 4 + 4 + meta.length + 8;
  for (const kf of kfs) size += 20 + 4 + 1 + 2 + 2 + 2 + 4 + 2 + 2 + kf.rayCount * 14 + (kf.stamps?.length || 0) * 12 + (kf.foot?.length || 0) * 16;
  size += edges.length * 30;
  const buf = new ArrayBuffer(size), dv = new DataView(buf);
  let o = 0;
  const u8 = (v) => { dv.setUint8(o, v); o += 1; };
  const u16 = (v) => { dv.setUint16(o, Math.max(0, Math.min(65535, v | 0)), true); o += 2; };
  const i16 = (v) => { dv.setInt16(o, v, true); o += 2; };
  const u32 = (v) => { dv.setUint32(o, v >>> 0, true); o += 4; };
  const f32 = (v) => { dv.setFloat32(o, v, true); o += 4; };
  u32(LASTING_MAGIC); u32(1); u32(meta.length);
  new Uint8Array(buf, o, meta.length).set(meta); o += meta.length;
  u32(kfs.length); u32(edges.length);
  for (const kf of kfs) {
    f32(kf.pose.x); f32(kf.pose.y); f32(kf.pose.theta); f32(kf.z || 0); f32(kf.cumDist || 0);
    u32(kf.id || 0); u8((kf.unreliable ? 1 : 0) | (kf.pruned ? 2 : 0)); u16(kf.session || 0);
    u16(kf.matchTries || 0); u16(kf.matchOk || 0);
    u32(kf.rayCount); u16(kf.stamps?.length || 0); u16(kf.foot?.length || 0);
    const r = kf.rays;
    for (let i = 0; i < kf.rayCount; i++) {
      const b = i * STRIDE;
      i16(q16(r[b])); i16(q16(r[b + 1])); i16(q16(r[b + 2])); i16(q16(r[b + 3])); i16(q16(r[b + 4])); i16(q16(r[b + 5]));
      u8(r[b + 6] & 255); u8(Math.min(255, Math.round(r[b + 7])));
    }
    for (const st of kf.stamps || []) { f32(st.lx); f32(st.ly); f32(st.strength); }
    for (const ft of kf.foot || []) { f32(ft.lx); f32(ft.ly); f32(ft.z); f32(ft.dth); }
  }
  for (const ed of edges) {
    u32(ed.i); u32(ed.j); f32(ed.z.x); f32(ed.z.y); f32(ed.z.theta); f32(ed.info[0]); f32(ed.info[1]);
    u8(Math.max(0, TYPES.indexOf(ed.type))); u8((ed.off ? 1 : 0) | (ed.proven ? 2 : 0));
  }
  return buf;
}

/** The graph back from encodeLastingMap's bytes (ArrayBuffer or Uint8Array), or null if it isn't one. */
export function decodeLastingMap(bytes) {
  const u = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
  if (u.length < 20) return null;
  const dv = new DataView(u.buffer, u.byteOffset, u.byteLength);
  let o = 0;
  const u8 = () => dv.getUint8(o++);
  const u16 = () => { const v = dv.getUint16(o, true); o += 2; return v; };
  const i16 = () => { const v = dv.getInt16(o, true); o += 2; return v; };
  const u32 = () => { const v = dv.getUint32(o, true); o += 4; return v; };
  const f32 = () => { const v = dv.getFloat32(o, true); o += 4; return v; };
  if (u32() !== LASTING_MAGIC || u32() !== 1) return null;
  const ml = u32();
  let meta = {};
  try { meta = JSON.parse(new TextDecoder().decode(u.subarray(o, o + ml))); } catch { /* none */ }
  o += ml;
  const nKf = u32(), nEdge = u32();
  const keyframes = [];
  for (let k = 0; k < nKf; k++) {
    const pose = { x: f32(), y: f32(), theta: f32() };
    const z = f32(), cumDist = f32(), id = u32(), flags = u8(), session = u16(), matchTries = u16(), matchOk = u16();
    const rayCount = u32(), nStamps = u16(), nFoot = u16();
    const rays = new Float32Array(rayCount * STRIDE);
    for (let i = 0; i < rayCount; i++) {
      const b = i * STRIDE;
      for (let c = 0; c < 6; c++) rays[b + c] = i16() / MM;
      rays[b + 6] = u8(); rays[b + 7] = u8();
    }
    const stamps = [];
    for (let i = 0; i < nStamps; i++) stamps.push({ lx: f32(), ly: f32(), strength: f32() });
    const foot = [];
    for (let i = 0; i < nFoot; i++) foot.push({ lx: f32(), ly: f32(), z: f32(), dth: f32() });
    keyframes.push({ pose, z, cumDist, id, unreliable: !!(flags & 1), pruned: !!(flags & 2), session, matchTries, matchOk, rays, rayCount, rayKeys: new Map(), stamps, foot });
  }
  const edges = [];
  for (let k = 0; k < nEdge; k++) {
    const i = u32(), j = u32(), z = { x: f32(), y: f32(), theta: f32() }, info = [f32(), f32()];
    const type = TYPES[u8()] || 'odom', fl = u8();
    edges.push({ i, j, z, info, type, off: !!(fl & 1), proven: !!(fl & 2) });
  }
  return { keyframes, edges, meta };
}
