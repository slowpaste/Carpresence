// Full presentation snapshots. Geometry/navigation remain authoritative on the phone.
// PCP1: magic, uint32 metadata bytes, uint32 point count, UTF-8 JSON, 16-byte points:
// little-endian float32 XYZ, uint8 RGB, reserved zero. Snapshots recover after packet loss.
export const MAX_PAINT_PACKET_POINTS = 100000;
const MAGIC = 0x31504350, HEADER = 12, STRIDE = 16, MAX_META = 4096;
const validMeta = m => m && typeof m.stream === 'string' && m.stream.length > 0 && m.stream.length <= 64 &&
  Number.isSafeInteger(m.seq) && m.seq > 0 && typeof m.mapFrame === 'string' &&
  m.mapFrame.length > 0 && m.mapFrame.length <= 128 &&
  Number.isSafeInteger(m.mapRevision) && m.mapRevision >= 0;

export function isPaintPacket(bytes) {
  return bytes?.byteLength >= 4 && new DataView(bytes.buffer || bytes, bytes.byteOffset || 0, bytes.byteLength).getUint32(0,true) === MAGIC;
}

export function encodePaintPacket(meta, points) {
  if (!validMeta(meta) || points.length % 6) throw Error('Invalid paint snapshot');
  const json = new TextEncoder().encode(JSON.stringify(meta));
  if (json.length > MAX_META) throw Error('Paint metadata too large');
  const total = points.length / 6, n = Math.min(total, MAX_PAINT_PACKET_POINTS);
  const bytes = new Uint8Array(HEADER + json.length + n * STRIDE), view = new DataView(bytes.buffer);
  view.setUint32(0,MAGIC,true); view.setUint32(4,json.length,true); view.setUint32(8,n,true);
  bytes.set(json,HEADER);
  for (let i=0;i<n;i++) {
    const q=Math.floor(i*total/n)*6, o=HEADER+json.length+i*STRIDE;
    for(let k=0;k<6;k++)if(!Number.isFinite(points[q+k]))throw Error('Non-finite paint point');
    for(let k=0;k<3;k++){
      view.setFloat32(o+k*4,points[q+k],true);
      if(!Number.isFinite(view.getFloat32(o+k*4,true)))throw Error('Paint coordinate overflow');
      view.setUint8(o+12+k,Math.max(0,Math.min(255,Math.round(points[q+3+k]))));
    }
  }
  return bytes;
}

export function decodePaintPacket(bytes) {
  if(!isPaintPacket(bytes)||bytes.byteLength<HEADER)throw Error('Invalid paint packet');
  const view=new DataView(bytes.buffer||bytes,bytes.byteOffset||0,bytes.byteLength);
  const size=view.getUint32(4,true),n=view.getUint32(8,true);
  if(size>MAX_META||n>MAX_PAINT_PACKET_POINTS||bytes.byteLength!==HEADER+size+n*STRIDE)throw Error('Invalid paint packet length');
  const raw=new Uint8Array(view.buffer,view.byteOffset+HEADER,size);
  const meta=JSON.parse(new TextDecoder('utf-8',{fatal:true}).decode(raw));
  if(!validMeta(meta))throw Error('Invalid paint metadata');
  const points=new Float32Array(n*6);
  for(let i=0;i<n;i++){
    const o=HEADER+size+i*STRIDE,q=i*6;
    if(view.getUint8(o+15)!==0)throw Error('Unsupported paint flags');
    for(let k=0;k<3;k++){
      const v=view.getFloat32(o+k*4,true);if(!Number.isFinite(v))throw Error('Non-finite paint coordinate');
      points[q+k]=v;points[q+3+k]=view.getUint8(o+12+k);
    }
  }
  return {meta,points};
}
