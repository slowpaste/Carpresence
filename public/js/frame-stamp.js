/** CPV1 exposure stamp in a JPEG APP15 segment. Ordinary JPEG decoders ignore it.
 * The sensor clock matches the phone's IMU clock; clients need no wall-clock synchronization.
 * Missing/invalid stamps return null, preserving compatibility with recordings and old phones.
 */
export function readFrameStamp(bytes) {
  const b =
    bytes instanceof DataView ? bytes : new DataView(bytes.buffer || bytes, bytes.byteOffset || 0, bytes.byteLength);
  if (
    b.byteLength < 34 ||
    b.getUint16(0) !== 0xffd8 ||
    b.getUint16(2) !== 0xffef ||
    b.getUint16(4) !== 30 ||
    b.getUint32(6) !== 0x43505631
  )
    return null;
  const sensorMs = b.getFloat64(14, true),
    epochMs = b.getFloat64(22, true),
    flags = b.getUint8(30);
  if (!Number.isFinite(sensorMs) || sensorMs < 0 || !Number.isFinite(epochMs) || epochMs <= 0 || flags > 1) return null;
  return { seq: b.getUint32(10, true), sensorMs, epochMs, exposure: flags === 1 };
}

/** Test/simulator encoder; the phone writes the identical segment in FrameStamp.kt. */
export function stampJpeg(bytes, { seq, sensorMs, epochMs, exposure = true }) {
  const source = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
  if (source.length < 2 || source[0] !== 255 || source[1] !== 216) throw Error('Expected JPEG');
  const out = new Uint8Array(source.length + 32),
    v = new DataView(out.buffer);
  out.set(source.subarray(0, 2));
  v.setUint16(2, 0xffef);
  v.setUint16(4, 30);
  v.setUint32(6, 0x43505631);
  v.setUint32(10, seq, true);
  v.setFloat64(14, sensorMs, true);
  v.setFloat64(22, epochMs, true);
  v.setUint8(30, exposure ? 1 : 0);
  out.set(source.subarray(2), 34);
  if (!readFrameStamp(out)) throw Error('Invalid frame timestamp');
  return out;
}
