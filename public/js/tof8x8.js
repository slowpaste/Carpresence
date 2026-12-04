/** 8x8 ToF depth frames, separate from the legacy single-distance front telemetry.
 * Packet T8 v1 (202 bytes): magic[2], version, seq, millis u32 LE, FoV centideg u16 LE,
 * 64 distances u16 LE, 64 ST target-status bytes. Zones are canonical image order:
 * row 0 = top, col 0 = left when looking out of the sensor (after optical reversal).
 */
export const BLE_TOF8_CHAR_UUID = 'c7d42a10-53a5-4b78-9a6b-0808a1b2c3d4';
export function validTofCalibration(cal) {
  return cal && [['yawDeg', -90, 90], ['pitchDeg', -90, 90], ['offsetMm', -35, 150], ['fovDeg', 20, 100]]
    .every(([key, lo, hi]) => Number.isFinite(cal[key]) && cal[key] >= lo && cal[key] <= hi) &&
    (cal.rollDeg === undefined || (Number.isFinite(cal.rollDeg) && Math.abs(cal.rollDeg) <= 20)); // optional: older saves have none
}
export function decodeTof8Packet(buffer) {
  const b =
    buffer instanceof DataView
      ? buffer
      : new DataView(buffer.buffer || buffer, buffer.byteOffset || 0, buffer.byteLength);
  if (b.byteLength !== 202 || b.getUint8(0) !== 0x54 || b.getUint8(1) !== 0x38 || b.getUint8(2) !== 1) return null;
  return {
    seq: b.getUint8(3),
    xiaoMs: b.getUint32(4, true),
    fovDeg: b.getUint16(8, true) / 100,
    distancesMm: Array.from({ length: 64 }, (_, i) => b.getUint16(10 + i * 2, true)),
    status: Array.from({ length: 64 }, (_, i) => b.getUint8(138 + i)),
  };
}

export function validTofZones(data) {
  if (
    !data ||
    !Array.isArray(data.distancesMm) ||
    data.distancesMm.length !== 64 ||
    !Array.isArray(data.status) ||
    data.status.length !== 64
  )
    return [];
  const zones = [];
  for (let i = 0; i < 64; i++) {
    const d = data.distancesMm[i];
    // Status 9 may be a merged target; omit it rather than paint across foreground edges.
    if (data.status[i] !== 5 || !Number.isFinite(d) || d < 60 || d > 2500) continue;
    zones.push({ row: i >> 3, col: i % 8, distM: d / 1000, hitType: 'tof8', status: 5 });
  }
  return zones;
}

/** Move the whole depth frame to the current IMU time, using the same planar history as lidar. */
export function prepareTof8(data, history) {
  const zones = validTofZones(data),
    latest = history?.latest;
  if (data?.t !== undefined) {
    if (!currentTof8Stamp(data.t, latest)) return [];
    const p = history.relPose(data.t, latest);
    zones.motion = { x: p.x, y: p.y, theta: p.th };
  }
  return zones;
}

export function currentTof8Stamp(t, sensorNow) {
  return Number.isFinite(t) && t >= 0 && Number.isFinite(sensorNow) && sensorNow >= 0 &&
    sensorNow - t <= .3 && sensorNow - t >= -.05;
}

/** One hardware depth observation may enter the live mapper once. Keep this gate
 * across map resets. Phone timestamps order modern frames; a bounded raw-ID window
 * also catches repeated hardware packets whose converted clock was recomputed.
 * Older browser bridges omit t but retain the T8 xiaoMs/seq identity. */
export class Tof8FrameGate {
  constructor() { this.lastT = null; this.ids = new Set(); }
  accept(data, sensorNow) {
    if (!data || !Array.isArray(data.distancesMm) || data.distancesMm.length !== 64 ||
      !Array.isArray(data.status) || data.status.length !== 64) return false;
    const stamped = data.t !== undefined;
    if (stamped) {
      if (!currentTof8Stamp(data.t, sensorNow) || (this.lastT !== null && data.t <= this.lastT)) return false;
    } else if (this.lastT !== null) return false;
    let key = null;
    if (data.xiaoMs !== undefined || data.seq !== undefined) {
      if (!Number.isInteger(data.xiaoMs) || data.xiaoMs < 0 || data.xiaoMs > 0xffffffff ||
        !Number.isInteger(data.seq) || data.seq < 0 || data.seq > 255) return false;
      key = `${data.xiaoMs}:${data.seq}`;
      if (this.ids.has(key)) return false;
    } else if (!stamped) return false;
    if (stamped) this.lastT = data.t;
    if (key !== null) {
      this.ids.add(key);
      while (this.ids.size > 64) this.ids.delete(this.ids.values().next().value);
    }
    return true;
  }
}
