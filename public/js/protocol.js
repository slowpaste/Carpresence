/**
 * Shared Binary BLE Protocol & Seeed Studio XIAO ESP32-C6 Emulator
 * Matches firmware/xiao_esp32c6_ble_rc/xiao_esp32c6_ble_rc.ino bit-for-bit.
 */

export const BLE_SERVICE_UUID = '4fafc201-1fb5-459e-8fcc-c5c9c331914b';
export const BLE_CONTROL_CHAR_UUID = 'beb5483e-36e1-4688-b7f5-ea07361b26a8';
export const BLE_TELEMETRY_CHAR_UUID = 'd8de624e-140f-4a22-8594-e2216b84a5f2';

export const PACKET_MAGIC_CONTROL = 0xA5;
export const PACKET_MAGIC_TELEMETRY = 0x5A;

export const PWM_NEUTRAL_US = 1500;
export const ESC_MIN_US = 1000;
export const ESC_MAX_US = 2000;
export const STEER_MIN_US = 1150;
export const STEER_MAX_US = 1850;
export const CRAWL_MAX_DELTA_US = 225;
export const SLEW_RATE_US_PER_TICK = 167; // firmware: away from neutral only, 0 to full in 60 ms
export const FAILSAFE_TIMEOUT_MS = 250;
export const REAR_REFLEX_STOP_MM = 65;
export const SIDE_REFLEX_STOP_MM = 50;
export const SIDE_REFLEX_STEER = 300;

export const ESP_STATE_NAMES = {
  0: 'ARMING',
  1: 'DISARMED',
  2: 'READY',
  3: 'FAILSAFE',
};

export function clamp(val, min, max) {
  return Math.max(min, Math.min(max, val));
}

export function computeCRC8(bytes, length = 7) {
  let crc = 0;
  for (let i = 0; i < length; i++) {
    crc ^= bytes[i] & 0xFF;
  }
  return crc & 0xFF;
}

/**
 * Encodes an 8-byte binary BLE control frame:
 *   [0]    0xA5 magic
 *   [1]    seq (0..255)
 *   [2..3] steering int16 LE (-1000..+1000)
 *   [4..5] throttle int16 LE (-1000..+1000)
 *   [6]    flags (bit0: armed, bit1: crawlMode, bit2: estop, bits3..7: trimSteps+16)
 *   [7]    crc8 XOR(bytes[0..6])
 *
 * @param {object} cmd
 * @param {number} [cmd.seq=0]
 * @param {number} [cmd.steering=0] Normalized -1..+1 OR integer -1000..+1000 if rawInt=true
 * @param {number} [cmd.throttle=0] Normalized -1..+1 OR integer -1000..+1000 if rawInt=true
 * @param {boolean} [cmd.armed=true]
 * @param {boolean} [cmd.crawlMode=true]
 * @param {boolean} [cmd.estop=false]
 * @param {number} [cmd.trim=0] Steering trim in microseconds (-80..+75, quantized to 5us steps)
 * @param {boolean} [cmd.rawInt=false]
 */
export function encodeControlPacket({
  seq = 0,
  steering = 0,
  throttle = 0,
  armed = true,
  crawlMode = true,
  estop = false,
  trim = 0,
  rawInt = false,
} = {}) {
  const buf = new Uint8Array(8);
  const view = new DataView(buf.buffer);

  const steerInt = clamp(
    Math.round(rawInt ? steering : steering * 1000),
    -1000,
    1000
  );
  const throtInt = clamp(
    Math.round(rawInt ? throttle : throttle * 1000),
    -1000,
    1000
  );

  const trimSteps = clamp(Math.round(trim / 5), -16, 15);
  const trimCode = (trimSteps + 16) & 0x1F;

  let flags = 0;
  if (armed) flags |= 0x01;
  if (crawlMode) flags |= 0x02;
  if (estop) flags |= 0x04;
  flags |= (trimCode << 3) & 0xF8;

  buf[0] = PACKET_MAGIC_CONTROL;
  buf[1] = seq & 0xFF;
  view.setInt16(2, steerInt, true);
  view.setInt16(4, throtInt, true);
  buf[6] = flags;
  buf[7] = computeCRC8(buf, 7);

  return buf;
}

export function decodeControlPacket(bytes) {
  if (!bytes || bytes.length !== 8) return null;
  const u8 = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
  if (u8[0] !== PACKET_MAGIC_CONTROL) return null;
  if (computeCRC8(u8, 7) !== u8[7]) return null;

  const view = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
  const steeringRaw = clamp(view.getInt16(2, true), -1000, 1000);
  const throttleRaw = clamp(view.getInt16(4, true), -1000, 1000);
  const flags = u8[6];
  const trimSteps = ((flags >> 3) & 0x1F) - 16;

  return {
    seq: u8[1],
    steeringRaw,
    throttleRaw,
    steering: steeringRaw / 1000,
    throttle: throttleRaw / 1000,
    armed: (flags & 0x01) !== 0,
    crawlMode: (flags & 0x02) !== 0,
    estop: (flags & 0x04) !== 0,
    trimUs: trimSteps * 5,
    crc: u8[7],
  };
}

export function decodeTelemetryPacket(bytes) {
  if (!bytes || (bytes.length !== 8 && (bytes.length < 11 || bytes.length > 20))) return null;
  const u8 = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
  if (u8[0] !== PACKET_MAGIC_TELEMETRY) return null;
  if (computeCRC8(u8, 7) !== u8[7]) return null;

  const view = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
  const stateCode = u8[1];
  return {
    stateCode,
    state: ESP_STATE_NAMES[stateCode] || 'UNKNOWN',
    escPwmUs: view.getUint16(2, true),
    servoPwmUs: view.getUint16(4, true),
    rxHz: u8[6],
    leftCm: u8.length >= 11 ? u8[8] : 255,
    rightCm: u8.length >= 11 ? u8[9] : 255,
    rearCm: u8.length >= 11 ? u8[10] : 255,
    frontCm: u8.length >= 12 ? u8[11] : 255,
    ...(u8.length >= 14 ? { failsafeTrips: u8[12], maxGapMs: u8[13] * 10 } : {}),
    ...(u8.length >= 18 ? { xiaoMs: view.getUint32(14, true) } : {}),
  };
}

export function formatPacketHex(bytes) {
  if (!bytes) return '--';
  return Array.from(bytes)
    .map((b) => b.toString(16).padStart(2, '0').toUpperCase())
    .join(' ');
}

export function mapThrottleToUs(throttleRaw, crawlMode) {
  const norm = clamp(throttleRaw, -1000, 1000) / 1000;
  if (crawlMode) {
    const shaped = 0.45 * norm + 0.55 * norm * norm * norm;
    return PWM_NEUTRAL_US + Math.round(shaped * CRAWL_MAX_DELTA_US);
  }
  return PWM_NEUTRAL_US + Math.round(norm * 500);
}

export function mapSteeringToUs(steeringRaw, trimUs = 0) {
  const norm = clamp(steeringRaw, -1000, 1000) / 1000;
  const span = (STEER_MAX_US - STEER_MIN_US) / 2;
  return clamp(
    PWM_NEUTRAL_US + Math.round(norm * span) + trimUs,
    STEER_MIN_US,
    STEER_MAX_US
  );
}

/**
 * Software twin of the XIAO ESP32-C6 BLE RC Receiver firmware.
 * Executes the exact boot arming delay, 250ms dead-man failsafe,
 * crawl exponential shaping, slew-rate limiting, and PWM clamping.
 */
export class ESP32C6Emulator {
  constructor({ bootArmDelayMs = 3000, failsafeTimeoutMs = FAILSAFE_TIMEOUT_MS } = {}) {
    this.bootArmDelayMs = bootArmDelayMs;
    this.failsafeTimeoutMs = failsafeTimeoutMs;
    this.reset();
  }

  reset(nowMs = performance.now()) {
    this.bootMs = nowMs;
    this.lastPacketMs = -Infinity;
    this.lastSeq = null;
    this.packetCount = 0;
    this.droppedPackets = 0;
    this.crcErrors = 0;
    this.bleConnected = true;

    this.targetSteeringRaw = 0;
    this.targetThrottleRaw = 0;
    this.flagArmed = false;
    this.flagCrawlMode = true;
    this.flagEstop = false;
    this.trimUs = 0;

    this.escPwmUs = PWM_NEUTRAL_US;
    this.servoPwmUs = PWM_NEUTRAL_US;
    this.state = 'ARMING';
    this.lastPacketHex = '--';
    this._tickAccumMs = 0;
    this._rxWindowTimestamps = [];
    this.rxHz = 0;
    // Perimeter ToF readings (mm) for the reflex stops; the simulator fills these in
    this.tofMm = { left: 4000, right: 4000, rear: 4000 };
    this.reflex = null;
  }

  skipArming(nowMs = performance.now()) {
    this.bootMs = nowMs - this.bootArmDelayMs - 10;
  }

  receivePacket(bytes, nowMs = performance.now()) {
    this.lastPacketHex = formatPacketHex(bytes);
    const decoded = decodeControlPacket(bytes);
    if (!decoded) {
      this.crcErrors++;
      return false;
    }

    if (this.lastSeq !== null) {
      const expected = (this.lastSeq + 1) & 0xFF;
      if (decoded.seq !== expected) {
        const diff = (decoded.seq - expected) & 0xFF;
        if (diff > 0 && diff < 64) {
          this.droppedPackets += diff;
        }
      }
    }

    this.lastSeq = decoded.seq;
    this.targetSteeringRaw = decoded.steeringRaw;
    this.targetThrottleRaw = decoded.throttleRaw;
    this.flagArmed = decoded.armed;
    this.flagCrawlMode = decoded.crawlMode;
    this.flagEstop = decoded.estop;
    this.trimUs = decoded.trimUs;
    this.lastPacketMs = nowMs;
    this.packetCount++;
    this._rxWindowTimestamps.push(nowMs);
    return true;
  }

  step(dtMs, nowMs = performance.now()) {
    // Update rolling 1-second RX Hz counter
    const cutoff = nowMs - 1000;
    while (this._rxWindowTimestamps.length && this._rxWindowTimestamps[0] < cutoff) {
      this._rxWindowTimestamps.shift();
    }
    this.rxHz = this._rxWindowTimestamps.length;

    const armElapsed = nowMs - this.bootMs;
    const armRemainingMs = Math.max(0, this.bootArmDelayMs - armElapsed);

    if (armRemainingMs > 0) {
      this.state = 'ARMING';
      this.escPwmUs = PWM_NEUTRAL_US;
      this.servoPwmUs = clamp(PWM_NEUTRAL_US + this.trimUs, STEER_MIN_US, STEER_MAX_US);
      return this.getSnapshot(armRemainingMs);
    }

    const linkTimeout =
      !this.bleConnected || (nowMs - this.lastPacketMs > this.failsafeTimeoutMs);

    if (linkTimeout || this.flagEstop) {
      // Firmware: throttle to neutral, steering held where it was
      this.state = 'FAILSAFE';
      this.escPwmUs = PWM_NEUTRAL_US;
      return this.getSnapshot(0);
    }

    if (!this.flagArmed) {
      this.state = 'DISARMED';
      this.escPwmUs = PWM_NEUTRAL_US;
      this.servoPwmUs = mapSteeringToUs(this.targetSteeringRaw, this.trimUs);
      return this.getSnapshot(0);
    }

    this.state = 'READY';
    this._tickAccumMs += dtMs;
    const ticks = Math.max(1, Math.round(this._tickAccumMs / 20));
    if (this._tickAccumMs >= 20) {
      this._tickAccumMs %= 20;
    }

    let desiredEscUs = clamp(
      mapThrottleToUs(this.targetThrottleRaw, this.flagCrawlMode),
      ESC_MIN_US,
      ESC_MAX_US
    );
    // Reflex stops (firmware: rear < 65 mm blocks reverse; side < 50 mm blocks forward while
    // steering toward it), cutting straight to neutral instead of through the slew limit
    const t = this.tofMm;
    const rearBlock = !this.trailerMode && t.rear < REAR_REFLEX_STOP_MM && desiredEscUs < PWM_NEUTRAL_US;   // off with the trailer ("mt1")
    const sideBlock = desiredEscUs > PWM_NEUTRAL_US
      && ((t.left < SIDE_REFLEX_STOP_MM && this.targetSteeringRaw < -SIDE_REFLEX_STEER)
        || (t.right < SIDE_REFLEX_STOP_MM && this.targetSteeringRaw > SIDE_REFLEX_STEER));
    this.reflex = rearBlock ? 'rear' : sideBlock ? (this.targetSteeringRaw > 0 ? 'right' : 'left') : null;
    if (rearBlock || sideBlock) {
      desiredEscUs = PWM_NEUTRAL_US;
      if ((rearBlock && this.escPwmUs < PWM_NEUTRAL_US) || (sideBlock && this.escPwmUs > PWM_NEUTRAL_US)) this.escPwmUs = PWM_NEUTRAL_US;
    }
    // As the firmware: easing off is immediate, crossing neutral stops at neutral first, only
    // pushing further from neutral is ramped
    const maxStep = SLEW_RATE_US_PER_TICK * ticks;
    const curOff = this.escPwmUs - PWM_NEUTRAL_US;
    const desOff = desiredEscUs - PWM_NEUTRAL_US;
    if (curOff !== 0 && desOff !== 0 && (curOff > 0) !== (desOff > 0)) this.escPwmUs = PWM_NEUTRAL_US;
    else if (Math.abs(desOff) <= Math.abs(curOff)) this.escPwmUs = desiredEscUs;
    else this.escPwmUs += Math.max(-maxStep, Math.min(maxStep, desiredEscUs - this.escPwmUs));

    this.servoPwmUs = mapSteeringToUs(this.targetSteeringRaw, this.trimUs);
    return this.getSnapshot(0);
  }

  getSnapshot(armRemainingMs = 0) {
    return {
      state: this.state,
      armRemainingMs,
      escPwmUs: this.escPwmUs,
      servoPwmUs: this.servoPwmUs,
      crawlMode: this.flagCrawlMode,
      armed: this.flagArmed,
      estop: this.flagEstop,
      trimUs: this.trimUs,
      rxHz: this.rxHz,
      packetCount: this.packetCount,
      droppedPackets: this.droppedPackets,
      crcErrors: this.crcErrors,
      lastPacketHex: this.lastPacketHex,
      reflex: this.reflex,
    };
  }
}
