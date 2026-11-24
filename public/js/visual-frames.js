import { MotionHistory } from './lidar-prep.js';

/** Camera observations have their own cadence; control/IMU ticks are not new images. */
export class VisualFrames {
  constructor() {
    this.reset();
  }
  reset() {
    this.time = 0;
    this.previous = null;
    this.lastSensorFrameTime = null;
    this.processMotion = new MotionHistory(1);
    this.sensorMotion = new MotionHistory(1);
    this.processAttitude = [];
    this.sensorAttitude = [];
    this.stats = { frames: 0, repeated: 0, missing: 0, stale: 0, outOfOrder: 0, reseeded: 0, intervalMs: 0 };
  }
  take(available, enabled, imu, dt, bias, metadata = null, attitude = null) {
    this.time += dt;
    const omega = (imu?.gyro?.z || 0) - bias;
    this.processMotion.push(this.time, omega, 0);
    if (Number.isFinite(imu?.t)) {
      if (this.sensorMotion.latest !== null && imu.t < this.sensorMotion.latest - 0.1) {
        this.sensorMotion.s.length = 0;
        this.sensorAttitude.length = 0;
        this.previous = null;
        this.lastSensorFrameTime = null;
      }
      this.sensorMotion.push(imu.t, omega, 0);
    }
    const remember = (history, t) => {
      if (!Number.isFinite(t) || (history.length && t <= history[history.length - 1].t)) return;
      history.push({ t, pitch: attitude?.pitch || 0, roll: attitude?.roll || 0 });
      while (history.length > 2 && t - history[0].t > 1) history.shift();
    };
    remember(this.processAttitude, this.time);
    remember(this.sensorAttitude, imu?.t);
    if (!enabled) {
      this.previous = null;
      return { fresh: false, reset: true };
    }
    if (!available) {
      this.stats.missing++;
      return { fresh: false };
    }
    const id = metadata?.id;
    if (id !== undefined && this.previous?.id === id) {
      this.stats.repeated++;
      return { fresh: false };
    }
    const age = Number.isFinite(metadata?.ageMs) ? metadata.ageMs : 0;
    if (age > 250 || age < -25) {
      this.stats.stale++;
      return { fresh: false };
    }
    const clock = metadata?.clock || 'processed';
    const time = Number.isFinite(metadata?.timeMs) ? metadata.timeMs / 1000 : this.time;
    // A different sequence ID does not make an earlier exposure new evidence.
    // Only the authoritative IMU clock restart above permits another sensor epoch.
    if (clock === 'sensor' && this.lastSensorFrameTime !== null && time <= this.lastSensorFrameTime) {
      this.stats.outOfOrder++;
      return { fresh: false };
    }
    const at = clock === 'sensor' ? time : this.time - Math.max(0, age) / 1000;
    const history = clock === 'sensor' ? this.sensorMotion : this.processMotion;
    const previous = this.previous;
    const interval = previous ? time - previous.time : 0;
    const covered =
      history.s.length && previous && previous.at >= history.s[0].t - 0.005 && at <= history.latest + 0.01;
    const reset = !previous || previous.clock !== clock || interval < 0.005 || interval > 0.25 || !covered;
    const yaw = reset ? 0 : history.relPose(at, previous.at).th;
    const attitudes = clock === 'sensor' ? this.sensorAttitude : this.processAttitude;
    let sample = attitudes[0] || { pitch: 0, roll: 0 };
    for (let i = 1; i < attitudes.length; i++) {
      const a = attitudes[i - 1],
        b = attitudes[i];
      if (b.t < at) {
        sample = b;
        continue;
      }
      const f = Math.max(0, Math.min(1, (at - a.t) / (b.t - a.t)));
      sample = { pitch: a.pitch + (b.pitch - a.pitch) * f, roll: a.roll + (b.roll - a.roll) * f };
      break;
    }
    const sampledAttitude = { pitch: sample.pitch, roll: sample.roll };
    this.previous = { id, clock, time, at, attitude: sampledAttitude };
    if (clock === 'sensor') this.lastSensorFrameTime = time;
    this.stats.frames++;
    this.stats.reseeded += Number(reset);
    this.stats.intervalMs = reset ? 0 : interval * 1000;
    return {
      fresh: true,
      reset,
      dt: reset ? 0 : interval,
      yaw,
      attitude: sampledAttitude,
      previousAttitude: reset ? null : previous.attitude,
    };
  }
}
