import { MotionHistory } from './lidar-prep.js';

/** Camera observations have their own cadence; control/IMU ticks are not new images. */
export class VisualFrames {
  constructor() {
    this.reset();
  }
  reset() {
    this.time = 0;
    this.previous = null;
    this.processMotion = new MotionHistory(1);
    this.sensorMotion = new MotionHistory(1);
    this.stats = { frames: 0, repeated: 0, missing: 0, stale: 0, reseeded: 0, intervalMs: 0 };
  }
  take(available, enabled, imu, dt, bias, metadata = null) {
    this.time += dt;
    const omega = (imu?.gyro?.z || 0) - bias;
    this.processMotion.push(this.time, omega, 0);
    if (Number.isFinite(imu?.t)) {
      if (this.sensorMotion.latest !== null && imu.t < this.sensorMotion.latest - 0.1) {
        this.sensorMotion.s.length = 0;
        this.previous = null;
      }
      this.sensorMotion.push(imu.t, omega, 0);
    }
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
    const at = clock === 'sensor' ? time : this.time - Math.max(0, age) / 1000;
    const history = clock === 'sensor' ? this.sensorMotion : this.processMotion;
    const previous = this.previous;
    const interval = previous ? time - previous.time : 0;
    const covered =
      history.s.length && previous && previous.at >= history.s[0].t - 0.005 && at <= history.latest + 0.01;
    const reset = !previous || previous.clock !== clock || interval < 0.005 || interval > 0.25 || !covered;
    const yaw = reset ? 0 : history.relPose(at, previous.at).th;
    this.previous = { id, clock, time, at };
    this.stats.frames++;
    this.stats.reseeded += Number(reset);
    this.stats.intervalMs = reset ? 0 : interval * 1000;
    return { fresh: true, reset, dt: reset ? 0 : interval, yaw };
  }
}
