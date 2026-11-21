/**
 * Learned driving model: what the truck really does with a steering pulse, and how quickly it
 * responds. Learned by the brain while driving (lidar scan matching + the phone's gyro), kept
 * across restarts, and used by motion planning, assisted driving, autonomy and the cockpit's
 * lag prediction. The ESC pulse → speed curve is learned separately (speed-curve.js).
 *
 *  - Steering → curvature, per 25 µs of servo pulse, each side separately (servos and linkages
 *    are rarely symmetric, and the centre bin captures any drift). A sample is the heading change
 *    over the distance driven (both from scan matching) while the pulse is held steady, so it is
 *    independent of speed. Unlearned bins follow the bicycle model scaled by what the learned
 *    bins on that side say, the same scheme as the speed curve.
 *  - Speed response time, separately for speeding up and slowing down (the ESC brakes differently
 *    from how it accelerates): after each throttle step, the first-order response that best fits
 *    the distance the lidar says the truck covered.
 *  - Steering response time: after each steering step while moving, the first-order lag that best
 *    fits the gyro's turn rate.
 *
 * Times are the brain's processed time (vslam._clockS), the same clock as the scan fixes.
 */

import { SPEC } from './vehicle-spec.js';

const SPAN_US = 350;                 // servo pulse range each side of 1500 (protocol STEER_MIN/MAX)
const BIN_US = 25;
const NB = (2 * SPAN_US) / BIN_US + 1; // 29 bins, centre one at 1500 µs
const MID = (NB - 1) / 2;
const W_CAP = 40;                    // keeps adapting (tyre wear, servo saver) after converging
const STEER_STEADY_US = 6;
const STEER_SETTLE_S = 0.25;         // servo travel + tyre scrub after a change
const SAMPLE_MIN_S = 0.4;
const SAMPLE_MIN_M = 0.08;
const MIN_SPEED = 0.08;              // m/s; slower and the scan matcher's noise dominates
const MAX_K = 15;                    // 1/m; anything tighter is a bad fix or the truck hit something

// The prior: bicycle model (same constants as navigation.js DEFAULT_VEHICLE)
const MAX_STEER_RAD = 0.56;
const STEER_SIGN = -1;               // +pulse turns right (clockwise)
const physicsK = (off) => Math.tan(STEER_SIGN * (off / SPAN_US) * MAX_STEER_RAD) / SPEC.wheelbaseM;

export const DEFAULT_TAUS = { up: 0.18, down: 0.18, steer: 0.08 };
const SPEED_TAUS = [0.04, 0.06, 0.08, 0.1, 0.13, 0.16, 0.2, 0.25, 0.3, 0.4, 0.5, 0.65, 0.8];
const STEER_TAUS = [0.02, 0.03, 0.04, 0.05, 0.065, 0.08, 0.1, 0.13, 0.16, 0.2, 0.25, 0.3, 0.4];
const DEAD_TIMES = [0, 0.02, 0.04, 0.06, 0.08]; // s: ESC / servo dead time tried in the fits
const EPISODE_N_CAP = 12;            // response times: running mean over about the last dozen steps

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

/** Least squares for r ≈ a·X + b·Y over rows [X, Y, r]: {a, b, res}, or null if degenerate. */
function ls2(rows) {
  let xx = 0; let xy = 0; let yy = 0; let xr = 0; let yr = 0;
  for (const [X, Y, r] of rows) { xx += X * X; xy += X * Y; yy += Y * Y; xr += X * r; yr += Y * r; }
  const det = xx * yy - xy * xy;
  if (!(Math.abs(det) > 1e-12 * Math.max(1, xx * yy))) return null;
  const a = (xr * yy - yr * xy) / det;
  const b = (yr * xx - xr * xy) / det;
  let res = 0;
  for (const [X, Y, r] of rows) res += (r - a * X - b * Y) ** 2;
  return { a, b, res };
}

export class MotionModel {
  constructor() { this.reset(); }

  reset() {
    this.bins = new Array(NB).fill(null).map(() => ({ k: 0, w: 0 }));
    this.samples = 0;
    this.tau = { ...DEFAULT_TAUS };
    this.n = { up: 0, down: 0, steer: 0 };
    this._cache = null;
    this._dirty = false;
    this._sw = null;       // steering sample window
    this._fixes = [];      // recent good fixes [{t, x, y, theta}], ~1.5 s
    this._esc = null;      // {us, since}
    this._servo = null;    // {us, since}
    this._speedEp = null;
    this._steerEp = null;
  }

  /* ------------------------------ steering → curvature ------------------------------ */

  _scale(side) {
    let num = 0;
    let den = 0;
    this.bins.forEach((b, i) => {
      const off = (i - MID) * BIN_US;
      if (b.w <= 0 || Math.abs(off) < 75 || Math.sign(off) !== side) return; // centre says nothing about the gain
      const p = physicsK(off);
      num += b.w * b.k * p;
      den += b.w * p * p;
    });
    return den > 0 ? Math.max(0.4, Math.min(2, num / den)) : 1;
  }

  /** Curvature per bin, learned where there is data, monotonic (more pulse = more right turn). */
  _table() {
    if (this._cache) return this._cache;
    const sL = this._scale(-1);
    const sR = this._scale(1);
    const t = this.bins.map((b, i) => {
      const off = (i - MID) * BIN_US;
      const c = Math.min(1, b.w / 4);
      return c * b.k + (1 - c) * physicsK(off) * (off < 0 ? sL : sR);
    });
    for (let i = MID + 1; i < NB; i++) t[i] = Math.min(t[i], t[i - 1]);
    for (let i = MID - 1; i >= 0; i--) t[i] = Math.max(t[i], t[i + 1]);
    this._cache = t;
    return t;
  }

  /** Path curvature (1/m, CCW +) at a servo pulse (µs). */
  curvature(servoUs) {
    const t = this._table();
    const x = Math.max(0, Math.min(NB - 1, (servoUs - 1500) / BIN_US + MID));
    const i = Math.min(NB - 2, Math.floor(x));
    return t[i] + (t[i + 1] - t[i]) * (x - i);
  }

  /** Servo pulse (µs) that gives curvature k; the end stop if out of reach. */
  usForCurvature(k) {
    const t = this._table();
    if (k >= t[0]) return 1500 - SPAN_US;
    if (k <= t[NB - 1]) return 1500 + SPAN_US;
    for (let i = 0; i < NB - 1; i++) {
      if (k <= t[i] && k >= t[i + 1]) {
        const f = t[i] === t[i + 1] ? 0.5 : (t[i] - k) / (t[i] - t[i + 1]);
        return 1500 + (i + f - MID) * BIN_US;
      }
    }
    return 1500;
  }

  _addSteer(us, k) {
    const x = Math.max(0, Math.min(NB - 1, (us - 1500) / BIN_US + MID));
    const i0 = Math.min(NB - 2, Math.floor(x));
    const f = x - i0;
    for (const [i, wt] of [[i0, 1 - f], [i0 + 1, f]]) {
      if (wt < 0.05) continue;
      const b = this.bins[i];
      b.w = Math.min(W_CAP, b.w + wt);
      b.k += (wt / b.w) * (k - b.k);
    }
    this.samples++;
    this._cache = null;
    this._dirty = true;
  }

  /* ------------------------------------ learning ------------------------------------ */

  /** Speed along the heading over the last ~0.3 s of fixes (m/s, signed), or null. */
  _recentSpeed(t) {
    const F = this._fixes;
    if (F.length < 2 || t - F[F.length - 1].t > 0.3) return null;
    const b = F[F.length - 1];
    let a = F[0];
    for (let i = F.length - 2; i >= 0; i--) { a = F[i]; if (b.t - a.t >= 0.3) break; }
    if (b.t - a.t < 0.12) return null;
    return ((b.x - a.x) * Math.cos(a.theta) + (b.y - a.y) * Math.sin(a.theta)) / (b.t - a.t);
  }

  /**
   * Feed once per brain tick, after vslam.processFrame. t: vslam._clockS; servoUs / escUs: the
   * pulses the ESP32 reports it outputs (null when its telemetry is stale: nothing is learned);
   * gyroZ: yaw rate (rad/s, CCW +); fixes: vslam.drainScanFixes() of this tick.
   * Returns true when anything new was learned.
   */
  update(t, servoUs, escUs, gyroZ, fixes) {
    let learned = false;
    for (const f of fixes || []) {
      if (!f.good) { this._fixes.length = 0; this._sw = null; this._speedEp = null; continue; }
      this._fixes.push({ t: f.t, x: f.x, y: f.y, theta: f.theta });
    }
    while (this._fixes.length > 2 && t - this._fixes[0].t > 1.5) this._fixes.shift();
    if (!Number.isFinite(servoUs) || !Number.isFinite(escUs)) { this._sw = null; this._speedEp = null; this._steerEp = null; return false; }
    const v = this._recentSpeed(t);

    // Steady-pulse bookkeeping (and the steps that start response episodes)
    const prevServo = this._servo;
    if (!prevServo || Math.abs(servoUs - prevServo.us) > STEER_STEADY_US) {
      if (prevServo && Math.abs(servoUs - prevServo.us) > 60 && t - prevServo.since > 0.3 && v !== null && Math.abs(v) > 0.15) {
        this._steerEp = { t0: t, k0: this.curvature(prevServo.us), k1: this.curvature(servoUs), us: servoUs, esc: escUs, pts: [] };
      } else if (this._steerEp && Math.abs(servoUs - this._steerEp.us) > STEER_STEADY_US) this._steerEp = null;
      this._servo = { us: servoUs, since: t };
    }
    const prevEsc = this._esc;
    if (!prevEsc || Math.abs(escUs - prevEsc.us) > 15) {
      // A throttle change ends the running episode (what it has so far may still be enough)
      if (this._speedEp) { learned = this._finishSpeed() || learned; this._speedEp = null; }
      if (prevEsc && Math.abs(escUs - prevEsc.us) > 40 && t - prevEsc.since > 0.3 && v !== null) {
        this._speedEp = { t0: t, v0: v, us: escUs, pts: [] };
      }
      this._esc = { us: escUs, since: t };
    }

    // 1. Curvature at a steady servo pulse: heading change / distance, between consecutive fixes
    let w = this._sw;
    if (!w || w.us !== this._servo.us) w = this._sw = { us: this._servo.us, yaw: 0, dist: 0, time: 0 };
    if (t - this._servo.since >= STEER_SETTLE_S) {
      for (const f of fixes || []) {
        if (!f.good) continue;
        const F = this._fixes;
        const i = F.findIndex((p) => p.t === f.t);
        if (i < 1) continue;
        const a = F[i - 1];
        const dtF = f.t - a.t;
        if (!(dtF > 0 && dtF < 0.5) || a.t < this._servo.since + STEER_SETTLE_S) continue;
        w.dist += (f.x - a.x) * Math.cos(a.theta) + (f.y - a.y) * Math.sin(a.theta);
        w.yaw += wrap(f.theta - a.theta);
        w.time += dtF;
      }
      if (w.time >= SAMPLE_MIN_S) {
        const speed = Math.abs(w.dist) / w.time;
        if (Math.abs(w.dist) >= SAMPLE_MIN_M && speed >= MIN_SPEED) {
          const k = w.yaw / w.dist;
          if (Math.abs(k) < MAX_K) { this._addSteer(this._servo.us, k); learned = true; }
        }
        w.yaw = 0; w.dist = 0; w.time = 0;
      }
    }

    // 2. Speed response episode: distance covered after a throttle step
    const se = this._speedEp;
    if (se) {
      for (const f of fixes || []) if (f.good && f.t > se.t0) se.pts.push(f);
      if (t - se.t0 >= 1.2) { learned = this._finishSpeed() || learned; this._speedEp = null; }
    }

    // 3. Steering response episode: yaw rate after a steering step
    if (this._steerEp && Math.abs(escUs - this._steerEp.esc) > 40) this._steerEp = null; // speed changed under it
    const st = this._steerEp;
    if (st && Number.isFinite(gyroZ)) {
      st.pts.push([t - st.t0, gyroZ]);
      if (t - st.t0 >= 0.6) { learned = this._finishSteer() || learned; this._steerEp = null; }
    }
    return learned;
  }

  _blendTau(key, tau) {
    const n = Math.min(EPISODE_N_CAP, ++this.n[key]);
    this.tau[key] += (tau - this.tau[key]) / n;
    this._dirty = true;
    return true;
  }

  /**
   * First-order speed response after a throttle step, with a possible dead time d: for each
   * candidate (τ, d) the distance curve is linear in the speed at the step and the steady speed it
   * heads for, so both are solved for exactly (least squares) and the best fit wins. Solving for
   * the starting speed too means a step seen late (telemetry lag) or one that came before the
   * previous one settled still times correctly. Its effective lag, τ + d, is what is kept.
   */
  _finishSpeed() {
    const se = this._speedEp;
    if (!se || se.pts.length < 5) return false;
    // Distance along the path (each step projected on its own heading: right through turns too)
    let sAcc = 0;
    const obs = se.pts.map((p, i) => {
      if (i > 0) { const q = se.pts[i - 1]; sAcc += (p.x - q.x) * Math.cos(q.theta) + (p.y - q.y) * Math.sin(q.theta); }
      return [p.t - se.t0, sAcc];
    });
    const ta = obs[0][0];
    if (obs[obs.length - 1][0] - ta < 0.5) return false;
    let best = null;
    for (const d of DEAD_TIMES) {
      for (const tau of SPEED_TAUS) {
        // Distance from the step: v0·min(t, d) + vss·u − (vss − v0)·τ(1 − e^(−u/τ)), u = max(0, t − d)
        const S = (tt) => {
          const u = Math.max(0, tt - d);
          const g = tau * (1 - Math.exp(-u / tau));
          return [u - g, Math.min(tt, d) + g]; // coefficients of vss, v0
        };
        const [Aa, Ba] = S(ta);
        const fit = ls2(obs.map(([tt, sv]) => { const [A, B] = S(tt); return [A - Aa, B - Ba, sv]; }));
        if (fit && (!best || fit.res < best.res)) best = { tau: tau + d, vss: fit.a, v0: fit.b, res: fit.res };
      }
    }
    if (!best || Math.abs(best.vss - best.v0) < 0.08) return false; // too small a change to time
    if (best.vss * best.v0 < 0 && Math.abs(best.v0) > 0.05) return false; // a reversal: brake + reverse logic, not first-order
    return this._blendTau(Math.abs(best.vss) > Math.abs(best.v0) ? 'up' : 'down', best.tau);
  }

  /** Steering lag: turn rate after a steering step, r(t) = P + Q·e^(−(t − d)/τ), P and Q solved for exactly. */
  _finishSteer() {
    const st = this._steerEp;
    if (!st || st.pts.length < 8) return false;
    let best = null;
    for (const d of DEAD_TIMES) {
      for (const tau of STEER_TAUS) {
        const fit = ls2(st.pts.map(([tt, r]) => [1, Math.min(1, Math.exp(-(tt - d) / tau)), r]));
        if (fit && (!best || fit.res < best.res)) best = { tau: tau + d, P: fit.a, Q: fit.b, res: fit.res };
      }
    }
    if (!best || Math.abs(best.Q) < 0.3) return false; // turn-rate change too small to time
    // The steady turn rate must head the way the new pulse steers (else it was something else, e.g. a bump)
    if (Math.abs(st.k1 - st.k0) > 0.5 && Math.sign(best.Q) !== Math.sign(st.k0 - st.k1) * Math.sign(best.P / (st.k1 || 1e-9) || 1)) return false;
    return this._blendTau('steer', best.tau);
  }

  /* ---------------------------------- persistence ----------------------------------- */

  toJSON() {
    return {
      v: 1, binUs: BIN_US, spanUs: SPAN_US,
      k: this.bins.map((b) => [+b.k.toFixed(4), +b.w.toFixed(2)]),
      tau: { up: +this.tau.up.toFixed(3), down: +this.tau.down.toFixed(3), steer: +this.tau.steer.toFixed(3) },
      n: { ...this.n }, samples: this.samples,
    };
  }

  static fromJSON(obj) {
    const m = new MotionModel();
    if (obj && obj.v === 1 && obj.binUs === BIN_US && obj.spanUs === SPAN_US) {
      (obj.k || []).slice(0, NB).forEach(([k, w], i) => { m.bins[i] = { k: +k || 0, w: +w || 0 }; });
      for (const key of ['up', 'down', 'steer']) {
        if (Number.isFinite(obj.tau?.[key])) m.tau[key] = obj.tau[key];
        if (Number.isFinite(obj.n?.[key])) m.n[key] = obj.n[key];
      }
      m.samples = obj.samples || 0;
    }
    return m;
  }

  /** Response times, the defaults until a few steps have been timed. */
  taus() {
    const pick = (key) => (this.n[key] >= 3 ? this.tau[key] : DEFAULT_TAUS[key]);
    return { up: pick('up'), down: pick('down'), steer: pick('steer') };
  }

  summary() {
    const r = (k) => (Math.abs(k) > 1e-3 ? +(1 / Math.abs(k)).toFixed(3) : null);
    const centre = this.curvature(1500);
    const T = this.taus();
    return {
      samples: this.samples,
      bins: this.bins.filter((b) => b.w >= 2).length, binsTotal: NB,
      leftRadiusM: r(this.curvature(1500 - SPAN_US)), rightRadiusM: r(this.curvature(1500 + SPAN_US)),
      centreDriftRadiusM: Math.abs(centre) > 0.05 ? r(centre) : null, centreDriftDir: centre > 0.05 ? 'left' : centre < -0.05 ? 'right' : null,
      tauUpMs: Math.round(T.up * 1000), tauDownMs: Math.round(T.down * 1000), steerTauMs: Math.round(T.steer * 1000),
      steps: { ...this.n },
    };
  }

  takeDirty() { const d = this._dirty; this._dirty = false; return d; }
}
