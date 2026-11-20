/**
 * Learned ESC-pulse → ground-speed curve (no wheel encoder on the SCX30).
 *
 * Starts from the physics line (speed ∝ duty, vehicle-spec no-load speed) and learns the real
 * ESC + motor response from the lidar: while the ESC pulse is held steady, the distance the
 * scan matcher says the truck moved, divided by the time, is a speed sample for that pulse.
 * Samples go into 20 µs bins per direction, so the curve captures the ESC's dead band off
 * neutral, the non-linear crawl region and load sag at the top, which one scale factor cannot.
 *
 * Unlearned bins follow the physics line times the scale learned from the bins that do have
 * data, so a few samples already help everywhere. The curve is kept monotonic for inversion
 * (deltaForSpeed) and serialised to JSON so the brain can keep it across restarts.
 */

import { DERIVED } from './vehicle-spec.js';

const BIN_US = 20;
const NBINS = 25;            // 20 .. 500 µs off neutral, per direction
const W_CAP = 40;            // keeps adapting (battery sag) after it has converged
const SETTLE_S = 0.45;       // pulse must be steady this long before sampling (motor + ESC lag)
const STEADY_US = 8;         // "steady" = within ±8 µs of the window's pulse
const MIN_WINDOW_S = 0.35;

const physics = (a) => (a < 15 ? 0 : (a / 500) * DERIVED.noLoadSpeedMs);

export class SpeedCurve {
  constructor() { this.reset(); }

  reset() {
    this.bins = { f: new Array(NBINS).fill(null).map(() => ({ v: 0, w: 0 })), r: new Array(NBINS).fill(null).map(() => ({ v: 0, w: 0 })) };
    this.samples = 0;
    this._win = null;
    this._lastFix = null;
    this._dirty = false;
    this._cache = null;
  }

  /** Scale of the learned bins vs. physics (weighted), per direction; 1 with no data. */
  _scale(side) {
    let num = 0;
    let den = 0;
    this.bins[side].forEach((b, i) => {
      const a = (i + 1) * BIN_US;
      if (b.w <= 0 || a < 80) return; // the dead-band region says nothing about the slope
      const p = physics(a);
      num += b.w * b.v * p;
      den += b.w * p * p;
    });
    return den > 0 ? Math.max(0.5, Math.min(1.6, num / den)) : 1;
  }

  /** Per-direction table of [µs off neutral, m/s] points, monotonic, cached until new data. */
  _table(side) {
    if (!this._cache) this._cache = {};
    if (this._cache[side]) return this._cache[side];
    const R = this._scale(side);
    const pts = [[0, 0]];
    let vmax = 0;
    this.bins[side].forEach((b, i) => {
      const a = (i + 1) * BIN_US;
      const c = Math.min(1, b.w / 4);
      let v = c * b.v + (1 - c) * R * physics(a);
      v = Math.max(v, vmax); // monotonic
      vmax = v;
      pts.push([a, v]);
    });
    this._cache[side] = pts;
    return pts;
  }

  /** Expected steady speed (m/s, signed) at an ESC pulse. */
  speed(escUs) {
    const d = escUs - 1500;
    const a = Math.abs(d);
    const t = this._table(d >= 0 ? 'f' : 'r');
    if (a >= t[t.length - 1][0]) return Math.sign(d) * t[t.length - 1][1];
    const i = Math.floor(a / BIN_US);
    const [a0, v0] = t[i];
    const [a1, v1] = t[i + 1];
    return Math.sign(d) * (v0 + ((v1 - v0) * (a - a0)) / (a1 - a0));
  }

  /** Pulse offset (µs, ≥ 0) that gives |v| m/s in direction `dir` (+1 / −1); 500 if out of reach. */
  deltaForSpeed(v, dir = 1) {
    const t = this._table(dir >= 0 ? 'f' : 'r');
    const target = Math.abs(v);
    if (target <= 0) return 0;
    for (let i = 1; i < t.length; i++) {
      if (t[i][1] >= target) {
        const [a0, v0] = t[i - 1];
        const [a1, v1] = t[i];
        return v1 > v0 ? a0 + ((a1 - a0) * (target - v0)) / (v1 - v0) : a1;
      }
    }
    return 500;
  }

  /** Smallest pulse offset that moves the truck (the ESC dead band), per direction. */
  breakaway(dir = 1) { return this.deltaForSpeed(0.01, dir); }

  _add(escUs, v) {
    const d = escUs - 1500;
    const a = Math.abs(d);
    if (a < BIN_US * 0.5 || a > 500) return;
    // Opposite-sign motion (e.g. rolling back on a slope) isn't the ESC's steady response
    if (v * d < -0.005) return;
    const side = d >= 0 ? 'f' : 'r';
    // Linear split between the two neighbouring bin centres
    const x = a / BIN_US - 1;
    const i0 = Math.max(0, Math.min(NBINS - 1, Math.floor(x)));
    const i1 = Math.min(NBINS - 1, i0 + 1);
    const f = Math.max(0, Math.min(1, x - i0));
    for (const [i, wt] of [[i0, 1 - f], [i1, f]]) {
      if (wt < 0.05) continue;
      const b = this.bins[side][i];
      b.w = Math.min(W_CAP, b.w + wt);
      b.v += (wt / b.w) * (Math.abs(v) - b.v);
    }
    this.samples++;
    this._dirty = true;
    this._cache = null;
  }

  /**
   * Feed once per tick: dt (s), the ESC pulse actually being output (µs, from the ESP32's
   * telemetry) and the scan-match fixes since the last call ([{t, x, y, theta, good}], from
   * vslam.drainScanFixes()). Returns true when a new sample was learned.
   */
  update(dt, escUs, fixes) {
    const now = (this._t = (this._t || 0) + dt);
    let w = this._win;
    if (!w || Math.abs(escUs - w.us) > STEADY_US) {
      w = this._win = { us: escUs, since: now, dist: 0, time: 0, sum: 0, n: 0 };
      this._lastFix = null;
    }
    let learned = false;
    for (const f of fixes || []) {
      const last = this._lastFix;
      this._lastFix = f.good ? f : null;
      if (!f.good || !last) continue;
      if (now - w.since < SETTLE_S) continue; // still accelerating to the new pulse
      const dtF = f.t - last.t;
      if (!(dtF > 0 && dtF < 0.5)) continue;
      const hx = Math.cos(last.theta);
      const hy = Math.sin(last.theta);
      w.dist += (f.x - last.x) * hx + (f.y - last.y) * hy; // signed, along the heading
      w.time += dtF;
      w.sum += escUs; w.n++;
      if (w.time >= MIN_WINDOW_S) {
        this._add(w.sum / w.n, w.dist / w.time);
        w.dist = 0; w.time = 0; w.sum = 0; w.n = 0;
        learned = true;
      }
    }
    return learned;
  }

  /** Learned bins as plain data (for localStorage and the cockpit). */
  toJSON() {
    const pack = (arr) => arr.map((b) => [+b.v.toFixed(4), +b.w.toFixed(2)]);
    return { v: 1, binUs: BIN_US, f: pack(this.bins.f), r: pack(this.bins.r), samples: this.samples };
  }

  static fromJSON(obj) {
    const c = new SpeedCurve();
    if (obj && obj.v === 1 && obj.binUs === BIN_US) {
      for (const side of ['f', 'r']) {
        (obj[side] || []).slice(0, NBINS).forEach(([v, w], i) => { c.bins[side][i] = { v: +v || 0, w: +w || 0 }; });
      }
      c.samples = obj.samples || 0;
    }
    return c;
  }

  /** Compact summary for status displays. */
  summary() {
    const learnedBins = (side) => this.bins[side].filter((b) => b.w >= 2).length;
    return {
      samples: this.samples,
      fwdBins: learnedBins('f'), revBins: learnedBins('r'),
      fwdScale: +this._scale('f').toFixed(3), revScale: +this._scale('r').toFixed(3),
      fwdBreakawayUs: Math.round(this.breakaway(1)), revBreakawayUs: Math.round(this.breakaway(-1)),
      fwdTopMs: +this.speed(2000).toFixed(3), revTopMs: +(-this.speed(1000)).toFixed(3),
    };
  }

  /** True once since the last call if anything new was learned (for throttled saving). */
  takeDirty() { const d = this._dirty; this._dirty = false; return d; }
}
