/**
 * Traversability memory: what the truck has driven over, and how that went.
 *
 * Something the sensors see where the truck (or the trailer) has already driven isn't
 * necessarily nothing: it can be a climbable bump, grass or a cable that bends, a floor echo.
 * But how the truck got over it says how much it should be feared next time. Every pass adds
 * evidence, weighted by how it went (PassScorer, a score from −1 to +1):
 *
 *  - effort: the speed reached against what the commands should give (learned ESC curve and
 *    response times): falling short means resistance; a stall counts against;
 *  - jolts the commands don't explain: the IMU's vertical and roll motion count in full
 *    (inputs hardly cause them); forward/back acceleration and pitch only after subtracting
 *    what the throttle changes predict, and less while the input itself is jerky (the
 *    response model is least sure then: a weight, not a blackout); a hard knock counts in full;
 *  - tilt: pitch / roll nearing the limits counts against even if it made it.
 *
 * Per 4 cm cell (TraverseMemory): a log-odds that the things seen there are traversable,
 * per direction of travel (a step can be climbable one way only) and the speed that worked.
 * Evidence only builds where something was seen around the pass: a cell that was empty when driven through says nothing about a thing
 * that turns up there later, so that thing gets no discount. It fades back to unknown over
 * hours, and lives as long as the map (it is in its frame).
 *
 * Getting over something at all is the evidence that it's traversable: a fall clears the map,
 * and this memory with it. How the passes went sets its difficulty instead.
 *
 * Assisted driving asks about the point that limits it: confidence c in [0, 1) eases the
 * slowdown towards the speed that worked there, lower the harder it was.
 */

import { SPEC } from './vehicle-spec.js';
import { speedForThrottle } from './navigation.js';
import { DEFAULT_TAUS } from './motion-model.js';
import { trailerBoxDistance } from './trailer.js';

export const TRAV = {
  cell: 0.04,          // m
  sectors: 4,          // directions of travel
  gain: 1.0,           // log-odds a full, perfect pass adds (×score×weight)
  loMax: 6,
  fadeS: 3 * 3600,     // evidence fades back to unknown over ~3 h
  seenTauS: 8,         // "seen around the pass": sightings within the last ~8 s
  // m/s², rad/s (per-tick peaks). On the truck (2026-12-05) the combined jolt was p50 0.18 /
  // p97 1.04 on flat floor, p75 0.88 climbing a lump, p50 1.46 tipping over: below 1.0 is free,
  // and jolt is a weak sign on its own (tilt separates climbing and tipping far better)
  jolt: { vert: 2.5, roll: 1.2, lon: 2.5, pitch: 1.0, free: 1.0, slope: 0.8, hard: 3.0 },
  shortFree: 0.2,      // speed shortfall below this is the speed curve's own scatter (flat p90 0.18)
  // On the truck: clean climbs over a lump peaked at 13-16° of tilt; the one that rolled over went
  // through 18-30° first
  tiltFreeRad: 17 * Math.PI / 180, tiltBadRad: 25 * Math.PI / 180,
  inputJerkRef: 4,     // 1/s of stick change: a full stick swing in 0.25 s halves the weight
};

const HL = SPEC.lengthM / 2, HW = SPEC.widthM / 2;
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

/**
 * IMU high-pass peaks between brain ticks (feed every sample; take() once per tick). Gravity and
 * slow tilts drop out; what's left is the short-term shake.
 */
export class ImuShake {
  constructor() { this.lp = null; this.peak = { vert: 0, roll: 0, pitch: 0, lon: 0 }; this._t = null; }
  push(s) {
    if (!s?.accel || !s?.gyro) return;
    const t = Number.isFinite(s.t) ? s.t : null;
    const dt = this._t !== null && t !== null ? clamp(t - this._t, 0.001, 0.1) : 0.01;
    this._t = t;
    const a = 1 - Math.exp(-dt / 0.25);   // 0.25 s low-pass = what isn't shake
    const v = { az: s.accel.z, ax: s.accel.x, gx: s.gyro.x, gy: s.gyro.y };
    if (!this.lp) this.lp = { ...v };
    for (const k in v) this.lp[k] += (v[k] - this.lp[k]) * a;
    const P = this.peak;
    P.vert = Math.max(P.vert, Math.abs(v.az - this.lp.az));
    P.roll = Math.max(P.roll, Math.abs(v.gx - this.lp.gx));
    P.pitch = Math.max(P.pitch, Math.abs(v.gy - this.lp.gy));
    P.lonRaw = (P.lonRaw ?? 0);
    // forward/back: keep the signed high-passed value with the largest magnitude
    const lon = v.ax - this.lp.ax;
    if (Math.abs(lon) > Math.abs(P.lonRaw)) P.lonRaw = lon;
  }
  take() { const p = this.peak; this.peak = { vert: 0, roll: 0, pitch: 0, lon: 0 }; return { vert: p.vert, roll: p.roll, pitch: p.pitch, lon: p.lonRaw ?? 0 }; }
}

/**
 * Scores the driving as it happens: per tick, { q (−1..1), w (0..1: how much to trust it),
 * parts } from what was commanded, what the truck did and what the IMU felt.
 */
export class PassScorer {
  constructor() { this.reset(); }
  reset() { this.vExp = 0; this.aExpLp = 0; this.aExpPrev = 0; this.jerkIn = 0; this.prevCmd = null; this.last = null; }

  /**
   * dt; cmd {steering, throttle} (−1..1) as output; v measured (signed); vCmd: the speed that
   * output should give (learned ESC curve), else from cmd.throttle; crawl; veh; taus (learned
   * responses); shake from ImuShake.take(); att {pitch, roll} (rad).
   */
  step({ dt, cmd, v, vCmd = null, crawl, veh, taus, shake, att }) {
    const T = taus || DEFAULT_TAUS;
    dt = clamp(dt, 0.005, 0.2);
    // What the commands should do: speed through the learned ESC curve and response times
    if (!Number.isFinite(vCmd)) vCmd = cmd && Math.abs(cmd.throttle) > 0.005 ? speedForThrottle(cmd.throttle, crawl, veh) : 0;
    const faster = Math.abs(vCmd) > Math.abs(this.vExp) && vCmd * this.vExp >= 0;
    const vPrev = this.vExp;
    this.vExp += (vCmd - this.vExp) * (1 - Math.exp(-dt / (faster ? T.up : T.down)));
    const aExp = (this.vExp - vPrev) / dt;
    // How jerky the input is (stick units per second, smoothed)
    if (this.prevCmd && cmd) {
      const d = (Math.abs(cmd.throttle - this.prevCmd.throttle) + Math.abs(cmd.steering - this.prevCmd.steering)) / dt;
      this.jerkIn += (d - this.jerkIn) * (1 - Math.exp(-dt / 0.3));
    }
    this.prevCmd = cmd ? { ...cmd } : null;
    // Its high-frequency part (what the IMU high-pass would also see from the input alone)
    this.aExpLp += (aExp - this.aExpLp) * (1 - Math.exp(-dt / 0.25));
    const aExpHf = aExp - this.aExpLp;
    this.aExpHf = aExpHf;
    const wIn = 1 / (1 + this.jerkIn / TRAV.inputJerkRef);

    // Effort: the speed reached against what was asked (once it has had time to respond)
    let short = 0;
    if (Math.abs(this.vExp) > 0.04 && Math.abs(vCmd) > 0.04) short = clamp(1 - (v * Math.sign(this.vExp)) / Math.abs(this.vExp), 0, 1);
    // Jolts the input doesn't explain
    const J = TRAV.jolt, sh = shake || { vert: 0, roll: 0, pitch: 0, lon: 0 };
    const lonRes = Math.abs(sh.lon - aExpHf);
    const terrain = Math.hypot(sh.vert / J.vert, sh.roll / J.roll);
    const inputy = Math.hypot(lonRes / J.lon, sh.pitch / J.pitch);
    const jolt = Math.hypot(terrain, wIn * inputy);
    const hard = sh.vert > J.hard || lonRes > 2 * J.hard;     // a knock: whatever the input
    // Tilt
    const tilt = Math.max(Math.abs(att?.pitch || 0), Math.abs(att?.roll || 0));
    const tiltPen = clamp((tilt - TRAV.tiltFreeRad) / (TRAV.tiltBadRad - TRAV.tiltFreeRad), 0, 1.5);

    const shortPen = 2 * Math.max(0, short - TRAV.shortFree) / (1 - TRAV.shortFree);   // a stall: −2
    const q = clamp(1 - shortPen * wIn - J.slope * Math.max(0, jolt - J.free) - 1.2 * tiltPen - (hard ? 1.5 : 0), -1, 1);
    // Trust: a jerky input makes the effort / forward-back readings less sure; a knock is sure
    const w = hard ? 1 : 0.4 + 0.6 * wIn;
    this.last = { q: +q.toFixed(2), w: +w.toFixed(2), short: +short.toFixed(2), jolt: +jolt.toFixed(2), tiltDeg: +(tilt * 180 / Math.PI).toFixed(1), wIn: +wIn.toFixed(2), hard };
    return this.last;
  }
}

export class TraverseMemory {
  constructor() { this.cells = new Map(); this._pruneAt = 0; this.dirty = false; }
  reset() { this.cells.clear(); this.dirty = true; }

  _key(ix, iy) { return ix * 100003 + iy; }
  _cell(x, y, make) {
    const ix = Math.floor(x / TRAV.cell), iy = Math.floor(y / TRAV.cell), k = this._key(ix, iy);
    let c = this.cells.get(k);
    if (!c && make) { c = { lo: new Array(TRAV.sectors).fill(0), diff: new Array(TRAV.sectors).fill(0), tLo: 0, seenR: 0, tSeen: -1e9, vPass: 0 }; this.cells.set(k, c); }
    return c;
  }
  _seen(c, nowS) { return { r: c.seenR * Math.exp(-(nowS - c.tSeen) / TRAV.seenTauS) }; }
  _fade(c, nowS) {
    if (c.tLo && nowS > c.tLo) { const f = Math.exp(-(nowS - c.tLo) / TRAV.fadeS); for (let i = 0; i < c.lo.length; i++) c.lo[i] *= f; }
    c.tLo = nowS;
  }

  /** Obstacle points seen now (world [[x, y]...]), one call per scan / reading. */
  observe(points, nowS) {
    const done = new Set();
    for (const p of points || []) {
      const c = this._cell(p[0], p[1], true);
      if (done.has(c)) continue;
      done.add(c);
      const s = this._seen(c, nowS);
      c.seenR = s.r + 0.35 * (1 - s.r);
      c.tSeen = nowS;
    }
    if (nowS > this._pruneAt) this._prune(nowS);
  }

  _sector(heading) { return ((Math.round(wrap(heading) / (2 * Math.PI / TRAV.sectors)) % TRAV.sectors) + TRAV.sectors) % TRAV.sectors; }

  /**
   * The truck (and trailer, at angle phi, if given) moved ds metres in direction dir (±1) at
   * pose, scoring {q, w}: every cell under the body takes evidence in proportion to ds (a full
   * pass over a cell adds gain·w), scaled by how much was seen there around the pass. Getting
   * over it at all is the evidence (a fall clears the map, and this memory with it); the score
   * says how hard it was: difficulty (1 − q) / 2, averaged over the passes by their weight.
   */
  pass(pose, dir, ds, score, nowS, { phi = null, speed = 0 } = {}) {
    if (!(ds > 0) || !score) return;
    const sector = this._sector(pose.theta + (dir < 0 ? Math.PI : 0));
    const c = Math.cos(pose.theta), s = Math.sin(pose.theta), h = TRAV.cell;
    const seenCells = new Set();
    const visit = (bx, by, len) => {
      const wx = pose.x + c * bx - s * by, wy = pose.y + s * bx + c * by;
      const cell = this._cell(wx, wy, false);
      if (!cell || seenCells.has(cell)) return; // nothing was ever seen there: nothing to vouch for
      seenCells.add(cell);
      const seen = this._seen(cell, nowS).r;
      if (seen < 0.03) return;
      this._fade(cell, nowS);
      const ev = TRAV.gain * score.w * (ds / len) * Math.min(1, 2 * seen);
      const lo = cell.lo[sector] + ev, a = ev / Math.max(1e-6, lo);   // running weighted mean
      cell.diff[sector] += ((1 - score.q) / 2 - cell.diff[sector]) * a;
      cell.lo[sector] = Math.min(TRAV.loMax, lo);
      cell.vPass = cell.vPass ? cell.vPass + (speed - cell.vPass) * Math.min(1, ev) : speed;
      this.dirty = true;
    };
    // Half-cell steps with both edges included, so no cell the outline touches is skipped
    const span = (a, b) => { const n = Math.max(1, Math.ceil((b - a) / (h / 2))); return Array.from({ length: n + 1 }, (_, i) => a + (b - a) * i / n); };
    for (const bx of span(-HL, HL)) for (const by of span(-HW, HW)) visit(bx, by, 2 * HL);
    if (phi !== null) {
      // The trailer: cells within ~0.3 m behind, inside its outline at this angle
      for (const bx of span(-HL - 0.3, -HL + 0.05)) for (const by of span(-0.14, 0.14)) {
        if (trailerBoxDistance(bx, by, phi) < 0) visit(bx, by, 0.16);
      }
    }
  }

  /**
   * Confidence that what is seen at world (x, y) now is traversable, travelling at `heading`:
   * c in [0, 1) (0 = unknown), how hard it was (diff 0..1) and the speed that worked. What
   * counts as "the same thing" is
   * where it's seen: the 2D lidar can't tell a cell's height, but something bigger or new
   * reaches cells that were empty during the passes, and those have nothing to vouch for them.
   */
  confidence(x, y, heading, nowS) {
    const cell = this._cell(x, y, false);
    if (!cell) return { c: 0, vPass: 0, diff: 0 };
    this._fade(cell, nowS);
    const S = TRAV.sectors, k = this._sector(heading);
    let best = 0, diff = 0;
    for (let i = 0; i < S; i++) {
      const d = Math.min((i - k + S) % S, (k - i + S) % S);
      const e = cell.lo[i] * (d === 0 ? 1 : d === 1 ? 0.5 : 0.25);   // other directions vouch less
      if (e > best) { best = e; diff = cell.diff[i]; }
    }
    return { c: Math.tanh(best / 2), vPass: cell.vPass, diff };
  }

  _prune(nowS) {
    this._pruneAt = nowS + 5;
    for (const [k, c] of this.cells) {
      if (nowS - c.tSeen > 30 && c.lo.every((v) => v < 0.05)) this.cells.delete(k);
    }
  }

  summary(nowS) {
    let known = 0, easy = 0, hard = 0;
    for (const c of this.cells.values()) {
      const i = c.lo.indexOf(Math.max(...c.lo));
      if (c.lo[i] < 0.3) continue;
      known++;
      if (c.diff[i] < 0.25) easy++;
      else if (c.diff[i] > 0.6) hard++;
    }
    return { cells: this.cells.size, known, easy, hard };
  }
}

/**
 * The query assisted driving uses: body-frame point (of `pose`) → {c, vPass}, cached per cell
 * for one tick.
 */
export function bodyQuery(mem, pose, dir, nowS) {
  if (!mem) return null;
  const c = Math.cos(pose.theta), s = Math.sin(pose.theta), heading = pose.theta + (dir < 0 ? Math.PI : 0);
  const cache = new Map();
  return (bx, by) => {
    const wx = pose.x + c * bx - s * by, wy = pose.y + s * bx + c * by;
    const k = Math.floor(wx / TRAV.cell) * 100003 + Math.floor(wy / TRAV.cell);
    let r = cache.get(k);
    if (!r) { r = mem.confidence(wx, wy, heading, nowS); cache.set(k, r); }
    return r;
  };
}
