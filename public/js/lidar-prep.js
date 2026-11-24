/**
 * D500 scan preparation before SLAM: the usual fixes for a cheap spinning 2D lidar.
 *
 *  - Weak returns (intensity under MIN_INTENSITY) are dropped: dark / shiny / glancing surfaces,
 *    the noisiest points.
 *  - Edge ghosts ("mixed pixels"): where a beam straddles a near object and the wall behind, the
 *    sensor reports a point in between. A point that sits between its two neighbours' ranges,
 *    far from both, while they differ a lot, is dropped.
 *  - Strays: a lone point with no neighbour near it.
 *  - Broken revolutions (a big angle gap, or far fewer points than usual) are flagged `partial`:
 *    still mapped, but not used to correct the pose.
 *  - Motion correction ("de-skew" + lag): every point is moved from where the truck was when it
 *    was measured to where it is now, using the gyro and speed history (MotionHistory). That
 *    removes both the smear across one revolution and the delay before the scan arrives.
 *
 * Rays are the simulator's / vslam's format: {relAngle, distM, hit, i?, tOff?}, relAngle about the
 * lidar's centre in the body frame (x forward, y left), tOff = when the point was measured, in s
 * relative to the reference time (≤ 0). Shared by brain.js (real truck), app.js and the benches.
 */

import { LAYOUT } from './vehicle-spec.js';
import { advanceMidpoint, MIDPOINT_OFFSET_M } from './vehicle-kinematics.js';

export const MIN_INTENSITY = 25;       // D500 intensity 0..255: below this a return is unreliable (tuned on a recorded run: tests/replay_run.py)
const GHOST_JUMP_M = 0.15;             // neighbours this far apart in range: an edge
const GHOST_MARGIN_M = 0.04;           // ... and the middle point this far from both: a ghost
const PARTIAL_GAP_RAD = (30 * Math.PI) / 180;
const LIDAR_X = LAYOUT.d500Centre[0];  // lidar centre ahead of the body origin (m)

/** Filters one revolution. Returns {rays, partial, stats}. */
export function filterScan(rays, { minIntensity = MIN_INTENSITY, typicalCount = 0, ghosts = true, strays = true } = {}) {
  const stats = { in: rays?.length || 0, weak: 0, ghost: 0, stray: 0, maxGapDeg: 0 };
  if (!rays?.length) return { rays: rays || [], partial: true, stats };
  // Weak returns go first (misses are kept: they carry free space)
  let pts = [];
  for (const r of rays) {
    if (r.hit && Number.isFinite(r.i) && r.i < minIntensity) { stats.weak++; continue; }
    pts.push(r);
  }
  pts.sort((a, b) => a.relAngle - b.relAngle);
  const n = pts.length;
  const hit = (k) => pts[(k + n) % n];
  const angGap = (a, b) => { let d = b.relAngle - a.relAngle; if (d < 0) d += 2 * Math.PI; return d; };
  // Typical step between neighbours, to tell a neighbour from a gap
  let step = (2 * Math.PI) / Math.max(1, n);
  if (n > 8) {
    const g = [];
    for (let k = 1; k < n; k++) g.push(pts[k].relAngle - pts[k - 1].relAngle);
    g.sort((a, b) => a - b);
    step = Math.max(1e-3, g[g.length >> 1]);
  }
  const drop = new Uint8Array(n);
  const xy = (r) => [r.distM * Math.cos(r.relAngle), r.distM * Math.sin(r.relAngle)];
  for (let k = 0; k < n; k++) {
    const p = pts[k];
    if (!p.hit) continue;
    const a = hit(k - 1), b = hit(k + 1);
    const nearA = a.hit && angGap(a, p) < step * 2.5, nearB = b.hit && angGap(p, b) < step * 2.5;
    const P = xy(p), A = xy(a), B = xy(b);
    // Ghost: between its neighbours' ranges, far from both, at an edge, and off the line between
    // them (on an angled wall the middle point is between too, but on the line)
    if (ghosts && nearA && nearB && Math.abs(a.distM - b.distM) > GHOST_JUMP_M) {
      const lo = Math.min(a.distM, b.distM), hi = Math.max(a.distM, b.distM);
      if (p.distM > lo + GHOST_MARGIN_M && p.distM < hi - GHOST_MARGIN_M) {
        const ex = B[0] - A[0], ey = B[1] - A[1], el = Math.hypot(ex, ey);
        const off = el > 1e-6 ? Math.abs((P[0] - A[0]) * ey - (P[1] - A[1]) * ex) / el : 1;
        // |sin| between the A→B line and the beam: near 0, the "surface" runs along the beam,
        // which is what an edge with a ghost between looks like (and grazing returns are junk anyway)
        const pl = Math.hypot(P[0], P[1]);
        const along = el > 1e-6 && pl > 1e-6 ? Math.abs(ex * P[1] - ey * P[0]) / (el * pl) : 0;
        if (off > Math.max(0.03, 0.012 * p.distM) || along < 0.26) { drop[k] = 1; stats.ghost++; continue; }
      }
    }
    // Stray: both neighbours far from it in space (allowing for the beam spacing at that range)
    const tol = Math.max(0.06, 3 * step * p.distM);
    const closeA = nearA && Math.hypot(A[0] - P[0], A[1] - P[1]) < tol, closeB = nearB && Math.hypot(B[0] - P[0], B[1] - P[1]) < tol;
    if (strays && !closeA && !closeB && nearA && nearB) { drop[k] = 1; stats.stray++; }
  }
  const out = [];
  for (let k = 0; k < n; k++) if (!drop[k]) out.push(pts[k]);
  // Broken revolution (lost batches): a big gap, or far fewer points than usual, in the turn as it
  // arrived (gaps the filters leave, e.g. along a dark surface, are not lost data)
  // (rays.maxGapRad: from everything the D500 sent, no-return points included, so open space and
  // out-of-range directions don't count as gaps)
  let maxGap = rays.maxGapRad;
  if (!Number.isFinite(maxGap)) {
    const all = rays.map((r) => r.relAngle).sort((x, y) => x - y);
    maxGap = all.length > 1 ? all[0] + 2 * Math.PI - all[all.length - 1] : 2 * Math.PI;
    for (let k = 1; k < all.length; k++) maxGap = Math.max(maxGap, all[k] - all[k - 1]);
  }
  stats.maxGapDeg = +((maxGap * 180) / Math.PI).toFixed(1);
  const partial = maxGap > PARTIAL_GAP_RAD || (typicalCount > 0 && stats.in < typicalCount * 0.6);
  stats.out = out.length;
  return { rays: out, partial, stats };
}

/**
 * Gyro (yaw rate) and speed samples in time, to answer "how did the truck move between t1 and t2":
 * yaw from the integrated gyro, distance from the speed, along the heading at each moment.
 */
export class MotionHistory {
  constructor(keepS = 2, referenceOffsetM = MIDPOINT_OFFSET_M) { this.keepS = keepS; this.referenceOffsetM=referenceOffsetM; this.s = []; }

  push(t, omega, v) {
    const s = this.s;
    if (s.length && t <= s[s.length - 1].t) return;
    s.push({ t, w: omega || 0, v: v || 0 });
    while (s.length > 2 && t - s[0].t > this.keepS) s.shift();
  }

  get latest() { return this.s.length ? this.s[this.s.length - 1].t : null; }

  /** Rate (w, v) at time t: the sample at or before it (or the first / last). */
  _at(t) {
    const s = this.s;
    if (!s.length) return { w: 0, v: 0 };
    if (t <= s[0].t) return s[0];
    for (let k = s.length - 1; k >= 0; k--) if (s[k].t <= t) return s[k];
    return s[0];
  }

  /**
   * The body pose at time `t` expressed in the body frame at time `tRef` (both on the history's
   * clock): {x, y, th}. Integrated in small steps; before the history starts the first rates are used.
   */
  relPose(t, tRef) {
    if (!this.s.length || t === tRef) return { x: 0, y: 0, th: 0 };
    // Walk from tRef back (or forward) to t, accumulating the inverse motion
    const dir = t < tRef ? -1 : 1;
    const span = Math.abs(t - tRef);
    const N = Math.max(1, Math.ceil(span / 0.005));
    const h = span / N;
    let x = 0, y = 0, th = 0, tt = tRef;
    const next=[0,0,0];
    for (let k = 0; k < N; k++) {
      const r = this._at(tt + (dir * h) / 2);
      const dth = r.w * h * dir, ds = r.v * h * dir;
      advanceMidpoint(x,y,th,ds,dth,this.referenceOffsetM,next);
      [x,y,th]=next;
      tt += dir * h;
    }
    return { x, y, th };
  }
}

/**
 * Moves every ray's end point from the body frame when it was measured (`tScan + ray.tOff`) to the
 * body frame at `tRef`, and back into lidar-centred {relAngle, distM}. Misses keep their length
 * (they are free space along the corrected direction). `tOff` missing = measured at tScan.
 */
export function deskewScan(rays, history, tScan, tRef) {
  if (!history?.s.length || !rays?.length) return rays;
  const cache = new Map();
  const poseAt = (t) => {
    const key = Math.round(t * 400); // 2.5 ms buckets
    let p = cache.get(key);
    if (!p) { p = history.relPose(key / 400, tRef); cache.set(key, p); }
    return p;
  };
  const out = new Array(rays.length);
  for (let k = 0; k < rays.length; k++) {
    const r = rays[k];
    const p = poseAt(tScan + (r.tOff || 0));
    // Lidar-centred → body frame at measurement → body frame at tRef → lidar-centred
    const bx = LIDAR_X + r.distM * Math.cos(r.relAngle), by = r.distM * Math.sin(r.relAngle);
    const c = Math.cos(p.th), s = Math.sin(p.th);
    const ex = bx * c - by * s + p.x, ey = bx * s + by * c + p.y;
    // As a ray from the lidar now (the free space it crossed is approximated from here)
    const dx = ex - LIDAR_X, dy = ey;
    out[k] = { ...r, relAngle: Math.atan2(dy, dx), distM: Math.hypot(dx, dy), tOff: 0 };
  }
  return out;
}

/** Per-point times for a revolution of `n` points in measurement order over `durS`, ending at 0. */
export function sweepOffsets(n, durS) {
  const o = new Float64Array(n);
  for (let k = 0; k < n; k++) o[k] = -durS * (1 - (k + 1) / n);
  return o;
}

/**
 * The whole preparation for one revolution: filter, then move every point to the body frame at
 * `tRef` (s, the motion history's clock). `tScan` = when its last point was measured; without one
 * (older phone app) the scan is taken as measured at tRef and only the sweep is corrected.
 * Legacy callers may fall back when clocks disagree. Live ingestion validates supplied
 * stamps with currentLidarStamp before calling this function; it must not take that fallback.
 */
export function prepareD500(rays, history, { tScan = null, tRef = null, typicalCount = 0, deskew = true, filter = {} } = {}) {
  const f = filterScan(rays, { typicalCount, ...filter });
  if (!deskew || !history?.s.length) return f;
  const ref = tRef ?? history.latest;
  let ts = Number.isFinite(tScan) ? tScan : ref;
  const lag = ref - ts;
  if (!(lag > -0.05 && lag < 0.6)) ts = ref;
  f.stats.lagMs = Math.round((ref - ts) * 1000);
  f.rays = deskewScan(f.rays, history, ts, ref);
  return f;
}

/** A supplied scan stamp is on the phone IMU clock. Missing stamps are legacy;
 * invalid/expired supplied stamps must never be silently replaced with arrival time. */
export function currentLidarStamp(t, sensorNow) {
  return Number.isFinite(t) && t>=0 && Number.isFinite(sensorNow) && sensorNow>=0 && sensorNow-t > -.05 && sensorNow-t < .6;
}

/** Live ingestion only; retain across map reset so old observations cannot re-enter.
 * Stamped producers can restart sequence numbers: time, not seq, orders those scans.
 * Legacy seq-only producers use a bounded replay window. Unidentified legacy frames
 * necessarily retain arrival-time semantics; identical geometry is not a frame ID. */
export class LidarFrameGate {
  constructor() { this.lastT=null; this.legacySeq=new Set(); }
  accept(msg, sensorNow) {
    if(msg.t !== undefined) {
      if(!currentLidarStamp(msg.t,sensorNow) || (this.lastT!==null && msg.t<=this.lastT)) return false;
      this.lastT=msg.t;
      return true;
    }
    // Once this producer supplies a clock, losing the field cannot bypass its gate.
    if(this.lastT!==null) return false;
    if(msg.seq !== undefined && msg.seq !== null) {
      if(!Number.isSafeInteger(msg.seq) || this.legacySeq.has(msg.seq)) return false;
      this.legacySeq.add(msg.seq);
      while(this.legacySeq.size>64)this.legacySeq.delete(this.legacySeq.values().next().value);
    }
    return true;
  }
}
