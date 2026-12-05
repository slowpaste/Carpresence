/**
 * The small trailer behind the truck: where it is, and how to back it up.
 *
 *  - TrailerTracker finds a thin pole on the trailer in each raw D500 turn and turns it into the
 *    hitch angle φ, learns the pole's angle with the trailer straight (driving forward straight
 *    pulls it straight), and says which lidar points are the pole or the trailer, so mapping,
 *    people tracking and the driving aids don't treat them as obstacles.
 *  - Kinematics of a truck with an off-axle hitch: steadyCurvature / steadyAngle relate a steady
 *    turn to the angle the trailer settles at, and reverseCurvature is the controller that keeps
 *    the trailer at a wanted angle while reversing (open loop it folds up: jackknifes).
 *  - Footprint helpers for the planner (circles) and the driving aids (a box).
 *
 * Frames: body x forward, y left, origin on the ground under the wheelbase midpoint
 * (vehicle-spec.js). φ = truck heading − trailer heading: + when the trailer's tail has swung to
 * the truck's left (and the steady turn that holds it there is to the left, curvature +).
 * Curvatures are the rear axle's (bicycle model, as navigation.js).
 *
 * Measured on the bench (2026-11-25, trailertof.html): hitch 53–62 mm behind the lidar (the
 * hitch has a few mm of play), pole 120 mm from the hitch, ±0.4° per lidar turn. The rear ToF
 * can't give the angle (it sees the drawbar and cables), but reads past ~90 mm from about ±35°.
 */

import { SPEC, LAYOUT } from './vehicle-spec.js';

const DEG = Math.PI / 180;
const LIDAR_X = LAYOUT.d500Centre[0];
const REAR_AXLE_X = -SPEC.wheelbaseM / 2;
const BODY_REAR_X = -SPEC.lengthM / 2 + 0.010;

export const TRAILER = {
  hitchX: LIDAR_X - 0.062,   // m, body frame [measured: circle fit of the pole's positions]
  // hitch → trailer axle [measured: the pole is ~115 mm back along the trailer (120 mm from the
  // hitch, 35 mm to one side), the wheels ~30 mm ahead of it]
  axleM: 0.085,
  // How the trailer actually swings, as an ideal trailer's axle distance behind the pole: its
  // axle is solid (both tyres turn together), so in any turn one scrubs and that resists swinging.
  // TrailerResponse estimates it from driving, but the brain doesn't apply it: lagged angle
  // readings bias it long (19-27 cm on the truck vs ≤ 11 cm shown by a fold). Null = axleM.
  effL: null,
  wheelR: 0.020,             // m, the trailer's wheels (axle ~20 mm off the floor)
  poleAt: { back: 0.115, side: -0.035 },   // drawing only: the angle comes from the pole's track
  // The trailer's outline, along its axis behind the hitch and to each side [width est. from
  // photos, ~93 mm over the wheels; length measured: the lidar sees its back end 15-19 cm behind
  // the hitch (assist stopping for it, 250 sightings), where photos suggested 14]
  box: { from: 0.03, to: 0.19, halfWidth: 0.048 },
  // Three circles covering the box, for the planner's clearance field
  circles: [{ d: 0.058, r: 0.056 }, { d: 0.105, r: 0.056 }, { d: 0.15, r: 0.056 }],
  // Set from how tight the truck really turns (setTurnLimit: the learned full lock, motion-model.js)
  turnLimit: 0,              // 1/m, the truck's tightest turn
  maxRefRad: 0,              // widest angle assisted reversing / the planner will ask for
  jackknifeRad: 0,           // past this, reversing can't bring it back: pull forward
  gain: 10,                  // 1/m: angle error halves every ~7 cm backed
  gainI: 60,                 // 1/m²: integral action (ReverseHold): 10° short for 10 cm adds ~1/m of steering
  reverseSpeed: 0.12,        // m/s cap while reversing with the trailer
  tofJackknifeM: 0.09,       // rear ToF past this: the trailer has swung out of its beam
  freshS: 0.4,               // an angle older than this doesn't steer anything
  pole: {
    minFromHitch: 0.05, maxFromHitch: 0.24,
    maxWidth: 0.03,          // near face only (edge returns mixed with what's behind read deeper)
    trackM: 0.035,           // how far it may move between turns (10 Hz) and still be the same pole
    radiusTolM: 0.02,        // reacquiring: this close to the learned distance from the hitch
    holdRad: 4 * Math.PI / 180, // standing still, sightings this far apart are the same angle
    swingPerM: 12,           // rad of trailer swing per metre driven, at most (short trailer, full lock)
    rejectTurns: 10,         // a jump seen steadily this many turns (1 s) is taken as real
  },
};

export const HITCH_BEHIND_AXLE = REAR_AXLE_X - TRAILER.hitchX; // m (≈ 0.04)

/**
 * The trailer as a solid body, for the simulator (sim-physics.js, sim-world.js). Frame: origin at
 * the hitch pin, x toward the truck, z up; parts behind the hitch are at −x.
 *   Load: a Sharge Flow 3 power bank (10 000 mAh; 80 × 50 × 35.8 mm, ~220 g [retail listings]),
 *   lying flat on the bed, centred over the axle [est.]. Bed and wheels: ~45 g [est.]. No springs.
 */
export const TRAILER_BODY = {
  hitchZ: 0.028,                                         // hitch pin above the floor [est.]
  bed: { x0: -TRAILER.box.to, x1: -TRAILER.box.from, hw: TRAILER.box.halfWidth, z0: -0.006, z1: 0, massKg: 0.033 },
  battery: { x0: -0.125, x1: -0.045, hw: 0.025, z0: 0, z1: 0.0358, massKg: 0.220 },
  pole: { x: -TRAILER.poleAt.back, y: TRAILER.poleAt.side, r: 0.004, z1: 0.135 },
  wheel: { x: -TRAILER.axleM, y: TRAILER.box.halfWidth + 0.010, z: TRAILER.wheelR - 0.028, r: TRAILER.wheelR, hw: 0.006, massKg: 0.006 },
};

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

/**
 * The trailer's limits from the tightest turn the truck really makes (1/m; it scrubs: on the real
 * truck ~3.2–3.8/m against 6.3/m from the steering geometry). Reversing at full lock only holds
 * the trailer at the steady angle for that turn: past it, it can only fold (jackknifeRad, the
 * warning). Assist asks for up to 2° inside it (maxRefRad): with the steering's lag (servo, link,
 * 10 Hz angle) that still holds, and centring the stick still straightens it in reverse; 1.5°
 * inside folded 2 runs in 8 (tests/trailer_test.cjs closed loop).
 */
const ASK_MARGIN_RAD = 2 * DEG;
export function setTurnLimit(kMax, T = TRAILER) {
  if (!(kMax > 0.5)) return false;
  kMax = Math.min(kMax, Math.tan(SPEC.maxSteerRad) / SPEC.wheelbaseM);
  if (Math.abs(kMax - T.turnLimit) < 0.02) return false;
  T.turnLimit = kMax;
  T.jackknifeRad = Math.max(10 * DEG, steadyAngle(kMax, T));
  T.maxRefRad = T.jackknifeRad - ASK_MARGIN_RAD;
  return true;
}

/** Re-derives the angle limits after the trailer's response (effL) changes. */
export function refreshLimits(T = TRAILER) {
  const k = T.turnLimit;
  T.turnLimit = -1;
  return setTurnLimit(k, T);
}

/**
 * Learns the trailer's effective length (T.effL) from driving: over each few cm of travel,
 *   Δφ/Δs − k = (h·k·cosφ − sinφ) / L
 * (the kinematics, either direction), one-parameter least squares with slow forgetting. Only
 * stretches that say something count (turning, or the trailer angled), and a direction change or
 * a missing angle starts the stretch again.
 */
export class TrailerResponse {
  constructor({ windowM = 0.03, minSamples = 25, keep = 0.995, lo = 0.06, hi = 0.5 } = {}) {
    Object.assign(this, { windowM, minSamples, keep, lo, hi });
    this.sxx = 0; this.sxy = 0; this.n = 0; this.L = null;
    this._w = null;
  }
  toJSON() { return this.L === null ? {} : { effL: this.L, effN: this.n }; }
  load(j) { if (Number.isFinite(j?.effL) && j.effL >= this.lo && j.effL <= this.hi) { this.L = j.effL; this.n = Math.min(j.effN || this.minSamples, 200); this.sxx = 0; this.sxy = 0; } }
  /** phi: current angle (rad) or null; ds: travel since last call (signed); k: truck curvature. Returns true when L changed noticeably. */
  step(phi, ds, k) {
    if (phi === null || !Number.isFinite(phi) || !Number.isFinite(k) || Math.abs(k) > 8) { this._w = null; return false; }
    if (!this._w || (ds !== 0 && this._w.s !== 0 && Math.sign(ds) !== Math.sign(this._w.s))) this._w = { phi0: phi, s: 0, ks: 0, ps: 0 };
    const w = this._w;
    w.s += ds; w.ks += k * Math.abs(ds); w.ps += phi * Math.abs(ds);
    if (Math.abs(w.s) < this.windowM) return false;
    const a = Math.abs(w.s), kAvg = w.ks / a, pAvg = w.ps / a;
    const y = (phi - w.phi0) / w.s - kAvg, x = HITCH_BEHIND_AXLE * kAvg * Math.cos(pAvg) - Math.sin(pAvg);
    this._w = { phi0: phi, s: 0, ks: 0, ps: 0 };
    if (Math.abs(x) < 0.06) return false;          // straight and straight-on: nothing to learn
    this.sxx = this.sxx * this.keep + x * x; this.sxy = this.sxy * this.keep + x * y; this.n++;
    if (this.n < this.minSamples || !(this.sxy > 0)) return false;
    const L = Math.max(this.lo, Math.min(this.hi, this.sxx / this.sxy));
    const changed = this.L === null || Math.abs(L - this.L) / this.L > 0.05;
    this.L = L;
    return changed;
  }
}

/** The truck's tightest turn (1/m) from a learned motion model's summary (the weaker side). */
export function turnLimitFromMotion(summary) {
  const r = Math.max(summary?.leftRadiusM || 0, summary?.rightRadiusM || 0);
  return r > 0 ? 1 / r : 0;
}

// Until the truck has learned its own: as measured on it (2026-11, ~0.31 m radius on the wider side)
setTurnLimit(3.2);

/* ------------------------------------------------------------------------------------------ */
/* Kinematics                                                                                  */
/* ------------------------------------------------------------------------------------------ */

/**
 * Rate of change of φ per metre the rear axle travels (signed: + forward) at rear-axle curvature k:
 *   dφ/ds = k·(1 + h·cosφ / L) − sinφ / L
 * Forward this pulls φ toward the steady angle; reversing it pushes away from it.
 */
export function phiRate(phi, k, T = TRAILER) {
  const L = T.effL ?? T.axleM, h = HITCH_BEHIND_AXLE;
  return k * (1 + (h * Math.cos(phi)) / L) - Math.sin(phi) / L;
}

/** The truck curvature of a steady turn with the trailer at φ (both turning together). */
export function steadyCurvature(phi, T = TRAILER) {
  return Math.sin(phi) / ((T.effL ?? T.axleM) + HITCH_BEHIND_AXLE * Math.cos(phi));
}

/** Inverse of steadyCurvature, within ±80°. */
export function steadyAngle(k, T = TRAILER) {
  let lo = -80 * DEG, hi = 80 * DEG;
  for (let i = 0; i < 40; i++) {
    const mid = (lo + hi) / 2;
    if (steadyCurvature(mid, T) < k) lo = mid; else hi = mid;
  }
  return (lo + hi) / 2;
}

/** Tightest truck curvature reversing will ask for (the steady turn at maxRefRad). */
export const maxReverseCurvature = (T = TRAILER) => steadyCurvature(T.maxRefRad, T);

/**
 * Reversing: the truck curvature that brings the trailer to phiRef, with the angle error
 * shrinking as e^(−gain·distance backed). From dφ/ds above with ds < 0.
 */
export function reverseCurvature(phi, phiRef, T = TRAILER) {
  const L = T.effL ?? T.axleM, h = HITCH_BEHIND_AXLE;
  return (Math.sin(phi) / L + T.gain * (phi - phiRef)) / (1 + (h * Math.cos(phi)) / L);
}

/**
 * What reversing should steer for a requested rig curvature (the stick's, or the path's): the
 * trailer is held at the angle whose steady turn has that curvature, so the stick means the same
 * with or without a trailer (right: the back goes right).
 */
export function reverseSteerCurvature(phi, kRequest, T = TRAILER) {
  const kMax = maxReverseCurvature(T);
  return reverseCurvature(phi, steadyAngle(clamp(kRequest, -kMax, kMax), T), T);
}

/**
 * reverseSteerCurvature plus integral action on the angle error, per metre reversed. The model
 * alone isn't enough on the real trailer: its solid axle scrubs, so it holds an angle where the
 * kinematics say it swings out (on the truck: 11° held for 50 cm with the wheels near straight,
 * while asked for 21°). Whatever the error the model leaves, the correction builds until the
 * trailer gets there. reset() whenever reversing stops or the angle is lost.
 */
export class ReverseHold {
  constructor(T = TRAILER) { this.T = T; this.reset(); }
  reset() { this.i = 0; this._w = null; this._stalled = false; }
  /** phi: trailer angle; kRequest: the curve asked for; ds: metres reversed since the last call. */
  step(phi, kRequest, ds) {
    const T = this.T, kMax = maxReverseCurvature(T);
    const ref = steadyAngle(clamp(kRequest, -kMax, kMax), T);
    const err = phi - ref, step = Math.min(0.05, Math.abs(ds));
    // Stuck? Over each 2 cm reversed: the steering asks the angle to close at ~gain·error per metre;
    // under a third of that (a scrubbing trailer that won't swing) and the integral builds. On a
    // trailer that follows the model it never does, so it can't carry it over the edge.
    if (!this._w) this._w = { s: 0, phi0: phi, err0: err };
    this._w.s += step;
    if (this._w.s >= 0.02) {
      const want = -T.gain * this._w.err0 * this._w.s, got = phi - this._w.phi0;
      this._stalled = Math.abs(this._w.err0) > 1.5 * DEG && got * Math.sign(want) < Math.abs(want) / 3;
      this._w = { s: 0, phi0: phi, err0: err };
    }
    const iMax = (T.turnLimit || 3.2) / T.gainI;     // never more than full lock's worth
    if (err * this.i < 0) this.i += err * step * 4;  // there or past it: unwind quickly
    else if (this._stalled) this.i += err * step;
    this.i = clamp(this.i, -iMax, iMax);
    return reverseCurvature(phi, ref, T) + T.gainI * this.i;
  }
}

/**
 * φ after the rear axle travels `travel` m (signed) at curvature k. Forward: the kinematics.
 * Reversing: as the controller holds it, settling toward the steady angle of k (rate `gain`).
 */
export function propagatePhi(phi, k, travel, T = TRAILER) {
  const n = Math.max(1, Math.ceil(Math.abs(travel) / 0.01));
  const ds = travel / n;
  if (travel >= 0) {
    for (let i = 0; i < n; i++) phi += phiRate(phi, k, T) * ds;
    return phi;
  }
  const kMax = maxReverseCurvature(T);
  const ref = steadyAngle(clamp(k, -kMax, kMax), T);
  return ref + (phi - ref) * Math.exp(-T.gain * Math.abs(travel));
}

/* ------------------------------------------------------------------------------------------ */
/* Footprint                                                                                   */
/* ------------------------------------------------------------------------------------------ */

/** Signed distance from a body-frame point to the trailer's box at angle φ (negative inside). */
export function trailerBoxDistance(x, y, phi, T = TRAILER) {
  const qx = x - T.hitchX, qy = y;
  const c = Math.cos(phi), s = Math.sin(phi);
  const behind = -(qx * c - qy * s);   // along the trailer, behind the hitch
  const side = qx * s + qy * c;        // to the trailer's left
  const mid = (T.box.from + T.box.to) / 2, half = (T.box.to - T.box.from) / 2;
  const dx = Math.abs(behind - mid) - half;
  const dy = Math.abs(side) - T.box.halfWidth;
  if (dx <= 0 && dy <= 0) return Math.max(dx, dy);
  return Math.hypot(Math.max(dx, 0), Math.max(dy, 0));
}

/** World-frame centres and radii of the trailer's circles for a body pose (x, y, θ) and φ. */
export function trailerCircles(x, y, theta, phi, T = TRAILER, out = []) {
  const hx = x + T.hitchX * Math.cos(theta), hy = y + T.hitchX * Math.sin(theta);
  const psi = theta - phi;
  T.circles.forEach((c, i) => {
    out[i] = out[i] || { x: 0, y: 0, r: 0 };
    out[i].x = hx - c.d * Math.cos(psi);
    out[i].y = hy - c.d * Math.sin(psi);
    out[i].r = c.r;
  });
  out.length = T.circles.length;
  return out;
}

/* ------------------------------------------------------------------------------------------ */
/* The pole                                                                                    */
/* ------------------------------------------------------------------------------------------ */

/**
 * Hitch angle from a pole on the trailer, seen by the D500.
 * Persisted: `zero` (the pole's bearing round the hitch with the trailer straight) and `radius`
 * (its distance from the hitch); see toJSON / fromJSON.
 */
export class TrailerTracker {
  constructor(T = TRAILER) {
    this.T = T;
    this.zero = null;      // rad
    this.radius = null;    // m
    this.pole = null;      // { x, y, t } body frame, last seen
    this.bearing = null;   // rad, raw pole bearing round the hitch
    this.phi = null;       // rad
    this.t = -Infinity;    // s, when phi was measured
    this.misses = 0;
    this._straight = { dist: 0, samples: [] };
    this.dirty = false;
    this._travel = null;   // m driven since the last accepted sighting (null: not told, no rate check)
    this._rejects = 0;
    this.debug = null;     // last turn: candidates (angle°, mm from hitch, points) and what was done
  }

  /** Distance the truck drove (any direction) since the last call. With it, the angle may only
   * change as fast as driving can swing the trailer; a bigger jump is a misread (another part of
   * the trailer, something behind) and is held off. */
  addTravel(ds) { this._travel = (this._travel ?? 0) + Math.abs(ds || 0); }

  toJSON() { return { zero: this.zero, radius: this.radius }; }
  static fromJSON(j, T = TRAILER) {
    const tr = new TrailerTracker(T);
    if (Number.isFinite(j?.zero)) tr.zero = j.zero;
    if (Number.isFinite(j?.radius)) tr.radius = j.radius;
    return tr;
  }

  /** Is there a current angle (seen within freshS, zero known)? */
  fresh(nowS) { return this.phi !== null && this.zero !== null && nowS - this.t <= this.T.freshS; }

  /**
   * One raw lidar turn: rays {relAngle, distM} about the lidar (before lidar-prep's filters, which
   * can drop a thin pole's few points as strays). Returns the set of ray indices to leave out of
   * mapping and obstacles: the pole, and anything inside the trailer's outline.
   */
  update(rays, nowS) {
    const T = this.T, P = T.pole;
    const cand = [];
    const pts = new Array(rays.length);
    for (let i = 0; i < rays.length; i++) {
      const r = rays[i];
      if (r.hit === false || !(r.distM > 0)) continue;
      const x = LIDAR_X + r.distM * Math.cos(r.relAngle), y = r.distM * Math.sin(r.relAngle);
      pts[i] = [x, y];
      if (x > BODY_REAR_X - 0.005) continue;
      const fromHitch = Math.hypot(x - T.hitchX, y);
      if (fromHitch < P.minFromHitch || fromHitch > P.maxFromHitch) continue;
      // Angle about the lidar measured from straight back: no ±180° seam through a pole behind
      cand.push({ i, x, y, r: r.distM, a: Math.atan2(-y, -(x - LIDAR_X)) });
    }
    cand.sort((p, q) => p.a - q.a);
    const clusters = [];
    for (const p of cand) {
      const c = clusters[clusters.length - 1], q = c && c[c.length - 1];
      // A glossy pole's centre can saturate and return nothing: join by distance, not by angle
      if (q && Math.hypot(p.x - q.x, p.y - q.y) < 0.02) c.push(p); else clusters.push([p]);
    }
    const poles = [];
    for (const all of clusters) {
      const near = Math.min(...all.map((p) => p.r));
      const core = all.filter((p) => p.r < near + 0.015);
      const a = core[0], b = core[core.length - 1];
      if (Math.hypot(a.x - b.x, a.y - b.y) > P.maxWidth || core.length > 30) continue;
      let x = core.reduce((s, p) => s + p.x, 0) / core.length, y = core.reduce((s, p) => s + p.y, 0) / core.length;
      // The lidar sees the near face: move back along the ray by about the pole's radius (half its
      // visible width), so its centre's bearing round the hitch doesn't depend on the view angle
      const w = Math.hypot(a.x - b.x, a.y - b.y) / 2, rx = x - LIDAR_X, ry = y, rn = Math.hypot(rx, ry);
      x += (rx / rn) * w; y += (ry / rn) * w;
      poles.push({ x, y, idx: all.map((p) => p.i), fromHitch: Math.hypot(x - T.hitchX, y), n: core.length });
    }
    // Same pole as last turn if one is close to where it was; else one at its usual distance from
    // the hitch, nearest the last known bearing; with nothing learned yet, the nearest to the hitch
    let pick = null;
    // Lost for 3 turns (hand in the way, a bump): look for it again by its distance from the hitch
    const tracking = this.pole && nowS - this.pole.t < 1 && this.misses < 3;
    const atRadius = (p) => this.radius === null || Math.abs(p.fromHitch - this.radius) <= P.radiusTolM * 1.5;
    if (tracking) {
      let best = P.trackM;
      for (const p of poles) { if (!atRadius(p)) continue; const d = Math.hypot(p.x - this.pole.x, p.y - this.pole.y); if (d < best) { best = d; pick = p; } }
    } else if (this.radius !== null) {
      let best = Infinity;
      const want = this.bearing ?? this.zero ?? 0;
      for (const p of poles) {
        if (Math.abs(p.fromHitch - this.radius) > P.radiusTolM) continue;
        const d = Math.abs(wrap(Math.atan2(p.y, T.hitchX - p.x) - want));
        if (d < best) { best = d; pick = p; }
      }
    } else {
      let best = Infinity;
      for (const p of poles) if (p.fromHitch < best) { best = p.fromHitch; pick = p; }
    }
    const drop = new Set();
    let verdict = pick ? 'ok' : 'none';
    if (pick && this.bearing !== null && this._travel !== null) {
      // Standing still it can't swing; driving, by up to about 12 rad per metre on this short trailer
      const gate = P.holdRad + this._travel * P.swingPerM;
      if (Math.abs(wrap(Math.atan2(pick.y, T.hitchX - pick.x) - this.bearing)) > gate && ++this._rejects < P.rejectTurns) {
        for (const i of pick.idx) drop.add(i);
        pick = null; verdict = 'jump held off';
      }
    }
    const zeroRef = this.zero ?? 0;
    this.debug = { cands: poles.map((p) => [+((wrap(Math.atan2(p.y, T.hitchX - p.x) - zeroRef)) * 180 / Math.PI).toFixed(1), Math.round(p.fromHitch * 1000), p.n]), verdict };
    if (pick) {
      this._rejects = 0;
      if (this._travel !== null) this._travel = 0;
      this.pole = { x: pick.x, y: pick.y, t: nowS };
      this.bearing = Math.atan2(pick.y, T.hitchX - pick.x);
      this.radius = this.radius === null ? pick.fromHitch : this.radius + 0.05 * (pick.fromHitch - this.radius);
      this.misses = 0;
      if (this.zero !== null) { this.phi = wrap(this.bearing - this.zero); this.t = nowS; }
      for (const i of pick.idx) drop.add(i);
    } else this.misses++;
    // The trailer itself (anything of it that reaches the scan plane), at the last known angle
    if (this.phi !== null && nowS - this.t < 1) {
      for (let i = 0; i < pts.length; i++) if (pts[i] && trailerBoxDistance(pts[i][0], pts[i][1], this.phi, T) < 0.01) drop.add(i);
    }
    return drop;
  }

  /**
   * Learning the zero: forward and nearly straight for 35 cm pulls the trailer straight (its angle
   * decays over ~10 cm), so the pole's bearing over the last part of such a stretch is the zero.
   *   travel: rear-axle metres since the last call (signed), k: curvature driven
   */
  learnStraight(travel, k, nowS) {
    const S = this._straight;
    if (!(travel > 0) || Math.abs(k) > 0.3) { S.dist = 0; S.samples.length = 0; return false; }
    S.dist += travel;
    if (this.pole && nowS - this.pole.t < 0.2 && S.dist > 0.25) S.samples.push(this.bearing);
    if (S.dist < 0.35 || S.samples.length < 5) return false;
    const m = Math.atan2(S.samples.reduce((s, a) => s + Math.sin(a), 0), S.samples.reduce((s, a) => s + Math.cos(a), 0));
    this.zero = this.zero === null ? m : wrap(this.zero + 0.3 * wrap(m - this.zero));
    S.dist = 0; S.samples.length = 0;
    this.dirty = true;
    return true;
  }

  /** "The trailer is straight now" from the cockpit. */
  setStraight(nowS) {
    if (!this.pole || nowS - this.pole.t > 0.5) return false;
    this.zero = this.bearing;
    this.phi = 0; this.t = nowS;
    this.dirty = true;
    return true;
  }

  takeDirty() { const d = this.dirty; this.dirty = false; return d; }
}

/**
 * Jackknife: the trailer is past the angle reversing can recover from (by the pole), or the rear
 * ToF no longer sees it. The ToF counts only once it has seen the trailer close (its range reads
 * the same with nothing fitted).
 */
export class JackknifeWatch {
  constructor(T = TRAILER) { this.T = T; this.armed = false; this.tofFar = false; }
  /** rearM: rear ToF metres (null = nothing in range), fresh telemetry only */
  onToF(rearM) {
    const near = Number.isFinite(rearM) && rearM < this.T.tofJackknifeM;
    if (near) this.armed = true;
    this.tofFar = this.armed && !near;
  }
  /** jackknife: past the angle reversing can recover from. byToF (the rear sensor lost the
   * trailer) is a warning only: it can't see far round a short trailer at wide angles. */
  state(phi, phiFresh) {
    const byAngle = phiFresh && Math.abs(phi) > this.T.jackknifeRad;
    return { jackknife: byAngle, byAngle, byToF: this.tofFar };
  }
}
