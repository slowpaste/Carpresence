/**
 * Kinematically feasible navigation for a car-like robot (no DOM; unit-testable).
 *
 *  - ClearanceField: exact Euclidean distance (m) from every grid cell to the nearest occupied
 *    cell (Felzenszwalb–Huttenlocher EDT) — one lookup answers "does the footprint fit here".
 *  - planHybridAStar: Hybrid A* over (x, y, θ) with forward/reverse constant-curvature
 *    primitives limited to the truck's real turning radius, penalties for reversing, gear
 *    changes and steering effort, a soft clearance cost, and an obstacle-aware 2D Dijkstra
 *    heuristic. Returns a path split into forward / reverse segments at cusps.
 *  - Vehicle helpers: curvature ↔ steering command (bicycle model, servo sign) and an inverse
 *    of the firmware throttle curve so the tracker can command a speed in m/s.
 */

import { CRAWL_MAX_DELTA_US, mapThrottleToUs } from './protocol.js';
import { SPEC, DERIVED } from './vehicle-spec.js';
import { advanceMidpoint, midpointGoalArc, MIDPOINT_OFFSET_M } from './vehicle-kinematics.js';
import { TRAILER, propagatePhi, trailerCircles, maxReverseCurvature } from './trailer.js';

export const DEFAULT_VEHICLE = {
  wheelbase: SPEC.wheelbaseM, // m (SCX30: 99 mm)
  maxSteerRad: 0.56,     // servo end-point at |cmd| = 1
  steerSign: -1,         // +cmd turns right (clockwise) on this truck
  steerTauS: 0.08,       // servo first-order lag
  latencyS: 0.04,        // BLE + firmware tick
  footprintRadius: 0.11, // m, collision circle about the wheelbase midpoint
  referenceOffsetM: MIDPOINT_OFFSET_M,
  // Speed at a given ESC pulse: v = (pwm − 1500) / 500 · vMax (one ESC/motor; crawl mode only
  // narrows the pulse range). Flat-floor speed at full duty = no-load speed (MuJoCo: 0.998×).
  vMaxCrawl: DERIVED.noLoadSpeedMs,
  vMaxFull: DERIVED.noLoadSpeedMs,
};

/** Mean unobserved clearance at nine body-footprint samples; never collision permission. */
export function footprintClearanceRisk(field, risk, x, y, theta) {
  const c = Math.cos(theta), s = Math.sin(theta);
  let sum = 0;
  for (let f = -1; f <= 1; f++) for (let l = -1; l <= 1; l++) {
    const dx = f * SPEC.lengthM / 2, dy = l * SPEC.widthM / 2;
    const cell = field.cellOf(x + dx*c - dy*s, y + dx*s + dy*c);
    sum += cell < 0 || !Number.isFinite(risk[cell]) ? 1 : Math.max(0, Math.min(1, risk[cell]));
  }
  return sum / 9;
}

/* ------------------------------------------------------------------------------------------ */
/* Vehicle model helpers                                                                      */
/* ------------------------------------------------------------------------------------------ */

// With a learned driving model on the vehicle (veh.motion, motion-model.js) steering goes through
// the curvature the truck was measured to drive at each servo pulse; otherwise the bicycle model.
const STEER_SPAN_US = 350; // protocol.mapSteeringToUs: ±350 µs at |cmd| = 1
const servoUsFor = (cmd, veh) => 1500 + Math.max(-1, Math.min(1, cmd)) * STEER_SPAN_US + (veh.trimUs || 0);

/** Tightest turning radius at a fraction of full lock; with a learned model, the wider side's. */
export function minTurnRadius(veh = DEFAULT_VEHICLE, steerFrac = 1) {
  if (veh.motion) {
    const kl = Math.abs(veh.motion.curvature(servoUsFor(-steerFrac, veh)));
    const kr = Math.abs(veh.motion.curvature(servoUsFor(steerFrac, veh)));
    const k = Math.min(kl, kr);
    if (k > 0.2) return 1 / k;
  }
  return veh.wheelbase / Math.tan(veh.maxSteerRad * steerFrac);
}

/** Path curvature (dθ/dx_body, CCW +) → normalised steering command in −1..1. */
export function steeringForCurvature(kappa, veh = DEFAULT_VEHICLE) {
  if (veh.motion) return Math.max(-1, Math.min(1, (veh.motion.usForCurvature(kappa) - 1500 - (veh.trimUs || 0)) / STEER_SPAN_US));
  const delta = Math.atan(kappa * veh.wheelbase);
  return Math.max(-1, Math.min(1, (veh.steerSign * delta) / veh.maxSteerRad));
}

/** Normalised steering command → curvature (dθ/dx_body). */
export function curvatureForSteering(cmd, veh = DEFAULT_VEHICLE) {
  if (veh.motion) return veh.motion.curvature(servoUsFor(cmd, veh));
  return Math.tan(veh.steerSign * cmd * veh.maxSteerRad) / veh.wheelbase;
}

/** Steady speed (m/s, signed) the ESC gives for a normalised throttle: learned curve, else physics. */
export function speedForThrottle(throttle, crawl, veh = DEFAULT_VEHICLE) {
  const us = mapThrottleToUs(Math.round(throttle * 1000), crawl);
  if (veh.speedCurve) return veh.speedCurve.speed(us);
  return ((us - 1500) / 500) * veh.vMaxFull;
}

/**
 * Inverse of the firmware throttle map (protocol.mapThrottleToUs) composed with the ESC/motor:
 * returns the normalised throttle (0..1) that yields |v| m/s, or 1 if out of range.
 */
export function throttleForSpeed(speed, crawl, veh = DEFAULT_VEHICLE, dir = 1) {
  const vMax = crawl ? veh.vMaxCrawl : veh.vMaxFull;
  // With a learned ESC curve (speed-curve.js), invert that instead of the physics line
  const escNorm = veh.speedCurve
    ? veh.speedCurve.deltaForSpeed(Math.max(0, speed), dir) / 500
    : Math.max(0, speed) / vMax; // (pwm − 1500) / 500
  if (!crawl) return Math.min(1, escNorm);
  const shaped = (escNorm * 500) / CRAWL_MAX_DELTA_US; // 0.45 t + 0.55 t³
  if (shaped >= 1) return 1;
  let tt = shaped;
  for (let i = 0; i < 12; i++) {
    const f = 0.45 * tt + 0.55 * tt * tt * tt - shaped;
    tt -= f / (0.45 + 1.65 * tt * tt);
  }
  return Math.max(0, Math.min(1, tt));
}

/** Inverse of the firmware throttle map: the normalised throttle (signed) that gives this pulse. */
export function throttleForUs(us, crawl) {
  const d = us - 1500, s = Math.sign(d);
  if (!crawl) return Math.max(-1, Math.min(1, d / 500));
  const shaped = Math.min(1, Math.abs(d) / CRAWL_MAX_DELTA_US); // 0.45 t + 0.55 t³
  let tt = shaped;
  for (let i = 0; i < 12; i++) tt -= (0.45 * tt + 0.55 * tt ** 3 - shaped) / (0.45 + 1.65 * tt * tt);
  return s * Math.max(0, Math.min(1, tt));
}

/**
 * Trigger / stick (−1..1) → the throttle to send, so the travel feels right:
 *   'linear': the ESC pulse in proportion to the travel, like a hobby receiver (the firmware's
 *             crawl curve undone);
 *   'even':   speed in proportion to the travel, through the learned ESC curve (the ESC barely
 *             moves the truck over the first ~100 µs, then climbs steeply), blended 70/30 with a
 *             linear ramp before inverting, so flat stretches of the curve can't make it jump.
 * Without a learned curve the two are the same.
 */
export function shapeThrottle(t, crawl, veh = DEFAULT_VEHICLE, mode = 'even') {
  const a = Math.min(1, Math.abs(t));
  if (a <= 0) return 0;
  const dir = t > 0 ? 1 : -1;
  const maxDelta = crawl ? CRAWL_MAX_DELTA_US : 500;
  let delta = a * maxDelta;
  if (mode === 'even' && veh.speedCurve) {
    const g = evenTable(veh.speedCurve, maxDelta, dir);
    if (g) {
      // g rises at least as fast as the linear share, so the inverse never jumps (flat stretches
      // of the learned curve would otherwise skip tens of µs at once)
      const target = a * g[maxDelta];
      let lo = 0, hi = maxDelta;
      while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (g[mid] < target) lo = mid; else hi = mid; }
      delta = g[hi] > g[lo] ? lo + (target - g[lo]) / (g[hi] - g[lo]) : hi;
    }
  }
  return throttleForUs(1500 + dir * delta, crawl);
}

// Per learned curve: cumulative "speed + 30 % linear" per µs of pulse, rising everywhere
const evenCache = new WeakMap();
function evenTable(curve, maxDelta, dir) {
  let c = evenCache.get(curve);
  if (!c) evenCache.set(curve, (c = {}));
  const key = `${maxDelta}:${dir}`;
  if (key in c) return c[key];
  const vMax = Math.abs(curve.speed(1500 + dir * maxDelta));
  if (!(vMax > 0.01)) return (c[key] = null);
  const g = new Float64Array(maxDelta + 1);
  let run = 0;
  for (let u = 1; u <= maxDelta; u++) {
    run = Math.max(run, Math.abs(curve.speed(1500 + dir * u)));       // never falls (bin noise)
    g[u] = 0.7 * run + 0.3 * vMax * (u / maxDelta);
  }
  return (c[key] = g);
}

/** Top speed (m/s) reachable at full throttle in this mode. */
export function maxSpeed(crawl, veh = DEFAULT_VEHICLE) {
  if (veh.speedCurve) return Math.abs(veh.speedCurve.speed(1500 + (crawl ? CRAWL_MAX_DELTA_US : 500)));
  return crawl ? (CRAWL_MAX_DELTA_US / 500) * veh.vMaxCrawl : veh.vMaxFull;
}

/* ------------------------------------------------------------------------------------------ */
/* Clearance field                                                                            */
/* ------------------------------------------------------------------------------------------ */

function edt1d(f, n, d, v, z) {
  let k = 0;
  v[0] = 0;
  z[0] = -Infinity;
  z[1] = Infinity;
  for (let q = 1; q < n; q++) {
    let s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    while (s <= z[k]) {
      k--;
      s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    }
    k++;
    v[k] = q;
    z[k] = s;
    z[k + 1] = Infinity;
  }
  k = 0;
  for (let q = 0; q < n; q++) {
    while (z[k + 1] < q) k++;
    d[q] = (q - v[k]) * (q - v[k]) + f[v[k]];
  }
}

export class ClearanceField {
  constructor(dim, res) {
    this.dim = dim;
    this.res = res;
    this.x0 = 0; // world coordinate of cell (0,0)'s lower-left corner
    this.y0 = 0;
    this.dist = new Float32Array(dim * dim);
    this._f = new Float64Array(dim);
    this._d = new Float64Array(dim);
    this._v = new Int32Array(dim);
    this._z = new Float64Array(dim + 1);
    this._tmp = new Float64Array(dim * dim);
  }

  /** occ(i) → true for occupied cells. Distances are to the nearest occupied cell's edge (m). */
  build(isOccupied, x0, y0) {
    const { dim, res, _f: f, _d: d, _v: v, _z: z, _tmp: tmp } = this;
    this.x0 = x0;
    this.y0 = y0;
    const INF = 1e12;
    for (let x = 0; x < dim; x++) {
      for (let y = 0; y < dim; y++) f[y] = isOccupied(y * dim + x) ? 0 : INF;
      edt1d(f, dim, d, v, z);
      for (let y = 0; y < dim; y++) tmp[y * dim + x] = d[y];
    }
    for (let y = 0; y < dim; y++) {
      const row = y * dim;
      for (let x = 0; x < dim; x++) f[x] = tmp[row + x];
      edt1d(f, dim, d, v, z);
      for (let x = 0; x < dim; x++) {
        // centre-to-centre distance minus half a cell ≈ distance to the occupied cell's edge
        this.dist[row + x] = d[x] >= INF ? 99 : Math.max(0, Math.sqrt(d[x]) * res - res * 0.5);
      }
    }
    return this;
  }

  cellOf(wx, wy) {
    const gx = Math.floor((wx - this.x0) / this.res);
    const gy = Math.floor((wy - this.y0) / this.res);
    if (gx < 0 || gy < 0 || gx >= this.dim || gy >= this.dim) return -1;
    return gy * this.dim + gx;
  }

  /** Bilinear clearance at a world point (m); 0 outside the grid. */
  at(wx, wy) {
    const fx = (wx - this.x0) / this.res - 0.5;
    const fy = (wy - this.y0) / this.res - 0.5;
    const ix = Math.floor(fx);
    const iy = Math.floor(fy);
    if (ix < 0 || iy < 0 || ix >= this.dim - 1 || iy >= this.dim - 1) return 0;
    const tx = fx - ix;
    const ty = fy - iy;
    const k = iy * this.dim + ix;
    const D = this.dist;
    return (D[k] * (1 - tx) + D[k + 1] * tx) * (1 - ty) + (D[k + this.dim] * (1 - tx) + D[k + this.dim + 1] * tx) * ty;
  }
}

/* ------------------------------------------------------------------------------------------ */
/* Min-heap keyed by Float64 priority                                                         */
/* ------------------------------------------------------------------------------------------ */

class Heap {
  constructor(cap = 1024) {
    this.k = new Float64Array(cap);
    this.v = new Int32Array(cap);
    this.n = 0;
  }
  push(key, val) {
    if (this.n === this.k.length) {
      const k2 = new Float64Array(this.n * 2);
      const v2 = new Int32Array(this.n * 2);
      k2.set(this.k);
      v2.set(this.v);
      this.k = k2;
      this.v = v2;
    }
    let c = this.n++;
    while (c > 0) {
      const p = (c - 1) >> 1;
      if (this.k[p] <= key) break;
      this.k[c] = this.k[p];
      this.v[c] = this.v[p];
      c = p;
    }
    this.k[c] = key;
    this.v[c] = val;
  }
  pop() {
    const top = this.v[0];
    const lk = this.k[--this.n];
    const lv = this.v[this.n];
    let c = 0;
    for (;;) {
      let m = 2 * c + 1;
      if (m >= this.n) break;
      if (m + 1 < this.n && this.k[m + 1] < this.k[m]) m++;
      if (this.k[m] >= lk) break;
      this.k[c] = this.k[m];
      this.v[c] = this.v[m];
      c = m;
    }
    this.k[c] = lk;
    this.v[c] = lv;
    return top;
  }
}

/* ------------------------------------------------------------------------------------------ */
/* Obstacle-aware holonomic heuristic                                                         */
/* ------------------------------------------------------------------------------------------ */

function* dijkstraFromGoal(field, goalCell, minClear, window, checkpoint, riskCost = 0, riskGrid = null) {
  const { dim, res } = field;
  const cost = new Float64Array(dim * dim).fill(Infinity);
  const heap = new Heap(4096);
  cost[goalCell] = 0;
  heap.push(0, goalCell);
  const DXS = [1, -1, 0, 0, 1, -1, 1, -1];
  const DYS = [0, 0, 1, -1, 1, 1, -1, -1];
  const nb = DXS.map((dx, i) => dx + DYS[i] * dim);
  const nc = [1, 1, 1, 1, Math.SQRT2, Math.SQRT2, Math.SQRT2, Math.SQRT2];
  const D = field.dist;
  const riskCache = riskCost > 0 && riskGrid ? new Float32Array(dim * dim).fill(-1) : null;
  const localRisk = (cell) => {
    if (riskCache[cell] >= 0) return riskCache[cell];
    const x = cell % dim, y = Math.floor(cell / dim);
    let sum = 0;
    for (let dy=-1;dy<=1;dy++) for (let dx=-1;dx<=1;dx++) {
      const nx=x+dx,ny=y+dy,value=nx<0||ny<0||nx>=dim||ny>=dim?1:riskGrid[ny*dim+nx];
      sum += Number.isFinite(value) ? Math.max(0,Math.min(1,value)) : 1;
    }
    return riskCache[cell] = sum / 9;
  };
  let visits = 0;
  while (heap.n) {
    if ((++visits & 127) === 0 && !(yield* checkpoint())) return null;
    const k = heap.pop();
    const ck = cost[k];
    const x = k % dim;
    const y = (k / dim) | 0;
    for (let i = 0; i < 8; i++) {
      const nx = x + DXS[i];
      const ny = y + DYS[i];
      if (nx < window.x0 || ny < window.y0 || nx > window.x1 || ny > window.y1) continue;
      const nk = k + nb[i];
      if (D[nk] < minClear) continue;
      const risk = riskCache ? (localRisk(k) + localRisk(nk)) / 2 : 0;
      const nd = ck + nc[i] * res * (1 + riskCost * (Number.isFinite(risk) ? Math.max(0,Math.min(1,risk)) : 1));
      if (nd < cost[nk]) {
        cost[nk] = nd;
        heap.push(nd, nk);
      }
    }
  }
  return cost;
}

/* ------------------------------------------------------------------------------------------ */
/* Hybrid A*                                                                                  */
/* ------------------------------------------------------------------------------------------ */

const TH_BINS = 72;

/**
 * @param {ClearanceField} field
 * @param {{x,y,theta}} start
 * @param {{x,y}} goal         position goal (any final heading)
 * @param {object} opts       opts.trailer: { phi (rad, now), noReverse } with a trailer hitched: its
 *                             angle is carried along each primitive, reverse turns are held to what
 *                             the trailer controller can follow, and its footprint must fit too
 * With opts.partial, a search that runs out of time or options returns the drivable path to the
 * node nearest the goal (plan.partial = true, plan.left = m still to go) if that gets closer.
 * @returns {{segments: Array<{dir:1|-1, pts:Array<{x,y,th,k}>, length:number}>, goal:{x,y},
 *            expansions:number, cost:number} | null}
 */
export function planHybridAStar(field, start, goal, opts = {}) {
  const search = planHybridAStarSteps(field, start, goal, { ...opts, sliceMs: Infinity });
  let result;
  do { result = search.next(); } while (!result.done);
  return result.value;
}

/** Resumable search. Call next() once per control tick; pauses do not consume CPU budget. */
export function* planHybridAStarSteps(field, start, goal, opts = {}) {
  const veh = { ...DEFAULT_VEHICLE, ...(opts.vehicle || {}) };
  const offset=veh.referenceOffsetM, nextPose=[0,0,0];
  const margin = opts.margin ?? 0.02;
  const comfort = opts.comfort ?? 0.10;          // extra clearance below which a soft cost applies
  const rReq = veh.footprintRadius + margin;
  const steerFrac = opts.steerFrac ?? 0.86;      // plan below the servo limit to leave tracking margin
  const kMax = 1 / minTurnRadius(veh, steerFrac);
  const ds = opts.stepM ?? 0.08;
  const reverseCost = opts.reverseCost ?? 1.6;
  const gearCost = opts.gearCost ?? 0.30;        // metres-equivalent per direction change
  const steerCost = opts.steerCost ?? 0.015;
  const steerChangeCost = opts.steerChangeCost ?? 0.03;
  const proxCost = opts.proxCost ?? 1.2;
  const riskCost = Number.isFinite(opts.riskCost) && opts.riskCost > 0 ? opts.riskCost : 0;
  // Map cells seen only a few times (opts.softGrid: 0..1 per cell, already spread over the
  // footprint) cost extra to drive over instead of being walls: a stray reading barely matters, a
  // well-seen one is avoided unless nothing else gets there. Confident cells are walls in the field.
  const softGrid = opts.softGrid || null;
  const softCost = opts.softCost ?? 3;
  const goalTol = opts.goalTol ?? 0.05;
  const maxExp = opts.maxExpansions ?? 30000;
  const budgetMs = opts.budgetMs ?? 90;          // total active compute; cooperative callers also cap each slice
  const now = opts.now || (typeof performance !== 'undefined' ? () => performance.now() : () => Date.now());
  let sliceStart = now(), activeMs = 0;
  const elapsed = () => activeMs + now() - sliceStart;
  const checkpoint = function* () {
    const used = now() - sliceStart;
    if (used >= (opts.sliceMs ?? 4)) {
      activeMs += used;
      yield;
      sliceStart = now();
    }
    return elapsed() <= budgetMs;
  };
  const hWeight = opts.heuristicWeight ?? 1.25;
  const startDir = opts.startDir ?? 0;           // current motion (+1/−1/0) to price an immediate gear change
  const { dim, res } = field;
  const trailer = opts.trailer || null;
  const kRevScale = trailer ? Math.min(1, maxReverseCurvature() / kMax) : 1;
  const phiLimit = TRAILER.maxRefRad + 5 * Math.PI / 180;
  const tCircles = [];
  // Trailer clearance at a pose: the tightest circle's room (m) beyond its radius
  const trailerRoom = (x, y, th, phi) => {
    let m = Infinity;
    for (const c of trailerCircles(x, y, th, phi, TRAILER, tCircles)) m = Math.min(m, field.at(c.x, c.y) - c.r);
    return m;
  };
  const trailerStart = trailer ? trailerRoom(start.x, start.y, start.theta, trailer.phi) : Infinity;
  const trailerEscape = trailerStart < margin ? Math.max(0, trailerStart - 0.01) : margin;

  const goalCell = field.cellOf(goal.x, goal.y);
  const startCell = field.cellOf(start.x, start.y);
  if (goalCell < 0 || startCell < 0) return null;

  // Escape allowance: if the start is tighter than rReq (e.g. after a bump), the first part of
  // the path may be tight, but clearance must *grow* along it (escapeGain m per m travelled).
  // A flat allowance let escapes slide along the obstacle just hit, and re-hit it.
  const startClear = field.at(start.x, start.y);
  const escape = startClear < rReq ? Math.max(0, startClear - 0.01) : rReq;
  const escapeLen = 0.35;
  const escapeGain = opts.escapeGain ?? 0.4;
  const escapeGrace = startClear < rReq ? res * Math.SQRT2 : 0;

  // Heuristic window: bounding box of start/goal padded by 2.5 m
  const pad = Math.ceil(2.5 / res);
  const sgx = startCell % dim;
  const sgy = (startCell / dim) | 0;
  const ggx = goalCell % dim;
  const ggy = (goalCell / dim) | 0;
  const win = {
    x0: Math.max(1, Math.min(sgx, ggx) - pad),
    y0: Math.max(1, Math.min(sgy, ggy) - pad),
    x1: Math.min(dim - 2, Math.max(sgx, ggx) + pad),
    y1: Math.min(dim - 2, Math.max(sgy, ggy) + pad),
  };
  // A local risk average approximates the pose-dependent footprint cost for guidance.
  // Like the existing weighted heuristic, this does not promise an optimal route;
  // every actual primitive still uses its full footprint risk and collision samples.
  const hField = yield* dijkstraFromGoal(field, goalCell, Math.min(rReq, escape), win, checkpoint, riskCost, opts.heuristicRisk);
  if (!hField) {
    if (opts.out) Object.assign(opts.out, { timedOut: true, expansions: 0, computeMs: elapsed(), exhausted: null });
    return null;
  }
  const hAt = (x, y) => {
    const c = field.cellOf(x, y);
    // The coarse cell-centre graph is only a heuristic. Bilinear clearance can admit
    // a continuous path through a cell whose centre the graph considers blocked.
    return c < 0 ? Infinity : Number.isFinite(hField[c]) ? hField[c] : Math.hypot(x - goal.x, y - goal.y);
  };
  if (!Number.isFinite(hAt(start.x, start.y))) return null;

  // Node arrays
  let cap = 8192;
  let NX = new Float64Array(cap);
  let NY = new Float64Array(cap);
  let NT = new Float64Array(cap);
  let NG = new Float64Array(cap);
  let NP = new Int32Array(cap);
  let ND = new Int8Array(cap);
  let NS = new Float32Array(cap);   // curvature of the primitive that reached this node
  let NL = new Float32Array(cap);   // path length from start
  let NF = new Float32Array(cap);   // trailer angle (rad), with a trailer
  let n = 0;
  const grow = () => {
    cap *= 2;
    const g = (A, T) => { const B = new T(cap); B.set(A); return B; };
    NX = g(NX, Float64Array); NY = g(NY, Float64Array); NT = g(NT, Float64Array); NG = g(NG, Float64Array);
    NP = g(NP, Int32Array); ND = g(ND, Int8Array); NS = g(NS, Float32Array); NL = g(NL, Float32Array); NF = g(NF, Float32Array);
  };
  const addNode = (x, y, th, gC, parent, dir, k, len, phi = 0) => {
    if (n === cap) grow();
    NX[n] = x; NY[n] = y; NT[n] = th; NG[n] = gC; NP[n] = parent; ND[n] = dir; NS[n] = k; NL[n] = len; NF[n] = phi;
    return n++;
  };
  const stateRes = Math.max(0.01, Math.min(res, opts.stateResM ?? res));
  const stateDim = Math.ceil(dim * res / stateRes);
  const keyOf = (x, y, th, dir) => {
    const c = stateRes === res ? field.cellOf(x, y) :
      Math.floor((y - field.y0) / stateRes) * stateDim + Math.floor((x - field.x0) / stateRes);
    let b = Math.round((th / (2 * Math.PI)) * TH_BINS) % TH_BINS;
    if (b < 0) b += TH_BINS;
    return (c * TH_BINS + b) * 2 + (dir > 0 ? 1 : 0);
  };

  const best = new Map();
  const closed = new Set();
  const heap = new Heap(8192);
  const s0 = addNode(start.x, start.y, start.theta, 0, -1, startDir, 0, 0, trailer ? trailer.phi : 0);
  heap.push(hWeight * hAt(start.x, start.y), s0);

  const curvs = [-kMax, -kMax * 0.5, 0, kMax * 0.5, kMax];
  const nSamp = Math.max(2, Math.ceil(ds / 0.02));
  let found = -1;
  let expansions = 0;
  let timedOut = false;
  let pops = 0;
  const h0 = hAt(start.x, start.y);
  let bestH = h0;
  let bestNode = -1;

  while (heap.n && expansions < maxExp) {
    // Duplicate closed states still cost CPU; they must not bypass the slice limit.
    if ((++pops & 63) === 0 && !(yield* checkpoint())) { timedOut = true; break; }
    const cur = heap.pop();
    const ck = keyOf(NX[cur], NY[cur], NT[cur], ND[cur] || 1);
    if (closed.has(ck)) continue;
    closed.add(ck);
    expansions++;
    if (opts.partial && cur !== s0) {
      const hc = hAt(NX[cur], NY[cur]);
      // (not inside the escape allowance: the path must end somewhere the body fits)
      if (hc < bestH && field.at(NX[cur], NY[cur]) >= rReq) { bestH = hc; bestNode = cur; }
    }

    if (Math.hypot(NX[cur] - goal.x, NY[cur] - goal.y) <= goalTol) {
      found = cur;
      break;
    }

    for (let di = 0; di < 2; di++) {
      const dir = di === 0 ? 1 : -1;
      if (dir < 0 && trailer?.noReverse) continue;
      for (const k0 of curvs) {
        const k = dir < 0 ? k0 * kRevScale : k0;
        // Integrate the arc, checking clearance along the way
        let x = NX[cur];
        let y = NY[cur];
        let th = NT[cur];
        let phi = NF[cur];
        let minC = Infinity;
        let ok = true;
        const h = (dir * ds) / (nSamp*Math.hypot(1,offset*k));
        for (let s = 0; s < nSamp; s++) {
          advanceMidpoint(x,y,th,h,k*h,offset,nextPose);
          [x,y,th]=nextPose;
          const c = field.at(x, y);
          const lenHere = NL[cur] + ((s + 1) * ds) / nSamp;
          const need = lenHere < escapeLen ? Math.min(rReq, escape + escapeGain * Math.max(0, lenHere - escapeGrace)) : rReq;
          if (c < need) { ok = false; break; }
          if (c < minC) minC = c;
          if (trailer) {
            phi = propagatePhi(phi, k, h);
            // Only reversing can fold it: forward, a full-lock turn settles it at its steady angle
            // (~24° on this short trailer, past the reversing limit) and straightening pulls it back
            if (dir < 0 && Math.abs(phi) > phiLimit) { ok = false; break; }
            const needT = lenHere < escapeLen ? Math.min(margin, trailerEscape + escapeGain * lenHere) : margin;
            if (trailerRoom(x, y, th, phi) < needT) { ok = false; break; }
          }
        }
        if (!ok) continue;
        const hv = hAt(x, y);
        if (!Number.isFinite(hv) && Math.hypot(x - goal.x, y - goal.y) > goalTol) continue;

        let step = ds * (dir < 0 ? reverseCost : 1);
        if (riskCost > 0 && opts.traversalRisk) {
          const risk = opts.traversalRisk(x, y, th);
          step *= 1 + riskCost * (Number.isFinite(risk) ? Math.max(0, Math.min(1, risk)) : 1);
        }
        if (softGrid) {
          const ci = field.cellOf(x, y);
          if (ci >= 0 && softGrid[ci] > 0) step += softCost * ds * softGrid[ci];
        }
        if (ND[cur] !== 0 && ND[cur] !== dir) step += gearCost;
        step += steerCost * (Math.abs(k) / kMax) * ds / 0.08;
        if (ND[cur] === dir) step += steerChangeCost * (Math.abs(k - NS[cur]) / kMax);
        if (minC < rReq + comfort) step += proxCost * ds * ((rReq + comfort - minC) / comfort);
        const gNew = NG[cur] + step;
        const key = keyOf(x, y, th, dir);
        if (closed.has(key)) continue;
        const prev = best.get(key);
        if (prev !== undefined && prev <= gNew) continue;
        best.set(key, gNew);
        const id = addNode(x, y, th, gNew, cur, dir, k, NL[cur] + ds, phi);
        heap.push(gNew + hWeight * (Number.isFinite(hv) ? hv : 0), id);
      }
    }
  }

  if (opts.out) {
    opts.out.timedOut = timedOut;
    opts.out.expansions = expansions;
    opts.out.computeMs = elapsed();
    opts.out.exhausted = !timedOut && found < 0 ? (expansions >= maxExp ? 'limit' : 'open') : null;
  }
  const partial = found < 0 && opts.partial && bestNode >= 0 && h0 - bestH >= (opts.partialGainM ?? 0.15);
  if (partial) found = bestNode;
  if (found < 0) return null;

  // Reconstruct primitives, resample at ~2 cm, split at cusps
  const chain = [];
  for (let c = found; c !== -1; c = NP[c]) chain.push(c);
  chain.reverse();
  const segments = [];
  let seg = null;
  for (let i = 1; i < chain.length; i++) {
    const a = chain[i - 1];
    const b = chain[i];
    const dir = ND[b];
    const k = NS[b];
    if (!seg || seg.dir !== dir) {
      seg = { dir, pts: [{ x: NX[a], y: NY[a], th: NT[a], k }], length: 0 };
      segments.push(seg);
    }
    let x = NX[a];
    let y = NY[a];
    let th = NT[a];
    const h = (dir * ds) / (nSamp*Math.hypot(1,offset*k));
    for (let s = 0; s < nSamp; s++) {
      advanceMidpoint(x,y,th,h,k*h,offset,nextPose);
      [x,y,th]=nextPose;
      seg.pts.push({ x, y, th, k });
      seg.length += ds/nSamp;
    }
  }
  if (!segments.length) {
    // Already within tolerance: a single zero-length forward segment
    segments.push({ dir: 1, pts: [{ x: start.x, y: start.y, th: start.theta, k: 0 }], length: 0 });
  }
  // Connect to the exact goal only with a realizable steering arc. A lateral chord
  // labelled k=0 makes the controller aim at a pose the vehicle cannot drive through.
  const last = segments[segments.length - 1];
  const end = last.pts[last.pts.length - 1];
  const dx = goal.x - end.x, dy = goal.y - end.y, chord = Math.hypot(dx, dy);
  const xb = dx * Math.cos(end.th) + dy * Math.sin(end.th);
  const yb = -dx * Math.sin(end.th) + dy * Math.cos(end.th);
  if (!partial && last.dir * xb > 0.005 && chord > 1e-6) {
    const arc=midpointGoalArc(xb,yb,last.dir,kMax,offset);
    const k=arc?.k??Infinity,distance=arc?.distance??0;
    const bodyDistance=arc?distance*Math.hypot(1,offset*k):0;
    const samples = arc?Math.max(1, Math.ceil(bodyDistance / 0.02)):1, extension = [];
    if (Math.abs(k) <= kMax + 1e-8) {
      for (let i = 1; i <= samples; i++) {
        const travel = last.dir * distance * i / samples;
        const [x,y,th]=advanceMidpoint(end.x,end.y,end.th,travel,k*travel,offset,nextPose);
        if (field.at(x, y) < rReq) { extension.length = 0; break; }
        extension.push({ x, y, th, k });
      }
      if (extension.length) { last.pts.push(...extension); last.length += bodyDistance; }
    }
  }
  if (partial) return { segments, goal: { x: end.x, y: end.y }, expansions, cost: NG[found], partial: true, left: bestH };
  return { segments, goal: { x: goal.x, y: goal.y }, expansions, cost: NG[found] };
}

/**
 * Distance (m, along the grid) from `start` to every cell the footprint can get to; Infinity
 * elsewhere. Holonomic: says "connected", not "drivable".
 */
export function reachableFrom(field, start, minClear) {
  const { dim, res, dist: D } = field;
  const cost = new Float32Array(dim * dim).fill(Infinity);
  const s = field.cellOf(start.x, start.y);
  if (s < 0) return cost;
  const need = Math.min(minClear, Math.max(0, field.at(start.x, start.y) - 0.01));
  const heap = new Heap(4096);
  cost[s] = 0;
  heap.push(0, s);
  while (heap.n) {
    const key = heap.k[0];
    const k = heap.pop();
    if (key > cost[k] + 1e-6) continue;
    const x = k % dim;
    const y = (k / dim) | 0;
    // Tight start: the first 35 cm may be as tight as the start itself
    const min = key < 0.35 ? need : minClear;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = x + dx, ny = y + dy;
      if (nx < 1 || ny < 1 || nx >= dim - 1 || ny >= dim - 1) continue;
      const nk = ny * dim + nx;
      if (D[nk] < min) continue;
      const nd = key + (dx && dy ? Math.SQRT2 : 1) * res;
      if (nd < cost[nk] - 1e-6) { cost[nk] = nd; heap.push(nd, nk); }
    }
  }
  return cost;
}

/** The reachable cell (reachableFrom) nearest `goal` where the footprint fits: {x, y, d} or null. */
export function nearestReachable(field, cost, goal, minClear) {
  const { dim, res, x0, y0, dist: D } = field;
  let best = null;
  let bd = Infinity;
  for (let k = 0; k < cost.length; k++) {
    if (!(cost[k] < Infinity) || D[k] < minClear) continue;
    const x = x0 + ((k % dim) + 0.5) * res;
    const y = y0 + (((k / dim) | 0) + 0.5) * res;
    const d = Math.hypot(x - goal.x, y - goal.y);
    if (d < bd) { bd = d; best = { x, y, d }; }
  }
  return best;
}

/** Nearest point to `p` where the footprint fits (searching rings up to maxR metres). */
export function nearestFeasible(field, p, minClear, maxR = 0.6) {
  if (field.at(p.x, p.y) >= minClear) return { x: p.x, y: p.y };
  const step = field.res * 0.5;
  for (let r = step; r <= maxR; r += step) {
    const n = Math.max(8, Math.round((2 * Math.PI * r) / step));
    let bestP = null;
    let bestC = -1;
    for (let i = 0; i < n; i++) {
      const a = (i / n) * 2 * Math.PI;
      const x = p.x + r * Math.cos(a);
      const y = p.y + r * Math.sin(a);
      const c = field.at(x, y);
      if (c >= minClear && c > bestC) {
        bestC = c;
        bestP = { x, y };
      }
    }
    if (bestP) return bestP;
  }
  return null;
}
