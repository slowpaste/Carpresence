/**
 * Netcode-style lag hiding for the cockpit (display only: nothing here ever drives the truck).
 *
 *  - LagClock: ping/pong with the phone → round-trip time and the phone-clock offset, so control
 *    messages can carry the phone's time (the phone drops stale ones) and pose updates can be aged.
 *  - LagPredictor: like client-side prediction in games. The last pose the truck reported is
 *    `age` old, and what the operator does now reaches it `uplink` later; replaying the commands
 *    already in flight from that pose gives where the truck will be when the current input lands
 *    (the "ghost"), and continuing the current input from there gives the path it is about to take.
 *  - projectGround / frameShift: draw that path on the camera picture, and shift the (old) picture
 *    by the predicted turn so turning feels immediate (VR-style reprojection).
 */

import { LAYOUT, SPEC } from './vehicle-spec.js';
import { advanceMidpoint } from './vehicle-kinematics.js';

export class LagClock {
  constructor() {
    this.samples = [];   // [{rtt, offset}]
    this.rttMs = null;
    this.offsetMs = null; // phone clock − local clock
    this._sent = new Map();
    this._seq = 0;
  }

  /** Message to send now (every ~1 s). */
  ping() {
    const id = ++this._seq;
    const t = Date.now();
    this._sent.set(id, t);
    if (this._sent.size > 20) this._sent.delete(this._sent.keys().next().value);
    return { type: 'ping', id, t };
  }

  /** Handle {type:'pong', id, t, phone}. */
  pong(msg) {
    const t0 = this._sent.get(msg.id) ?? msg.t;
    this._sent.delete(msg.id);
    if (!Number.isFinite(t0) || !Number.isFinite(msg.phone)) return;
    const t1 = Date.now();
    const rtt = t1 - t0;
    this.samples.push({ rtt, offset: msg.phone - (t0 + rtt / 2) });
    if (this.samples.length > 8) this.samples.shift();
    const sorted = [...this.samples].sort((a, b) => a.rtt - b.rtt);
    this.rttMs = sorted[sorted.length >> 1].rtt;   // median
    this.offsetMs = sorted[0].offset;              // offset from the least-delayed exchange
    this.lastPongMs = t1;
  }

  get ready() { return this.offsetMs !== null && Date.now() - (this.lastPongMs || 0) < 5000; }
  /** Phone-clock "now" (ms), or null before the first pong. */
  phoneNow() { return this.ready ? Date.now() + this.offsetMs : null; }
  /** How old a phone-clock timestamp is (ms), or null. */
  ageOf(phoneMs) { return this.ready && Number.isFinite(phoneMs) ? Math.max(0, Date.now() + this.offsetMs - phoneMs) : null; }
}

// Response times until the brain has learned the truck's own (motion-model.js, via brain_model)
const DEFAULT_TAUS = { up: 0.18, down: 0.18, steer: 0.08 };

export class LagPredictor {
  constructor() {
    this.history = []; // [{t (local ms), v, k}] commands as sent
    this.taus = null;  // learned {up, down, steer} (s), or null for the defaults
  }

  /** One step of the truck's response: speed toward cmd.v (up / down rates), curvature toward cmd.k (servo lag). */
  _step(s, cmd, dt) {
    const T = this.taus || DEFAULT_TAUS;
    const faster = Math.abs(cmd.v) > Math.abs(s.v) && cmd.v * s.v >= 0;
    s.v += (cmd.v - s.v) * (1 - Math.exp(-dt / (faster ? T.up : T.down)));
    s.k += (cmd.k - s.k) * (1 - Math.exp(-dt / T.steer));
    const next=advanceMidpoint(s.x,s.y,s.th,s.v*dt,s.v*s.k*dt);
    s.x=next[0];s.y=next[1];s.th=next[2];
  }

  record(v, k, tMs = performance.now()) {
    this.history.push({ t: tMs, v, k });
    while (this.history.length && tMs - this.history[0].t > 3000) this.history.shift();
  }

  _cmdAt(t) {
    let c = { v: 0, k: 0 };
    for (const h of this.history) { if (h.t <= t) c = h; else break; }
    return c;
  }

  /**
   * What the truck executes at local time tExec: what was really sent to it, where the brain has
   * reported that (`actual`: [{t: local ms it takes effect, v, k}]), else this cockpit's history
   * at tExec − uplink.
   */
  _execAt(tExec, uplinkMs, actual) {
    if (actual?.length && tExec >= actual[0].t && tExec <= actual[actual.length - 1].t + 40) {
      let c = actual[0];
      for (const a of actual) { if (a.t <= tExec) c = a; else break; }
      return c;
    }
    return this._cmdAt(tExec - uplinkMs);
  }

  /**
   * obs: last reported pose {x, y, theta, v}; ageMs: its age; uplinkMs: one-way delay to the
   * truck; cur: the input being given now {v, k}. Returns { ghost, path: [[x, y, theta]...],
   * horizonS } in world coordinates. Without history it simply extrapolates.
   */
  predict(obs, ageMs, uplinkMs, cur, { horizonS = 1.4, maxLen = 0.7, nowMs = performance.now(), dt = 0.02, actual = null } = {}) {
    const tObs = nowMs - ageMs;
    // The wheels at the observed moment: where the command then had steered them
    const s = { x: obs.x, y: obs.y, th: obs.theta, v: obs.v || 0, k: this._execAt(tObs, uplinkMs, actual).k };
    const v0 = s.v;
    // 1. Replay what is in flight: the truck at time (now − age + s) executes what was sent at (now − age + s − uplink)
    const headings = [[tObs, s.th]]; // [local ms, heading] along the replay, for headingAt()
    for (let e = 0; e < ageMs + uplinkMs; e += dt * 1000) {
      this._step(s, this._execAt(tObs + e, uplinkMs, actual), dt);
      headings.push([tObs + e + dt * 1000, s.th]);
    }
    this._replay = { tObs, th0: obs.theta, v0, uplinkMs, headings };
    const ghost = { x: s.x, y: s.y, theta: s.th, v: s.v };
    // 2. The current input from there on
    const path = [[s.x, s.y, s.th]];
    const c = { v: cur?.v || 0, k: cur?.k || 0 };
    let len = 0;
    for (let e = 0; e < horizonS && len < maxLen; e += dt) {
      this._step(s, c, dt);
      len += Math.abs(s.v) * dt;
      path.push([s.x, s.y, s.th]);
    }
    return { ghost, path, horizonS };
  }

  /**
   * The truck's heading at local time `tMs` along the last prediction: interpolated in the replay
   * after the observed pose, and wound back from it (at the observed speed) before. Used to turn
   * each camera frame by what happened since *it* was taken, so frames arriving unevenly don't
   * make the picture jump.
   */
  headingAt(tMs) {
    const r = this._replay;
    if (!r) return null;
    const h = r.headings;
    if (tMs >= r.tObs) {
      for (let i = 1; i < h.length; i++) {
        if (h[i][0] >= tMs) {
          const f = (tMs - h[i - 1][0]) / (h[i][0] - h[i - 1][0] || 1);
          return h[i - 1][1] + f * (h[i][1] - h[i - 1][1]);
        }
      }
      return h[h.length - 1][1];
    }
    let th = r.th0;
    const step = 20;
    for (let t = r.tObs; t > tMs; t -= step) th -= r.v0 * this._cmdAt(t - r.uplinkMs).k * (Math.min(step, t - tMs) / 1000);
    return th;
  }
}

/** Camera model for drawing on the (mirror-corrected, 16:10) picture. */
export const CAMERA = {
  x: LAYOUT.camera[0],
  z: LAYOUT.camera[2],
  hfovRad: (SPEC.cameraHfovDeg * Math.PI) / 180,
  pitchUpRad: LAYOUT.cameraPitchUpRad || 0,
};

/**
 * World ground point → canvas pixel, for a camera on the truck at `view` {x, y, theta}, on a W×H
 * picture. Null if behind or too close to the camera.
 */
export function projectGround(px, py, view, W, H, z = 0) {
  const c = Math.cos(view.theta);
  const s = Math.sin(view.theta);
  const dx = px - view.x;
  const dy = py - view.y;
  const bx = c * dx + s * dy - CAMERA.x; // forward of the camera
  const by = -s * dx + c * dy;           // left
  const bz = z - CAMERA.z;               // up, relative to the camera
  const cp = Math.cos(CAMERA.pitchUpRad);
  const sp = Math.sin(CAMERA.pitchUpRad);
  const fwd = bx * cp + bz * sp;
  const up = -bx * sp + bz * cp;
  if (fwd < 0.03) return null;
  const f = W / 2 / Math.tan(CAMERA.hfovRad / 2);
  return [W / 2 - (f * by) / fwd, H / 2 - (f * up) / fwd];
}

/** Horizontal pixel shift that turns a picture taken at heading θ0 into one at θ1. */
export function frameShift(theta0, theta1, W) {
  let d = theta1 - theta0;
  d = Math.atan2(Math.sin(d), Math.cos(d));
  const f = W / 2 / Math.tan(CAMERA.hfovRad / 2);
  // Turning left (CCW, +) moves the scene right in the picture
  return Math.max(-0.3 * W, Math.min(0.3 * W, f * Math.tan(d)));
}

/**
 * How well the prediction matches what really happened. Every predicted position (the ghost:
 * where the truck will be when the input given now reaches it) is kept with the time it is for;
 * when a pose for that time arrives, the distance between them is the prediction's error. The
 * same distance from the pose the operator was looking at when the ghost was made is what an
 * unpredicted picture is off by, for comparison. Only while moving; the last 10 s.
 */
export class PredictionScore {
  constructor(windowMs = 10000) { this.windowMs = windowMs; this.reset(); }
  reset() { this.ghosts = []; this.samples = []; this._lastObsT = null; this._lastKeepT = -Infinity; }

  /** Each frame: nowMs; obsT: local time of the pose obs; ghost {x,y,theta} for nowMs + upMs. */
  update(nowMs, obsT, obs, ghost, upMs) {
    if (this._lastObsT === null || Math.abs(obsT - this._lastObsT) > 5) {
      this._lastObsT = obsT;
      // The prediction for exactly obsT: between the two kept either side (at most 200 ms apart)
      let best = null;
      const G = this.ghosts, i = G.findIndex((g) => g.t >= obsT);
      if (i > 0 && G[i].t - G[i - 1].t <= 200) {
        const a = G[i - 1], b = G[i], f = (obsT - a.t) / (b.t - a.t || 1), L = (u, w) => u + f * (w - u);
        const La = (u, w) => u + f * Math.atan2(Math.sin(w - u), Math.cos(w - u));
        best = { x: L(a.x, b.x), y: L(a.y, b.y), theta: La(a.theta, b.theta), bx: L(a.bx, b.bx), by: L(a.by, b.by), bth: La(a.bth, b.bth) };
      }
      if (best) {
        const base = Math.hypot(best.bx - obs.x, best.by - obs.y);
        if (base > 0.005) {
          const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
          this.samples.push({ t: nowMs, err: Math.hypot(best.x - obs.x, best.y - obs.y), base,
            head: Math.abs(wrap(best.theta - obs.theta)), headBase: Math.abs(wrap(best.bth - obs.theta)) });
        }
      }
    }
    if (ghost && nowMs - this._lastKeepT >= 15) {
      this._lastKeepT = nowMs;
      this.ghosts.push({ t: nowMs + upMs, x: ghost.x, y: ghost.y, theta: ghost.theta, bx: obs.x, by: obs.y, bth: obs.theta });
    }
    while (this.ghosts.length && this.ghosts[0].t < nowMs - 3000) this.ghosts.shift();
    while (this.samples.length && this.samples[0].t < nowMs - this.windowMs) this.samples.shift();
  }

  /** {n, errCm, baseCm, headDeg, headBaseDeg} (means over the window), or null with too few. */
  summary() {
    const S = this.samples;
    if (S.length < 5) return null;
    const m = (f) => S.reduce((a, x) => a + f(x), 0) / S.length;
    return { n: S.length, errCm: +(m((x) => x.err) * 100).toFixed(1), baseCm: +(m((x) => x.base) * 100).toFixed(1),
      headDeg: +(m((x) => x.head) * 180 / Math.PI).toFixed(1), headBaseDeg: +(m((x) => x.headBase) * 180 / Math.PI).toFixed(1) };
  }
}
