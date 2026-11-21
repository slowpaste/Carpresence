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

const SPEED_TAU = 0.18; // s, ESC/motor speed response (as the simulator and planner assume)

export class LagPredictor {
  constructor() { this.history = []; } // [{t (local ms), v, k}] commands as sent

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
   * obs: last reported pose {x, y, theta, v}; ageMs: its age; uplinkMs: one-way delay to the
   * truck; cur: the input being given now {v, k}. Returns { ghost, path: [[x, y, theta]...],
   * horizonS } in world coordinates. Without history it simply extrapolates.
   */
  predict(obs, ageMs, uplinkMs, cur, { horizonS = 1.4, maxLen = 0.7, nowMs = performance.now(), dt = 0.02 } = {}) {
    let x = obs.x;
    let y = obs.y;
    let th = obs.theta;
    let v = obs.v || 0;
    // 1. Replay what is in flight: the truck at time (now − age + s) executes what was sent at (now − age + s − uplink)
    const tObs = nowMs - ageMs;
    const v0 = v;
    const headings = [[tObs, th]]; // [local ms, heading] along the replay, for headingAt()
    for (let s = 0; s < ageMs + uplinkMs; s += dt * 1000) {
      const cmd = this._cmdAt(tObs + s - uplinkMs);
      v += (cmd.v - v) * (1 - Math.exp(-dt / SPEED_TAU));
      th += v * cmd.k * dt;
      x += v * Math.cos(th) * dt;
      y += v * Math.sin(th) * dt;
      headings.push([tObs + s + dt * 1000, th]);
    }
    this._replay = { tObs, th0: obs.theta, v0, uplinkMs, headings };
    const ghost = { x, y, theta: th, v };
    // 2. The current input from there on
    const path = [[x, y, th]];
    let len = 0;
    for (let s = 0; s < horizonS && len < maxLen; s += dt) {
      v += ((cur?.v || 0) - v) * (1 - Math.exp(-dt / SPEED_TAU));
      th += v * (cur?.k || 0) * dt;
      x += v * Math.cos(th) * dt;
      y += v * Math.sin(th) * dt;
      len += Math.abs(v) * dt;
      path.push([x, y, th]);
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
