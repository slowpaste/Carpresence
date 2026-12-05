/**
 * Cockpit driving aids for manual driving over a laggy link (display + input side; the truck
 * side lives in the brain, assist.js and the firmware reflexes):
 *
 *  - lag measurement (ping/pong with the phone) and phone-clock stamps on control messages
 *  - assisted manual: the stick becomes a speed + turn request ("drive" intent)
 *  - prediction: ghost truck + upcoming path on the map, the path drawn on the camera picture,
 *    and the picture shifted by the predicted turn
 *  - a red glow on the camera view's edges where something is close to the body
 *  - a simulated link lag for the simulator, so all of the above can be tried and tuned there
 */

import { LagClock, LagPredictor, PredictionScore, projectGround, frameShift } from './predict.js';
import { ObstacleField, clearances, glowLevels, GlowSmoother, BODY_HALF_WIDTH } from './proximity.js';
import { AssistDriver, intentFromStick } from './assist.js';
import { SpeedCurve } from './speed-curve.js';
import { MotionModel } from './motion-model.js';
import { DEFAULT_VEHICLE, speedForThrottle, curvatureForSteering, shapeThrottle } from './navigation.js';

const PREFS_KEY = 'teleplisence.drivingAids.v1';

export class DrivingAids {
  constructor(vslam) {
    this.vslam = vslam;
    this.settings = { assist: true, holdSpeed: false, throttleResponse: 'even', predict: true, glow: true, simLagMs: 0 };
    try { Object.assign(this.settings, JSON.parse(localStorage.getItem(PREFS_KEY) || '{}')); } catch { /* storage off */ }
    this.clock = new LagClock();
    this.predictor = new LagPredictor();
    this.score = new PredictionScore();       // prediction vs what really happened
    this.glow = new GlowSmoother();
    this.obstacles = new ObstacleField();   // used when SLAM runs in this cockpit (sim / elsewhere)
    this.assist = new AssistDriver(vslam.vehicle);
    this._lastPingMs = 0;
    this._simQueue = [];                     // simulated uplink: delayed stick input
    this._simFrames = [];                    // simulated downlink: delayed camera frames + poses
    this._framePool = [];
    this.lastPrediction = null;
    this.brain = null;                       // latest brain_state data (live, brain on the phone)
    this.brainMs = -1e9;
  }

  save() { try { localStorage.setItem(PREFS_KEY, JSON.stringify(this.settings)); } catch { /* storage off */ } }

  /* ---------------- link ---------------- */

  /** Call every frame with the live WebSocket (or null). */
  tickPing(ws, nowMs) {
    if (!ws || ws.readyState !== WebSocket.OPEN || nowMs - this._lastPingMs < 1000) return;
    this._lastPingMs = nowMs;
    ws.send(JSON.stringify(this.clock.ping()));
  }

  /** Returns true if the message was ours. */
  onMessage(msg) {
    if (msg.type === 'pong') { this.clock.pong(msg); return true; }
    if (msg.type === 'brain_state' && msg.data) { this.brain = msg.data; this.brainMs = performance.now(); }
    return false;
  }

  /**
   * Adds the phone-clock send time and how long the message stays valid, so the phone can drop
   * stragglers. The allowance follows the measured link (half a round trip + 200 ms, 300..900 ms):
   * a steady delay is what prediction is for; only messages held up beyond it are stale.
   */
  stamp(obj) {
    const t = this.clock.phoneNow();
    if (t !== null) {
      obj.t = Math.round(t);
      // Late is better than nothing on a jittery link: the truck drops only really old frames
      obj.ttl = 1500;
    }
    return obj;
  }

  brainFresh(nowMs) { return this.brain && nowMs - this.brainMs < 600; }
  brainCanDrive(nowMs) { return this.brainFresh(nowMs) && Array.isArray(this.brain.caps) && this.brain.caps.includes('drive'); }

  /** One-way delay estimate (ms) for display / prediction. */
  lagMs(mode) {
    if (mode === 'sim') return this.settings.simLagMs / 2;
    return this.clock.rttMs !== null ? this.clock.rttMs / 2 : null;
  }

  /**
   * How long until input given now moves the truck (live). The phone plays control frames out at
   * the fastest recent transit + its pacing margin (phone status ble.pacingMs), then writes them
   * on a 20 ms tick; without that figure, half the round trip.
   */
  /**
   * The truck's learned driving model (brain_model from the brain on the phone): the ESC speed
   * curve, steering → curvature and the response times, so prediction, the path ribbon and local
   * planning use the measured truck. `veh` is this cockpit's vehicle model; null clears it (sim).
   */
  applyModel(msg, veh) {
    if (!msg) {
      delete veh.speedCurve; delete veh.motion; veh.steerTauS = DEFAULT_VEHICLE.steerTauS;
      this.predictor.taus = null;
      return;
    }
    if (msg.speedCurve) veh.speedCurve = SpeedCurve.fromJSON(msg.speedCurve);
    if (msg.motion) {
      veh.motion = MotionModel.fromJSON(msg.motion);
      const T = veh.motion.taus();
      veh.steerTauS = T.steer;
      this.predictor.taus = T;
    }
  }

  uplinkMs(phoneStatus) {
    const pacing = phoneStatus?.ble?.pacingMs;
    const minRtt = this.clock.samples.length ? Math.min(...this.clock.samples.map((s) => s.rtt)) : null;
    if (!Number.isFinite(pacing) || minRtt === null) return this.lagMs('live');
    return minRtt / 2 + pacing + 10;
  }

  /* ---------------- simulator link lag ---------------- */

  /** Simulated uplink: what the truck receives now from stick input given `upMs` ago. */
  simDelayInput(input, nowMs) {
    const up = this.settings.simLagMs / 2;
    if (up <= 0) { this._simQueue.length = 0; return input; }
    this._simQueue.push({ t: nowMs, input });
    let out = null;
    while (this._simQueue.length && nowMs - this._simQueue[0].t >= up) out = this._simQueue.shift().input;
    if (out) this._simDelayed = out;
    return this._simDelayed || { steering: 0, throttle: 0 };
  }

  /** Simulated downlink: store this frame, get back the one from `downMs` ago. */
  simDelayFrame(srcCanvas, pose, nowMs) {
    const down = this.settings.simLagMs / 2;
    if (down <= 0) { this._simFrames.length = 0; return { canvas: srcCanvas, pose: { ...pose }, ageMs: 0 }; }
    let c = this._framePool.pop();
    if (!c || c.width !== srcCanvas.width || c.height !== srcCanvas.height) {
      c = document.createElement('canvas');
      c.width = srcCanvas.width;
      c.height = srcCanvas.height;
    }
    c.getContext('2d').drawImage(srcCanvas, 0, 0);
    this._simFrames.push({ t: nowMs, canvas: c, pose: { x: pose.x, y: pose.y, theta: pose.theta, v: pose.v } });
    while (this._simFrames.length > 2 && nowMs - this._simFrames[1].t >= down) this._framePool.push(this._simFrames.shift().canvas);
    const f = this._simFrames[0];
    return { canvas: f.canvas, pose: f.pose, ageMs: nowMs - f.t };
  }

  /* ---------------- driving ---------------- */

  /** The trigger / stick throttle as sent, per the throttle response setting (navigation.js). */
  shapeThrottle(t, crawl) { return shapeThrottle(t, crawl, this.vslam.vehicle, this.settings.throttleResponse || 'even'); }

  intent(steering, throttle, crawl) { return intentFromStick(steering, throttle, crawl, this.vslam.vehicle, Boolean(this.settings.holdSpeed)); }

  /** What the truck will do with a raw command (no assist in between): ESC speed + curvature. */
  commandMotion(steering, throttle, crawl) {
    const veh = this.vslam.vehicle;
    return { v: speedForThrottle(throttle, crawl, veh), k: curvatureForSteering(steering, veh) };
  }

  /**
   * The commands the brain on the phone really sent (brain_state.sent), as [{t, v, k}] with t the
   * local (performance.now) time each takes effect on the truck: phone time → local, plus the
   * phone → truck Bluetooth delay. Null without a fresh report or a synced clock.
   */
  brainActual(nowMs, phoneStatus, crawl) {
    const sent = this.brain?.sent, off = this.clock.offsetMs;
    if (!this.brainFresh(nowMs) || !Array.isArray(sent) || !sent.length || !this.clock.ready || !Number.isFinite(off)) return null;
    const pacing = phoneStatus?.ble?.pacingMs;
    const toLocal = performance.now() - Date.now() - off + (Number.isFinite(pacing) ? pacing + 10 : 30);
    return sent.map(([t, steering, throttle]) => ({ t: t + toLocal, ...this.commandMotion(steering, throttle, crawl) }));
  }

  /**
   * What the truck will do with the stick, assist on the phone in between: its reversing steering
   * with the trailer (the controller's, not the stick's), the side push it adds going forward, and
   * the speed it holds back to near obstacles. From its latest report; `raw` without one.
   */
  remoteAssistMotion(raw, steering, throttle, crawl, nowMs) {
    const a = this.brain?.assist;
    if (!this.brainFresh(nowMs) || !Array.isArray(a?.out) || Math.abs(throttle) < 0.005) return raw;
    const veh = this.vslam.vehicle;
    const k = a.trailerSteer && throttle < 0 ? curvatureForSteering(a.out[0], veh)
      : curvatureForSteering(Math.max(-1, Math.min(1, steering + (a.push || 0))), veh);
    let v = raw.v;
    if (a.limited && a.out[1] * throttle > 0) {
      const vCap = Math.abs(speedForThrottle(a.out[1], crawl, veh));
      v = Math.sign(v) * Math.min(Math.abs(v), vCap);
    }
    return { ...raw, v, k };
  }

  /** Local assisted driving (SLAM in this cockpit). */
  localAssist(intent, crawl, dt, nowMs, trailer = null) {
    const pose = this.vslam.pose;
    return this.assist.step(intent, { vMeas: pose.v || 0, pose, points: this.obstacles.bodyPoints(pose, nowMs), crawl, dt, trailer });
  }

  /**
   * Prediction for this frame. obs: last pose the operator has seen; ageMs: its age; upMs: delay
   * until the truck acts on input given now; cur: current intent {v, k}.
   */
  predict(obs, ageMs, upMs, cur, nowMs, actual = null) {
    this.predictor.record(cur.v, cur.k, nowMs);
    if (!this.settings.predict) { this.vslam.ghost = null; this.lastPrediction = null; return null; }
    const p = this.predictor.predict(obs, ageMs, upMs, cur, { nowMs, actual });
    this.score.update(nowMs, nowMs - ageMs, obs, p.ghost, upMs);
    const moving = Math.abs(p.ghost.v) > 0.01 || Math.abs(cur.v) > 0.005 || Math.hypot(p.ghost.x - obs.x, p.ghost.y - obs.y) > 0.01;
    this.vslam.ghost = moving ? { x: p.ghost.x, y: p.ghost.y, theta: p.ghost.theta, path: p.path.filter((_, i) => i % 3 === 0).map(([x, y]) => [x, y]) } : null;
    this.lastPrediction = { ...p, obs, moving };
    return this.lastPrediction;
  }

  /** Clearances: from the brain (live, brain on the phone) or this cockpit's own sensors. */
  clearances(nowMs) {
    if (this.brainFresh(nowMs) && this.brain.prox) {
      const b = this.brain.prox;
      const f = (d) => (d === null || d === undefined ? Infinity : d);
      return { front: f(b.front), left: f(b.left), right: f(b.right), rear: f(b.rear) };
    }
    if (!this.obstacles.hasData(nowMs)) return null;
    return clearances(this.obstacles.bodyPoints(this.vslam.pose, nowMs));
  }

  /* ---------------- drawing ---------------- */

  /** Horizontal shift (px) for the camera picture: the turn predicted since it was taken. */
  pictureShift(W, frameCapturedMs = null) {
    const p = this.lastPrediction;
    if (!this.settings.predict || !p || !p.moving) return 0;
    const th0 = frameCapturedMs !== null ? this.predictor.headingAt(frameCapturedMs) : null;
    return frameShift(th0 ?? p.obs.theta, p.ghost.theta, W);
  }

  /**
   * Path ribbon on the camera picture: from the predicted position on, as wide as the truck,
   * fading with distance; a red bar where assisted driving would stop.
   */
  drawPath(ctx, W, H, freeM = null) {
    const p = this.lastPrediction;
    if (!this.settings.predict || !p || !p.moving || p.path.length < 2) return;
    const view = { x: p.obs.x, y: p.obs.y, theta: p.ghost.theta }; // picture already turned to the predicted heading
    const edge = (side) => p.path.map(([x, y, th]) => projectGround(x - Math.sin(th) * side, y + Math.cos(th) * side, view, W, H));
    const L = edge(BODY_HALF_WIDTH);
    const R = edge(-BODY_HALF_WIDTH);
    ctx.save();
    for (let i = 0; i < p.path.length - 1; i++) {
      const a = L[i], b = L[i + 1], c = R[i + 1], d = R[i];
      if (!a || !b || !c || !d) continue;
      const fade = 1 - i / p.path.length;
      ctx.fillStyle = `rgba(250, 204, 21, ${(0.10 + 0.22 * fade).toFixed(3)})`;
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.lineTo(c[0], c[1]); ctx.lineTo(d[0], d[1]); ctx.closePath(); ctx.fill();
    }
    ctx.lineWidth = 2;
    ctx.strokeStyle = 'rgba(250, 204, 21, 0.9)';
    for (const E of [L, R]) {
      ctx.beginPath();
      let on = false;
      for (const q of E) { if (!q) { on = false; continue; } if (on) ctx.lineTo(q[0], q[1]); else { ctx.moveTo(q[0], q[1]); on = true; } }
      ctx.stroke();
    }
    // Where the input lands: a line across at the ghost
    const g0 = projectGround(p.ghost.x - Math.sin(p.ghost.theta) * BODY_HALF_WIDTH, p.ghost.y + Math.cos(p.ghost.theta) * BODY_HALF_WIDTH, view, W, H);
    const g1 = projectGround(p.ghost.x + Math.sin(p.ghost.theta) * BODY_HALF_WIDTH, p.ghost.y - Math.cos(p.ghost.theta) * BODY_HALF_WIDTH, view, W, H);
    if (g0 && g1) { ctx.setLineDash([4, 3]); ctx.beginPath(); ctx.moveTo(g0[0], g0[1]); ctx.lineTo(g1[0], g1[1]); ctx.stroke(); ctx.setLineDash([]); }
    // Assist stop point along the path
    if (Number.isFinite(freeM) && freeM < 0.8) {
      let s = 0;
      for (let i = 1; i < p.path.length; i++) {
        s += Math.hypot(p.path[i][0] - p.path[i - 1][0], p.path[i][1] - p.path[i - 1][1]);
        if (s >= freeM && L[i] && R[i]) {
          ctx.strokeStyle = 'rgba(244, 63, 94, 0.95)';
          ctx.lineWidth = 4;
          ctx.beginPath(); ctx.moveTo(L[i][0], L[i][1]); ctx.lineTo(R[i][0], R[i][1]); ctx.stroke();
          break;
        }
      }
    }
    ctx.restore();
  }

  /** Red glow on the edges toward close obstacles. Returns the smoothed levels. */
  drawGlow(ctx, W, H, c, steering, v, dt) {
    const target = this.settings.glow && c ? glowLevels(c, steering, v) : null;
    const g = this.glow.step(target, dt);
    if (!this.settings.glow) return g;
    const band = (lvl) => Math.min(W, H) * (0.06 + 0.10 * lvl);
    const paint = (lvl, x0, y0, x1, y1, rx, ry, rw, rh) => {
      if (lvl <= 0) return;
      const gr = ctx.createLinearGradient(x0, y0, x1, y1);
      gr.addColorStop(0, `rgba(244, 63, 94, ${(0.25 + 0.55 * lvl).toFixed(3)})`);
      gr.addColorStop(1, 'rgba(244, 63, 94, 0)');
      ctx.fillStyle = gr;
      ctx.fillRect(rx, ry, rw, rh);
    };
    ctx.save();
    const bl = band(g.left), br = band(g.right), bf = band(g.front), bb = band(g.rear);
    paint(g.left, 0, 0, bl, 0, 0, 0, bl, H);
    paint(g.right, W, 0, W - br, 0, W - br, 0, br, H);
    paint(g.front, 0, H, 0, H - bf, 0, H - bf, W, bf);
    // Rear: never in view, so a glow in both bottom corners
    if (g.rear > 0) {
      for (const cx of [0, W]) {
        const rg = ctx.createRadialGradient(cx, H, 0, cx, H, bb * 2.2);
        rg.addColorStop(0, `rgba(244, 63, 94, ${(0.3 + 0.5 * g.rear).toFixed(3)})`);
        rg.addColorStop(1, 'rgba(244, 63, 94, 0)');
        ctx.fillStyle = rg;
        ctx.fillRect(cx === 0 ? 0 : W - bb * 2.2, H - bb * 2.2, bb * 2.2, bb * 2.2);
      }
    }
    ctx.restore();
    return g;
  }
}
