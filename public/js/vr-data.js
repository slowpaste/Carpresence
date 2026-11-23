/**
 * VR view data link: the same operator socket the cockpit uses (/ws?role=operator, same origin, so
 * the relay's session cookie authenticates it), feeding a display replica of the brain's SLAM state
 * (brain-link.js) plus timestamped pose history and decoded camera frames.
 *
 * The brain sends brain_state ~10 Hz and its map ~1 Hz; the phone sends JPEG frames ~15 Hz. All of
 * them arrive jittery over the internet, so the view samples the pose history a little in the past
 * (sample(t)) and picks the camera frame that matches that moment (frameFor(t)).
 */

import { MonocularIMUVSLAM } from './vslam.js';
import { makeReplica, applyBrainState, applyBrainMap, isBrainMap } from './brain-link.js';

const HISTORY_N = 120;           // ~12 s of brain_state
const FRAMES_N = 8;              // decoded frames kept for pose matching

/** A brain_state for a camera frame arrives this much after the frame (brain processing time). */
export const FRAME_POSE_LAG_MS = 40;

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

export class VrLink {
  constructor({ url } = {}) {
    const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
    this.url = url || `${proto}//${location.host}/ws?role=operator`;
    this.vslam = new MonocularIMUVSLAM();
    makeReplica(this.vslam);
    this.hist = [];
    this.frames = [];
    this.mapSeq = 0;
    this.heightRange = null;
    this.last = { state: -1e9, map: -1e9, frame: -1e9, open: -1e9 };
    this.counts = { states: 0, maps: 0, frames: 0, msgs: 0, reconnects: 0 };
    this.state = 'connecting';
    this.brain = null;           // last brain_state extras (autonomy, perf …)
    this.onJson = null;          // every JSON message (vr-drive.js: pongs, assist caps)
    this._decoding = false;
    this._backoff = 500;
    this._connect();
    // Ask a cockpit running the simulator to share it (sim-share.js) whenever no real truck's
    // brain is publishing; the cockpit only uploads while someone asks
    setInterval(() => {
      const ws = this.ws;
      const real = this.brain && !this.brain.sim && performance.now() - this.last.state < 3000;
      if (ws && ws.readyState === WebSocket.OPEN && !real) ws.send(JSON.stringify({ type: 'sim_watch' }));
    }, 2000);
  }

  _connect() {
    let ws;
    try { ws = new WebSocket(this.url); } catch { this._retry(); return; }
    ws.binaryType = 'arraybuffer';
    this.ws = ws;
    this.state = 'connecting';
    ws.onopen = () => { this.state = 'open'; this.last.open = performance.now(); this._backoff = 500; };
    ws.onclose = () => { if (this.ws === ws) { this.ws = null; this.state = 'down'; this._retry(); } };
    ws.onerror = () => {};
    ws.onmessage = (ev) => this._onMessage(ev.data);
  }

  _retry() {
    this.counts.reconnects++;
    setTimeout(() => this._connect(), this._backoff);
    this._backoff = Math.min(8000, this._backoff * 2);
  }

  _onMessage(data) {
    this.counts.msgs++;
    const now = performance.now();
    if (data instanceof ArrayBuffer) {
      if (isBrainMap(data)) {
        try { applyBrainMap(this.vslam, data); } catch (e) { console.warn('bad map', e); return; }
        this.mapSeq++;
        this.counts.maps++;
        this.last.map = now;
      } else if (data.byteLength > 2 && new Uint8Array(data, 0, 2)[0] === 0xff && new Uint8Array(data, 0, 2)[1] === 0xd8) {
        if (this._decoding) return;
        this._decoding = true;
        createImageBitmap(new Blob([data], { type: 'image/jpeg' }))
          .then((bmp) => this._pushFrame(bmp, now))
          .catch(() => {})
          .finally(() => { this._decoding = false; });
      }
      return;
    }
    let msg;
    try { msg = JSON.parse(data); } catch { return; }
    if (this.onJson) try { this.onJson(msg); } catch (e) { console.warn(e); }
    if (msg.type === 'brain_state' && msg.data && msg.data.pose) {
      try { applyBrainState(this.vslam, msg.data); } catch { /* partial state */ }
      const p = msg.data.pose, a = msg.data.attitude || {};
      const prev = this.hist[this.hist.length - 1];
      // Unwrapped heading, so interpolation and smoothing never spin the long way round
      let th = p.theta;
      if (prev) th = prev.theta + wrap(p.theta - prev.theta);
      this.hist.push({ t: now, x: p.x, y: p.y, z: p.z || 0, theta: th, pitch: a.pitch || 0, roll: a.roll || 0 });
      if (this.hist.length > HISTORY_N) this.hist.shift();
      if (msg.data.heightRange) this.heightRange = msg.data.heightRange;
      this.brain = msg.data;
      this.counts.states++;
      this.last.state = now;
    }
  }

  _pushFrame(bmp, t) {
    this.frames.push({ t, bmp, w: bmp.width, h: bmp.height, seq: ++this.counts.frames });
    while (this.frames.length > FRAMES_N) this.frames.shift().bmp.close?.();
    this.last.frame = performance.now();
  }

  hasPose() { return this.hist.length > 0; }

  /** Pose (x, y, z, theta, pitch, roll) at arrival time t, interpolated; clamped to the history. */
  sample(t) {
    const h = this.hist;
    if (!h.length) return null;
    if (t >= h[h.length - 1].t) return { ...h[h.length - 1] };
    if (t <= h[0].t) return { ...h[0] };
    let i = h.length - 1;
    while (i > 0 && h[i - 1].t > t) i--;
    const a = h[i - 1], b = h[i];
    const f = (t - a.t) / Math.max(1e-3, b.t - a.t);
    const L = (k) => a[k] + (b[k] - a[k]) * f;
    return { t, x: L('x'), y: L('y'), z: L('z'), theta: L('theta'), pitch: L('pitch'), roll: L('roll') };
  }

  /**
   * The newest frame whose pose is known by render time t (its brain_state arrives
   * FRAME_POSE_LAG_MS after it). Without a live brain: simply the newest frame.
   */
  frameFor(t) {
    const fr = this.frames;
    if (!fr.length) return null;
    const brainLive = performance.now() - this.last.state < 1500;
    if (!brainLive) return fr[fr.length - 1];
    for (let i = fr.length - 1; i >= 0; i--) if (fr[i].t + FRAME_POSE_LAG_MS <= t) return fr[i];
    return fr[0];
  }

  /** Human-readable link status lines + a severity ('ok' | 'warn' | 'bad'). */
  status(now = performance.now()) {
    const age = (t) => (t < 0 ? 'never' : `${((now - t) / 1000).toFixed(1)} s`);
    const issues = [];
    if (this.state !== 'open') issues.push(this.state === 'connecting' ? 'connecting…' : 'link down, retrying');
    else {
      if (now - this.last.state > 2000) issues.push(this.counts.states ? `no brain state for ${age(this.last.state)}` : 'no truck or simulator yet: drive the real truck, or open the cockpit in simulator mode (Capture menu: "Share the simulator with VR viewers")');
      if (now - this.last.frame > 2000) issues.push(this.counts.frames ? `no camera for ${age(this.last.frame)}` : 'no camera frames yet');
      if (now - this.last.map > 5000) issues.push(this.counts.maps ? `map stale (${age(this.last.map)})` : 'no map yet');
    }
    const level = this.state !== 'open' ? 'bad' : issues.length ? 'warn' : 'ok';
    const live = this.brain?.sim ? 'live · simulator (shared by a cockpit)' : 'live';
    return { level, text: issues.length ? issues.join(' · ') : live, ages: { state: age(this.last.state), map: age(this.last.map), frame: age(this.last.frame) } };
  }
}
