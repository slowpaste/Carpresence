/**
 * Sensor stream for the server mapper (mapper/ on the NAS, RTAB-Map). While the cockpit runs the
 * simulator on a link that stores it (the relay, or server.py locally), the simulated truck's raw
 * sensors go out in exactly the messages the phone sends - D500 turns as {type:'lidar', a, d, i, t,
 * dur} (angles in 0.01°, distances in mm, the way the ESP32 forwards them) and {type:'imu', data}
 * in the vehicle frame - batched as {type:'map_feed', session, m:[...]} five times a second.
 * The relay appends them to the stream the mapper follows (relay.py StreamStore), under a source of
 * its own per user, so simulated drives never end up in the truck's map.
 */
import { D500_ZERO_YAW_RAD } from './brain-link.js';

const SEND_MS = 200;
const MAX_QUEUE = 400;   // ~4 s: a link that can't keep up loses the oldest, never blocks the sim

export class MapFeed {
  constructor() {
    this.enabled = true;
    this.session = `sim-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 7)}`;
    this.queue = [];
    this.lastSend = -1e9;
    this.seq = 0;
    this.sent = { batches: 0, lidar: 0, imu: 0, dropped: 0 };
    this._metaSent = false;
    this.ws = null;
    this.active = false;
  }

  /** Own socket to the link (relay or server.py), open while the simulator runs with the feed on. */
  setActive(on) {
    on = Boolean(on && this.enabled);
    if (on === this.active) return;
    this.active = on;
    if (on) this._connect();
    else { const ws = this.ws; this.ws = null; this.queue = []; try { ws?.close(); } catch { /* gone */ } }
  }

  _connect() {
    if (!this.active) return;
    const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
    const ws = new WebSocket(`${proto}//${location.host}/ws?role=operator&feed=1`);
    this.ws = ws;
    ws.onclose = () => { if (this.ws === ws) setTimeout(() => { if (this.ws === ws) this._connect(); }, 3000); };
    ws.onerror = () => {};
    ws.onmessage = () => {}; // the link's own messages (phone_status ...) are not for the feed
  }

  /** 'off' | 'connecting…' | 'sending' (for the cockpit) */
  status() {
    if (!this.active) return 'off';
    return this.ws?.readyState === WebSocket.OPEN ? 'sending' : 'connecting…';
  }

  /** A raw D500 turn: [[relAngle (rad, + left), distM (0 = no return), intensity], ...], t = last point. */
  lidar(turn, t, dur = 0.1) {
    if (!this.active || !turn?.length || !Number.isFinite(t)) return;
    const a = new Array(turn.length), d = new Array(turn.length), i = new Array(turn.length);
    for (let k = 0; k < turn.length; k++) {
      const [rel, dist, inten] = turn[k];
      // brain-link.js lidarToScan reads rel = -(a/100)° + D500_ZERO_YAW_RAD
      let deg = ((D500_ZERO_YAW_RAD - rel) * 180) / Math.PI;
      deg = ((deg % 360) + 360) % 360;
      a[k] = Math.round(deg * 100) % 36000;
      d[k] = Math.round(dist * 1000);
      i[k] = Math.round(inten || 0);
    }
    this._push({ type: 'lidar', seq: ++this.seq, rpm: Math.round(60 / dur), t: +t.toFixed(4), dur, clk: 'sim', a, d, i });
    this.sent.lidar++;
  }

  /** One IMU sample (vehicle frame: x forward, y left, z up; gyro rad/s, accel m/s²). */
  imu(t, s) {
    if (!this.active || !s?.gyro || !s?.accel || !Number.isFinite(t)) return;
    const r = (v) => +v.toFixed(5);
    this._push({ type: 'imu', data: { t: +t.toFixed(4), frame: 'vehicle',
      gyro: { x: r(s.gyro.x), y: r(s.gyro.y), z: r(s.gyro.z) },
      accel: { x: r(s.accel.x), y: r(s.accel.y), z: r(s.accel.z) } } });
    this.sent.imu++;
  }

  _push(m) {
    if (this.queue.length >= MAX_QUEUE) { this.queue.shift(); this.sent.dropped++; }
    this.queue.push(m);
  }

  /** Sends what has queued up, at most every SEND_MS, on an open socket. */
  flush(nowMs) {
    const ws = this.ws;
    if (!this.active || !ws || ws.readyState !== WebSocket.OPEN) { this.queue.length = 0; return; }
    if (nowMs - this.lastSend < SEND_MS || !this.queue.length) return;
    // A link that is already backed up: skip this round rather than pile on
    if (ws.bufferedAmount > 512 * 1024) return;
    this.lastSend = nowMs;
    const m = this.queue;
    if (!this._metaSent) {
      m.unshift({ type: 'feed_meta', source: 'simulator', lidar: 'D500', lidarZ: 0.11, imuFrame: 'vehicle', clock: 'sim' });
      this._metaSent = true;
    }
    this.queue = [];
    ws.send(JSON.stringify({ type: 'map_feed', session: this.session, m }));
    this.sent.batches++;
  }

  /** A new simulated drive (reset, new room): the mapper starts a new session. */
  newSession() {
    this.session = `sim-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 7)}`;
    this.queue = [];
    this._metaSent = false;
  }
}
