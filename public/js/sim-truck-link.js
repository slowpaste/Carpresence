/**
 * The simulator as the truck, for testing a brain on another page or machine (desktop.html)
 * without hardware. The cockpit in simulator mode connects to the dev server (server.py) as the
 * phone and sends what the phone app sends:
 *
 *   binary JPEG                 camera, ~15 fps (the 16:10 driving picture)
 *   {type:'imu', data}          every frame, vehicle frame (same as ImuSource.kt)
 *   {type:'lidar', a, d}        one D500 revolution ~10× a second, sensor angles (0.01°, clockwise)
 *   {type:'ble_telemetry', data} ESC/servo pulses and the perimeter ToFs, ~20× a second
 *
 * and takes the brain's {type:'control', packet} frames back: while they are fresh and nobody is
 * steering here, they drive the simulated ESP32 (autonomy, assisted manual on the brain).
 *
 * A second socket joins as an operator, so the brain counts someone watching (it only drives
 * autonomously then). Its traffic is ignored.
 */

import { D500_ZERO_YAW_RAD } from './brain-link.js';

const JPEG_EVERY_MS = 66;
const LIDAR_EVERY_MS = 100;
const LIDAR_RAYS = 450;
const TELEMETRY_EVERY_MS = 50;
const CONTROL_FRESH_MS = 300;

export class SimTruckLink {
  constructor() {
    this.enabled = false;
    this.ws = null;
    this.watch = null;
    this.state = 'off';
    this.brainPacket = null;
    this.brainPacketMs = -1e9;
    this._jpegBusy = false;
    this._last = { jpeg: 0, lidar: 0, tel: 0, tof8: 0 };
    this._tof8Seq = 0;
    this.sent = { frames: 0, scans: 0 };
  }

  setEnabled(on) {
    this.enabled = on;
    if (on) this._connect();
    else {
      for (const s of [this.ws, this.watch]) { if (s) { s.onclose = null; s.close(); } }
      this.ws = this.watch = null;
      this.state = 'off';
      this.brainPacket = null;
    }
  }

  _url(role) {
    const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
    return `${proto}//${location.host}/ws?role=${role}`;
  }

  _connect() {
    if (!this.enabled) return;
    this.state = 'connecting';
    const ws = new WebSocket(this._url('phone'));
    this.ws = ws;
    ws.onopen = () => { this.state = 'connected'; };
    ws.onclose = () => {
      if (this.ws !== ws) return;
      this.state = 'reconnecting';
      setTimeout(() => { if (this.ws === ws) this._connect(); }, 1000);
    };
    ws.onmessage = (ev) => {
      if (typeof ev.data !== 'string') return;
      let msg;
      try { msg = JSON.parse(ev.data); } catch { return; }
      // From the brain (control) or an operator cockpit on the link: both reach the "ESP32"
      if (msg.type === 'control' && Array.isArray(msg.packet) && msg.packet.length === 8) {
        this.brainPacket = new Uint8Array(msg.packet);
        this.brainPacketMs = performance.now();
      }
    };
    if (!this.watch || this.watch.readyState > 1) {
      const w = new WebSocket(this._url('operator'));
      w.onmessage = () => {};
      this.watch = w;
    }
  }

  /** A control frame from the link to apply instead of the local one (null: drive locally). */
  remotePacket(nowMs) {
    return this.brainPacket && nowMs - this.brainPacketMs < CONTROL_FRESH_MS ? this.brainPacket : null;
  }

  /** Once per simulator frame, after the sim stepped and the onboard camera rendered. */
  tick(nowMs, { sim, camera, imu, esp, perimeter, tofZones }) {
    const ws = this.ws;
    if (!this.enabled || !ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({ type: 'imu', data: { ...imu, t: nowMs / 1000, frame: 'vehicle' } }));
    if (tofZones?.length === 64 && nowMs - this._last.tof8 >= 200) {
      this._last.tof8 = nowMs;
      const distancesMm = Array(64).fill(0), status = Array(64).fill(255);
      for (const z of tofZones) {
        const i = z.row * 8 + z.col;
        if (z.hitType !== 'max') { distancesMm[i] = Math.round(z.distM * 1000); status[i] = 5; }
      }
      ws.send(JSON.stringify({ type: 'tof8x8', data: { seq: this._tof8Seq++ % 256, xiaoMs: Math.round(nowMs), t: nowMs / 1000, fovDeg: 45, distancesMm, status } }));
    }

    if (nowMs - this._last.jpeg >= JPEG_EVERY_MS && !this._jpegBusy) {
      this._last.jpeg = nowMs;
      this._jpegBusy = true;
      camera.toBlob((blob) => {
        this._jpegBusy = false;
        if (blob && ws.readyState === WebSocket.OPEN) { ws.send(blob); this.sent.frames++; }
      }, 'image/jpeg', 0.7);
    }

    if (nowMs - this._last.lidar >= LIDAR_EVERY_MS) {
      this._last.lidar = nowMs;
      const rays = sim.sampleD500Lidar360(LIDAR_RAYS);
      const a = [];
      const d = [];
      for (const r of rays) {
        if (!r.hit || !(r.distM > 0)) continue;
        // brain-link.js lidarToScan: rel = -(a/100)° + zeroYaw  →  a = -(rel - zeroYaw) in 0.01°
        let deg = (-(r.relAngle - D500_ZERO_YAW_RAD) * 180) / Math.PI;
        deg = ((deg % 360) + 360) % 360;
        a.push(Math.round(deg * 100));
        d.push(Math.round(r.distM * 1000));
      }
      ws.send(JSON.stringify({ type: 'lidar', seq: this.sent.scans++, rpm: 600, a, d }));
    }

    if (nowMs - this._last.tel >= TELEMETRY_EVERY_MS) {
      this._last.tel = nowMs;
      const cm = (r) => (r && r.hit ? Math.min(254, Math.round(r.distM * 100)) : 255);
      ws.send(JSON.stringify({
        type: 'ble_telemetry',
        data: {
          state: esp.state, escPwmUs: esp.escPwmUs, servoPwmUs: esp.servoPwmUs,
          leftCm: cm(perimeter?.left), rightCm: cm(perimeter?.right), rearCm: cm(perimeter?.rear), frontCm: 255,
        },
      }));
    }
  }
}
