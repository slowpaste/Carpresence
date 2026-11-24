/**
 * Simulator sharing: while the cockpit runs the simulator and no phone is on the link, it
 * publishes the simulated truck the way a real one would, so VR viewers (vr.html) on the same link
 * see it and can drive it:
 *
 *   cockpit → viewers  brain_state (10 Hz, {sim: true}), brain_model, the map (binary, 1 Hz),
 *                      camera JPEGs (10 Hz)
 *   viewers → cockpit  sim_watch (every 2 s: someone is looking), control frames (the simulated
 *                      ESP32 takes them while nobody steers in the cockpit), brain_cmd (goto,
 *                      explore, clearGoal, config), honk
 *
 * server.py and the relay pass these between operators only while no phone is connected (the
 * relay only between sessions of the same login). Publishing only happens while a viewer has sent
 * sim_watch in the last 5 s, so nothing is uploaded when nobody watches.
 */

import { brainStateSnapshot, encodeBrainMap } from './brain-link.js';
import { RangePaintStream } from './range-paint-stream.js';
import { stampJpeg } from './frame-stamp.js';
import { cameraCal, normalizeCameraCal } from './camera-model.js';

const STATE_MS = 100;
const MAP_MS = 1000;
const JPEG_MS = 100;
const WATCH_FRESH_MS = 5000;
const CONTROL_FRESH_MS = 300;

export class SimShare {
  constructor({ onCommand, onHonk } = {}) {
    this.onCommand = onCommand;
    this.onHonk = onHonk;
    this.ws = null;
    this.enabled = false;
    this.viewerMs = -1e9;
    this.packet = null;
    this.packetMs = -1e9;
    this._last = { state: -1e9, map: -1e9, jpeg: -1e9 };
    this._jpegBusy = false;
    this.paintStream = new RangePaintStream();
    this.mapFrame = `sim-${Date.now()}-${Math.random()}`;
    this.frameSequence = 0;
    this.sent = { states: 0, maps: 0, frames: 0 };
    this.received = { controls: 0, cmds: 0 };
  }

  setEnabled(on) {
    if (on === this.enabled) return;
    this.enabled = on;
    if (on) this._connect();
    else { const ws = this.ws; this.ws = null; try { ws?.close(); } catch { /* gone */ } }
  }

  _connect() {
    if (!this.enabled) return;
    const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
    const ws = new WebSocket(`${proto}//${location.host}/ws?role=operator`);
    ws.binaryType = 'arraybuffer';
    this.ws = ws;
    ws.onclose = () => { if (this.ws === ws) setTimeout(() => { if (this.ws === ws) this._connect(); }, 2000); };
    ws.onerror = () => {};
    ws.onmessage = (ev) => {
      if (typeof ev.data !== 'string') return;
      let msg;
      try { msg = JSON.parse(ev.data); } catch { return; }
      if (msg.type === 'sim_watch') this.viewerMs = performance.now();
      else if (msg.type === 'control' && Array.isArray(msg.packet) && msg.packet.length === 8) {
        this.packet = new Uint8Array(msg.packet);
        this.packetMs = performance.now();
        this.received.controls++;
      } else if (msg.type === 'brain_cmd') { this.received.cmds++; this.onCommand?.(msg); }
      else if (msg.type === 'honk') this.onHonk?.(msg);
    };
  }

  /** Someone is watching (a viewer sent sim_watch lately). */
  watched(nowMs = performance.now()) { return nowMs - this.viewerMs < WATCH_FRESH_MS; }

  /** A viewer's control frame to apply instead of the cockpit's own (null: none fresh). */
  remotePacket(nowMs) { return this.packet && nowMs - this.packetMs < CONTROL_FRESH_MS ? this.packet : null; }

  status() {
    if (!this.enabled) return 'off';
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return 'connecting…';
    return this.watched() ? `sharing with VR · ${this.sent.frames} frames` : 'ready (no VR viewer)';
  }

  /** Once per simulator frame. */
  tick(nowMs, { vslam, camera, model, follow = null }) {
    const ws = this.ws;
    if (!this.enabled || !ws || ws.readyState !== WebSocket.OPEN || !this.watched(nowMs)) return;
    if(this.paintStream.keyframes && this.paintStream.keyframes!==vslam.keyframes)
      this.mapFrame=`sim-${Date.now()}-${Math.random()}`;
    this.paintStream.collect(vslam,nowMs,nowMs,this.mapFrame);
    if (nowMs - this._last.state >= STATE_MS) {
      this._last.state = nowMs;
      // Proximity as the brain on a phone publishes it (the cockpit sets vslam.proximity each frame)
      const pr = vslam.proximity;
      const fin = (d) => (Number.isFinite(d) ? +d.toFixed(3) : null);
      const prox = pr?.clear ? { front: fin(pr.clear.front), left: fin(pr.clear.left), right: fin(pr.clear.right), rear: fin(pr.clear.rear) } : null;
      ws.send(JSON.stringify({ type: 'brain_state', data: brainStateSnapshot(vslam, {
        t: Date.now(), sim: true, caps: [], prox, tof: pr?.tof || null,
        sensorTimeMs:nowMs,mapFrame:this.mapFrame,paintScans:this.paintStream.snapshot(vslam,nowMs,this.mapFrame),
        cameraCalibration:normalizeCameraCal(cameraCal()),tofCalibration:vslam.tofCalibration,
        projectedTofZones:vslam.projectedTofZones || [],
        follow,lastScanWorld:[], // New viewers consume the bounded sequenced clouds, not a duplicate full cloud.
      }) }));
      this.sent.states++;
      if (model && this.sent.states % 50 === 1) ws.send(JSON.stringify({ type: 'brain_model', ...model }));
    }
    if (nowMs - this._last.map >= MAP_MS) {
      this._last.map = nowMs;
      ws.send(encodeBrainMap(vslam));
      this.sent.maps++;
    }
    if (camera && nowMs - this._last.jpeg >= JPEG_MS && !this._jpegBusy && ws.bufferedAmount < 512 * 1024) {
      this._last.jpeg = nowMs;
      this._jpegBusy = true;
      camera.toBlob((blob) => {
        this._jpegBusy = false;
        if (!blob || ws.readyState !== WebSocket.OPEN) return;
        blob.arrayBuffer().then((buf) => { if (ws.readyState === WebSocket.OPEN) {
          ws.send(stampJpeg(buf,{seq:++this.frameSequence,sensorMs:nowMs,epochMs:Date.now()}));this.sent.frames++;
        } });
      }, 'image/jpeg', 0.7);
    }
  }
}
