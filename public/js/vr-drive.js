/**
 * Driving from the VR view: the same messages the cockpit sends (app.js), over the VR page's own
 * operator socket.
 *
 *   - manual: 8-byte control frames at 50 Hz (encodeControlPacket), or, when the brain on the truck
 *     offers assisted manual (brain_state caps 'drive') and assist is on in this browser's cockpit
 *     settings, {type:'drive'} speed + turn requests at 30 Hz, like the cockpit. Both are stamped
 *     with the phone's clock (DrivingAids.stamp) so the phone drops stale ones.
 *   - frames go out only while there is input, E-STOP is on, or for a short neutral tail after
 *     release, so a VR viewer that isn't driving never fights a cockpit that is (or the brain).
 *   - any input cancels autonomy (brain_cmd clearGoal), as in the cockpit.
 *   - goals: brain_cmd goto (the laser pointer on the map), explore, clearGoal.
 */

import { encodeControlPacket } from './protocol.js';
import { DrivingAids } from './driving-aids.js';

const PACKET_MS = 19;
const DRIVE_MS = 33;
const TAIL_MS = 400;          // neutral frames after the input stops
const DEAD = 0.06;

export class VrDriver {
  constructor(link) {
    this.link = link;
    this.aids = new DrivingAids(link.vslam);
    this.enabled = true;
    this.estop = false;
    this.crawl = true;          // slow mode, the cockpit's default
    this.seq = 0;
    this.input = { steering: 0, throttle: 0, source: 'idle' };
    this._lastActiveMs = -1e9;
    this._lastPacketMs = -1e9;
    this._lastDriveMs = -1e9;
    this._cancelled = false;
    this.lastGoal = null;
    this.sent = { packets: 0, drives: 0, goals: 0, cmds: 0 };
    this.label = 'idle';
  }

  /** Every message the link receives (pongs for the lag clock, brain_state for assist caps). */
  onMessage(msg) {
    this.aids.onMessage(msg);
    if(msg.type==='brain_state'&&msg.data?.sim&&msg.data.pose)
      this.aids.obstacles.setToF(msg.data.tof||{},msg.data.pose,performance.now());
  }

  _ws() { const ws = this.link.ws; return ws && ws.readyState === WebSocket.OPEN ? ws : null; }
  _send(obj) { const ws = this._ws(); if (ws) ws.send(JSON.stringify(obj)); return Boolean(ws); }

  brainCmd(cmd) { this.sent.cmds++; return this._send({ type: 'brain_cmd', ...cmd }); }
  goTo(x, y) {
    if(!Number.isFinite(x)||!Number.isFinite(y)||this.estop||!this._ws())return false;
    this.lastGoal = { x, y, t: performance.now() };
    this.sent.goals++;
    return this.brainCmd({ cmd: 'goto', x: +x.toFixed(3), y: +y.toFixed(3) });
  }
  explore() { return !this.estop && this.brainCmd({ cmd: 'explore' }); }
  follow() { return !this.estop && this.brainCmd({cmd:'follow'}); }
  stopAutonomy() { this.lastGoal = null; return this.brainCmd({ cmd: 'clearGoal' }); }
  honk() { return this._send({ type: 'honk', seed: (Math.random() * 2 ** 31) | 0 }); }
  toggleEstop() {
    this.estop = !this.estop;
    if (this.estop && (this.link.vslam.autonomyActive||this.link.brain?.follow?.active)) this.stopAutonomy();
  }

  /** Once per rendered frame with the combined stick input (steering, throttle in −1..1). */
  tick(nowMs, steering, throttle, source = 'VR') {
    const dz = (v) => (Math.abs(v) < DEAD ? 0 : v);
    steering = this.enabled ? Math.max(-1, Math.min(1, dz(steering))) : 0;
    throttle = this.enabled ? Math.max(-1, Math.min(1, dz(throttle))) : 0;
    const manual = steering !== 0 || throttle !== 0;
    this.input = { steering, throttle, source: manual ? source : 'idle' };
    const ws = this._ws();
    this.aids.tickPing(ws, nowMs);
    if (manual) this._lastActiveMs = nowMs;

    // Input cancels autonomy once per press
    const autonomy = Boolean((this.link.brain?.autonomyActive ?? this.link.vslam.autonomyActive)||this.link.brain?.follow?.active);
    if (manual && autonomy && !this._cancelled) { this.stopAutonomy(); this._cancelled = true; }
    if (!manual) this._cancelled = false;

    const live = manual || this.estop || nowMs - this._lastActiveMs < TAIL_MS;
    const assist = !this.estop && this.aids.settings.assist && this.aids.brainCanDrive(nowMs);
    if (this.estop) this.label = 'E-STOP';
    else if (!this.enabled) this.label = 'driving off';
    else if (manual) this.label = `driving · ${source}${assist ? ' · assisted on truck' : ''}`;
    else if (autonomy) this.label = this.link.brain?.follow?.active ? `Follow: ${this.link.brain.follow.message||this.link.brain.follow.state||'active'}` : this.link.brain?.autoExplore ? 'exploring' : 'driving to goal';
    else this.label = ({'lidar-unavailable':'Lidar unavailable — stopped','depth-unavailable':'Front depth unavailable — stopped',
      'localization-lost':'Tracking lost — stopped','planning-limit':'Route search limit — stopped',
      'terrain-unsafe':'Unsafe tilt — stopped','stopped-short':'Stopped short','unreachable':'No feasible path',
      'rejected':'Target rejected','arrived':'Arrived','arrived-adjusted':'Reached nearest clear point'}[this.link.brain?.navigationResult]||'idle');
    if (!ws || !live) return;

    if (assist) {
      if (nowMs - this._lastDriveMs >= DRIVE_MS) {
        this._lastDriveMs = nowMs;
        const it = this.aids.intent(steering, throttle, this.crawl);
        ws.send(JSON.stringify(this.aids.stamp({ type: 'drive', v: +it.v.toFixed(4), k: +it.k.toFixed(3), steering: +steering.toFixed(3), throttle: +it.throttle.toFixed(3), hold: it.hold, crawl: this.crawl })));
        this.sent.drives++;
      }
      return;
    }
    if (nowMs - this._lastPacketMs >= PACKET_MS) {
      this._lastPacketMs = nowMs;
      this.seq = (this.seq + 1) & 0xff;
      // Real vehicles run assistance on the phone. A shared simulator has no phone
      // process, so use the same AssistDriver here with fresh physical side sensors.
      let cmdSteering=steering,cmdThrottle=throttle;
      if(!this.estop&&this.link.brain?.sim&&this.aids.settings.assist){
        const dt=Math.max(.005,Math.min(.05,(nowMs-(this._lastAssistMs??nowMs-20))/1000));
        this._lastAssistMs=nowMs;
        const out=this.aids.localAssist(this.aids.intent(steering,throttle,this.crawl),this.crawl,dt,nowMs);
        cmdSteering=out.steering;cmdThrottle=out.throttle;
      }
      const pkt = encodeControlPacket({
        seq: this.seq, steering:cmdSteering, throttle: this.estop ? 0 : cmdThrottle, armed: !this.estop,
        crawlMode: this.crawl, estop: this.estop, trim: 0,
      });
      ws.send(JSON.stringify(this.aids.stamp({ type: 'control', packet: Array.from(pkt) })));
      this.sent.packets++;
    }
  }
}
