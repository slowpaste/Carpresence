/**
 * Truck brain: SLAM + navigation on live data, headless.
 *
 * Runs inside the Android app (a WebView owned by the truck service), or in any browser that
 * opens /brain.html on the phone's server. It connects as /ws?role=brain and receives the
 * phone's camera (binary JPEG), IMU (vehicle frame), ESP32 telemetry and the operators'
 * messages; it sends `control` frames while driving autonomously and publishes its state and
 * map to the operators (see brain-link.js).
 */

import { encodeControlPacket, decodeControlPacket } from './protocol.js';
import { MonocularIMUVSLAM } from './vslam.js';
import { brainStateSnapshot, encodeBrainMap, lidarToScan } from './brain-link.js';
import { SpeedCurve } from './speed-curve.js';
import { MotionModel } from './motion-model.js';
import { ObstacleField, tofFromTelemetry, clearances } from './proximity.js';
import { AssistDriver } from './assist.js';

const TICK_MS = 33;           // SLAM / autonomy rate (~30 Hz)
const STATE_MS = 100;         // brain_state to operators
const MAP_MS = 1000;          // binary map to operators
const TELEMETRY_FRESH_MS = 300;
const OPERATOR_PACKET_FRESH_MS = 300;
// Assisted-manual intents: ride through Wi-Fi gaps (consistent movement first). The last intent is
// held in full for DRIVE_HOLD_MS, its throttle fades to 0 by DRIVE_FRESH_MS, steering held.
const DRIVE_HOLD_MS = 600;
const DRIVE_FRESH_MS = 1500;
const DRIVE_MAX_AGE_MS = 1500;  // an intent older than this (phone clock) when it arrives is dropped
const CURVE_KEY = 'teleplisence.speedCurve.v1';
const MOTION_KEY = 'teleplisence.motionModel.v1';
const MODEL_MS = 2000;        // learned models to operators (lag prediction there)
// Rollover: mapping stops the moment the truck tips past FALL_DEG (its own IMU, faster than the
// phone's guard), and everything mapped since it started tipping (past TIP_DEG, minus a margin for
// the lidar's own lag) is taken back. It resumes when the phone's guard is OK again: flat, stable
// and acknowledged by a driver.
const TIP_DEG = 12;
const FALL_DEG = 50;
const FALL_MS = 150;
const ROLLBACK_MARGIN_S = 0.4;
const UPRIGHT_DEG = 15;
const UPRIGHT_MS = 1000;
const CHECKPOINT_KEEP_S = 5;

const $ = (id) => document.getElementById(id);
const log = (msg) => {
  const el = $('log');
  if (!el) return;
  const line = document.createElement('div');
  line.textContent = `[${new Date().toLocaleTimeString()}] ${msg}`;
  el.prepend(line);
  while (el.children.length > 30) el.lastChild.remove();
};

const vslam = new MonocularIMUVSLAM();
vslam.reset({ x: 0, y: 0, theta: 0 });

// ESC pulse → speed, learned from the lidar and kept across restarts. It is the speed prior for
// SLAM and the throttle model for autonomy and assisted manual driving.
const speedCurve = (() => {
  try { return SpeedCurve.fromJSON(JSON.parse(localStorage.getItem(CURVE_KEY) || 'null')); } catch { return new SpeedCurve(); }
})();
vslam.vehicle.speedCurve = speedCurve;
const saveCurve = () => { try { localStorage.setItem(CURVE_KEY, JSON.stringify(speedCurve.toJSON())); } catch { /* storage off */ } };
// Steering → curvature and the speed / steering response times, learned the same way
const motion = (() => {
  try { return MotionModel.fromJSON(JSON.parse(localStorage.getItem(MOTION_KEY) || 'null')); } catch { return new MotionModel(); }
})();
const applyMotion = (veh) => { veh.motion = motion; veh.steerTauS = motion.taus().steer; };
applyMotion(vslam.vehicle);
const saveMotion = () => { try { localStorage.setItem(MOTION_KEY, JSON.stringify(motion.toJSON())); } catch { /* storage off */ } };
const obstacles = new ObstacleField();
const assist = new AssistDriver(vslam.vehicle);
// Live data: phone camera + IMU, plus the D500 whenever its scans arrive (switched on below).
Object.assign(vslam.sensorConfig, { nx1Camera: true, nx1Imu: true, frontTof8x8: false, tof400c3x: false, d500Lidar360: false });

const st = {
  ws: null,
  frame: null,            // latest decoded camera frame (ImageBitmap)
  frameSeq: 0,
  usedFrameSeq: -1,
  imuAcc: null,           // running sums since the last tick
  lastImu: { t: 0, gyro: { x: 0, y: 0, z: 0 }, accel: { x: 0, y: 0, z: 9.81 }, compassHeadingRad: null, compassAccuracyDeg: 15 },
  telemetry: null, telemetryMs: 0,
  lidarScan: null, lidarMs: 0, lidarFresh: false,
  opPacket: null, opPacketMs: 0,
  drive: null, driveMs: 0, driveStale: 0, driving: false,
  operators: 0,
  crawl: true, trimUs: 0,
  seq: 0,
  lastTick: performance.now(),
  lastStateMs: 0, lastMapMs: 0,
  perf: { n: 0, sum: 0, max: 0, ticks: 0, frames: 0, imu: 0, out: {} },
  decoding: false,
  // Rollover (see FALL_DEG)
  tiltHist: [],           // [t (vslam clock s), tilt deg]
  checkpoints: [],        // vslam.checkpoint() each tick, last CHECKPOINT_KEEP_S
  overSinceMs: -1, uprightSinceMs: -1,
  phoneRollover: 'OK',    // the phone guard: OK | FALLEN | WAIT_ACK
  phoneTripped: false,    // it tripped during this pause (so OK again means a driver acknowledged)
  rollover: null,         // while paused: {sinceMs, rolledBackS, restored}
};

function send(obj) {
  if (st.ws && st.ws.readyState === WebSocket.OPEN) st.ws.send(typeof obj === 'string' || obj instanceof ArrayBuffer ? obj : JSON.stringify(obj));
}

function connect() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const ws = new WebSocket(`${proto}//${location.host}/ws?role=brain`);
  ws.binaryType = 'blob';
  st.ws = ws;
  ws.onopen = () => { log('connected to the truck link'); $('link').textContent = 'link: connected'; };
  ws.onclose = () => {
    $('link').textContent = 'link: reconnecting…';
    st.ws = null;
    setTimeout(connect, 1000);
  };
  ws.onmessage = (ev) => {
    if (ev.data instanceof Blob) { onJpeg(ev.data); return; }
    let msg;
    try { msg = JSON.parse(ev.data); } catch { return; }
    switch (msg.type) {
      case 'imu': onImu(msg.data); break;
      case 'ble_telemetry':
        st.telemetry = msg.data; st.telemetryMs = performance.now();
        obstacles.setToF(tofFromTelemetry(msg.data), vslam.pose, st.telemetryMs);
        break;
      case 'lidar': {
        const scan = lidarToScan(msg);
        if (scan) { st.lidarScan = scan; st.lidarMs = performance.now(); st.lidarFresh = true; st.perf.scans = (st.perf.scans || 0) + 1; }
        break;
      }
      case 'phone_status':
        st.operators = msg.data?.clients?.operators ?? 0;
        if (msg.data?.ble?.rolloverState) onPhoneRollover(msg.data.ble.rolloverState);
        break;
      case 'rollover': onPhoneRollover(msg.state); break;
      case 'control': onOperatorPacket(msg.packet); break;
      case 'drive': onDrive(msg); break;
      case 'brain_cmd': onCommand(msg); break;
      case 'video_frame': // phone.html bridge (via server.py) sends JPEG data URLs
        if (msg.dataUrl) fetch(msg.dataUrl).then((r) => r.blob()).then(onJpeg).catch(() => {});
        break;
      default: break;
    }
  };
}

function onJpeg(blob) {
  if (st.decoding) return; // still decoding the previous one: skip (latest wins)
  st.decoding = true;
  createImageBitmap(blob)
    .then((bmp) => { st.frame?.close?.(); st.frame = bmp; st.frameSeq++; st.frameMs = performance.now(); st.perf.frames++; })
    .catch(() => {})
    .finally(() => { st.decoding = false; });
}

function onImu(s) {
  if (!s?.gyro || !s?.accel) return;
  st.perf.imu++;
  const a = st.imuAcc || (st.imuAcc = { n: 0, gx: 0, gy: 0, gz: 0, ax: 0, ay: 0, az: 0 });
  a.n++; a.gx += s.gyro.x; a.gy += s.gyro.y; a.gz += s.gyro.z; a.ax += s.accel.x; a.ay += s.accel.y; a.az += s.accel.z;
  st.lastImu = s;
}

function takeImu() {
  const a = st.imuAcc;
  const L = st.lastImu;
  st.imuAcc = null;
  if (!a || a.n === 0) return L;
  return {
    t: L.t,
    gyro: { x: a.gx / a.n, y: a.gy / a.n, z: a.gz / a.n },
    accel: { x: a.ax / a.n, y: a.ay / a.n, z: a.az / a.n },
    compassHeadingRad: L.compassHeadingRad,
    compassAccuracyDeg: L.compassAccuracyDeg,
  };
}

function onOperatorPacket(arr) {
  if (!Array.isArray(arr) || arr.length !== 8) return;
  const p = decodeControlPacket(new Uint8Array(arr));
  if (!p) return;
  st.opPacket = p; st.opPacketMs = performance.now();
  st.crawl = p.crawlMode;
  // Human input or E-STOP cancels autonomy immediately
  const manual = Math.abs(p.steeringRaw) > 80 || Math.abs(p.throttleRaw) > 80;
  if (vslam.autonomyActive && (p.estop || manual)) {
    vslam.clearGoal();
    log(p.estop ? 'E-STOP: autonomy cancelled' : 'manual input: autonomy cancelled');
  }
}

/**
 * Assisted manual driving: {type:'drive', v (m/s), k (curvature), steering, crawl, t (phone ms)}
 * from the cockpit at ~30 Hz. The brain turns each into throttle + steering (assist.js).
 */
function onDrive(msg) {
  if (!Number.isFinite(msg.v) || !Number.isFinite(msg.k)) return;
  const maxAge = Number.isFinite(msg.ttl) ? Math.max(DRIVE_MAX_AGE_MS, Math.min(2000, msg.ttl)) : DRIVE_MAX_AGE_MS;
  if (Number.isFinite(msg.t) && Date.now() - msg.t > maxAge) { st.driveStale++; return; } // stale: let it lapse
  st.drive = msg; st.driveMs = performance.now();
  if (typeof msg.crawl === 'boolean') st.crawl = msg.crawl;
  const manual = Math.abs(msg.v) > 0.005 || Math.abs(msg.steering || 0) > 0.08;
  if (manual && vslam.autonomyActive) { vslam.clearGoal(); log('manual input: autonomy cancelled'); }
}

function onPhoneRollover(state) {
  if (typeof state !== 'string') return;
  st.phoneRollover = state;
  if (state !== 'OK') st.phoneTripped = true;
}

/** Tilt from level (deg) from the IMU's gravity (vehicle frame). */
function tiltDeg(imu) {
  const a = imu?.accel;
  if (!a) return 0;
  const n = Math.hypot(a.x, a.y, a.z);
  return n > 1 ? (Math.acos(Math.max(-1, Math.min(1, a.z / n))) * 180) / Math.PI : 0;
}

/**
 * Rollover bookkeeping, once per tick before SLAM. Returns true while mapping is paused.
 * On a fall: rolls the map, keyframes and pose back to just before it started tipping.
 */
function rolloverStep(now, imu) {
  const t = vslam._clockS || 0;
  const tilt = tiltDeg(imu);
  st.lastTilt = tilt;
  st.tiltHist.push([t, tilt]);
  while (st.tiltHist.length > 2 && t - st.tiltHist[0][0] > CHECKPOINT_KEEP_S) st.tiltHist.shift();
  const falling = tilt > FALL_DEG ? (st.overSinceMs < 0 ? (st.overSinceMs = now, false) : now - st.overSinceMs >= FALL_MS) : (st.overSinceMs = -1, false);

  if (!st.rollover) {
    if (!falling && st.phoneRollover === 'OK') return false;
    // Fell over: back to the last moment it was still level (with a margin), then stop mapping
    let tStart = t;
    for (let i = st.tiltHist.length - 1; i >= 0 && st.tiltHist[i][1] > TIP_DEG; i--) tStart = st.tiltHist[i][0];
    const tCut = tStart - ROLLBACK_MARGIN_S;
    let cp = null;
    for (let i = st.checkpoints.length - 1; i >= 0; i--) { if (st.checkpoints[i].t <= tCut) { cp = st.checkpoints[i]; break; } }
    cp = cp || st.checkpoints[0] || null;
    const restored = cp ? vslam.rollbackTo(cp) : -1;
    st.checkpoints = [];
    st.rollover = { sinceMs: now, rolledBackS: cp ? +(t - cp.t).toFixed(2) : 0, restored };
    st.phoneTripped = st.phoneRollover !== 'OK';
    st.uprightSinceMs = -1;
    if (vslam.autonomyActive) vslam.clearGoal();
    st.lastMapMs = 0; // send the cleaned map at once
    log(`fell over: mapping paused, ${st.rollover.rolledBackS} s of data taken back (${restored} map columns)`);
    send({ type: 'brain_event', event: 'rollover', rolledBackS: st.rollover.rolledBackS, restored });
    return true;
  }
  // Paused: resume once flat and stable here, and the phone's guard is OK again (acknowledged if it tripped)
  if (tilt < UPRIGHT_DEG) { if (st.uprightSinceMs < 0) st.uprightSinceMs = now; } else st.uprightSinceMs = -1;
  const flat = st.uprightSinceMs >= 0 && now - st.uprightSinceMs >= UPRIGHT_MS;
  if (flat && st.phoneRollover === 'OK') {
    log(st.phoneTripped ? 'upright and acknowledged: mapping resumed' : 'upright again: mapping resumed');
    st.rollover = null;
    st.phoneTripped = false;
    st.lastTick = now;
    return false;
  }
  return true;
}

function onCommand(msg) {
  switch (msg.cmd) {
    case 'goto':
      vslam.autoExplore = false;
      vslam.planPathTo(msg.x, msg.y);
      log(`goal ${msg.x.toFixed(2)}, ${msg.y.toFixed(2)}`);
      break;
    case 'explore':
      if (vslam.autoExplore) vslam.clearGoal(); else vslam.startAutoExplore();
      log(vslam.autoExplore ? 'exploring' : 'explore stopped');
      break;
    case 'clearGoal': vslam.clearGoal(); break;
    case 'reset': vslam.reset({ x: 0, y: 0, theta: 0 }); vslam.vehicle.speedCurve = speedCurve; applyMotion(vslam.vehicle); st.lastMapMs = 0; log('map cleared'); break;
    case 'resetSpeedCurve': speedCurve.reset(); saveCurve(); motion.reset(); saveMotion(); applyMotion(vslam.vehicle); log('learned driving model reset'); break;
    case 'stitch': {
      const r = vslam.stitchMapNow();
      send({ type: 'brain_event', event: 'stitched', stitched: r.stitched, elapsedMs: Math.round(r.elapsedMs) });
      break;
    }
    case 'config':
      if (typeof msg.crawl === 'boolean') st.crawl = msg.crawl;
      if (Number.isFinite(msg.trimUs)) { st.trimUs = msg.trimUs; vslam.vehicle.trimUs = msg.trimUs; }
      break;
    default: break;
  }
}

function tick() {
  const now = performance.now();
  const dt = Math.min(0.08, Math.max(0.005, (now - st.lastTick) / 1000));
  st.lastTick = now;

  // Speed prior: actual ESC pulse from the ESP32 when fresh, else what is being commanded
  let escUs = 1500;
  if (st.telemetry && now - st.telemetryMs < TELEMETRY_FRESH_MS) escUs = st.telemetry.escPwmUs;
  else if (vslam.autonomyActive) escUs = 1500 + (vslam.lastCmdThrottle || 0) * (st.crawl ? 225 : 500);
  else if (st.opPacket && now - st.opPacketMs < OPERATOR_PACKET_FRESH_MS) escUs = 1500 + st.opPacket.throttle * (st.crawl ? 225 : 500);

  const imu = takeImu();
  // Fallen over: nothing is mapped, learned or driven until it is back on its wheels (and acknowledged)
  if (rolloverStep(now, imu)) {
    st.lidarFresh = false;
    publish(now);
    return;
  }
  st.checkpoints.push(vslam.checkpoint());
  while (st.checkpoints.length > 2 && st.checkpoints[st.checkpoints.length - 1].t - st.checkpoints[0].t > CHECKPOINT_KEEP_S) st.checkpoints.shift();
  // Camera counts only while frames keep coming (it pauses while a call borrows it for the top
  // camera); a frozen last frame would read as "not moving" to visual odometry
  vslam.sensorConfig.nx1Camera = Boolean(st.frame) && now - (st.frameMs || 0) < 700;
  // Each revolution is mapped once, on the tick after it arrives; the lidar counts as fitted while scans keep coming
  vslam.sensorConfig.d500Lidar360 = now - st.lidarMs < 1000;
  const sensors = st.lidarFresh ? { d500Scan: st.lidarScan } : null;
  st.lidarFresh = false;
  const t0 = performance.now();
  vslam.processFrame(st.frame, imu, { v: speedCurve.speed(escUs), omega: imu.gyro.z }, dt, sensors);
  const ms = performance.now() - t0;
  if (sensors) obstacles.setLidar(sensors.d500Scan, vslam.pose, now);
  // Learn the ESC curve only from the pulse the ESP32 actually outputs
  const fixes = vslam.drainScanFixes();
  const telFresh = st.telemetry && now - st.telemetryMs < TELEMETRY_FRESH_MS;
  if (telFresh) speedCurve.update(dt, st.telemetry.escPwmUs, fixes);
  if (motion.update(vslam._clockS, telFresh ? st.telemetry.servoPwmUs : null, telFresh ? st.telemetry.escPwmUs : null, imu.gyro.z, fixes)) {
    vslam.vehicle.steerTauS = motion.taus().steer;
  }
  const P = st.perf;
  P.n++; P.sum += ms; P.max = Math.max(P.max, ms); P.ticks++;

  // Autonomy: only while someone is watching (an operator connected) and not E-stopped
  if (vslam.autonomyActive) {
    const estopped = st.opPacket && now - st.opPacketMs < OPERATOR_PACKET_FRESH_MS && st.opPacket.estop;
    if (st.operators < 1 || estopped) {
      vslam.clearGoal();
      sendControl(0, 0);
      log(st.operators < 1 ? 'no operator connected: autonomy stopped' : 'E-STOP');
    } else {
      vslam.driveConfig.crawl = st.crawl;
      const cmd = vslam.computeAutonomyCommand(dt);
      if (cmd.active) sendControl(cmd.steering, cmd.throttle);
      else sendControl(0, 0);
    }
  }

  // Assisted manual: execute the operator's stick intent while it keeps arriving
  const estoppedNow = st.opPacket && now - st.opPacketMs < OPERATOR_PACKET_FRESH_MS && st.opPacket.estop;
  if (!vslam.autonomyActive) {
    if (st.drive && now - st.driveMs < DRIVE_FRESH_MS && !estoppedNow) {
      const out = assist.step(st.drive, { vMeas: vslam.pose.v || 0, pose: vslam.pose, points: obstacles.bodyPoints(vslam.pose, now), crawl: st.crawl, dt });
      const age = now - st.driveMs;
      const fade = age <= DRIVE_HOLD_MS ? 1 : Math.max(0, 1 - (age - DRIVE_HOLD_MS) / (DRIVE_FRESH_MS - DRIVE_HOLD_MS));
      sendControl(out.steering, out.throttle * fade);
      st.lastSteering = out.steering;
      st.driving = true;
    } else if (st.driving) {
      // Intents stopped (link gone or stale): throttle to neutral but keep the wheels where they
      // were, then go quiet so the ESP32's failsafe holds (it also keeps the steering)
      sendControl(st.lastSteering || 0, 0);
      if (!st.drive || now - st.driveMs > DRIVE_FRESH_MS + 500) { st.driving = false; st.drive = null; }
    }
  }

  publish(now);
}

/** brain_state / brain_model / the map to operators, and saving what was learned. */
function publish(now) {
  const P = st.perf;
  if (now - st.lastStateMs >= STATE_MS) {
    st.lastStateMs = now;
    const c = clearances(obstacles.bodyPoints(vslam.pose, now));
    const m = (d) => (Number.isFinite(d) ? +d.toFixed(3) : null);
    send({
      type: 'brain_state',
      data: brainStateSnapshot(vslam, {
        perf: P.out, imuHz: P.out.imuHz,
        t: Date.now(),                 // phone clock: lets the cockpit age the pose for lag prediction
        caps: ['drive'],
        prox: obstacles.hasData(now) ? { front: m(c.front), left: m(c.left), right: m(c.right), rear: m(c.rear) } : null,
        assist: st.driving ? { vAllowed: +assist.last.vAllowed.toFixed(3), free: m(assist.last.free), limited: assist.last.limited, stale: st.driveStale } : { stale: st.driveStale },
        speedCurve: speedCurve.summary(),
        motion: motion.summary(),
        rollover: st.rollover ? { paused: true, phone: st.phoneRollover, tiltDeg: Math.round(st.lastTilt || 0), rolledBackS: st.rollover.rolledBackS } : null,
      }),
    });
  }
  if (now - (st.lastModelMs || 0) >= MODEL_MS) {
    st.lastModelMs = now;
    send({ type: 'brain_model', speedCurve: speedCurve.toJSON(), motion: motion.toJSON() });
  }
  if (now - (st.motionSavedMs || 0) > 10000 && motion.takeDirty()) { st.motionSavedMs = now; saveMotion(); }
  if (speedCurve.samples && now - (st.curveSavedMs || 0) > 10000 && speedCurve.takeDirty()) { st.curveSavedMs = now; saveCurve(); }
  if (now - st.lastMapMs >= MAP_MS) {
    st.lastMapMs = now;
    const t1 = performance.now();
    const buf = encodeBrainMap(vslam);
    P.out.mapEncodeMs = +(performance.now() - t1).toFixed(1);
    P.out.mapKB = Math.round(buf.byteLength / 1024);
    send(buf);
  }
}

function sendControl(steering, throttle) {
  st.seq = (st.seq + 1) & 0xff;
  const pkt = encodeControlPacket({ seq: st.seq, steering, throttle, armed: true, crawlMode: st.crawl, estop: false, trim: st.trimUs });
  send({ type: 'control', packet: Array.from(pkt) });
}

// Once a second: performance summary (also shown to operators)
setInterval(() => {
  const P = st.perf;
  P.out = {
    ...P.out,
    slamMeanMs: P.n ? +(P.sum / P.n).toFixed(1) : 0,
    slamMaxMs: +P.max.toFixed(1),
    tickHz: P.ticks, frameHz: P.frames, imuHz: P.imu, lidarHz: P.scans || 0, lidarPoints: st.lidarScan?.length || 0,
  };
  P.n = 0; P.sum = 0; P.max = 0; P.ticks = 0; P.frames = 0; P.imu = 0; P.scans = 0;
  const pose = vslam.pose;
  $('stats').textContent =
    `SLAM ${P.out.slamMeanMs} ms (max ${P.out.slamMaxMs}) · ${P.out.tickHz} Hz · camera ${P.out.frameHz} fps · IMU ${P.out.imuHz} Hz · lidar ${P.out.lidarHz} scans/s (${P.out.lidarPoints} pts)\n` +
    `pose ${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} m, ${((pose.theta * 180) / Math.PI).toFixed(0)}° · ` +
    `${vslam.keyframes.length} keyframes · operators ${st.operators} · ` +
    `${vslam.autonomyActive ? (vslam.autoExplore ? 'exploring' : 'driving to goal') : 'idle'}`;
}, 1000);

// setTimeout loop rather than requestAnimationFrame: the brain runs in a WebView that is never on screen
(function loop() {
  try { tick(); } catch (err) { log(`tick error: ${err.message}`); console.error(err); }
  const spent = performance.now() - st.lastTick;
  setTimeout(loop, Math.max(1, TICK_MS - spent));
})();

connect();
window.__BRAIN__ = { vslam, st, speedCurve, motion, obstacles, assist, onPhoneRollover };
