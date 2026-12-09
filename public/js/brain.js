/**
 * Truck brain: SLAM + navigation on live data, headless.
 *
 * Runs inside the Android app in a WebView owned by the truck service.
 * It connects as /ws?role=brain and receives the
 * phone's camera (binary JPEG), IMU (vehicle frame), ESP32 telemetry and the operators'
 * messages; it sends `control` frames while driving autonomously and publishes its state and
 * map to the operators (see brain-link.js).
 */

import { encodeControlPacket, decodeControlPacket } from './protocol.js';
import { MonocularIMUVSLAM } from './vslam.js';
import { brainStateSnapshot, encodeBrainMap, lidarToScan } from './brain-link.js';
import { LegFollower } from './leg-follow.js';
import { MotionHistory, prepareD500, LidarFrameGate, currentLidarStamp } from './lidar-prep.js';
import { PeopleTracker } from './people.js';
import { SpeedCurve } from './speed-curve.js';
import { MotionModel } from './motion-model.js';
import { ObstacleField, tofFromTelemetry, clearances } from './proximity.js';
import { validTofZones, prepareTof8, validTofCalibration, Tof8FrameGate, Tof8Confirm } from './tof8x8.js';
import { loadTofCalibration, saveTofCalibration } from './tof-calibration-store.js';
import { AssistDriver } from './assist.js';
import { TrailerTracker, JackknifeWatch, TRAILER, setTurnLimit, turnLimitFromMotion, TrailerResponse } from './trailer.js';
import { shortPlan, PLAN_STEP_S } from './short-plan.js';
import { toBody } from './live-avoid.js';
import { LAYOUT } from './vehicle-spec.js';
import { RangePaintStream } from './range-paint-stream.js';
import { readFrameStamp } from './frame-stamp.js';
import { ImuShake, PassScorer, TraverseMemory, bodyQuery } from './traverse.js';
import { cameraCal, normalizeCameraCal, saveCameraCal, setCameraCalOverride } from './camera-model.js';
import { LastingKeeper } from './lasting-keeper.js';

const TICK_MS = 33;           // SLAM / autonomy rate (~30 Hz)
const STATE_MS = 100;         // brain_state to operators
const MAP_MS = 1000;          // binary map to operators
const TELEMETRY_FRESH_MS = 300;
// Autonomous pose fitting requires a usable surround scan. Once front depth has
// worked in this phone session, silently losing it must not downgrade navigation.
const AUTONOMY_LIDAR_FRESH_MS = 1000;
const AUTONOMY_DEPTH_FRESH_MS = 600;
const OPERATOR_PACKET_FRESH_MS = 300;
// Assisted-manual intents: ride through Wi-Fi gaps (consistent movement first). The last intent is
// held in full for DRIVE_HOLD_MS, its throttle fades to 0 by DRIVE_FRESH_MS, steering held.
const DRIVE_HOLD_MS = 600;
const DRIVE_FRESH_MS = 1500;
const DRIVE_MAX_AGE_MS = 1500;  // an intent older than this (phone clock) when it arrives is dropped
const CURVE_KEY = 'teleplisence.speedCurve.v1';
const MOTION_KEY = 'teleplisence.motionModel.v1';
const TRAILER_KEY = 'teleplisence.trailer.v1';
const MODEL_MS = 2000;        // learned models to operators (lag prediction there)
// Rollover: mapping stops the moment the truck tips past FALL_DEG (its own IMU, faster than the
// phone's guard). Once it is back on its wheels (flat and steady, and the phone's guard OK again:
// acknowledged by a driver if it tripped) the map is cleared and mapping starts over from there.
const FALL_DEG = 65;     // really over, not a steep climb or a bump
const FALL_MS = 400;
const UPRIGHT_DEG = 35;  // back on its wheels, maybe on uneven ground
const UPRIGHT_MS = 1000;

const $ = (id) => document.getElementById(id);
const follower = new LegFollower(); // follow mode: a person's legs in the lidar (cmd 'follow')
const peopleTracker = new PeopleTracker(); // people's legs: kept out of the map, avoided (people.js)
const log = (msg) => {
  const el = $('log');
  if (!el) return;
  const line = document.createElement('div');
  line.textContent = `[${new Date().toLocaleTimeString()}] ${msg}`;
  el.prepend(line);
  while (el.children.length > 30) el.lastChild.remove();
};

const vslam = new MonocularIMUVSLAM();
const rangePaint = new RangePaintStream();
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
// Trailer (cockpit: Driving → Trailer): its angle from a pole the lidar sees, kept with what was
// learned about the pole (its angle with the trailer straight, its distance from the hitch)
const trailer = (() => {
  let j = null;
  try { j = JSON.parse(localStorage.getItem(TRAILER_KEY) || 'null'); } catch { /* none */ }
  // Hitched unless switched off: the truck's main battery rides on the trailer
  // The learned response is reported, not used: on the truck it read 19-27 cm (lagged angles bias
  // it up) while a fold showed the trailer swinging like ≤ 11 cm, and steering by it let it fold
  const response = new TrailerResponse(); response.load(j);
  return { on: j?.on !== false, tracker: TrailerTracker.fromJSON(j), response, jack: new JackknifeWatch(), fwSentMs: -1e9, offSends: 0, state: null };
})();
// What the truck has driven over and how that went (eases assist for proven-traversable things)
const shake = new ImuShake(), passScore = new PassScorer(), traverse = new TraverseMemory();
const saveTrailer = () => { try { localStorage.setItem(TRAILER_KEY, JSON.stringify({ on: trailer.on, ...trailer.tracker.toJSON(), ...trailer.response.toJSON() })); } catch { /* storage off */ } };
// Live data: phone camera + IMU, plus the D500 whenever its scans arrive (switched on below).
Object.assign(vslam.sensorConfig, { nx1Camera: true, nx1Imu: true, frontTof8x8: false, tof400c3x: false, d500Lidar360: false });
try {
  const cal = loadTofCalibration();
  if (validTofCalibration(cal)) { vslam.tofCalibration = cal; vslam.tofFovAuto = cal.autoFov !== false; }
} catch { /* use sensor defaults */ }
// Navigator stop limits set live from the cockpit ("Navigator stops"), kept on the phone
const NAV_LIMITS_KEY = 'carpresence.navLimits.v1';
try { vslam.setNavLimits(JSON.parse(localStorage.getItem(NAV_LIMITS_KEY)) || {}); } catch { /* defaults */ }
// Camera visual odometry (cockpit Options > Driving > "Camera visual odometry"), kept on the phone.
// Off by default: replays showed it costs about half of SLAM's time without improving the lidar
// map. Off, the brain neither decodes camera frames nor asks the phone for them, so the phone
// only encodes JPEGs while someone is watching or a run is being recorded.
const VISUAL_ODOMETRY_KEY = 'carpresence.visualOdometry.v1';
let visualOdometry = false;
try { visualOdometry = localStorage.getItem(VISUAL_ODOMETRY_KEY) === '1'; } catch { /* default off */ }

// Gyro + speed over the last 2 s (phone sensor clock), to move each lidar point to where the
// truck is now (lidar-prep.js): undoes the sweep smear and the delay before a scan arrives
const motionHist = new MotionHistory(2);
const lidarFrames = new LidarFrameGate();
const depthFrames = new Tof8FrameGate();
const depthConfirm = new Tof8Confirm(); // a zone counts once the next frame agrees (flicker made phantoms)

const st = {
  mapFrame: crypto.randomUUID(),
  ws: null,
  frame: null,            // latest decoded camera frame (ImageBitmap)
  frameSeq: 0,
  frameStamp: null,
  imuAcc: null,           // running sums since the last tick
  lastImu: { t: 0, gyro: { x: 0, y: 0, z: 0 }, accel: { x: 0, y: 0, z: 9.81 }, compassHeadingRad: null, compassAccuracyDeg: 15 },
  telemetry: null, telemetryMs: 0,
  lidarScan: null, lidarMs: 0, lidarFresh: false,
  lidarUsableMs: null, tof8UsableMs: null,
  opPacket: null, opPacketMs: 0,
  drive: null, driveMs: 0, driveStale: 0, driving: false,
  operators: 0,
  crawl: true, trimUs: 0,
  seq: 0,
  lastTick: performance.now(),
  lastStateMs: 0, lastMapMs: 0,
  sent: [],                    // [[phone ms, steering, throttle]] recently sent (sendControl)
  perf: { n: 0, sum: 0, max: 0, ticks: 0, frames: 0, imu: 0, out: {} },
  decoding: false,
  // Rollover (see FALL_DEG)
  overSinceMs: -1, uprightSinceMs: -1,
  phoneRollover: 'OK',    // the phone guard: OK | FALLEN | WAIT_ACK
  phoneTripped: false,    // it tripped during this pause (so OK again means a driver acknowledged)
  rollover: null,         // while paused: {sinceMs}
  rangeInput: { received: {lidar:0,depth:0,perimeter:0}, overwritten: {lidar:0,depth:0,perimeter:0}, rejected: {lidar:0,depth:0,perimeter:0} },
};

function receivedRange(source, pending) {
  st.rangeInput.received[source]++;
  if (pending) st.rangeInput.overwritten[source]++;
}

function send(obj) {
  if (st.ws && st.ws.readyState === WebSocket.OPEN) st.ws.send(typeof obj === 'string' || obj instanceof ArrayBuffer ? obj : JSON.stringify(obj));
}

function connect() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const ws = new WebSocket(`${proto}//${location.host}/ws?role=brain`);
  ws.binaryType = 'blob';
  st.ws = ws;
  ws.onopen = () => {
    log('connected to the truck link'); $('link').textContent = 'link: connected';
    send({ type: 'video', on: visualOdometry }); // camera frames only when visual odometry uses them
  };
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
        receivedRange('perimeter', st.tofFresh);
        st.telemetry = msg.data; st.telemetryMs = performance.now();
        st.tofRaw = tofFromTelemetry(msg.data);
        // With the trailer on, the rear ToF sees the trailer: only the jackknife watch uses it
        if (trailer.on && st.tofRaw) { trailer.jack.onToF(st.tofRaw.rear); st.tofRaw = { ...st.tofRaw, rear: null }; }
        st.tofFresh = true;
        obstacles.setToF(st.tofRaw, vslam.pose, st.telemetryMs);
        traverse.observe(obstacles.tof.pts, st.telemetryMs / 1000);
        break;
      case 'lidar': {
        let scan = lidarToScan(msg);
        if (scan && trailer.on) scan = maskTrailer(scan);
        if (scan && lidarFrames.accept(msg, motionHist.latest)) {
          receivedRange('lidar', st.lidarFresh);
          // Typical point count per turn, to spot revolutions cut short by lost batches
          st.lidarTypical = st.lidarTypical ? st.lidarTypical * 0.95 + scan.count * 0.05 : scan.count;
          st.lidarScan = scan; st.lidarMs = performance.now(); st.lidarFresh = true; st.perf.scans = (st.perf.scans || 0) + 1;
        } else { st.rangeInput.received.lidar++; st.rangeInput.rejected.lidar++; }
        break;
      }
      case 'tof8x8': {
        const data = msg.data;
        if (!depthFrames.accept(data, motionHist.latest)) {
          st.rangeInput.received.depth++; st.rangeInput.rejected.depth++;
          break;
        }
        receivedRange('depth', st.tof8Fresh);
        st.tof8Zones = validTofZones(data);
        st.tof8Data = data;
        vslam.tof8Stats = { valid: st.tof8Zones.length, received: (vslam.tof8Stats?.received || 0) + 1, at: performance.now() };
        st.tof8Ms = performance.now(); st.tof8Fresh = true;
        if (vslam.tofFovAuto !== false && Number.isFinite(data?.fovDeg) && data.fovDeg >= 20 && data.fovDeg <= 100) vslam.tofCalibration.fovDeg = data.fovDeg;
        break;
      }
      case 'phone_status':
        st.operators = msg.data?.clients?.operators ?? 0;
        if (msg.data?.ble?.rolloverState) onPhoneRollover(msg.data.ble.rolloverState);
        break;
      case 'rollover': onPhoneRollover(msg.state); break;
      // A driver overrode the fall notice: fresh map and mapping again now, whatever the tilt
      case 'rollover_override': st.phoneRollover = 'OK'; st.forceResume = true; break;
      case 'control': onOperatorPacket(msg.packet); break;
      case 'drive': onDrive(msg); break;
      case 'brain_cmd': onCommand(msg); break;
      case 'video_frame': // JPEG data URLs (simulator / test harnesses via server.py)
        if (msg.dataUrl) fetch(msg.dataUrl).then((r) => r.blob()).then(onJpeg).catch(() => {});
        break;
      default: break;
    }
  };
}

function setVisualOdometry(on) {
  visualOdometry = on;
  try { localStorage.setItem(VISUAL_ODOMETRY_KEY, on ? '1' : '0'); } catch { /* storage off */ }
  send({ type: 'video', on });
  if (!on) { st.frame?.close?.(); st.frame = null; st.frameStamp = null; }
  log(`camera visual odometry ${on ? 'on' : 'off'}`);
}

function onJpeg(blob) {
  if (!visualOdometry) return; // frames already in flight when it was switched off
  if (st.decoding) return; // still decoding the previous one: skip (latest wins)
  st.decoding = true;
  const arrived = performance.now();
  const epoch = st.mapFrame;
  Promise.all([createImageBitmap(blob), blob.slice(0, 34).arrayBuffer().then(readFrameStamp)])
    .then(([bmp, stamp]) => {
      if (epoch !== st.mapFrame) { bmp.close(); return; }
      st.frame?.close?.(); st.frame = bmp; st.frameStamp = stamp; st.frameSeq++; st.frameMs = arrived; st.perf.frames++;
    })
    .catch(() => {})
    .finally(() => { st.decoding = false; });
}

function onImu(s) {
  if (!s?.gyro || !s?.accel) return;
  st.perf.imu++;
  const a = st.imuAcc || (st.imuAcc = { n: 0, gx: 0, gy: 0, gz: 0, ax: 0, ay: 0, az: 0 });
  if (Number.isFinite(s.t)) motionHist.push(s.t, s.gyro.z, vslam.pose.v || 0);
  shake.push(s);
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

/** Trailer angle from this turn's pole; the pole and the trailer left out of everything else. */
function maskTrailer(scan) {
  const drop = trailer.tracker.update(scan, performance.now() / 1000);
  if (!drop.size) return scan;
  const out = scan.filter((_, i) => !drop.has(i));
  out.maxGapRad = scan.maxGapRad; out.t = scan.t; out.count = scan.count;
  return out;
}

/** Trailer state for assist and navigation, the firmware's rear reflex, learning the zero. */
function trailerStep(now, dt, imu) {
  const nowS = now / 1000;
  // How far the trailer may swing comes from how tight the truck really turns (learned)
  if (now - (trailer.limitMs || 0) > 2000) {
    trailer.limitMs = now;
    const ms = motion.summary();
    if (ms.bins >= 6 && setTurnLimit(turnLimitFromMotion(ms))) {
      log(`trailer limits from the learned turn (${TRAILER.turnLimit.toFixed(2)}/m): asks ≤ ${(TRAILER.maxRefRad * 180 / Math.PI).toFixed(0)}°, jackknife past ${(TRAILER.jackknifeRad * 180 / Math.PI).toFixed(0)}°`);
    }
  }
  if (trailer.on) {
    const v = vslam.pose.v || 0;
    const k = Math.abs(v) > 0.02 ? (imu.gyro.z || 0) / v : 0;
    trailer.tracker.addTravel(v * dt);
    // How the trailer really swings (its solid axle scrubs): learned, then used everywhere
    if (trailer.response.step(trailer.tracker.fresh(nowS) ? trailer.tracker.phi : null, v * dt, k)) saveTrailer();
    if (trailer.tracker.learnStraight(v * dt, k, nowS)) log(`trailer: straight angle learned (${(trailer.tracker.zero * 180 / Math.PI).toFixed(1)}°)`);
    const T = trailer.tracker;
    const fresh = T.fresh(nowS);
    const j = trailer.jack.state(T.phi ?? 0, fresh);
    trailer.state = { phi: fresh ? T.phi : 0, fresh, jackknife: j.jackknife, byAngle: j.byAngle, byToF: j.byToF,
      seen: !!T.pole && nowS - T.pole.t < 0.5, zeroKnown: T.zero !== null, debug: T.debug };
  } else trailer.state = null;
  vslam.trailer = trailer.state;
  if (trailer.tracker.takeDirty()) saveTrailer();
  // The firmware's rear reflex (stop reversing under 65 mm) would always see the trailer: switched
  // off while it's hitched, re-sent every 2 s (it forgets on a reset)
  if ((trailer.on || trailer.offSends > 0) && now - trailer.fwSentMs > 2000) {
    trailer.fwSentMs = now;
    send({ type: 'rear_test_cmd', cmd: trailer.on ? 'mt1' : 'mt0' });
    if (!trailer.on) trailer.offSends--;
  }
}

function setTrailer(on) {
  if (trailer.on === on) return;
  trailer.on = on;
  trailer.jack = new JackknifeWatch();
  trailer.fwSentMs = -1e9;
  trailer.offSends = on ? 0 : 3;
  saveTrailer();
  log(on ? 'trailer hitched: reversing steers the trailer' : 'trailer off');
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
  if (manual && (vslam.autonomyActive || follower.active)) { follower.stop(vslam); vslam.clearGoal(); log('manual input: autonomy cancelled'); }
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
  const tilt = tiltDeg(imu);
  st.lastTilt = tilt;
  // Overridden: no new fall is detected until it has been upright once
  if (st.overridden && tilt < UPRIGHT_DEG) st.overridden = false;
  const falling = !st.overridden && tilt > FALL_DEG ? (st.overSinceMs < 0 ? (st.overSinceMs = now, false) : now - st.overSinceMs >= FALL_MS) : (st.overSinceMs = -1, false);
  if (st.forceResume) {
    st.forceResume = false;
    st.overridden = true;
    if (st.rollover) {
      clearMap();
      vslam.levelFromImu(imu);
      log('fall notice overridden by a driver: map cleared, mapping again');
      st.rollover = null;
      st.phoneTripped = false;
      st.lastTick = now;
    }
    return false;
  }

  if (!st.rollover) {
    if (!falling && st.phoneRollover === 'OK') return false;
    st.rollover = { sinceMs: now };
    follower.stop(vslam);
    st.phoneTripped = st.phoneRollover !== 'OK';
    st.uprightSinceMs = -1;
    if (vslam.autonomyActive) vslam.clearGoal();
    log('fell over: mapping paused; the map is cleared once it is back on its wheels');
    send({ type: 'brain_event', event: 'rollover' });
    return true;
  }
  // Paused: once flat and stable, and the phone's guard is OK again, start a fresh map
  if (tilt < UPRIGHT_DEG) { if (st.uprightSinceMs < 0) st.uprightSinceMs = now; } else st.uprightSinceMs = -1;
  const flat = st.uprightSinceMs >= 0 && now - st.uprightSinceMs >= UPRIGHT_MS;
  if (!flat || st.phoneRollover !== 'OK') return true;
  clearMap();
  vslam.levelFromImu(imu);
  log('upright: map cleared, mapping again');
  st.rollover = null;
  st.phoneTripped = false;
  st.lastTick = now;
  return false;
}

function clearMap() {
  lasting?.beforeReset();   // the session saved; the next one looks for its place on that map
  // Keep usable-range times: map reset cannot turn a missing fitted sensor into
  // an optional sensor or certify a new reading that has not arrived.
  rangePaint.clear();
  st.frame?.close?.(); st.frame = null; st.frameStamp = null;
  st.mapFrame = crypto.randomUUID();
  vslam.reset({ x: 0, y: 0, theta: 0 });
  traverse.reset(); passScore.reset();   // in the old map's frame
  st.lidarFresh = st.tofFresh = st.tof8Fresh = false;
  st.rangeInput = { received: {lidar:0,depth:0,perimeter:0}, overwritten: {lidar:0,depth:0,perimeter:0}, rejected: {lidar:0,depth:0,perimeter:0} };
  peopleTracker.reset();
  vslam.vehicle.speedCurve = speedCurve;
  applyMotion(vslam.vehicle);
  st.lastMapMs = 0;
  send({ type: 'brain_event', event: 'mapCleared' });
}

/** The map's frame moved under everything (the lasting map merged in, rolled back, forgotten). */
function frameMoved() {
  follower.stop(vslam);
  st.mapFrame = crypto.randomUUID();   // world-anchored colours need fresh observations
  traverse.reset(); passScore.reset();
  rangePaint.clear();
  peopleTracker.reset();
  st.lastMapMs = 0;
}

// The lasting map, kept on the phone; each save also goes to the relay (its copy, for backup and
// the server mapper), in chunks the relay takes out of the stream to operators
const MIRROR_CHUNK = 48 * 1024;
const mirrorQueue = [];
const lasting = new LastingKeeper(vslam, 'truck', { log, mirror: async (raw, entry) => {
  // gzip'd for the trip (about half); the relay unpacks it
  let bytes = raw;
  try { bytes = new Uint8Array(await new Response(new Blob([raw]).stream().pipeThrough(new CompressionStream('gzip'))).arrayBuffer()); } catch { /* sent as it is */ }
  const n = Math.ceil(bytes.length / MIRROR_CHUNK), id = `${entry.version}-${entry.saved}`;
  mirrorQueue.length = 0;   // a newer save replaces one still going out
  for (let k = 0; k < n; k++) {
    let bin = '';
    const part = bytes.subarray(k * MIRROR_CHUNK, (k + 1) * MIRROR_CHUNK);
    for (let i = 0; i < part.length; i += 8192) bin += String.fromCharCode.apply(null, part.subarray(i, i + 8192));
    mirrorQueue.push({ type: 'lasting_map_chunk', source: 'truck', id, k, n, size: bytes.length, ...(k === 0 ? { meta: entry.meta, saved: entry.saved } : {}), b64: btoa(bin) });
  }
} });
setInterval(() => { for (let i = 0; i < 4 && mirrorQueue.length; i++) send(mirrorQueue.shift()); }, 250);

// Calibration changes the mapping frame; do not carry drive/follow intent across it.
function stopForCalibration() {
  follower.stop(vslam);
  vslam.clearGoal();
  sendControl(0, 0);
  st.drive = null; st.driving = false;
}

function onCommand(msg) {
  if (st.opPacket?.estop && ['goto', 'explore', 'follow'].includes(msg.cmd)) return;
  switch (msg.cmd) {
    case 'follow':
      if (follower.active) { follower.stop(vslam); log('follow stopped'); } else { vslam.clearGoal(); follower.start(performance.now() / 1000); log('follow: looking for legs ahead'); }
      break;
    case 'goto':
      follower.stop(vslam);
      vslam.autoExplore = false;
      vslam.planPathTo(msg.x, msg.y);
      log(`goal ${msg.x.toFixed(2)}, ${msg.y.toFixed(2)}`);
      break;
    case 'explore':
      follower.stop(vslam);
      if (vslam.autoExplore) vslam.clearGoal(); else vslam.startAutoExplore();
      log(vslam.autoExplore ? 'exploring' : 'explore stopped');
      break;
    case 'clearGoal': follower.stop(vslam); vslam.clearGoal(); break;
    case 'cameraCalibration': {
      const cal = normalizeCameraCal(msg.cal);
      if (!cal) { send({ type:'brain_event', event:'cameraCalibration', ok:false }); break; }
      stopForCalibration();
      let persisted = true;
      try { saveCameraCal(cal); } catch { persisted = false; }
      setCameraCalOverride(cal);
      clearMap();
      send({ type:'brain_event', event:'cameraCalibration', ok:true, persisted });
      break;
    }
    case 'tofCalibration': {
      if (!validTofCalibration(msg.cal)) break;
      stopForCalibration();
      const { yawDeg, pitchDeg, offsetMm, fovDeg } = msg.cal;
      const cal = { yawDeg, pitchDeg, offsetMm, fovDeg, rollDeg: msg.cal.rollDeg ?? 0, autoFov: msg.cal.autoFov === true };
      vslam.tofCalibration = cal; vslam.tofFovAuto = cal.autoFov;
      try { saveTofCalibration(cal); } catch { /* storage off */ }
      clearMap();
      break;
    }
    case 'reset': clearMap(); log('map cleared'); break;
    case 'lasting':
      // The lasting map (lasting-keeper.js): save now, roll back to the save before, forget it
      if (msg.op === 'save') lasting.saveNow().then((e) => send({ type: 'brain_event', event: 'lasting', op: 'save', ok: Boolean(e), version: e?.version ?? null }));
      else if (msg.op === 'rollback' || msg.op === 'forget') {
        stopForCalibration();
        lasting[msg.op]().then(() => { frameMoved(); send({ type: 'brain_event', event: 'lasting', op: msg.op, ok: !lasting.error, versions: lasting.versions }); });
      }
      break;
    case 'resetSpeedCurve': speedCurve.reset(); saveCurve(); motion.reset(); saveMotion(); applyMotion(vslam.vehicle); log('learned driving model reset'); break;
    case 'stitch': {
      const r = vslam.stitchMapNow();
      st.mapFrame = crypto.randomUUID(); // world-anchored colours need fresh observations
      traverse.reset();                  // the stitch moves the frame
      send({ type: 'brain_event', event: 'stitched', stitched: r.stitched, elapsedMs: Math.round(r.elapsedMs) });
      break;
    }
    case 'config':
      if (typeof msg.crawl === 'boolean') st.crawl = msg.crawl;
      if (typeof msg.trailer === 'boolean') setTrailer(msg.trailer);
      if (msg.trailerStraight === true) log(trailer.tracker.setStraight(performance.now() / 1000) ? 'trailer: straight angle set' : 'trailer: pole not seen, straight angle not set');
      for (const k of ['liveAvoid', 'partialPaths', 'blindDrive', 'shortPlan']) {
        if (typeof msg[k] === 'boolean') { vslam.driveConfig[k] = msg[k]; log(`${k} ${msg[k] ? 'on' : 'off'}`); }
      }
      if (typeof msg.visualOdometry === 'boolean' && msg.visualOdometry !== visualOdometry) setVisualOdometry(msg.visualOdometry);
      if (Number.isFinite(msg.trimUs)) { st.trimUs = msg.trimUs; vslam.vehicle.trimUs = msg.trimUs; }
      if (msg.navLimits === 'default') {
        vslam.resetNavLimits();
        try { localStorage.removeItem(NAV_LIMITS_KEY); } catch { /* storage off */ }
        log('navigator stop limits: defaults');
      } else if (msg.navLimits && typeof msg.navLimits === 'object') {
        const lim = vslam.setNavLimits(msg.navLimits);
        try { localStorage.setItem(NAV_LIMITS_KEY, JSON.stringify(lim)); } catch { /* storage off */ }
        log(`navigator stop limits: obstacles from ${Math.round(lim.minObstacleM * 1000)} mm, tilt ${lim.stopTiltDeg}°`);
      }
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
  // Camera counts only while frames keep coming (it pauses while a call borrows it for the top
  // camera); a frozen last frame would read as "not moving" to visual odometry
  vslam.sensorConfig.nx1Camera = visualOdometry && Boolean(st.frame) && now - (st.frameMs || 0) < 700;
  // Each revolution is mapped once, on the tick after it arrives; the lidar counts as fitted while scans keep coming
  vslam.sensorConfig.d500Lidar360 = now - st.lidarMs < 1000;
  // Perimeter ToFs map their returns too (each reading once, as the lidar's revolutions). Only
  // hits: telemetry can't tell "nothing in range" from "not fitted" (both 255)
  vslam.sensorConfig.tof400c3x = now - (st.telemetryMs || -1e9) < 1000;
  let perimeterToF = null;
  if (st.tofFresh && st.tofRaw) {
    for (const [k, d] of Object.entries(st.tofRaw)) {
      const m = LAYOUT.tofs?.[k];
      if (!m || !(d > 0.03)) continue;
      (perimeterToF = perimeterToF || {})[k] = { relAngle: m.yawRad, distM: d, hit: true };
    }
  }
  if (st.tofFresh && !perimeterToF) st.rangeInput.rejected.perimeter++;
  st.tofFresh = false;
  vslam.sensorConfig.frontTof8x8 = now - (st.tof8Ms ?? -1e9) < 500;
  const tofFrame = st.tof8Fresh && vslam.sensorConfig.frontTof8x8 ? prepareTof8(st.tof8Data, motionHist) : null;
  // The sensor is working while current frames with valid zones arrive; how many of them the
  // frame-to-frame check passes (fewer while braking or turning) is no sign of it failing
  const tofZones = tofFrame ? depthConfirm.filter(tofFrame, st.tof8Data?.t) : null;
  if (tofFrame?.length) st.tof8UsableMs = now - (Number.isFinite(st.tof8Data.t) ? Math.max(0, motionHist.latest - st.tof8Data.t) * 1000 : 0);
  if (st.tof8Fresh && !tofFrame?.length) st.rangeInput.rejected.depth++;
  st.tof8Fresh = false;
  // Lidar: weak returns, edge ghosts and strays out, broken turns flagged, every point moved to now
  let d500 = null;
  if (st.lidarFresh && st.lidarScan.t !== null && !currentLidarStamp(st.lidarScan.t, motionHist.latest)) {
    // A queued scan may expire between receipt and the WebView processing tick.
    st.rangeInput.rejected.lidar++;
  } else if (st.lidarFresh) {
    const prep = prepareD500(st.lidarScan, motionHist, { tScan: st.lidarScan.t, typicalCount: st.lidarTypical || 0 });
    if (!prep.partial && prep.rays.length >= 10) st.lidarUsableMs = now - Math.max(0, prep.stats.lagMs || 0);
    if (!prep.rays.length) st.rangeInput.rejected.lidar++;
    d500 = prep;
    const L = st.lidarStats || (st.lidarStats = { n: 0, weak: 0, ghost: 0, stray: 0, partial: 0, lagMs: 0 });
    // People's legs: flagged (not mapped as walls), and temporary obstacles for the planner
    const ppl = peopleTracker.update(prep.rays, vslam.pose, now / 1000, (x, y) => vslam.isSeenFree(x, y));
    vslam.setPeople(ppl.people, ppl.forget);
    L.n++; L.weak += prep.stats.weak; L.ghost += prep.stats.ghost; L.stray += prep.stats.stray; L.partial += prep.partial ? 1 : 0; L.lagMs = prep.stats.lagMs ?? L.lagMs;
  }
  const sensors = d500 || perimeterToF || tofZones ? { ...(d500 ? { d500Scan: d500.rays, d500Partial: d500.partial } : {}), ...(perimeterToF ? { perimeterToF } : {}), ...(tofZones ? { tofZones } : {}) } : null;
  st.lidarFresh = false;
  const t0 = performance.now();
  const stamp = st.frameStamp;
  const cameraFrame = stamp?.exposure ? {
    id: `${stamp.seq}:${stamp.sensorMs}`, clock: 'sensor', timeMs: stamp.sensorMs,
    ageMs: imu.t * 1000 - stamp.sensorMs,
  } : { id: st.frameSeq, clock: 'arrival', timeMs: st.frameMs, ageMs: now - st.frameMs };
  vslam.processFrame(st.frame, imu, { v: speedCurve.speed(escUs), omega: imu.gyro.z }, dt, sensors, cameraFrame);
  rangePaint.collect(vslam, now, imu.t > 0 ? imu.t * 1000 : null, st.mapFrame);
  if (vslam.autonomyActive || follower.active) {
    const failure = st.lidarUsableMs === null || now - st.lidarUsableMs > AUTONOMY_LIDAR_FRESH_MS
      ? 'lidar-unavailable'
      : st.tof8UsableMs !== null && now - st.tof8UsableMs > AUTONOMY_DEPTH_FRESH_MS
        ? 'depth-unavailable' : null;
    if (failure) {
      follower.stop(vslam);
      vslam._navStop(failure);
      // A pre-goal manual intent must not take over in the same tick as this stop.
      st.drive = null; st.driving = false;
      sendControl(0, 0);
      log(failure === 'lidar-unavailable' ? 'lidar unavailable: autonomy stopped' : 'front depth unavailable: autonomy stopped');
    }
  }
  if (follower.active) {
    const was = follower.state;
    follower.step(vslam, sensors?.d500Scan || null, now / 1000);
    if (follower.state !== was) log(`follow: ${follower.message || follower.state}`);
  }
  const ms = performance.now() - t0;
  if (sensors) obstacles.setLidar(sensors.d500Scan, vslam.pose, now);
  if (sensors?.d500Scan) traverse.observe(obstacles.lidar.pts, now / 1000);
  // Learn the ESC curve only from the pulse the ESP32 actually outputs
  const fixes = vslam.drainScanFixes();
  const telFresh = st.telemetry && now - st.telemetryMs < TELEMETRY_FRESH_MS;
  if (telFresh) speedCurve.update(dt, st.telemetry.escPwmUs, fixes);
  if (motion.update(vslam._clockS, telFresh ? st.telemetry.servoPwmUs : null, telFresh ? st.telemetry.escPwmUs : null, imu.gyro.z, fixes)) {
    vslam.vehicle.steerTauS = motion.taus().steer;
  }
  const P = st.perf;
  P.n++; P.sum += ms; P.max = Math.max(P.max, ms); P.ticks++;
  trailerStep(now, dt, imu);
  // Score the driving as it happens and credit (or debit) what the truck and trailer drove over
  {
    // What the ESP32 really outputs (telemetry), so unassisted driving is scored too; the brain's
    // own last command only without telemetry
    const v = vslam.pose.v || 0, tel = telFresh ? st.telemetry : null, last = st.sent[st.sent.length - 1];
    const cmd = tel ? { steering: (tel.servoPwmUs - 1500) / 350, throttle: (tel.escPwmUs - 1500) / 500 }
      : last && Date.now() - last[0] < 300 ? { steering: last[1], throttle: last[2] } : { steering: 0, throttle: 0 };
    const vCmd = tel ? (Math.abs(tel.escPwmUs - 1500) > 2 ? speedCurve.speed(tel.escPwmUs) : 0) : null;
    const sc = passScore.step({ dt, cmd, v, vCmd, crawl: st.crawl, veh: vslam.vehicle, taus: motion.taus(), shake: shake.take(), att: vslam.attitude });
    const ts = trailer.state;
    if (Math.abs(v) > 0.01) traverse.pass(vslam.pose, Math.sign(v), Math.abs(v) * dt, sc, now / 1000, { phi: ts?.fresh ? ts.phi : null, speed: Math.abs(v) });
  }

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
      if (cmd.active) {
        const plan = vslam.driveConfig.shortPlan !== false ? shortPlan(vslam, { crawl: st.crawl, body: toBody(vslam._livePoints(), vslam.pose) }) : null;
        sendControl(cmd.steering, cmd.throttle, plan);
      } else sendControl(0, 0);
    }
  }

  // Assisted manual: execute the operator's stick intent while it keeps arriving
  const estoppedNow = st.opPacket && now - st.opPacketMs < OPERATOR_PACKET_FRESH_MS && st.opPacket.estop;
  if (!vslam.autonomyActive) {
    if (st.drive && now - st.driveMs < DRIVE_FRESH_MS && !estoppedNow) {
      const out = assist.step(st.drive, { vMeas: vslam.pose.v || 0, pose: vslam.pose, points: obstacles.bodyPoints(vslam.pose, now), crawl: st.crawl, dt, trailer: trailer.state, traverse: (dir) => bodyQuery(traverse, vslam.pose, dir, now / 1000) });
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
        sent: st.sent,                 // commands really sent: the in-flight part of the prediction
        traverse: { ...traverse.summary(), score: passScore.last },   // what's been driven over; how the driving scores now
        sensorTimeMs: st.lastImu?.t > 0 ? st.lastImu.t * 1000 : null,
        mapFrame: st.mapFrame,
        lasting: lasting.status(),
        paintScans: rangePaint.snapshot(vslam, performance.now(), st.mapFrame),
        paintStreamStats: { ...rangePaint.stats },
        rangeStats: { ...vslam.rangeStats },
        rangeInputStats: { received:{...st.rangeInput.received}, overwritten:{...st.rangeInput.overwritten}, rejected:{...st.rangeInput.rejected} },
        caps: ['drive'],
        prox: obstacles.hasData(now) ? { front: m(c.front), left: m(c.left), right: m(c.right), rear: m(c.rear) } : null,
        assist: st.driving ? { vAllowed: +Math.min(assist.last.vAllowed, 9.999).toFixed(3), free: m(assist.last.free), limited: assist.last.limited, stale: st.driveStale, trailerHold: assist.last.trailerHold || null, hit: assist.last.hit || null, push: +(assist.last.steeringPush || 0).toFixed(3), trav: assist.last.trav || 0, trailerSteer: Boolean(assist.last.trailerSteer), out: [+assist.last.steering.toFixed(3), +assist.last.throttle.toFixed(3)] } : { stale: st.driveStale },
        trailer: trailer.state ? {
          phiDeg: +(trailer.state.phi * 180 / Math.PI).toFixed(1), fresh: trailer.state.fresh, seen: trailer.state.seen,
          zeroKnown: trailer.state.zeroKnown, jackknife: trailer.state.jackknife, byAngle: trailer.state.byAngle, byToF: trailer.state.byToF,
          maxDeg: +(TRAILER.maxRefRad * 180 / Math.PI).toFixed(1), jackknifeDeg: +(TRAILER.jackknifeRad * 180 / Math.PI).toFixed(1),
          learnedLcm: trailer.response.L ? +(trailer.response.L * 100).toFixed(1) : null, learnedN: trailer.response.n,
          poleCands: trailer.state.debug?.cands?.slice(0, 6) || [], poleVerdict: trailer.state.debug?.verdict || null,
        } : null,
        speedCurve: speedCurve.summary(),
        motion: motion.summary(),
        tof: st.tofRaw && now - (st.telemetryMs || -1e9) < 600 ? st.tofRaw : null, // perimeter ToF readings (m)
        live: { ...vslam.liveState, free: m(vslam.liveState.free ?? NaN) },
        auto: Object.fromEntries(['liveAvoid', 'partialPaths', 'blindDrive', 'shortPlan'].map((k) => [k, vslam.driveConfig[k] !== false])),
        navMessage: vslam.navMessage || '',
        relocalised: vslam.mapStats.relocalised || 0,
        tiltDeg: +(st.lastTilt || 0).toFixed(1), // IMU tilt from level (live colouring skips tipped frames)
        tofCalibration: vslam.tofCalibration,
        navLimits: vslam.navLimits(),
        visualOdometry,
        cameraCalibration: normalizeCameraCal(cameraCal()),
        follow: follower.showing ? follower.summary() : null,
        people: peopleTracker.people.slice(0, 12).map((p) => [+p.x.toFixed(2), +p.y.toFixed(2)]),
        rollover: st.rollover ? {
          paused: true, phone: st.phoneRollover, tiltDeg: Math.round(st.lastTilt || 0),
        } : null,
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

function sendControl(steering, throttle, plan = null) {
  st.seq = (st.seq + 1) & 0xff;
  // The last ~0.7 s of what was really sent (phone time), for the cockpit's lag prediction
  const tNow = Date.now(), S = st.sent;
  if (!S.length || tNow - S[S.length - 1][0] >= 30 || Math.abs(S[S.length - 1][1] - steering) > 0.05 || Math.abs(S[S.length - 1][2] - throttle) > 0.05) S.push([tNow, +steering.toFixed(3), +throttle.toFixed(3)]);
  while (S.length && tNow - S[0][0] > 700) S.shift();
  const frame = (s, t) => Array.from(encodeControlPacket({ seq: st.seq, steering: s, throttle: t, armed: true, crawlMode: st.crawl, estop: false, trim: st.trimUs }));
  const msg = { type: 'control', packet: frame(steering, throttle) };
  // What the phone plays if the next command doesn't come (short-plan.js); older apps ignore it
  if (plan) { msg.plan = plan.map((p) => frame(p.steering, p.throttle)); msg.planStepMs = Math.round(PLAN_STEP_S * 1000); }
  send(msg);
}

// Once a second: performance summary (also shown to operators)
setInterval(() => {
  const P = st.perf;
  P.out = {
    ...P.out,
    slamMeanMs: P.n ? +(P.sum / P.n).toFixed(1) : 0,
    slamMaxMs: +P.max.toFixed(1),
    tickHz: P.ticks, frameHz: P.frames, imuHz: P.imu, lidarHz: P.scans || 0, lidarPoints: st.lidarScan?.length || 0,
    // Lidar prep over the last second: points dropped per turn, broken turns, scan age when mapped
    lidarPrep: st.lidarStats?.n ? {
      weak: +(st.lidarStats.weak / st.lidarStats.n).toFixed(1), ghost: +(st.lidarStats.ghost / st.lidarStats.n).toFixed(1),
      stray: +(st.lidarStats.stray / st.lidarStats.n).toFixed(1), partial: st.lidarStats.partial, lagMs: st.lidarStats.lagMs,
    } : null,
  };
  st.lidarStats = null;
  // The lasting map: saved when due; the truck just found its place on it → the map frame moved
  if (lasting.tick()) {
    frameMoved();
    const s = lasting.status();
    log(`lasting map: found the truck's place (search ${s.searches}, score ${s.lastScore})`);
    send({ type: 'brain_event', event: 'lasting', op: 'located', ok: true });
  }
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

lasting.start().then(() => frameMoved());
connect();
window.__BRAIN__ = { vslam, st, speedCurve, motion, obstacles, assist, onPhoneRollover };
