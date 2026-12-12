/**
 * Operator cockpit: input (gamepad / keyboard / virtual stick / click-to-drive), binary BLE
 * protocol, ESP32-C6 emulator, synthetic SCX30 world, the live phone app link and the SLAM map.
 */

import {
  clamp,
  encodeControlPacket,
  ESP32C6Emulator,
  ESC_MIN_US,
  ESC_MAX_US,
  STEER_MIN_US,
  STEER_MAX_US,
  PWM_NEUTRAL_US,
  formatPacketHex,
} from './protocol.js';
import { SyntheticSCX30World } from './sim-world.js';
import { SimSensorStream } from './sim-sensors.js';
import { SPEC } from './vehicle-spec.js';
import { ICON, setIconButton } from './icons.js';
import { MonocularIMUVSLAM, VSLAM_IMG_W, VSLAM_IMG_H } from './vslam.js';
import { GamepadController } from './gamepad.js';
import { maxSpeed } from './navigation.js';
import { mapRelativeStick } from './map-stick.js';
import { TruckCall } from './call.js';
import { makeReplica, dropReplica, applyBrainState, applyBrainMap, isBrainMap, lidarToScan } from './brain-link.js';
import { DrivingAids } from './driving-aids.js';
import { TrailerTracker, JackknifeWatch, TRAILER, setTurnLimit, turnLimitFromMotion } from './trailer.js';
import { MotionModel } from './motion-model.js';
import { tofFromSim, tofFromTelemetry } from './proximity.js';
import { Honker } from './honk.js';
import { SplatCapture } from './splat-capture.js';
import { readFrameStamp } from './frame-stamp.js';
import { setCameraCalOverride, simCameraCal, normalizeCameraCal } from './camera-model.js';
import { wireCaptureUi } from './capture-ui.js';
import { SimShare } from './sim-share.js';
import { MapFeed } from './map-feed.js';
import { SplatLayer } from './splat-ui.js';
import { LiveColourFeed } from './live-colour.js';
import { drawMapProjection } from './camera-nav.js';
import { LegFollower } from './leg-follow.js';
import { PeopleTracker } from './people.js';
import { validTofZones, Tof8FrameGate } from './tof8x8.js';
import { Tof8FloorCalibration } from './tof8-floor-cal.js';
import { drawTofZoneOverlay } from './tof-overlay.js';
import { LastingKeeper } from './lasting-keeper.js';
// Simulator's raw sensors for the server mapper (created first: resetSimulation uses it at startup)
const mapFeed = new MapFeed();

const $ = (id) => document.getElementById(id);
const liveDepthFrames = new Tof8FrameGate();

// Header
const btnModeSim = $('btn-mode-sim');
const btnModeLive = $('btn-mode-live');
const espStatusPill = $('esp-status-pill');
const espStatusText = $('esp-status-text');
const btnSkipArm = $('btn-skip-arm');
const gamepadStatusPill = $('gamepad-status-pill');
const gamepadStatusText = $('gamepad-status-text');
const btnSpeedCrawl = $('btn-speed-crawl');
const btnSpeedFull = $('btn-speed-full');
const btnEstop = $('btn-estop');

// Stage toolbar
const btnCamOnboard = $('btn-cam-onboard');
const btnCamChase = $('btn-cam-chase');
const chkKlt = $('chk-klt');
const chkTofOverlay = $('chk-tof-overlay');
const chkScan = $('chk-scan');
const chkTrajectory = $('chk-trajectory');
const chkLoops = $('chk-loops');
const chkKeyframes = $('chk-keyframes');

// Stage
const viewCameraBox = $('view-camera-box');
const viewMapBox = $('view-map-box');
const cameraCanvas = $('camera-canvas');
const cameraCtx = cameraCanvas.getContext('2d');
const liveVideo = $('live-video');
const hudDriveMode = $('hud-drive-mode');
const hudSpeed = $('hud-speed');
const hudTilt = $('hud-tilt');
const mapCanvas = $('map-canvas');
const mapCtx = mapCanvas.getContext('2d');
const btnMap2D = $('btn-map-2d');
const btnMap3D = $('btn-map-3d');
const btnMapFollow = $('btn-map-follow');
const btnMapFree = $('btn-map-free');
const btnMapZoomIn = $('btn-map-zoom-in');
const btnMapZoomOut = $('btn-map-zoom-out');
const mapHintChip = $('map-hint-chip');
const btnMapCompass = $('btn-map-compass');
const compassNeedle = $('compass-needle');
const compassLabel = $('compass-label');

// Action bar
const btnAutoExplore = $('btn-auto-explore');
const btnClearGoal = $('btn-clear-goal');
const btnStitchMap = $('btn-stitch-map');
const btnResetVslam = $('btn-reset-vslam');
const btnResetWorld = $('btn-reset-world');
const mapStats = $('map-stats');

// Sidebar
// Pose / localization / map readouts are no longer on screen (detached: still updated, unseen)
const offscreen = () => document.createElement('div');
const valPose = offscreen();
const subPose = offscreen();
const lblLoc = offscreen();
const valLoc = offscreen();
const subLoc = offscreen();
const valMap = offscreen();
const subMap = offscreen();
const valAutonomy = $('val-autonomy');
const subAutonomy = $('sub-autonomy');
const autonomyChip = $('autonomy-chip');
const loadoutModeTag = $('loadout-mode-tag');
const loadoutBudgetText = $('loadout-budget-text');
const sensorSwitches = {
  d500Lidar360: $('sw-d500'),
  tof400c3x: $('sw-tof400c'),
  frontTof8x8: $('sw-tof8x8'),
  nx1Camera: $('sw-camera'),
  nx1Imu: $('sw-imu'),
  nx1Compass: $('sw-compass'),
};
const sliderTofYaw = $('slider-tof-yaw');
const sliderTofPitch = $('slider-tof-pitch');
const sliderTofRoll = $('slider-tof-roll');
const sliderTofOffset = $('slider-tof-offset');
const sliderTofFov = $('slider-tof-fov');
const valCalibYaw = $('val-calib-yaw');
const valCalibPitch = $('val-calib-pitch');
const valCalibRoll = $('val-calib-roll');
const valCalibOffset = $('val-calib-offset');
const valCalibFov = $('val-calib-fov');
const btnResetCalib = $('btn-reset-calib');
const btnTofFloorCal = $('btn-tof-floor-cal');
const tofCalStatus = $('tof-cal-status');
const escPwmText = $('esc-pwm-text');
const escPwmFill = $('esc-pwm-fill');
const servoPwmText = $('servo-pwm-text');
const servoPwmFill = $('servo-pwm-fill');
const trimText = $('trim-text');
const btnTrimLeft = $('btn-trim-left');
const btnTrimRight = $('btn-trim-right');
const bleHexText = $('ble-hex-text');
const bleRateText = $('ble-rate-text');
const bleDroppedText = $('ble-dropped-text');
const joystickPad = $('joystick-pad');
const joystickKnob = $('joystick-knob');

// Offscreen canvas for the onboard camera (consumed by SLAM + display)
const onboardCanvas = document.createElement('canvas');
onboardCanvas.width = 480;
onboardCanvas.height = 300;
const onboardCtx = onboardCanvas.getContext('2d');

// Core subsystems
const simWorld = new SyntheticSCX30World();
// The simulator's driving camera copies the truck's (calibrated mount, lens and distortion);
// ?simlens=ideal gives the old plain pinhole of the vehicle-spec.js estimates
simWorld.cameraModel = new URLSearchParams(location.search).get('simlens') === 'ideal' ? 'ideal' : 'real';
simWorld.sensorGeometry = simWorld.gl ? 'mesh' : 'analytic';
const simSensors = new SimSensorStream(simWorld);
// The simulated truck starts with its trailer hitched (the Trailer hitched box unhitches it)
simWorld.trailerOn = true;
// The rigid-body MuJoCo truck takes over once its WASM has loaded (kinematic model until then)
simWorld.initPhysics().then((ok) => console.info(ok ? 'Sim physics: MuJoCo rigid-body truck' : 'Sim physics: kinematic fallback'));
const vslam = new MonocularIMUVSLAM();
// The installed VL53L7CX is part of the default simulated truck loadout.
vslam.sensorConfig.frontTof8x8 = true;
const espEmulator = new ESP32C6Emulator({ bootArmDelayMs: 1500 });
const gamepad = new GamepadController();
// Gamepad dead zones per axis (Driving menu), kept in this browser. The two shared settings of
// v1 (stick, trigger) carry over to the axes they covered.
{
  const KEY = 'teleplisence.deadzones.v2', OLD = 'teleplisence.deadzones.v1';
  const dz = gamepad.deadzones;
  try {
    const v2 = JSON.parse(localStorage.getItem(KEY) || 'null');
    const v1 = v2 ? null : JSON.parse(localStorage.getItem(OLD) || 'null');
    if (v2) for (const k of Object.keys(dz)) { if (Number.isFinite(v2[k])) dz[k] = v2[k]; }
    else if (v1) {
      if (Number.isFinite(v1.stick)) dz.steer = dz.lookX = dz.lookY = v1.stick;
      if (Number.isFinite(v1.trigger)) dz.r2 = dz.l2 = v1.trigger;
    }
  } catch { /* storage off */ }
  const save = () => { try { localStorage.setItem(KEY, JSON.stringify(dz)); } catch { /* storage off */ } };
  const keys = Object.keys(dz);
  for (const k of keys) {
    const el = $('slider-dz-' + k), out = $('val-dz-' + k);
    const show = () => { out.textContent = `${el.value}%`; };
    el.value = String(Math.round(dz[k] * 100)); show();
    el.addEventListener('input', () => { dz[k] = +el.value / 100; show(); save(); });
  }
  // Live raw readings while the Driving menu is open (triggers 0..100 %, sticks ± from centre)
  let timer = 0;
  const readout = () => {
    const pad = gamepad.connectedGamepadName && gamepad.gamepadIndex !== null;
    for (const k of keys) {
      const v = gamepad.raw[k] || 0;
      $('raw-dz-' + k).textContent = pad ? `now ${Math.round(Math.abs(v) * 100)}%` : '';
    }
  };
  $('driving-menu').addEventListener('toggle', (e) => {
    clearInterval(timer);
    if (e.target.open) { readout(); timer = setInterval(readout, 150); }
  });
}
const aids = new DrivingAids(vslam);

const state = {
  mode: 'sim',           // 'sim' | 'live'
  primaryView: 'map',
  viewMode: 'map', // 'map' | 'split'
  splitProjection: false,
  cameraView: 'onboard', // 'onboard' | 'chase'
  showKltOverlay: true,
  showTofOverlay: true,
  mapLayers: { scan: true, trajectory: true, loops: true, keyframes: false, camColour: true, heightFill: true, camProject: 'sphere', camProjectM: 1.5, truckModel: true },
  crawlMode: true,
  estop: false,
  trimUs: 0,
  seq: 0,
  lastPacketSentMs: 0,
  lastFrameMs: performance.now(),
  ws: null,
  wsConnected: false,
  rtcPeer: null,
  liveTelemetry: null,
  liveImu: { t: 0, gyro: { x: 0, y: 0, z: 0 }, accel: { x: 0, y: 0, z: 9.81 } },
  liveImgFallback: null,
  brainLastMs: -1e9,     // last brain_state from a SLAM brain on the link (e.g. the phone app)
  phoneStatus: null,
  // Input profile drives map defaults: 'desk' (mouse / keyboard) or 'gamepad'.
  // Each profile remembers its own compass choice (defaults: desk = map-locked, gamepad = car-locked).
  inputProfile: null,
  orientPref: { desk: 'map', gamepad: 'car' },
};

// Splats (Options → Splats, or dropped on the map): kept on the server, placed on the map by themselves
const splatLayer = new SplatLayer({ vslam, mapCanvas });
window.__SCX30_APP__ = { state, simWorld, simSensors, vslam, espEmulator, gamepad, aids, splatLayer, applyInputProfile: (...a) => applyInputProfile(...a) };

// --- Rollover: the phone stopped the truck because it fell over --------------------------------
// It stays stopped (and the brain doesn't map) until it is flat and steady again and a driver
// acknowledges here; then the throttle has to be released once.
const rolloverUi = (() => {
  const box = $('rollover-overlay');
  const text = $('rollover-text');
  const ack = $('rollover-ack');
  const course = $('rollover-course');
  const resume = $('rollover-resume');
  const note = $('rollover-note');
  let phase = 'OK', acknowledged=false;
  const render = (acked) => {
    const live = state.mode === 'live';
    box.hidden = !live || phase === 'OK';
    if (box.hidden) { course.checked = false; resume.disabled = true; note.textContent = ''; return; }
    const lost = ' The map is cleared when it is back on its wheels.';
    if (phase === 'FALLEN') {
      text.textContent = `The truck has fallen over. Driving is stopped and mapping is paused.${lost} Set it back on its wheels, on a flat surface.`;
      ack.hidden = true;
      note.textContent = 'Waiting for it to be flat and steady…';
    } else if (acked) {
      text.textContent = 'Acknowledged. Driving resumes as soon as the throttle is released.';
      ack.hidden = true;
      note.textContent = '';
    } else {
      text.textContent = `It is back on its wheels. Driving and mapping stay paused until you confirm.${lost}`;
      ack.hidden = false;
      resume.disabled = !course.checked;
    }
  };
  course.addEventListener('change', () => { resume.disabled = !course.checked; });
  // Clicking outside the card overrides the guard: fresh map and controls back, whatever the tilt
  box.addEventListener('click', (e) => {
    if (e.target !== box || !state.ws || state.ws.readyState !== WebSocket.OPEN) return;
    state.ws.send(JSON.stringify({ type: 'rollover_override' }));
    phase = 'OK';
    render(false);
  });
  resume.addEventListener('click', () => {
    if (!course.checked || !state.ws || state.ws.readyState !== WebSocket.OPEN) return;
    state.ws.send(JSON.stringify({ type: 'rollover_ack' }));
    resume.disabled = true;
    note.textContent = 'Sending…';
  });
  return {
    get phase(){return phase;},
    status(){return phase==='OK'?'Vehicle upright':phase==='FALLEN'?'Fallen: set upright and steady':acknowledged?'Release throttle to continue':note.textContent||'Upright: choose Continue after fall';},
    resume(){
      if(phase==='OK'||phase==='FALLEN'||acknowledged)return false;
      course.checked=true;resume.disabled=false;resume.click();return true;
    },
    fromPhone(s, acked) {
      if (typeof s !== 'string') return;
      if (s !== phase) {
        if (s === 'FALLEN') course.checked = false;
        note.textContent = '';
        phase = s;
      }
      acknowledged=Boolean(acked);render(acknowledged);
    },
    ackResult(ok) {
      note.textContent = ok ? '' : 'Not yet: it has to stay flat and steady first.';
      if (!ok) resume.disabled = !course.checked;
    },
  };
})();

window.__SCX30_APP__.rolloverUi = rolloverUi;

// VR is another presentation of this cockpit, never a second control client.
let vrView=null, vrLink=null, vrActive=false, vrOpening=false;
let vrIntent={steering:0,throttle:0,source:'idle',t:-Infinity};
const clearVrHistory=()=>{if(vrLink){vrLink._clearFrames();vrLink.hist.length=0;vrLink.mapSeq++;}};
async function openVrView(){
  if(vrOpening)return;
  vrOpening=true;
  const host=$('vr-view');host.hidden=false;
  try {
    if(!vrView){
      const [{mountVR},{VrLink}]=await Promise.all([import('./vr.js'),import('./vr-data.js')]);
      vrLink=new VrLink({shared:{vslam,capture,colourFeed:liveColour}});
      const driver={
        enabled:true,aids,input:vrIntent,lastGoal:null,sent:{goals:0},
        get estop(){return state.estop;},
        get crawl(){return state.crawlMode;},set crawl(on){setCrawlMode(on);},
        get label(){return state.estop?'E-STOP':vslam.navigationResult|| (vslam.autonomyActive?'Autonomy':this.input.source==='idle'?'Idle':'Manual · VR');},
        brainCmd(cmd){if(cmd.cmd!=='config')sendBrain(cmd);},
        toggleEstop, honk,
        explore(){btnAutoExplore.click();},follow(){btnFollow.click();},
        stopAutonomy(){this.lastGoal=null;btnClearGoal.click();},
        goTo(x,y){
          if(state.estop||!Number.isFinite(x)||!Number.isFinite(y))return false;
          follower.stop(vslam);this.lastGoal={x,y,t:performance.now()};this.sent.goals++;
          if(remoteBrain())sendBrain({cmd:'goto',x,y});
          else {vslam.autoExplore=false;vslam.planPathTo(x,y);}
          return true;
        },
        tick(now,steering,throttle,source){
          steering=this.enabled?steering:0;throttle=this.enabled?throttle:0;
          vrIntent={steering,throttle,source:steering||throttle?source:'idle',t:now};this.input=vrIntent;
        },
      };
      vrView=mountVR({host:$('vr-stage'),enterId:'btn-enter-vr',statusId:'vr-status',
        link:vrLink,driver,pad:gamepad,splat:splatLayer,
        onXRFrame:runFrameStep,
        clearMap:()=>btnResetVslam.click(),
        recovery:{
          needed:()=>rolloverUi.phase!=='OK',
          status:()=>rolloverUi.status(),
          label:()=>rolloverUi.phase==='FALLEN'?'Fallen: set upright':rolloverUi.phase==='OK'?'Vehicle upright':'Continue after fall',
          resume:()=>rolloverUi.resume(),
        },
      });
    }
    vrActive=true;document.body.classList.add('in-vr');
    gamepad.keys.clear();gamepad.clearVirtualStick();gamepad.centreKeyboardSteer();
    await vrView.setActive(true);
    $('btn-close-vr').focus();
  } catch(err){
    $('vr-status').textContent=`VR could not load: ${err.message}`;
  } finally {vrOpening=false;}
}
async function closeVrView(){
  await vrView?.setActive(false);
  vrActive=false;vrIntent={steering:0,throttle:0,source:'idle',t:-Infinity};
  gamepad.keys.clear();gamepad.clearVirtualStick();gamepad.centreKeyboardSteer();
  $('vr-view').hidden=true;document.body.classList.remove('in-vr');
  $('btn-open-vr').focus();
}
$('btn-open-vr').addEventListener('click',openVrView);
$('btn-close-vr').addEventListener('click',closeVrView);
window.__SCX30_APP__.vr={open:openVrView,close:closeVrView,get active(){return vrActive;},get view(){return vrView;}};

// --- Run log: a raw sensor recording on the phone (RunRecorder.kt), started / ended here ------
const runLog = (() => {
  const btn = $('btn-run-log'), info = $('run-log-info'), list = $('run-log-list');
  let recording = null, runs = null, asked = false;
  const viaRelay = () => Boolean(state.phoneStatus?.relay);
  const fmt = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
  const send = (m) => { if (state.ws?.readyState === WebSocket.OPEN) state.ws.send(JSON.stringify(m)); };
  function render() {
    btn.textContent = recording ? `End run · ${fmt(recording.seconds)} · ${recording.mb.toFixed(0)} MB` : 'Record run';
    btn.classList.toggle('recording', Boolean(recording));
    info.textContent = recording
      ? `Recording ${recording.name}: ${recording.frames} frames${recording.dropped ? `, ${recording.dropped} dropped` : ''}.`
      : viaRelay() ? `Saved on the phone. Connected through the relay, so runs can't be downloaded here: open https://${state.phoneStatus?.server?.addresses?.[0] || '<phone address>'}:8443/ on the truck's Wi-Fi, or plug the phone into a computer.` : 'Saved on the phone; click one to download.';
    list.replaceChildren();
    for (const r of runs || []) {
      const row = document.createElement('div');
      row.className = 'run-row';
      const label = `${r.name.slice(4)} · ${fmt(r.seconds)} · ${r.mb.toFixed(0)} MB`;
      if (viaRelay()) { const t = document.createElement('span'); t.textContent = label; t.style.flex = '1'; row.append(t); }
      else { const link = document.createElement('a'); link.href = `/api/runs/${r.name}.zip`; link.download = `${r.name}.zip`; link.textContent = label; row.append(link); }
      const del = document.createElement('button');
      del.type = 'button'; del.textContent = '✕'; del.title = `Delete ${r.name} from the phone`;
      del.addEventListener('click', () => { if (confirm(`Delete ${r.name} from the phone?`)) send({ type: 'run_delete', name: r.name }); });
      row.append(del);
      list.append(row);
    }
  }
  async function refreshList() {
    // Through the relay the phone's web server isn't reachable: ask it over the socket instead
    if (viaRelay()) { send({ type: 'run_list' }); return; }
    try { runs = await fetch('/api/runs').then((r) => (r.ok ? r.json() : runs)); } catch { /* not served by the phone */ }
    render();
  }
  btn.addEventListener('click', () => send({ type: recording ? 'run_stop' : 'run_start' }));
  $('capture-menu').addEventListener('toggle', (e) => { if (e.target.open && state.mode === 'live') refreshList(); });
  return {
    fromStatus(rec) { const was = Boolean(recording); recording = rec || null; render(); if ((was && !recording) || (runs === null && !asked)) { asked = true; refreshList(); } },
    fromPhone(msg) { recording = msg.recording || null; if (Array.isArray(msg.runs)) runs = msg.runs; render(); },
  };
})();

// --- Truck Wi-Fi: networks the phone joins (TruckWifi.kt), set from here because the phone's
// keyboard is under the lidar. Changes are only accepted from the truck's own Wi-Fi (direct QR).
const truckWifi = (() => {
  const info = $('wifi-info'), list = $('wifi-list'), form = $('wifi-form'), status = $('wifi-status');
  const ssid = $('wifi-ssid'), pass = $('wifi-pass');
  let st = null;
  const send = (m) => { if (state.ws?.readyState === WebSocket.OPEN) { state.ws.send(JSON.stringify(m)); return true; } return false; };
  const APPROVAL = {
    pending: 'Android is asking once on the truck phone: swipe down from the top edge of its screen (the hood end) and allow "suggested Wi-Fi networks".',
    rejected: "Android was told not to use this app's networks: allow it on the truck phone in Settings → Apps → Special app access → Wi-Fi control.",
  };
  function render() {
    const direct = Boolean(st?.direct);
    for (const el of [ssid, pass, $('btn-wifi-add')]) el.disabled = !direct;
    info.textContent = !st ? 'Asking the truck…'
      : direct ? `Networks the truck phone joins by itself when they're in range${st.addresses?.length ? ` (on Wi-Fi now: ${st.addresses.join(', ')})` : ' (not on any other Wi-Fi now)'}.`
      : "To add or remove networks, connect through the truck's own Wi-Fi: its screen's direct QR code.";
    list.replaceChildren();
    for (const name of st?.networks || []) {
      const row = document.createElement('div');
      row.className = 'run-row';
      const t = document.createElement('span'); t.textContent = name; t.style.flex = '1';
      row.append(t);
      if (direct) {
        const del = document.createElement('button');
        del.type = 'button'; del.textContent = '✕'; del.title = `Remove ${name} from the truck`;
        del.addEventListener('click', () => { if (confirm(`Remove "${name}" from the truck?`)) send({ type: 'wifi_remove', ssid: name }); });
        row.append(del);
      }
      list.append(row);
    }
  }
  form.addEventListener('submit', (e) => {
    e.preventDefault();
    if (!send({ type: 'wifi_add', ssid: ssid.value, password: pass.value })) { status.textContent = 'Not connected to the truck.'; return; }
    status.textContent = 'Saving…';
    pass.value = ''; // never kept on the page
  });
  $('driving-menu').addEventListener('toggle', (e) => { if (e.target.open && state.mode === 'live') send({ type: 'wifi_list' }); });
  return {
    fromPhone(msg) {
      st = msg;
      if (msg.error) status.textContent = msg.error;
      else if (msg.result) { status.textContent = msg.result.replace(/^ok: /, ''); ssid.value = ''; }
      else status.textContent = APPROVAL[msg.approval] || '';
      if (!msg.error && msg.result && APPROVAL[msg.approval]) status.textContent += ` ${APPROVAL[msg.approval]}`;
      render();
    },
  };
})();

// --- AI mode (relay only): let AI agents use /mcp, see who is connected, make tokens ----------
const aiMode = (() => {
  const box = $('ai-box'), toggle = $('btn-ai-toggle'), list = $('ai-list'), status = $('ai-status');
  const out = $('ai-token-out'), cmd = $('ai-cmd');
  let st = null, poll = 0, token = '';
  async function api(body) {
    const r = await fetch('/api/ai', body ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) } : {});
    if (!r.ok) throw new Error(r.status === 403 ? 'needs a user login (not a guest)' : `HTTP ${r.status}`);
    return r.json();
  }
  function render() {
    box.hidden = !st;
    if (!st) return;
    toggle.textContent = st.enabled ? 'On' : 'Off';
    toggle.setAttribute('aria-pressed', String(st.enabled));
    toggle.title = st.enabled ? 'AI agents may act: click to stop them' : 'Let AI agents act';
    list.replaceChildren();
    const active = new Map((st.active || []).map((a) => [a.name, a]));
    for (const name of st.agents || []) {
      const a = active.get(name);
      const row = document.createElement('div');
      row.className = 'run-row';
      const t = document.createElement('span');
      t.style.flex = '1';
      t.textContent = `${name} · ${a ? (a.driving ? 'connected, driving' : 'connected') : 'not connected'}`;
      const del = document.createElement('button');
      del.type = 'button'; del.textContent = '✕'; del.title = `Remove ${name}'s token (it stops working at once)`;
      del.addEventListener('click', async () => {
        if (!confirm(`Remove the AI token "${name}"? It stops working at once.`)) return;
        try { st = await api({ remove: name }); status.textContent = `Removed ${name}.`; render(); } catch (e) { status.textContent = e.message; }
      });
      row.append(t, del);
      list.append(row);
    }
    if (!(st.agents || []).length) list.textContent = 'No AI tokens yet.';
  }
  async function refresh() {
    try { st = await api(); } catch { st = null; }
    render();
  }
  toggle.addEventListener('click', async () => {
    try {
      st = await api({ enabled: !st?.enabled });
      status.textContent = st.enabled ? 'AI mode on: agents with a token may act now.' : 'AI mode off: agents are stopped and refused.';
      render();
    } catch (e) { status.textContent = e.message; }
  });
  $('ai-token-form').addEventListener('submit', async (e) => {
    e.preventDefault();
    const name = $('ai-name').value.trim();
    try {
      const r = await api({ newToken: name });
      st = r; render();
      token = r.token;
      cmd.value = `claude mcp add -s user --transport http truck ${location.origin}/mcp --header "Authorization: Bearer ${r.token}"`;
      out.hidden = false;
      status.textContent = `Token for ${name} made${st.enabled ? '' : ' (AI mode is off: turn it on to let it act)'}.`;
    } catch (err) { status.textContent = err.message; }
  });
  const copy = async (text, what) => {
    try { await navigator.clipboard.writeText(text); status.textContent = `${what} copied.`; } catch { cmd.select(); status.textContent = 'Select and copy it.'; }
  };
  $('btn-ai-copy').addEventListener('click', () => copy(cmd.value, 'Command'));
  $('btn-ai-copy-token').addEventListener('click', () => copy(token, 'Token'));
  $('driving-menu').addEventListener('toggle', (e) => {
    clearInterval(poll);
    if (e.target.open) { refresh(); poll = setInterval(refresh, 5000); } else { out.hidden = true; cmd.value = ''; token = ''; } // the token isn't left on the page
  });
  refresh();
  return { refresh };
})();

// --- Honk: a synthesised goose honk on the truck's speaker (its screen plays it) -------------
let honker = null;
let lastHonkMs = 0;
function honk() {
  const now = performance.now();
  if (now - lastHonkMs < 60) return; // presses stack (up to 4 at once); this only stops key-repeat floods
  lastHonkMs = now;
  const seed = (Math.random() * 2 ** 32) >>> 0;
  if (state.mode === 'live' && state.ws && state.ws.readyState === WebSocket.OPEN) state.ws.send(JSON.stringify({ type: 'honk', seed }));
  // Here too, quietly, unless a call carries the truck's own speaker back anyway
  if (truckCall.state === 'connected') return;
  try {
    honker = honker || new Honker(new AudioContext());
    honker.ctx.resume?.();
    honker.play(seed, state.mode === 'live' ? 0.35 : 0.8).catch(() => {});
  } catch { /* no audio here */ }
}
$('btn-honk')?.addEventListener('click', honk);

// --- Telepresence call (operator webcam + mic → truck screen/speaker, truck mic → here) ---
const btnCallSpeaker = $('btn-call-speaker');
const btnCallMic = $('btn-call-mic');
const btnCallCam = $('btn-call-cam');
const btnCallUp = $('btn-call-up');
const callStatus = $('call-status');
const truckCall = new TruckCall((msg) => {
  if (!state.ws || state.ws.readyState !== WebSocket.OPEN) return false;
  state.ws.send(JSON.stringify(msg));
  return true;
}, {
  onState: (c) => {
    // Always in a call with the truck (autoCall); these choose what goes each way, all off at first
    const toggle = (btn, on, iconOn, iconOff, titleOn, titleOff) => {
      setIconButton(btn, on ? iconOn : iconOff, on ? titleOn : titleOff);
      btn.classList.toggle('off', !on);
      btn.setAttribute('aria-pressed', String(on));
    };
    toggle(btnCallSpeaker, c.speakerOn, ICON.speaker, ICON.speakerOff, 'Hearing the truck (click to mute)', 'Truck sound muted (click to hear the truck)');
    toggle(btnCallMic, c.micOn, ICON.mic, ICON.micOff, 'Microphone on the truck\'s speaker (click to mute)', 'Microphone off (click to talk through the truck)');
    toggle(btnCallCam, c.camOn, ICON.cam, ICON.camOff, 'Webcam on the truck screen (click to turn off)', 'Webcam off: the truck screen shows a silhouette (click to show yourself)');
    callStatus.textContent = c.state === 'connected' ? '' : c.message;
    callStatus.title = c.message;
    $('call-self-wrap').hidden = !c.camOn;
    btnCallUp.hidden = !c.active;
    btnCallUp.disabled = c.state !== 'connected' || c.upPending;
    setIconButton(btnCallUp, c.upOn ? ICON.topCam : ICON.topCamOff,
      c.upPending ? 'Switching the truck\'s top camera…' : c.upOn ? 'Truck\'s top camera on, in the vehicle camera view (click to go back to driving)' : 'Truck\'s top camera off (click to see the people above the truck)');
    btnCallUp.classList.toggle('pending', c.upPending);
    btnCallUp.classList.toggle('in-call', c.upOn);
    btnCallUp.setAttribute('aria-pressed', String(c.upOn));
  },
});
truckCall.selfView = $('call-self-view');
truckCall.upView = $('call-up-view');
truckCall.onState(truckCall); // draw the call buttons (icons) before anything has changed
window.__SCX30_APP__.truckCall = truckCall;
btnCallUp.addEventListener('click', () => truckCall.setUpCam(!truckCall.upOn));
btnCallSpeaker.addEventListener('click', () => truckCall.setSpeaker(!truckCall.speakerOn));
btnCallMic.addEventListener('click', () => truckCall.setMic(!truckCall.micOn));
btnCallCam.addEventListener('click', () => truckCall.setCam(!truckCall.camOn));
// Calls the truck by itself while live with the phone on the link (muted until the buttons say
// otherwise); retries after a failure, later if another cockpit holds the call
setInterval(() => {
  const phoneHere = state.mode === 'live' && state.wsConnected && performance.now() - (state.phoneStatusMs || -1e9) < 6000;
  if (phoneHere && !truckCall.active && performance.now() >= truckCall.retryAt) truckCall.start();
}, 1000);
/** The preview takes the shape of the truck's screen (reported by the phone), so the crop matches. */
function setTruckAspect(screen) {
  if (screen?.w > 0 && screen?.h > 0) $('call-self-wrap').style.setProperty('--truck-aspect', `${screen.w} / ${screen.h}`);
}

/** Live mode with a brain (SLAM + navigation) running elsewhere, e.g. on the phone: show its state. */
function remoteBrain() {
  return state.mode === 'live' && performance.now() - state.brainLastMs < 2500;
}
function sendBrain(cmd) {
  if (state.ws && state.ws.readyState === WebSocket.OPEN) state.ws.send(JSON.stringify({ type: 'brain_cmd', ...cmd }));
}

// --- Small UI helpers ---
function setSeg(activeBtn, ...others) {
  activeBtn?.classList.add('active');
  activeBtn?.setAttribute('aria-pressed', 'true');
  for (const b of others) {
    b?.classList.remove('active');
    b?.setAttribute('aria-pressed', 'false');
  }
}

// The picture being drawn in the camera view and its pose (for the 3D map's projection)
let camNav = null;
const projectedCameraCanvas = document.createElement('canvas');
const projectedCameraCtx = projectedCameraCanvas.getContext('2d');

function setMode(mode) {
  if (state.tofFloorCal) cancelTofFloorCal('view mode changed; start again');
  state.mode = mode;
  clearVrHistory();
  // Nothing painted in one mode carries into the other: the simulator's camera colours and last
  // picture must not land on the real truck's map (or the other way round)
  camNav = null;
  if (capture.recording) capture.stop();
  capture.clear();
  liveColour.reset();
  document.body.classList.toggle('mode-live', mode === 'live');
  if (mode === 'live') {
    setSeg(btnModeLive, btnModeSim);
    mapFeed.setActive(false); // live: the truck feeds the mapper itself
    connectLiveRelay();
    simLasting.beforeReset();
    vslam.setLastingBase(null);   // the simulator's lasting map isn't the real truck's
    vslam.reset({ x: 0, y: 0, theta: 0 });
  } else {
    setSeg(btnModeSim, btnModeLive);
    truckCall.release();
    disconnectLiveRelay();
    dropReplica(vslam);
    aids.applyModel(null, vslam.vehicle); // the simulated truck is the spec one
    rolloverUi.fromPhone('OK');
    chkTrailer.checked = simTrailer.on;   // live mode's box showed the real truck's trailer
    resetSimulation();
    simLasting.start();
    mapFeed.setActive(true);
  }
}

function setCameraView(view) {
  state.cameraView = view;
  if (view === 'onboard') setSeg(btnCamOnboard, btnCamChase);
  else setSeg(btnCamChase, btnCamOnboard);
}

function syncProjectionControls() {
  const on = state.viewMode === 'map' || state.splitProjection;
  state.mapLayers.camProject = on ? 'sphere' : 'off';
  const btn = $('btn-map-projection');
  btn.hidden = state.viewMode !== 'split';
  btn.classList.toggle('active', on);
  btn.setAttribute('aria-pressed', String(on));
  btn.setAttribute('aria-label', on ? 'Hide camera projection' : 'Show camera projection');
  btn.title = on ? 'Hide camera projection' : 'Show camera projection';
  $('slider-cam-project').closest('label').hidden = !on;
}

// Shared desktop/mobile layout: Map has the camera projected; Split adds its own camera pane.
function setCockpitView(v) {
  state.viewMode = v;
  document.body.classList.toggle('mview-map', v === 'map');
  document.body.classList.toggle('mview-split', v === 'split');
  setSeg(...(v === 'map' ? [$('btn-mview-map'), $('btn-mview-split')] : [$('btn-mview-split'), $('btn-mview-map')]));
  if ((v === 'map' || state.splitProjection) && !vslam.mapView.is3D) setMap3D(true);
  syncProjectionControls();
  syncMapCamButtons();
}

// Navigator stop limits (sidebar "Navigator stops"): live on the brain that's driving, the
// phone's when one is connected (it keeps them), otherwise this page's simulator
const sliderNavObstacle = $('slider-nav-obstacle'), sliderNavTilt = $('slider-nav-tilt');
let navLimitsSentMs = -1e9;
function showNavLimits({ minObstacleM, stopTiltDeg }, where) {
  sliderNavObstacle.value = String(minObstacleM * 100); sliderNavTilt.value = String(stopTiltDeg);
  $('val-nav-obstacle').textContent = `${(minObstacleM * 100).toFixed(1)} cm`;
  $('val-nav-tilt').textContent = `${Math.round(stopTiltDeg)}°`;
  if (where) $('nav-limits-status').textContent = where;
}
function sendNavLimits(limits) {
  navLimitsSentMs = performance.now();
  if (remoteBrain()) {
    sendBrain({ cmd: 'config', navLimits: limits });
    $('nav-limits-status').textContent = 'sent to the truck';
  } else {
    showNavLimits(limits === 'default' ? vslam.resetNavLimits() : vslam.setNavLimits(limits),
      'applied to this page (no truck brain connected)');
  }
}
[sliderNavObstacle, sliderNavTilt].forEach((el) => {
  el.addEventListener('input', () => showNavLimits({ minObstacleM: +sliderNavObstacle.value / 100, stopTiltDeg: +sliderNavTilt.value }));
  el.addEventListener('change', () => sendNavLimits({ minObstacleM: +sliderNavObstacle.value / 100, stopTiltDeg: +sliderNavTilt.value }));
});
$('btn-nav-limits-reset').addEventListener('click', () => sendNavLimits('default'));
showNavLimits(vslam.navLimits());

// Camera visual odometry (Driving > Autonomy, live only): run and kept by the truck's brain, off
// by default there; the simulator has its own camera switch under Sensors
const chkVisualOdometry = $('chk-visual-odometry');
let visualOdometrySentMs = -1e9;
chkVisualOdometry.addEventListener('change', () => {
  visualOdometrySentMs = performance.now();
  sendBrain({ cmd: 'config', visualOdometry: chkVisualOdometry.checked });
});

// Trailer (Driving menu): kept and run by the truck's brain; its angle and warnings come back in
// brain_state (trailer.js has the details)
const chkTrailer = $('chk-trailer'), hudTrailer = $('hud-trailer'), trailerStatus = $('trailer-status');
let trailerSentMs = -1e9;
// The simulator's trailer (sim-world.js / sim-physics.js: a solid body carrying the power bank),
// tracked here the way the brain tracks the real one: pole from the simulated lidar, jackknife
// watch on the simulated rear ToF
const simTrailer = { on: true, tracker: new TrailerTracker(), jack: new JackknifeWatch(), state: null, limitMs: 0 };
// The simulator learns how its truck really steers, as the brain does on the real one (motion-model.js):
// the rigid-body truck scrubs (locked 4WD) and turns ~30 % wider than the steering geometry says
const simMotion = new MotionModel();
function setSimTrailer(on) {
  simTrailer.on = on;
  simTrailer.tracker = new TrailerTracker();   // the sim trailer goes on straight: zero set on first sight
  simTrailer.jack = new JackknifeWatch();
  simTrailer.state = null;
  simWorld.setTrailer(on);
  espEmulator.trailerMode = on;
  vslam.trailer = null;
  if (!on) showTrailer(null);
}
/** Per sim frame: drops the pole and trailer from the scan, feeds the watch, sets vslam.trailer. */
function simTrailerStep(scan, perim, nowS, dt) {
  if (!simTrailer.on) return scan;
  const T = simTrailer.tracker;
  if (nowS * 1000 - simTrailer.limitMs > 2000) {
    simTrailer.limitMs = nowS * 1000;
    const ms = simMotion.summary();
    if (ms.bins >= 6) setTurnLimit(turnLimitFromMotion(ms));
  }
  if (scan) {
    const drop = T.update(scan, nowS);
    if (T.zero === null && T.pole) T.setStraight(nowS);
    if (drop.size) { const kept = scan.filter((_, i) => !drop.has(i)); for (const k of Object.keys(scan)) if (isNaN(+k)) kept[k] = scan[k]; scan = kept; }
  }
  simTrailer.jack.onToF(perim?.rear?.hit ? perim.rear.distM : 4);
  const v = vslam.pose.v || 0;
  T.learnStraight(v * dt, Math.abs(v) > 0.02 ? (vslam.lastImuGyroZ ?? 0) / v : 0, nowS);
  const fresh = T.fresh(nowS), j = simTrailer.jack.state(T.phi ?? 0, fresh);
  simTrailer.state = { phi: fresh ? T.phi : 0, fresh, jackknife: j.jackknife, byAngle: j.byAngle, byToF: j.byToF, seen: !!T.pole && nowS - T.pole.t < 0.5, zeroKnown: T.zero !== null };
  vslam.trailer = simTrailer.state;
  const t = simTrailer.state;
  showTrailer({ phiDeg: +(t.phi * 180 / Math.PI).toFixed(1), fresh: t.fresh, seen: t.seen, zeroKnown: t.zeroKnown, jackknife: t.jackknife, byAngle: t.byAngle, byToF: t.byToF,
    maxDeg: +(TRAILER.maxRefRad * 180 / Math.PI).toFixed(1), jackknifeDeg: +(TRAILER.jackknifeRad * 180 / Math.PI).toFixed(1) });
  return scan;
}
/** The rear ToF sees the trailer: kept out of mapping and the driving aids (the watch has it). */
if (state.mode === 'sim') chkTrailer.checked = simTrailer.on;
const withoutRear = (p) => (p && p.rear ? { ...p, rear: { ...p.rear, hit: false, distM: 2.55, hitType: 'max' } } : p);
chkTrailer.addEventListener('change', () => {
  if (state.mode === 'sim') { trailerSentMs = performance.now(); setSimTrailer(chkTrailer.checked); return; }
  if (!remoteBrain()) { chkTrailer.checked = false; trailerStatus.textContent = 'needs the truck: its brain tracks the trailer'; return; }
  trailerSentMs = performance.now();
  sendBrain({ cmd: 'config', trailer: chkTrailer.checked });
  trailerStatus.textContent = chkTrailer.checked ? 'looking for the pole…' : '';
});
$('btn-trailer-straight').addEventListener('click', () => {
  if (state.mode === 'sim') { if (simTrailer.on) simTrailer.tracker.setStraight(performance.now() / 1000); return; }
  if (remoteBrain()) sendBrain({ cmd: 'config', trailerStraight: true });
});
function showTrailer(t) {
  if (performance.now() - trailerSentMs > 1500) chkTrailer.checked = !!t;
  // Drawn on the maps behind the truck (vslam.js _trailerOutline); straight while its angle is unknown
  vslam.trailerView = t ? { phi: t.fresh ? t.phiDeg * Math.PI / 180 : 0, known: t.fresh && t.zeroKnown, jackknife: t.jackknife } : null;
  if (!t) { hudTrailer.hidden = true; if (performance.now() - trailerSentMs > 1500) trailerStatus.textContent = ''; return; }
  let text, warn = true;
  // The limit is where reversing stops being controllable: full-lock counter-steer only just holds
  // the angle there. Forward turns can pass it (forward straightens it). The rear sensor losing
  // the trailer is a warning only
  if (t.jackknife) text = `Trailer ${t.phiDeg > 0 ? '+' : ''}${Math.round(t.phiDeg)}° · past the reversing limit (forward straightens it)`;
  else if (!t.seen) text = 'Trailer pole not seen · reversing is unassisted';
  else if (!t.zeroKnown) text = 'Trailer: drive forward straight ~40 cm';
  else if (t.byToF) text = `Trailer ${t.phiDeg > 0 ? '+' : ''}${Math.round(t.phiDeg)}° · rear sensor lost it`;
  else { text = `Trailer ${t.phiDeg > 0 ? '+' : ''}${Math.round(t.phiDeg)}°`; warn = false; }
  hudTrailer.textContent = text;
  hudTrailer.hidden = false;
  hudTrailer.classList.toggle('warn', warn);
  trailerStatus.textContent = text + (t.byToF ? ' · warning: the rear sensor no longer sees it' : '') +
    (Number.isFinite(t.jackknifeDeg) ? ` · reversing holds it within ${Math.round(t.maxDeg)}°, uncontrollable past ${Math.round(t.jackknifeDeg)}°` : '') +
    (!t.zeroKnown && t.seen ? ' (or line it up and press "Trailer is straight now")' : '');
}

// Reversing with the trailer: whether assist is steering the trailer or the stick has the wheels
// (assist off, stick hard over to fold it, past the reversing limit, no angle). A HUD chip and the
// trailer's outline colour; held ~0.6 s so it doesn't flicker at the change of direction.
const hudReverse = $('hud-reverse'), mapReverse = $('map-reverse');
const REVERSE_HOLD_MS = 600;
let reverseShown = { mode: null, text: '', untilMs: 0 };
function updateReverseIndicator(nowMs, stick, manual, remoteAssist, assistOut, brainDriving) {
  const hitched = Boolean(vslam.trailerView) || (state.mode === 'sim' && simTrailer.on);
  const reversing = hitched && manual && !state.estop && !brainDriving && stick.throttle < -0.05;
  if (reversing) {
    const assisted = remoteAssist || (aids.settings.assist && !remoteBrain() && assistOut);
    const hold = remoteAssist ? aids.brain?.assist?.trailerHold : assistOut?.trailerHold;
    const why = !assisted ? 'assist off'
      : hold === 'jackknife' ? 'past the reversing limit' : hold === 'no-angle' ? 'no trailer angle' : null;
    reverseShown = why
      ? { mode: 'manual', text: `◀ Reverse: unassisted · ${why}`, untilMs: nowMs + REVERSE_HOLD_MS }
      : { mode: 'assisted', text: '◀ Reverse: assisted (holding the trailer)', untilMs: nowMs + REVERSE_HOLD_MS };
  } else if (nowMs > reverseShown.untilMs) reverseShown = { mode: null, text: '', untilMs: 0 };
  // On the camera view's HUD and on the map (the fused / gamepad view shows no HUD chips)
  for (const el of [hudReverse, mapReverse]) {
    el.hidden = !reverseShown.mode;
    el.textContent = reverseShown.text;
    el.classList.toggle('rev-assisted', reverseShown.mode === 'assisted');
    el.classList.toggle('warn', reverseShown.mode === 'manual');
  }
  vslam.trailerReverse = reverseShown.mode;
}

function setCrawlMode(on) {
  state.crawlMode = on;
  if (on) setSeg(btnSpeedCrawl, btnSpeedFull);
  else setSeg(btnSpeedFull, btnSpeedCrawl);
  if (remoteBrain()) sendBrain({ cmd: 'config', crawl: on });
}

function toggleEstop(forceState = null) {
  state.estop = forceState !== null ? forceState : !state.estop;
  if (state.estop) {
    vslam.clearGoal();
    if (remoteBrain()) sendBrain({ cmd: 'clearGoal' });
  }
  btnEstop.textContent = state.estop ? 'Release E-STOP' : 'E-STOP';
  btnEstop.classList.toggle('btn-amber', state.estop);
  btnEstop.classList.toggle('btn-danger', !state.estop);
}

function adjustTrim(deltaUs) {
  state.trimUs = clamp(state.trimUs + deltaUs, -80, 75);
  trimText.textContent = `${state.trimUs > 0 ? '+' : ''}${state.trimUs} µs`;
}

function resetSimulation() {
  if (state.mode === 'sim') simLasting.beforeReset();   // the drive so far saved; the next looks for its place on it
  clearVrHistory();
  mapFeed.newSession(); // a new simulated drive is a new session for the server mapper
  simWorld.reset();
  simSensors.reset();
  vslam.reset({ x: simWorld.vehicle.x, y: simWorld.vehicle.y, theta: simWorld.vehicle.theta });
  espEmulator.reset(performance.now());
  toggleEstop(false);
}

// The lasting map (lasting-keeper.js): the simulator's brain keeps one per room in this browser,
// as the truck's brain does on the phone; the menu shows whichever brain the cockpit is showing
const simLasting = new LastingKeeper(vslam, `sim-${simWorld.room?.name || 'room'}`, { log: (m) => console.info(m) });
if (state.mode === 'sim') simLasting.start();
function lastingOn() { return remoteBrain() ? state.brainLasting : state.mode === 'sim' ? simLasting.status() : null; }
function agoText(ms) {
  const s = Math.max(0, Math.round(ms / 1000));
  return s < 90 ? `${s} s ago` : s < 5400 ? `${Math.round(s / 60)} min ago` : s < 172800 ? `${Math.round(s / 3600)} h ago` : `${Math.round(s / 86400)} days ago`;
}
function showLasting() {
  const s = lastingOn();
  const sum = $('lasting-summary'), el = $('lasting-status');
  const on = Boolean(s);
  for (const id of ['btn-lasting-save', 'btn-lasting-rollback', 'btn-lasting-forget']) $(id).disabled = !on;
  if (!s) { sum.textContent = ''; el.textContent = state.mode === 'live' ? 'The truck’s brain hasn’t reported its lasting map (an older app, or not connected).' : 'Not kept here.'; return; }
  sum.textContent = { none: 'new', searching: 'finding its place', located: 'on it' }[s.state] || '';
  const saved = s.savedAt ? `saved ${agoText(Date.now() - s.savedAt)}` : 'not saved yet';
  const kept = `${s.versions} save${s.versions === 1 ? '' : 's'} kept`;
  let t;
  if (s.state === 'searching') {
    t = `Looking for its place on the remembered map (${s.baseSessions} drive${s.baseSessions === 1 ? '' : 's'}, ${s.baseKeyframes} places)` +
      (s.searches ? ` · ${s.searches} search${s.searches === 1 ? '' : 'es'}, best ${s.lastScore ?? '–'}` : '') +
      '. Until it finds it, the remembered map is left as it was.';
  } else if (s.state === 'located') {
    t = `On the remembered map (drive ${s.session}); today’s view replaces what moved · ${saved} · ${kept}.`;
  } else t = `Mapping from nothing (no remembered map) · ${saved}${s.versions ? ` · ${kept}` : ''}.`;
  if (s.rejectedLinks) t += ` ${s.rejectedLinks} wrong link${s.rejectedLinks === 1 ? '' : 's'} switched off.`;
  if (s.error) t += ` Storage: ${s.error}.`;
  el.textContent = t;
}
function flashLasting(op, ok, where = '') {
  const what = { save: ok ? 'lasting map saved' : 'nothing new to save', rollback: 'lasting map rolled back: finding its place again', forget: 'lasting map forgotten: a new one from here', located: 'found its place on the lasting map' }[op] || op;
  mapStats.dataset.flash = where ? `${what} (${where})` : what;
  mapStats.dataset.flashUntil = String(performance.now() + 4000);
}
async function lastingOp(op) {
  if (op === 'forget' && !confirm('Forget the remembered map? The truck starts a new one from nothing (the saves are deleted).')) return;
  if (op === 'rollback' && !confirm('Drop the last save and go back to the one before? The truck looks for its place again.')) return;
  if (remoteBrain()) { sendBrain({ cmd: 'lasting', op }); return; }
  if (state.mode !== 'sim') return;
  const r = op === 'save' ? await simLasting.saveNow() : await simLasting[op]();
  if (op !== 'save') { capture.clear(); liveColour.reset(); clearVrHistory(); }
  flashLasting(op, op === 'save' ? Boolean(r) : true);
  showLasting();
}
$('btn-lasting-save').addEventListener('click', () => lastingOp('save'));
$('btn-lasting-rollback').addEventListener('click', () => lastingOp('rollback'));
$('btn-lasting-forget').addEventListener('click', () => lastingOp('forget'));
setInterval(() => {
  if (state.mode === 'sim' && !remoteBrain() && simLasting.tick()) flashLasting('located', true);
  showLasting();
}, 1000);

btnModeSim.addEventListener('click', () => state.mode !== 'sim' && setMode('sim'));
btnModeLive.addEventListener('click', () => state.mode !== 'live' && setMode('live'));
btnSkipArm.addEventListener('click', () => espEmulator.skipArming(performance.now()));
btnSpeedCrawl.addEventListener('click', () => setCrawlMode(true));
btnSpeedFull.addEventListener('click', () => setCrawlMode(false));
btnEstop.addEventListener('click', () => toggleEstop());

btnCamOnboard.addEventListener('click', () => setCameraView('onboard'));
btnCamChase.addEventListener('click', () => setCameraView('chase'));

// Capture menu: camera colours + splat dataset (splat-capture.js), where this cockpit runs SLAM
const capture = new SplatCapture();
vslam.colorCloud = capture;
// The simulator renders its own camera (simWorld.cameraModel); a real calibration saved in this browser is for live
let calMode = null;
setInterval(() => {
  if (calMode === state.mode) return;
  calMode = state.mode;
  // ?simcam=1 (tests): live frames that come from a simulator acting as the truck
  setCameraCalOverride(state.mode === 'sim' ? simCameraCal(simWorld.cameraModel)
    : new URLSearchParams(location.search).get('simcam') === '1' ? simCameraCal() : (state.phoneCameraCalibration || null));
}, 250);
const captureUi = wireCaptureUi({
  capture,
  layers: state.mapLayers,
  show3D: () => { if (!vslam.mapView.is3D) setMap3D(true); },
});
// SLAM on the truck: colour here from its camera frames + published poses (live-colour.js)
const liveColour = new LiveColourFeed(capture);
Object.assign(window.__SCX30_APP__, { capture, liveColour, mapFeed });

// Optional remote simulator subscribers. Integrated VR uses the local map directly.
const AUTO_SWITCHES = [['chk-live-avoid', 'liveAvoid'], ['chk-partial', 'partialPaths'], ['chk-blind', 'blindDrive'], ['chk-short-plan', 'shortPlan']];
const simShare = new SimShare({
  onCommand: (msg) => {
    if (state.mode !== 'sim') return;
    if (state.estop && ['goto', 'explore', 'follow'].includes(msg.cmd)) return;
    if (msg.cmd === 'goto' && Number.isFinite(msg.x) && Number.isFinite(msg.y)) {
      follower.stop(vslam);
      vslam.autoExplore = false;
      vslam.planPathTo(msg.x, msg.y);
    } else if (msg.cmd === 'explore') {
      follower.stop(vslam);
      if (vslam.autoExplore) vslam.clearGoal();
      else vslam.startAutoExplore();
    } else if (msg.cmd === 'clearGoal') {follower.stop(vslam);vslam.clearGoal();}
    else if (msg.cmd === 'follow') {
      if(follower.active)follower.stop(vslam);
      else {vslam.clearGoal();follower.start(performance.now()/1000);}
    }
    else if (msg.cmd === 'config' && typeof msg.crawl === 'boolean') setCrawlMode(msg.crawl);
    else if (msg.cmd === 'config') syncAutoSwitches(msg);
  },
  onHonk: () => honk(),
});
const chkSimShare = $('chk-sim-share');
const simShareInfo = $('sim-share-info');
setInterval(() => {
  simShare.setEnabled(chkSimShare.checked && state.mode === 'sim');
  simShareInfo.textContent = state.mode !== 'sim' ? 'Simulator mode only (a real truck shares itself).'
      : chkSimShare.checked ? `${simShare.status()} · optional remote subscribers; VR view works directly` : 'Off.';
}, 500);

// Layers menu
chkKlt.addEventListener('change', () => { state.showKltOverlay = chkKlt.checked; });
chkTofOverlay.addEventListener('change', () => { state.showTofOverlay = chkTofOverlay.checked; });
// Point colours (Camera / Both / Height) beside the 2D/3D buttons; the hidden checkbox is what
// capture-ui.js reads and sets (recording turns camera colours on). Both: camera colours where
// painted, height colours elsewhere (mapLayers.heightFill)
{
  const chk = $('chk-cam-colour'), bCam = $('btn-colour-cam'), bBoth = $('btn-colour-both'), bH = $('btn-colour-height');
  const L = state.mapLayers;
  try { L.heightFill = localStorage.getItem('teleplisence.colourBoth') !== '0'; } catch { /* storage off */ }
  const sync = () => {
    const mode = !chk.checked ? 'height' : L.heightFill ? 'both' : 'cam';
    for (const [b, m] of [[bCam, 'cam'], [bBoth, 'both'], [bH, 'height']]) { b.classList.toggle('active', mode === m); b.setAttribute('aria-pressed', String(mode === m)); }
  };
  const pick = (on, fill) => {
    if (fill !== undefined) { L.heightFill = fill; try { localStorage.setItem('teleplisence.colourBoth', fill ? '1' : '0'); } catch { /* storage off */ } }
    if (chk.checked !== on) { chk.checked = on; chk.dispatchEvent(new Event('change')); }
    sync();
  };
  bCam.addEventListener('click', () => pick(true, false));
  bBoth.addEventListener('click', () => pick(true, true));
  bH.addEventListener('click', () => pick(false));
  chk.addEventListener('change', sync);
  setInterval(sync, 500);
  setTimeout(sync, 0);
}
$('btn-map-projection').addEventListener('click', (e) => {
  e.stopPropagation();
  state.splitProjection = !state.splitProjection;
  if (state.splitProjection && !vslam.mapView.is3D) setMap3D(true);
  syncProjectionControls();
});
$('btn-mview-map').addEventListener('click', () => setCockpitView('map'));
$('btn-mview-split').addEventListener('click', () => setCockpitView('split'));
$('slider-cam-project').addEventListener('input', (e) => { state.mapLayers.camProjectM = +e.target.value; $('cam-project-dist-val').textContent = `${(+e.target.value).toFixed(1)} m`; });
for (const [key, el] of [['scan', chkScan], ['trajectory', chkTrajectory], ['loops', chkLoops], ['keyframes', chkKeyframes]]) {
  el.addEventListener('change', () => { state.mapLayers[key] = el.checked; });
}
// Cutaway in the 3D map (map-cutaway.js): near walls drawn faint; remembered on this device
{
  const chk = $('chk-cutaway');
  try { vslam.mapView.cutaway = localStorage.getItem('teleplisence.cutaway') !== '0'; } catch { /* storage off */ }
  if (chk) {
    chk.checked = vslam.mapView.cutaway !== false;
    chk.addEventListener('change', () => {
      vslam.mapView.cutaway = chk.checked;
      try { localStorage.setItem('teleplisence.cutaway', chk.checked ? '1' : '0'); } catch { /* storage off */ }
    });
  }
}
// Scanned truck in the 3D map (truck-model.js) or the wireframe; remembered on this device
{
  const chk = $('chk-truck-model');
  try { state.mapLayers.truckModel = localStorage.getItem('teleplisence.truckModel') !== '0'; } catch { /* storage off */ }
  if (chk) {
    chk.checked = state.mapLayers.truckModel !== false;
    chk.addEventListener('change', () => {
      state.mapLayers.truckModel = chk.checked;
      try { localStorage.setItem('teleplisence.truckModel', chk.checked ? '1' : '0'); } catch { /* storage off */ }
    });
  }
}
// Options: as tall as fits between where it opens and the bottom of the screen (or the action
// bar, on phones), scrolling inside
$('options-menu')?.addEventListener('toggle', (e) => {
  if (!e.target.open) return;
  const panel = e.target.querySelector('.options-panel');
  const bar = document.body.classList.contains('mobile') ? document.querySelector('.action-bar') : null;
  const floor = bar && getComputedStyle(bar).opacity !== '0' ? bar.getBoundingClientRect().top : window.innerHeight;
  panel.style.maxHeight = `${Math.max(100, Math.floor(floor - panel.getBoundingClientRect().top - 10))}px`;
});
document.addEventListener('pointerdown', (e) => {
  const optionsMenu = $('options-menu');
  if (optionsMenu?.open && !optionsMenu.contains(e.target)) optionsMenu.open = false;
  const captureMenu = $('capture-menu');
  if (captureMenu?.open && !captureMenu.contains(e.target)) captureMenu.open = false;
});

// Sensors
const SENSOR_BUDGET = {
  d500Lidar360: { g: 45, ma: 290, tag: 'D500' },
  tof400c3x: { g: 4, ma: 54, tag: '3×ToF' },
  frontTof8x8: { g: 2, ma: 35, tag: '8×8' },
  nx1Camera: { g: 0, ma: 0, tag: 'cam' },
  nx1Imu: { g: 0, ma: 0, tag: 'IMU' },
  nx1Compass: { g: 0, ma: 0, tag: 'mag' },
};

function syncSensorUI() {
  const cfg = vslam.sensorConfig;
  let grams = 4 + ((cfg.nx1Camera || cfg.nx1Imu || cfg.nx1Compass) ? 106 : 0);
  let ma = 80;
  const tags = [];
  for (const [key, el] of Object.entries(sensorSwitches)) {
    el.checked = Boolean(cfg[key]);
    if (cfg[key]) {
      grams += SENSOR_BUDGET[key].g;
      ma += SENSOR_BUDGET[key].ma;
      tags.push(SENSOR_BUDGET[key].tag);
    }
  }
  vslam.tofAssistEnabled = Boolean(cfg.frontTof8x8);
  loadoutModeTag.textContent = tags.length ? tags.join(' + ') : 'none';
  const mapping = cfg.d500Lidar360 ? 'scan-matched' : 'dead reckoning only';
  loadoutBudgetText.innerHTML =
    `<span>+${grams} g · ${ma}/2000 mA</span><span>${mapping}</span>`;
}

for (const [key, el] of Object.entries(sensorSwitches)) {
  el.addEventListener('change', () => {
    vslam.sensorConfig[key] = el.checked;
    syncSensorUI();
  });
}

function syncTofCalibrationFromSliders() {
  const yawDeg = parseFloat(sliderTofYaw.value);
  const pitchDeg = parseFloat(sliderTofPitch.value);
  const offsetMm = parseFloat(sliderTofOffset.value);
  const fovDeg = parseFloat(sliderTofFov.value);
  const rollDeg = parseFloat(sliderTofRoll.value);
  vslam.tofCalibration = { yawDeg, pitchDeg, offsetMm, fovDeg, rollDeg };
  valCalibYaw.textContent = `${yawDeg > 0 ? '+' : ''}${yawDeg.toFixed(1)}°`;
  valCalibPitch.textContent = `${pitchDeg > 0 ? '+' : ''}${pitchDeg.toFixed(1)}°`;
  valCalibRoll.textContent = `${rollDeg > 0 ? '+' : ''}${rollDeg.toFixed(1)}°${rollDeg ? (rollDeg > 0 ? ' left' : ' right') : ''}`;
  valCalibOffset.textContent = `${offsetMm > 0 ? '+' : ''}${offsetMm} mm`;
  valCalibFov.textContent = `${fovDeg}°`;
}

[sliderTofYaw, sliderTofPitch, sliderTofRoll, sliderTofOffset, sliderTofFov].forEach((el) => {
  el.addEventListener('input', syncTofCalibrationFromSliders);
  el.addEventListener('change', () => {
    capture.clear(); liveColour.reset();
    if (remoteBrain()) sendBrain({ cmd: 'tofCalibration', cal: { ...vslam.tofCalibration, autoFov: false } });
  });
});
btnResetCalib.addEventListener('click', (e) => {
  e.preventDefault(); // don't toggle the <details>
  sliderTofYaw.value = '0';
  sliderTofPitch.value = '0';
  sliderTofRoll.value = '0';
  sliderTofOffset.value = '0';
  sliderTofFov.value = String(SPEC.tof8FovDeg);
  syncTofCalibrationFromSliders();
  capture.clear(); liveColour.reset();
  if (remoteBrain()) sendBrain({ cmd: 'tofCalibration', cal: { ...vslam.tofCalibration, autoFov: true } });
});

// Floor calibration: truck still on flat, open floor; ~3 s of 8x8 frames set Pitch and Height trim
function setTofCalStatus(text, kind = '') { tofCalStatus.textContent = text; tofCalStatus.className = `tof-cal-status ${kind}`; }
function tofCalibrationObservation() {
  const live = state.mode === 'live', now = performance.now();
  if (live && (!aids.brain || now - state.brainLastMs > 500)) return { error: 'waiting for current vehicle motion data' };
  // Read the authoritative phone snapshot: the cockpit's replica command fields
  // can be overwritten by its own idle input between publications.
  const s = live ? aids.brain : vslam, att = s.attitude, speed = s.pose?.v, throttle = s.lastCmdThrottle;
  if (live && !Number.isFinite(s.sensorTimeMs)) return { error: 'waiting for the vehicle sensor clock' };
  if (![att?.pitch, att?.roll, speed, throttle].every(Number.isFinite)) return { error: 'vehicle motion or attitude is unknown' };
  const esc = live && now - (state.liveTelemetryMs ?? -1e9) < 350 ? state.liveTelemetry?.escPwmUs : null;
  const moving = s.autonomyActive || (live ? s.follow?.active : follower.active) || Math.abs(speed) > .015 ||
    Math.abs(throttle) > .05 || Math.abs(s.assist?.vAllowed || 0) > .015 || (Number.isFinite(esc) && Math.abs(esc - 1500) > 15);
  if (moving) return { error: 'stop driving and navigation before calibrating' };
  if (Math.hypot(att.pitch, att.roll) > 6 * Math.PI / 180) return { error: 'the truck is tilted; set it on flat floor' };
  return { live, attitude: { pitch: att.pitch, roll: att.roll }, frame: live ? s.mapFrame : vslam.mapRevision,
    calibration: { ...s.tofCalibration }, sensorMs: s.sensorTimeMs };
}
function cancelTofFloorCal(reason) {
  const run = state.tofFloorCal;
  if (run) clearTimeout(run.timer);
  state.tofFloorCal = null; btnTofFloorCal.disabled = false;
  setTofCalStatus(`Not calibrated: ${reason}.`, 'bad');
}
function validateTofFloorCal(run) {
  const obs = tofCalibrationObservation();
  const changed = !obs.error && (obs.live !== run.live || obs.frame !== run.frame ||
    JSON.stringify(obs.calibration) !== JSON.stringify(run.calibration));
  // Attitude moved: the smoothed attitude against where it settled (the average of the first three
  // frames, then fixed). Single IMU samples shake by more than half a degree with the lidar
  // spinning, though the truck stands still; a truck that is really moved or leant on takes the
  // smoothed attitude past 1° within about a second.
  let tilted = false;
  if (!obs.error) {
    const a = obs.attitude, e = run.attEma ||= { pitch: a.pitch, roll: a.roll };
    e.pitch += (a.pitch - e.pitch) * .15; e.roll += (a.roll - e.roll) * .15;
    if (!run.attBase && run.cal.frames >= 3) run.attBase = { pitch: run.pitchSum / run.cal.frames, roll: run.rollSum / run.cal.frames };
    const base = run.attBase || run.attitude;
    tilted = Math.hypot(e.pitch - base.pitch, e.roll - base.roll) > Math.PI / 180;
  }
  const error = obs.error || (changed ? 'the mapping frame or alignment changed; start again' : tilted ? 'body attitude changed; hold the truck still and start again' : null);
  // A short pause in the brain's state (a relay hiccup) only skips frames; past 2 s it gives up
  if (obs.error && /^waiting for/.test(obs.error)) {
    run.waitSince ??= performance.now();
    if (performance.now() - run.waitSince < 2000) return null;
  } else run.waitSince = null;
  if (error) { cancelTofFloorCal(error); return null; }
  return obs;
}
function feedTofFloorCal(zones, stamp = null) {
  const run = state.tofFloorCal;
  if (!run) return;
  const obs = validateTofFloorCal(run);
  if (!obs) return;
  if (performance.now() - run.startedMs < 300) return;
  if (obs.live) {
    // Each hardware frame once, in order: a repeated picture is not another floor measurement.
    // No freshness window: late frames (relay, a backed-up link) are fine, as the truck is checked
    // still on every one. Only frames taken from 0.3 s after the button press (same phone clock),
    // so a backlog from before it doesn't count.
    const t = stamp?.t;
    if (!Number.isFinite(t) || t < run.sensorMs / 1000 + .3 || t <= run.lastT) return;
    const key = Number.isFinite(stamp.xiaoMs) && Number.isFinite(stamp.seq) ? `${stamp.xiaoMs}:${stamp.seq}` : `t:${t}`;
    if (run.keys.has(key)) return;
    run.keys.add(key); run.lastT = t;
  }
  run.armIdle();
  run.pitchSum += obs.attitude.pitch; run.rollSum += obs.attitude.roll;
  run.cal.add(zones);
  setTofCalStatus(`Measuring the floor… ${run.cal.frames}/${run.cal.target}: keep the truck still`);
  if (run.cal.done) finishTofFloorCal();
}
function finishTofFloorCal() {
  const run = state.tofFloorCal;
  if (!run || !validateTofFloorCal(run)) return;
  state.tofFloorCal = null; clearTimeout(run.timer); btnTofFloorCal.disabled = false;
  // Pitch and roll of the body (IMU; from the phone's brain when live): the fit is done level, as
  // the mapping is, so the body sitting nose-down on its suspension isn't taken for sensor tilt
  const att = { pitch: run.pitchSum / run.cal.frames, roll: run.rollSum / run.cal.frames };
  const tiltDeg = Math.hypot(att.pitch, att.roll) * 180 / Math.PI;
  if (tiltDeg > 6) { setTofCalStatus(`Not calibrated: the truck is tilted ${tiltDeg.toFixed(0)}°; set it on flat floor.`, 'bad'); return; }
  const res = run.cal.solve(run.calibration, { attitude: att });
  if (!res.ok) { setTofCalStatus(`Not calibrated: ${res.reason}.`, 'bad'); return; }
  const inRange = (el, v) => v >= parseFloat(el.min) && v <= parseFloat(el.max);
  if (!inRange(sliderTofPitch, res.pitchDeg) || !inRange(sliderTofOffset, res.offsetMm) || !inRange(sliderTofRoll, res.rollDeg)) {
    setTofCalStatus(`Not calibrated: measured pitch ${res.pitchDeg}°, roll ${res.rollDeg}° and height trim ${res.offsetMm} mm, beyond what the sliders allow. Check the mount, or the mount angle and height in vehicle-spec.js.`, 'bad');
    return;
  }
  const was = { ...vslam.tofCalibration };
  sliderTofPitch.value = String(res.pitchDeg);
  sliderTofRoll.value = String(res.rollDeg);
  sliderTofOffset.value = String(res.offsetMm);
  syncTofCalibrationFromSliders();
  capture.clear(); liveColour.reset();
  if (remoteBrain()) sendBrain({ cmd: 'tofCalibration', cal: { ...vslam.tofCalibration, autoFov: false } });
  const sign = (v) => (v > 0 ? '+' : '') + v;
  setTofCalStatus(`Calibrated from ${res.floorZones} floor zones (fit ±${res.rmsMm} mm): pitch ${sign(vslam.tofCalibration.pitchDeg)}° (was ${sign(was.pitchDeg)}°), ` +
    `roll ${sign(res.rollDeg)}° (${res.rollDeg >= 0 ? 'leaning left' : 'leaning right'}, was ${sign(was.rollDeg || 0)}°), ` +
    `sensor ${res.heightMm} mm above the floor (height trim ${sign(res.offsetMm)} mm, was ${sign(was.offsetMm)}). Yaw is unchanged.` +
    (res.warnings.length ? ` Note: ${res.warnings.join('; ')}.` : ''), res.warnings.length ? 'bad' : 'ok');
}
btnTofFloorCal.addEventListener('click', (e) => {
  e.preventDefault(); // don't toggle the <details>
  if (state.tofFloorCal) return;
  const live = state.mode === 'live';
  if (live && !(performance.now() - (state.liveTof8RxMs ?? -1e9) < 1500)) {
    setTofCalStatus('No 8×8 frames from the truck: is it on and connected?', 'bad'); return;
  }
  if (!live && !vslam.sensorConfig.frontTof8x8) {
    setTofCalStatus('Turn on the 8×8 ToF in the sensor loadout first.', 'bad'); return;
  }
  const obs = tofCalibrationObservation();
  if (obs.error) { cancelTofFloorCal(obs.error); return; }
  const cal = new Tof8FloorCalibration({ frames: 15 });
  state.tofFloorCal = {
    cal, ...obs, startedMs: performance.now(), keys: new Set(), lastT: -Infinity, pitchSum: 0, rollSum: 0,
    timer: 0,
    // Gives up after 5 s without a new frame, or 30 s in all (frames can come in bursts over the relay)
    armIdle() {
      clearTimeout(this.timer);
      const left = Math.min(5000, 30000 - (performance.now() - this.startedMs));
      this.timer = setTimeout(() => {
        if (state.tofFloorCal?.cal !== cal) return;
        state.tofFloorCal = null; btnTofFloorCal.disabled = false;
        const idle = performance.now() - this.startedMs < 29900;
        setTofCalStatus(`Not calibrated: the 8×8 frames stopped (${idle ? 'none new for 5 s' : 'too few in 30 s'}, ${cal.frames}/${cal.target}).`, 'bad');
      }, Math.max(0, left));
    },
  };
  state.tofFloorCal.armIdle();
  btnTofFloorCal.disabled = true;
  setTofCalStatus('Measuring the floor… keep the truck still');
});

btnTrimLeft.addEventListener('click', () => adjustTrim(-5));
btnTrimRight.addEventListener('click', () => adjustTrim(5));

// Action bar
btnAutoExplore.addEventListener('click', () => {
  if (state.estop) { flashMapMessage('Release E-STOP before driving'); return; }
  follower.stop(vslam);
  if (remoteBrain()) {
    sendBrain({ cmd: 'explore' });
    return;
  }
  if (vslam.autoExplore) {
    vslam.clearGoal();
    return;
  }
  vslam.startAutoExplore();
});
btnClearGoal.addEventListener('click', () => { follower.stop(vslam); if (remoteBrain()) sendBrain({ cmd: 'clearGoal' }); else vslam.clearGoal(); });
// Follow mode (leg-follow.js): here in the simulator, on the brain when it drives the real truck
const follower = new LegFollower();
const peopleTracker = new PeopleTracker(); // people's legs in the lidar: kept out of the map, avoided (people.js)
const btnFollow = $('btn-follow');
btnFollow.addEventListener('click', () => {
  if (state.estop) { flashMapMessage('Release E-STOP before driving'); return; }
  if (remoteBrain()) { sendBrain({ cmd: 'follow' }); return; }
  if (follower.active) follower.stop(vslam);
  else { vslam.clearGoal(); follower.start(performance.now() / 1000); }
});
window.__SCX30_APP__.follower = follower;
window.__SCX30_APP__.peopleTracker = peopleTracker;
/** What follow mode is doing now: the local one, or the brain's (brain_state.follow). */
const followNow = () => (remoteBrain() ? state.brainFollow : (follower.showing ? follower.summary() : null));
function syncFollowButton(f) {
  const on = Boolean(f?.active);
  btnFollow.classList.toggle('in-call', on);
  btnFollow.textContent = !f ? 'Follow' : f.active ? (f.state === 'looking' ? 'Follow: looking…' : `Following · stop`) : 'Follow: lost';
  btnFollow.title = f?.message ? `Follow mode: ${f.message}` : 'Follow the person standing in front of the truck (their legs in the lidar), keeping 0.7 m behind';
}
/** People's legs (people.js; kept out of the map, avoided): small pink discs. */
function drawPeople(ctx, W, H, pts) {
  if (!pts?.length) return;
  ctx.save();
  ctx.fillStyle = 'rgba(244, 114, 182, 0.85)';
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.7)';
  ctx.lineWidth = 1;
  for (const [x, y] of pts) {
    const p = vslam.worldToCanvas(x, y, W, H);
    if (p.px < 0) continue;
    ctx.beginPath(); ctx.arc(p.px, p.py, 4.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  }
  ctx.restore();
}
/** Legs (small orange dots) and the person followed (ring) on the map. */
function drawFollow(ctx, W, H, f) {
  if (!f) return;
  const at = (x, y) => vslam.worldToCanvas(x, y, W, H);
  ctx.save();
  ctx.fillStyle = '#fb923c';
  for (const [x, y] of f.legs || []) { const p = at(x, y); if (p.px >= 0) { ctx.beginPath(); ctx.arc(p.px, p.py, 3.5, 0, Math.PI * 2); ctx.fill(); } }
  if (f.person) {
    const p = at(f.person.x, f.person.y);
    if (p.px >= 0) {
      ctx.strokeStyle = f.state === 'lost' ? '#f87171' : '#e879f9';
      ctx.lineWidth = 2.5;
      ctx.beginPath(); ctx.arc(p.px, p.py, 11, 0, Math.PI * 2); ctx.stroke();
      ctx.font = '600 11px system-ui, sans-serif';
      ctx.fillStyle = ctx.strokeStyle;
      ctx.fillText(f.state === 'lost' ? 'lost' : 'following', p.px + 14, p.py + 4);
    }
  }
  ctx.restore();
}
btnStitchMap.addEventListener('click', () => {
  if (remoteBrain()) {
    sendBrain({ cmd: 'stitch' });
    return;
  }
  btnStitchMap.disabled = true;
  btnStitchMap.textContent = 'Optimizing…';
  // Let the label paint before the (≈0.5 s) optimisation runs
  setTimeout(() => {
    const r = vslam.stitchMapNow();
    btnStitchMap.disabled = false;
    btnStitchMap.textContent = 'Re-optimize map';
    mapStats.dataset.flash = `re-optimized: ${r.stitched} new loop${r.stitched === 1 ? '' : 's'} · ${Math.round(r.elapsedMs)} ms`;
    mapStats.dataset.flashUntil = String(performance.now() + 4000);
  }, 30);
});
btnResetVslam.addEventListener('click', () => {
  if (remoteBrain()) {
    sendBrain({ cmd: 'reset' });
    return;
  }
  const pose = state.mode === 'sim'
    ? { x: simWorld.vehicle.x, y: simWorld.vehicle.y, theta: simWorld.vehicle.theta }
    : { x: 0, y: 0, theta: 0 };
  if (state.mode === 'sim') simLasting.beforeReset();
  vslam.reset(pose);
  capture.clear();liveColour.reset();clearVrHistory();
  simSensors.reset();
});
btnResetWorld.addEventListener('click', resetSimulation);

// --- Map camera controls & interaction ---
function syncMapCamButtons() {
  const mode = vslam.mapView?.mode || 'follow';
  const is3D = Boolean(vslam.mapView?.is3D);
  if (is3D) setSeg(btnMap3D, btnMap2D);
  else setSeg(btnMap2D, btnMap3D);
  if (mode === 'follow') setSeg(btnMapFollow, btnMapFree);
  else setSeg(btnMapFree, btnMapFollow);
  btnMapFollow.title = mode === 'follow'
    ? 'Tracking the truck (drag to adjust the framing). Click again to recenter.'
    : 'Track the truck; drag to adjust framing. Click again to recenter.';
  btnMapFree.title = mode === 'follow'
    ? 'Keep the view fixed over the map while the truck moves (dragging the truck off screen does this too).'
    : 'View fixed over the map. Click again to fit the room to the view.';
  joystickPad.classList.toggle('map-relative', vslam.mapView?.orient !== 'car');
  joystickPad.title = vslam.mapView?.orient === 'car'
    ? 'Drag to steer and drive: up is forward'
    : 'Drag the way to go on the map: the truck turns and drives that way (backs up if it is behind)';
  mapHintChip.textContent = document.body.classList.contains('mobile')
    ? (is3D ? 'Tap: drive here · Drag: pan · Pinch: zoom · Twist: turn · Two-finger up/down: tilt' : 'Tap: drive here · Drag: pan · Pinch: zoom · Twist: turn')
    : is3D
      ? 'Drag: pan · Right-drag / Shift+drag: orbit · Wheel: zoom · Click: drive here'
      : 'Click: drive here · Drag: pan · Right-drag / Shift+drag: turn · Wheel: zoom';
}

function syncCompass() {
  const carLocked = vslam.mapView.orient === 'car';
  btnMapCompass.classList.toggle('car-locked', carLocked);
  btnMapCompass.setAttribute('aria-pressed', String(carLocked));
  compassLabel.textContent = carLocked ? 'Car' : 'Map';
  btnMapCompass.title = carLocked
    ? "View follows the car's heading. Click to lock to the map."
    : "View locked to the map. Click to follow the car's heading.";
}

function toggleMapOrientation() {
  vslam.toggleMapOrientation();
  if (state.inputProfile) state.orientPref[state.inputProfile] = vslam.mapView.orient;
  syncCompass();
  syncMapCamButtons();
}

function applyInputProfile(profile, { force = false } = {}) {
  if (!force && state.inputProfile === profile) return;
  state.inputProfile = profile;
  vslam.setMapOrientation(state.orientPref[profile], { keepMode: true });
  syncCompass();
  syncMapCamButtons();
}

btnMapCompass.addEventListener('click', (e) => {
  e.stopPropagation();
  toggleMapOrientation();
});

function setMap3D(on) {
  vslam.setMap3DMode(on);
  syncMapCamButtons();
}

const stop = (fn) => (e) => { e.stopPropagation(); fn(); syncMapCamButtons(); };
btnMap2D.addEventListener('click', stop(() => vslam.setMap3DMode(false)));
btnMap3D.addEventListener('click', stop(() => vslam.setMap3DMode(true)));
// Follow again recenters on the truck; Free again fits the room (inside the walls) to the view
btnMapFollow.addEventListener('click', stop(() => vslam.setMapViewMode('follow')));
btnMapFree.addEventListener('click', stop(() => {
  if (vslam.mapView.mode === 'manual') vslam.fitMapToWalls(mapCanvas.width, mapCanvas.height);
  else vslam.setMapViewMode('manual');
}));
btnMapZoomIn.addEventListener('click', stop(() => vslam.zoomMap(0.78)));
btnMapZoomOut.addEventListener('click', stop(() => vslam.zoomMap(1.28)));

mapCanvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  if(!e.deltaY)return;
  applyInputProfile('desk');
  const rect = mapCanvas.getBoundingClientRect();
  const cx = ((e.clientX - rect.left) / rect.width) * mapCanvas.width;
  const cy = ((e.clientY - rect.top) / rect.height) * mapCanvas.height;
  const unit=e.deltaMode===1?16:e.deltaMode===2?rect.height:1;
  vslam.zoomMap(Math.exp(clamp(e.deltaY*unit*.0015,-.7,.7)),cx,cy,mapCanvas.width,mapCanvas.height);
  syncMapCamButtons();
}, { passive: false });

let mapDragState = null;
// Maps-style gestures: drag pans; pinch zooms; twist turns. Only a deliberate
// parallel vertical two-finger slide tilts, with intent locked for the gesture.
// A multi-touch sequence can never become a drive tap, even after one finger lifts.
const mapTouches = new Map();
let mapPinch = null;
let mapPinchIntent=null;
let mapPinchFrame=null;
const pinchOf = () => {
  const [a, b] = [...mapTouches.values()];
  return { d: Math.max(10, Math.hypot(b.x - a.x, b.y - a.y)), ang: Math.atan2(b.y - a.y, b.x - a.x), cx: (a.x + b.x) / 2, cy: (a.y + b.y) / 2 };
};
function resetMapPinch(){
  mapPinch=mapTouches.size===2?pinchOf():null;
  mapPinchIntent=mapPinch?{...mapPinch,mode:vslam.mapView.is3D?null:'pan'}:null;
}
function mapPinchMove() {
  const p = pinchOf(), q = mapPinch;
  const intent=mapPinchIntent;
  const dx=p.cx-intent.cx,dy=p.cy-intent.cy;
  const scale=Math.abs(Math.log(p.d/intent.d));
  const turn=Math.abs(Math.atan2(Math.sin(p.ang-intent.ang),Math.cos(p.ang-intent.ang)));
  if(intent.mode==='tilt'&&(scale>.06||turn>.08||Math.abs(dx)>Math.max(10,Math.abs(dy)*.4)))intent.mode='pan';
  if(!intent.mode){
    if(Math.hypot(dx,dy)<8&&scale<.03&&turn<.04)return;
    intent.mode=Math.abs(dy)>2.5*Math.abs(dx)&&scale<.03&&turn<.04?'tilt':'pan';
  }
  const rect = mapCanvas.getBoundingClientRect();
  const sx = mapCanvas.width / Math.max(1, rect.width), sy = mapCanvas.height / Math.max(1, rect.height);
  if(intent.mode==='tilt'){
    vslam.orbit3DMapByPixels(0,p.cy-q.cy);
    mapPinch=p;syncMapCamButtons();return;
  }
  vslam.zoomMap(q.d / p.d, (p.cx - rect.left) * sx, (p.cy - rect.top) * sy, mapCanvas.width, mapCanvas.height);
  let dA = p.ang - q.ang;
  dA = Math.atan2(Math.sin(dA), Math.cos(dA));
  if (Math.abs(dA) > 1e-3) vslam.rotateMap(dA);
  vslam.panMapByPixels((p.cx-q.cx)*sx,(p.cy-q.cy)*sy,mapCanvas.width,mapCanvas.height,
    (p.cx-rect.left)*sx,(p.cy-rect.top)*sy);
  mapPinch = p;
  syncMapCamButtons();
}
function flushMapPinch(){
  if(mapPinchFrame===null)return;
  cancelAnimationFrame(mapPinchFrame);mapPinchFrame=null;
  if(mapPinch&&mapTouches.size===2)mapPinchMove();
}
const mapTouchEnd = (e) => {
  flushMapPinch();
  if(!mapTouches.delete(e.pointerId))return;
  resetMapPinch();
  if(mapTouches.size===1){
    const [pointerId,p]=[...mapTouches][0];
    mapDragState={pointerId,startX:p.x,startY:p.y,lastX:p.x,lastY:p.y,moved:true,canTap:false,orbit:false};
  }
};
mapCanvas.addEventListener('contextmenu',e=>e.preventDefault());
mapCanvas.addEventListener('pointerdown', (e) => {
  if(e.pointerType!=='touch'&&![0,1,2].includes(e.button))return;
  e.preventDefault();
  try { mapCanvas.setPointerCapture(e.pointerId); } catch { /* pointer already gone */ }
  if (e.pointerType === 'touch') {
    flushMapPinch();
    mapTouches.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if(mapTouches.size>=2){resetMapPinch();mapDragState=null;return;}
  } else applyInputProfile('desk');
  mapDragState = {
    pointerId: e.pointerId,
    startX: e.clientX,
    startY: e.clientY,
    lastX: e.clientX,
    lastY: e.clientY,
    moved: false,
    canTap:e.button===0&&!e.shiftKey,
    orbit:e.pointerType!=='touch'&&(e.button===2||e.shiftKey),
  };
});

mapCanvas.addEventListener('pointermove', (e) => {
  if (mapTouches.has(e.pointerId)) {
    mapTouches.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (mapPinch && mapTouches.size === 2) {
      // Both pointer events from a touch frame must arrive before interpreting
      // the pair; otherwise a parallel drag briefly looks like a pinch/twist.
      if(mapPinchFrame===null)mapPinchFrame=requestAnimationFrame(()=>{
        mapPinchFrame=null;if(mapPinch&&mapTouches.size===2)mapPinchMove();
      });
      return;
    }
  }
  if (!mapDragState || mapDragState.pointerId !== e.pointerId) return;
  if (Math.hypot(e.clientX - mapDragState.startX, e.clientY - mapDragState.startY) > 5) {
    mapDragState.moved = true;
  }
  if (!mapDragState.moved) return;
  const rect = mapCanvas.getBoundingClientRect();
  const dPx = (e.clientX - mapDragState.lastX) * (mapCanvas.width / Math.max(1, rect.width));
  const dPy = (e.clientY - mapDragState.lastY) * (mapCanvas.height / Math.max(1, rect.height));
  mapDragState.lastX = e.clientX;
  mapDragState.lastY = e.clientY;
  if (mapDragState.orbit) {
    if(vslam.mapView.is3D)vslam.orbit3DMapByPixels(dPx*rect.width/mapCanvas.width,dPy*rect.height/mapCanvas.height);
    else vslam.rotateMap(-dPx*rect.width/mapCanvas.width*.0085);
  } else {
    vslam.panMapByPixels(dPx,dPy,mapCanvas.width,mapCanvas.height,
      (e.clientX-rect.left)*mapCanvas.width/rect.width,(e.clientY-rect.top)*mapCanvas.height/rect.height);
  }
  syncMapCamButtons();
});

mapCanvas.addEventListener('pointerup', (e) => {
  const drag=mapDragState?.pointerId===e.pointerId?mapDragState:null;
  mapTouchEnd(e);
  if(mapDragState?.pointerId===e.pointerId)mapDragState=null;
  if(!drag||drag.moved||!drag.canTap||e.button!==0)return;
  const rect = mapCanvas.getBoundingClientRect();
  const cx = ((e.clientX - rect.left) / rect.width) * mapCanvas.width;
  const cy = ((e.clientY - rect.top) / rect.height) * mapCanvas.height;
  if (state.estop) { flashMapMessage('Release E-STOP before driving'); return; }
  const worldPt = vslam.pickNavigationGoal(cx, cy, mapCanvas.width, mapCanvas.height);
  if (!worldPt) { flashMapMessage('Choose clear ground on the map'); return; }
  follower.stop(vslam);
  if (remoteBrain()) {
    sendBrain({ cmd: 'goto', x: worldPt.x, y: worldPt.y });
    return;
  }
  vslam.autoExplore = false;
  vslam.planPathTo(worldPt.x, worldPt.y);
});

const cancelMapPointer=e=>{
  mapTouchEnd(e);
  if(mapDragState?.pointerId===e.pointerId)mapDragState=null;
};
mapCanvas.addEventListener('pointercancel',cancelMapPointer);
mapCanvas.addEventListener('lostpointercapture',cancelMapPointer);

window.__SCX30_APP__.camNav = () => camNav;
/** Remembers the picture being drawn and its pose. */
function cameraNavOverlay(ctx, W, H, pose, shift, src = null) {
  const sw = src?.videoWidth || src?.naturalWidth || src?.width || 0, sh = src?.videoHeight || src?.naturalHeight || src?.height || 0;
  camNav = { pose: { x: pose.x, y: pose.y, theta: pose.theta }, attitude: { ...vslam.attitude }, shift, frame: src ? { src, sw, sh } : null };
}

// --- Virtual joystick ---
let joystickDragging = false;
function updateVirtualJoystick(clientX, clientY) {
  const rect = joystickPad.getBoundingClientRect();
  const maxR = rect.width * 0.42;
  let dx = clientX - (rect.left + rect.width * 0.5);
  let dy = clientY - (rect.top + rect.height * 0.5);
  const dist = Math.hypot(dx, dy);
  if (dist > maxR) {
    dx = (dx / dist) * maxR;
    dy = (dy / dist) * maxR;
  }
  joystickKnob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
  gamepad.setVirtualStick(dx / maxR, -dy / maxR);
}

joystickPad.addEventListener('pointerdown', (e) => {
  applyInputProfile('desk');
  joystickDragging = true;
  try { joystickPad.setPointerCapture(e.pointerId); } catch { /* pointer already gone */ }
  updateVirtualJoystick(e.clientX, e.clientY);
});
joystickPad.addEventListener('pointermove', (e) => {
  if (joystickDragging) updateVirtualJoystick(e.clientX, e.clientY);
});
function releaseVirtualJoystick() {
  if (!joystickDragging) return;
  joystickDragging = false;
  joystickKnob.style.transform = 'translate(-50%, -50%)';
  gamepad.clearVirtualStick();
}
joystickPad.addEventListener('pointerup', releaseVirtualJoystick);
joystickPad.addEventListener('pointercancel', releaseVirtualJoystick);

// --- Live WebSocket + WebRTC Bridge ---
function connectLiveRelay() {
  if (state.ws) return;
  const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  const ws = new WebSocket(`${proto}//${window.location.host}/ws?role=operator`);
  ws.binaryType = 'arraybuffer';
  state.ws = ws;

  ws.onopen = () => {
    state.wsConnected = true;
  };

  ws.onmessage = async (event) => {
    if (event.data instanceof ArrayBuffer) {
      // Binary: the brain's map, or one JPEG camera frame from the phone app
      if (isBrainMap(event.data)) {
        if(vrLink){vrLink.mapSeq++;vrLink.counts.maps++;vrLink.last.map=performance.now();}
        makeReplica(vslam);
        applyBrainMap(vslam, event.data);
      } else if (!state.decodingFrame) {
        state.decodingFrame = true;
        const arrivedMs = performance.now(), vrGeneration=vrLink?._streamGeneration;
        createImageBitmap(new Blob([event.data], { type: 'image/jpeg' }))
          .then((bmp) => {
            if (remoteBrain() && captureUi.active()) liveColour.onFrame(arrivedMs, bmp, readFrameStamp(event.data));
            state.liveImgFallback?.close?.();
            if(vrActive && vrGeneration===vrLink?._streamGeneration && !(liveVideo.readyState>=2 && liveVideo.videoWidth>0))
              vrLink?.pushSharedFrame(bmp,arrivedMs,readFrameStamp(event.data));
            state.liveImgFallback = bmp; state.liveFrameId = (state.liveFrameId || 0) + 1; state.liveFrameMs = arrivedMs;
          })
          .catch(() => {})
          .finally(() => { state.decodingFrame = false; });
      }
      return;
    }
    try {
      const msg = JSON.parse(event.data);
      if (aids.onMessage(msg)) return;
      if (msg.type === 'brain_model') {
        if (state.mode === 'live') aids.applyModel(msg, vslam.vehicle);
        return;
      }
      if (msg.type === 'brain_state' && msg.data) {
        const camera = normalizeCameraCal(msg.data.cameraCalibration);
        const cameraKey = camera ? JSON.stringify(camera) : null;
        if (cameraKey && cameraKey !== state.phoneCameraCalKey) {
          state.phoneCameraCalKey = cameraKey; state.phoneCameraCalibration = camera;
          if (state.mode === 'live' && new URLSearchParams(location.search).get('simcam') !== '1') {
            setCameraCalOverride(camera); capture.clear(); liveColour.reset();clearVrHistory();
          }
        }
        const cal = msg.data.tofCalibration;
        const calKey = JSON.stringify(cal);
        if (cal && calKey !== state.phoneTofCalKey && ['yawDeg','pitchDeg','offsetMm','fovDeg'].every(k => Number.isFinite(cal[k]))) {
          state.phoneTofCalKey = calKey;
          [sliderTofYaw.value, sliderTofPitch.value, sliderTofOffset.value, sliderTofFov.value] = [cal.yawDeg, cal.pitchDeg, cal.offsetMm, cal.fovDeg];
          sliderTofRoll.value = String(Number.isFinite(cal.rollDeg) ? cal.rollDeg : 0);
          syncTofCalibrationFromSliders();
        }
        const nl = msg.data.navLimits;
        // Follow the truck's limits, except right after a change from here (until it echoes back)
        if (nl && Number.isFinite(nl.minObstacleM) && Number.isFinite(nl.stopTiltDeg) && performance.now() - navLimitsSentMs > 1500 &&
            document.activeElement !== sliderNavObstacle && document.activeElement !== sliderNavTilt) {
          showNavLimits(nl, `on the truck: obstacles from ${(nl.minObstacleM * 100).toFixed(1)} cm, stop past ${Math.round(nl.stopTiltDeg)}°`);
        }
        // Follow the truck's setting, except right after a change from here (until it echoes back)
        if (typeof msg.data.visualOdometry === 'boolean' && performance.now() - visualOdometrySentMs > 1500) chkVisualOdometry.checked = msg.data.visualOdometry;
        showTrailer(msg.data.trailer || null);
        liveColour.onState(performance.now(), msg.data);
        vrLink?.pushState(msg.data);
        makeReplica(vslam);
        applyBrainState(vslam, msg.data);
        state.brainFollow = msg.data.follow || null;
        state.brainLasting = msg.data.lasting || null;
        state.brainPeople = msg.data.people || null;
        vslam.navMessage = msg.data.navMessage || '';
        if (msg.data.auto && performance.now() - (state.autoSetMs || -1e9) > 2000) syncAutoSwitches(msg.data.auto);
        state.brainLastMs = performance.now();
        return;
      }
      if (msg.type === 'rollover') { rolloverUi.fromPhone(msg.state, msg.acked); return; }
      if (msg.type === 'rollover_ack_result') { rolloverUi.ackResult(msg.ok); return; }
      if (msg.type === 'brain_event' && msg.event === 'rollover') { clearVrHistory();liveColour.onRollover(); return; }
      if (msg.type === 'brain_event' && msg.event === 'mapCleared') { clearVrHistory();capture.clear(); liveColour.reset(); return; }
      if (msg.type === 'run_state') { runLog.fromPhone(msg); return; }
      if (msg.type === 'wifi_state') { truckWifi.fromPhone(msg); return; }
      // The phone's 8x8 frames: project the valid zones into the camera picture with the current
      // alignment, for the camera overlay (the brain on the phone does the mapping)
      if (msg.type === 'tof8x8' && msg.data) {
        // Floor calibration first: the truck stands still, so a frame that arrives late (relay,
        // a backed-up link) is still a good measurement; the overlay below wants fresh ones only
        if (Array.isArray(msg.data.distancesMm) && msg.data.distancesMm.length === 64) {
          state.liveTof8RxMs = performance.now();   // frames arrive (late or not): calibration can start
          if (state.tofFloorCal) feedTofFloorCal(validTofZones(msg.data), msg.data);
        }
        const clocks = [state.liveImu?.t, aids.brain?.sensorTimeMs / 1000].filter(t => Number.isFinite(t) && t > 0);
        if (!liveDepthFrames.accept(msg.data, clocks.length ? Math.max(...clocks) : null)) return;
        const zones = validTofZones(msg.data);
        vslam.projectToFZones(zones, 0, 0); state.liveTof8Ms = performance.now();
        if(vrLink)vrLink.tofAt=state.liveTof8Ms;
        return;
      }
      if (msg.type === 'phone_status') { runLog.fromStatus(msg.data?.recording); if (msg.data?.ble?.rolloverState) rolloverUi.fromPhone(msg.data.ble.rolloverState, msg.data.ble.rolloverAcked); state.phoneStatus = msg.data; state.phoneStatusMs = performance.now(); setTruckAspect(msg.data?.screen); if (msg.data?.relay) followTruck(msg.data); return; }
      if (typeof msg.type === 'string' && msg.type.startsWith('call_')) { truckCall.onMessage(msg); return; }
      if (msg.type === 'brain_event' && msg.event === 'lasting') {
        if (msg.op !== 'save') { clearVrHistory(); capture.clear(); liveColour.reset(); }
        flashLasting(msg.op, msg.ok, 'on the truck');
        return;
      }
      if (msg.type === 'brain_event' && msg.event === 'stitched') {
        clearVrHistory();capture.clear(); liveColour.reset();
        mapStats.dataset.flash = `re-optimized on the truck: ${msg.stitched} new loop${msg.stitched === 1 ? '' : 's'} · ${msg.elapsedMs} ms`;
        mapStats.dataset.flashUntil = String(performance.now() + 4000);
        return;
      }
      if (msg.type === 'rtc_offer') {
        await handleRtcOffer(msg.sdp);
      } else if (msg.type === 'rtc_ice' && state.rtcPeer && msg.candidate) {
        await state.rtcPeer.addIceCandidate(msg.candidate);
      } else if (msg.type === 'imu' && msg.data) {
        state.liveImu = msg.data;
      } else if (msg.type === 'ble_telemetry' && msg.data) {
        state.liveTelemetry = msg.data;
        state.liveTelemetryMs = performance.now();
        aids.obstacles.setToF(tofFromTelemetry(msg.data), vslam.pose, performance.now());
      } else if (msg.type === 'lidar') {
        // Only sent while no brain maps: this cockpit then maps with it itself
        const scan = lidarToScan(msg);
        if (scan) { state.liveLidarScan = scan; state.liveLidarFresh = true; aids.obstacles.setLidar(scan, vslam.pose, performance.now()); }
      } else if (msg.type === 'video_frame' && msg.dataUrl) {
        const img = new Image();
        img.onload = () => { state.liveImgFallback = img; state.liveFrameId = (state.liveFrameId || 0) + 1; state.liveFrameMs = performance.now(); };
        img.src = msg.dataUrl;
      }
    } catch {
      // Ignore malformed messages
    }
  };

  ws.onclose = () => {
    state.wsConnected = false;
    state.ws = null;
  };
}

function disconnectLiveRelay() {
  if (state.rtcPeer) {
    state.rtcPeer.close();
    state.rtcPeer = null;
  }
  if (state.ws) {
    state.ws.close();
    state.ws = null;
  }
  state.wsConnected = false;
}

async function handleRtcOffer(sdp) {
  if (state.rtcPeer) state.rtcPeer.close();
  const pc = new RTCPeerConnection({
    iceServers: [{ urls: 'stun:stun.l.google.com:19302' }],
  });
  state.rtcPeer = pc;

  pc.onicecandidate = (ev) => {
    if (ev.candidate && state.ws?.readyState === WebSocket.OPEN) {
      state.ws.send(JSON.stringify({ type: 'rtc_ice', candidate: ev.candidate }));
    }
  };

  pc.ontrack = (ev) => {
    if (ev.streams && ev.streams[0]) {
      liveVideo.srcObject = ev.streams[0];
      watchVideoFrames();
    }
  };

  await pc.setRemoteDescription({ type: 'offer', sdp });
  const answer = await pc.createAnswer();
  await pc.setLocalDescription(answer);
  if (state.ws?.readyState === WebSocket.OPEN) {
    state.ws.send(JSON.stringify({ type: 'rtc_answer', sdp: answer }));
  }
}

// --- HUD & Overlay Drawing ---
function drawKltOverlay(ctx, vx, vy, vw, vh, pitchRad, rollRad) {
  const sx = vw / VSLAM_IMG_W;
  const sy = vh / VSLAM_IMG_H;

  // Draw Shi-Tomasi corners & KLT motion trails
  ctx.save();
  for (const f of vslam.features) {
    const px = vx + (f.x+.5) * sx;
    const py = vy + (f.y+.5) * sy;
    const tailX = vx + (f.x+.5 - f.dx * 2.5) * sx;
    const tailY = vy + (f.y+.5 - f.dy * 2.5) * sy;

    // Velocity vector tail
    if (Math.hypot(f.dx, f.dy) > 0.15) {
      ctx.strokeStyle = '#10b981';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(tailX, tailY);
      ctx.lineTo(px, py);
      ctx.stroke();
    }

    // Feature marker (older features glow brighter cyan)
    ctx.fillStyle = f.age > 5 ? '#38bdf8' : '#fbbf24';
    ctx.beginPath();
    ctx.arc(px, py, 2.3, 0, Math.PI * 2);
    ctx.fill();
  }

  // Subtle artificial horizon reticle at viewport center
  const cx = vx + vw * 0.5;
  const cy = vy + vh * 0.5 - pitchRad * 90;
  ctx.translate(cx, cy);
  ctx.rotate(-rollRad);
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.45)';
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  ctx.moveTo(-36, 0);
  ctx.lineTo(-10, 0);
  ctx.moveTo(10, 0);
  ctx.lineTo(36, 0);
  ctx.stroke();
  ctx.restore();
}

/**
 * Draws the projected ST VL53L7CX 8x8 (64-zone) Multizone ToF LiDAR grid
 * onto the Bluefox NX1 camera feed using the current extrinsic calibration.
 */
// Live: draw the 8x8 zones only while its frames keep coming (5 Hz), so a stalled sensor shows nothing
function liveTof8Fresh(nowMs) { return state.showTofOverlay && nowMs - (state.liveTof8Ms ?? -1e9) < 600; }

function drawToF8x8Overlay(ctx, vx, vy, vw, vh) {
  drawTofZoneOverlay(ctx, vslam.projectedTofZones, vx, vy, vw, vh);
}

function updatePwmBar(fillEl, textEl, us, minUs, maxUs) {
  textEl.textContent = `${Math.round(us)} µs`;
  const halfSpan = (maxUs - minUs) * 0.5;
  const deltaNorm = clamp((us - PWM_NEUTRAL_US) / halfSpan, -1, 1);
  const pct = Math.abs(deltaNorm) * 50;
  if (deltaNorm >= 0) {
    fillEl.style.left = '50%';
    fillEl.style.width = `${pct.toFixed(1)}%`;
  } else {
    fillEl.style.left = `${(50 - pct).toFixed(1)}%`;
    fillEl.style.width = `${pct.toFixed(1)}%`;
  }
}

const MANEUVER_LABELS = {
  PRESTEER: ['Aligning wheels', '#38bdf8'],
  COLLISION_REVERSE: ['Bump · backing off', '#f43f5e'],
  REVERSE: ['Reversing (planned)', '#f59e0b'],
  CUSP: ['Changing direction', '#f59e0b'],
  SETTLE: ['Stopping', '#38bdf8'],
  BLOCKED: ['No path yet', '#f43f5e'],
  TRAILER_JACKKNIFE: ['Trailer too angled to back up · drive forward to straighten it', '#f43f5e'],
  TRAILER_UNSEEN: ['Trailer pole not seen', '#f43f5e'],
  BLIND: ['Waiting for its sensors', '#f43f5e'],
  ESCAPE: ['Easing out of a tight spot', '#f59e0b'],
};

function flashMapMessage(message) {
  mapStats.dataset.flash = message;
  mapStats.dataset.flashUntil = String(performance.now() + 2500);
}

function updateSidebar(vslamMetrics, imuSample) {
  const deg = ((vslamMetrics.pose.theta * 180) / Math.PI).toFixed(1);
  valPose.textContent = `${vslamMetrics.pose.x.toFixed(2)}, ${vslamMetrics.pose.y.toFixed(2)} m`;
  subPose.textContent = `${deg}° · z ${((vslam.pose.z || 0) * 100).toFixed(1)} cm`;

  const sm = vslam.scanMatch;
  const smText = sm?.attempted
    ? `scan fit ${Math.round((sm.inlierFrac || 0) * 100)}% · speed ×${(vslam.odomScale || 1).toFixed(2)}`
    : (vslam.sensorConfig.d500Lidar360 ? 'scan matching (parked)' : 'no 360° scan: dead reckoning');
  if (state.mode === 'sim') {
    lblLoc.textContent = 'Drift vs truth';
    valLoc.textContent = `${(vslamMetrics.posRmseM * 100).toFixed(1)} cm · ${vslamMetrics.headingErrDeg.toFixed(1)}°`;
  } else {
    lblLoc.textContent = 'Localization';
    const compass = vslamMetrics.compassHeadingDeg;
    valLoc.textContent = compass !== null && compass !== undefined ? `compass ${compass.toFixed(0)}°` : `ωz ${(imuSample?.gyro?.z || 0).toFixed(2)} rad/s`;
  }
  subLoc.textContent = smText;

  const kfCount = vslamMetrics.keyframeCount || 0;
  const lcCount = vslamMetrics.loopClosureCount || 0;
  valMap.textContent = `${kfCount} keyframes`;
  subMap.textContent = `${lcCount} loops · ${(vslam.voxel3DCount || 0).toLocaleString()} pts`;

  if (vslam.autonomyActive && vslam.goal) {
    const dist = Math.hypot(vslam.goal.x - vslam.pose.x, vslam.goal.y - vslam.pose.y);
    const label = MANEUVER_LABELS[vslam.maneuverState];
    valAutonomy.textContent = label ? label[0] : (vslam.autoExplore ? 'Exploring' : 'Driving to goal');
    valAutonomy.style.color = label ? label[1] : '';
    const adjusted = vslam.navTarget && Math.hypot(vslam.navTarget.x - vslam.goal.x, vslam.navTarget.y - vslam.goal.y);
    subAutonomy.textContent = vslam.navMessage
      || (adjusted > 0.02 ? `target moved ${(adjusted * 100).toFixed(0)} cm to fit vehicle` : `${dist.toFixed(2)} m to goal`);
  } else if (vslam.navigationResult === 'terrain-unsafe') {
    valAutonomy.textContent = 'Vehicle tilted — stopped';
    valAutonomy.style.color = '#f59e0b';
    subAutonomy.textContent = 'check vehicle before choosing a new goal';
  } else if (['lidar-unavailable', 'depth-unavailable'].includes(vslam.navigationResult)) {
    valAutonomy.textContent = vslam.navigationResult === 'lidar-unavailable' ? 'Lidar unavailable — stopped' : 'Front depth unavailable — stopped';
    valAutonomy.style.color = '#f59e0b';
    subAutonomy.textContent = 'restore sensor readings, then choose a new goal';
  } else if (vslam.collisionDetected) {
    valAutonomy.textContent = vslam.lastCollisionPoint?.terrain ? 'Uneven terrain' : vslam.lastCollisionPoint?.stalled ? 'Stall recovery' : 'Collision';
    valAutonomy.style.color = '#f43f5e';
    subAutonomy.textContent = vslam.lastCollisionPoint?.terrain ? 'route temporarily avoided' : vslam.lastCollisionPoint?.stalled
      ? 'brief reverse; no obstacle added to map' : `bump marked on map (${vslam.collisionCount})`;
  } else if (vslam.navigationResult === 'planning-limit') {
    valAutonomy.textContent = 'Route search limit — stopped';
    valAutonomy.style.color = '#f59e0b';
    subAutonomy.textContent = 'choose a closer goal or another route';
  } else if (['stopped-short', 'rejected', 'unreachable', 'exploration-exhausted', 'recovery-interrupted', 'recovery-failed', 'localization-lost'].includes(vslam.navigationResult)) {
    valAutonomy.textContent = vslam.navigationResult === 'localization-lost' ? 'Tracking lost — stopped' : vslam.navigationResult === 'recovery-failed' ? 'Recovery failed — stopped' : vslam.navigationResult === 'recovery-interrupted' ? 'Pose changed during recovery' : vslam.navigationResult === 'exploration-exhausted' ? 'No exploration targets available' : vslam.navigationResult === 'stopped-short' ? 'Stopped short' : vslam.navigationResult === 'unreachable' ? 'No feasible path' : 'Target rejected';
    valAutonomy.style.color = '#f59e0b';
    const target = vslam.navTarget || vslam.goal;
    subAutonomy.textContent = target ? `${Math.hypot(target.x - vslam.pose.x, target.y - vslam.pose.y).toFixed(2)} m remaining · choose a new goal` : 'choose a new goal';
  } else if (vslam.goalReached) {
    valAutonomy.textContent = vslam.navigationResult === 'arrived-adjusted' ? 'Reached nearest clear point' : 'Arrived';
    valAutonomy.style.color = '#10b981';
    subAutonomy.textContent = 'click map to drive';
  } else {
    valAutonomy.textContent = 'Idle';
    valAutonomy.style.color = '';
    subAutonomy.textContent = 'click map to drive';
  }
  autonomyChip.hidden = valAutonomy.textContent === 'Idle';
  autonomyChip.style.borderColor = valAutonomy.style.color || '';

  const exploring = vslam.autoExplore && vslam.autonomyActive;
  btnAutoExplore.textContent = exploring ? 'Stop exploring' : 'Explore';
  btnAutoExplore.classList.toggle('running', exploring);

  // Action-bar status line
  const now = performance.now();
  if (mapStats.dataset.flashUntil && now < Number(mapStats.dataset.flashUntil)) {
    mapStats.textContent = mapStats.dataset.flash;
  } else if (vslamMetrics.loopClosureActive && vslamMetrics.lastLoopClosure) {
    mapStats.textContent = `loop closed · corrected ${vslamMetrics.lastLoopClosure.corrCm.toFixed(1)} cm`;
  } else {
    const perf = remoteBrain() ? vslam.remoteStats?.perf : null;
    mapStats.textContent = perf?.slamMeanMs !== undefined
      ? `SLAM on truck ${perf.slamMeanMs} ms · ${perf.tickHz} Hz · camera ${perf.frameHz} fps · map ${perf.mapKB} kB`
      : `${vslam.heightRange ? `height ${Math.round(vslam.heightRange.lo * 100)}–${Math.round(vslam.heightRange.hi * 100)} cm` : ''}`;
  }
}

// --- Main loop ---
// One bad frame (e.g. a renderer meeting data it does not expect) must not freeze the cockpit:
// log it and keep looping, so the camera, controls and E-STOP stay live.
let frameErrorsLogged = 0;
/** The truck's top (sky-facing) camera, whole picture fitted into the vehicle camera view, labelled. */
function drawTopCamera(ctx, W, H, video) {
  ctx.fillStyle = '#020617';
  ctx.fillRect(0, 0, W, H);
  const s = Math.min(W / video.videoWidth, H / video.videoHeight);
  const w = video.videoWidth * s;
  const h = video.videoHeight * s;
  ctx.drawImage(video, (W - w) / 2, (H - h) / 2, w, h);
  const label = 'Top camera · above the truck (driving camera paused)';
  ctx.font = `600 ${Math.max(11, Math.round(H * 0.03))}px Inter, sans-serif`;
  const tw = ctx.measureText(label).width;
  const pad = Math.max(6, H * 0.012);
  const bh = Math.max(20, H * 0.05);
  ctx.fillStyle = 'rgba(2, 6, 23, 0.72)';
  ctx.fillRect(pad, H - bh - pad, tw + pad * 2, bh);
  ctx.fillStyle = '#e2e8f0';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  ctx.fillText(label, pad * 2, H - pad - bh / 2);
  ctx.textBaseline = 'alphabetic';
}

/**
 * When the frame on screen was taken (performance.now clock), from the browser's per-frame
 * metadata: the WebRTC capture time when it has one, else its arrival minus the one-way delay.
 * Wi-Fi delivers frames unevenly, so assuming every frame is equally old made the turn
 * reprojection jump each time a late frame landed.
 */
function watchVideoFrames() {
  if (state.videoFrameWatch || !liveVideo.requestVideoFrameCallback) return;
  state.videoFrameWatch = true;
  const onFrame = (now, meta) => {
    const oneWay = aids.lagMs('live') ?? 0;
    let t = Number.isFinite(meta.captureTime) ? meta.captureTime : null;
    if (t === null || t > now || now - t > 2000) t = (Number.isFinite(meta.receiveTime) ? meta.receiveTime : now) - oneWay;
    state.videoFrameT = t; state.videoFrameId = meta.presentedFrames;
    liveVideo.requestVideoFrameCallback(onFrame);
  };
  liveVideo.requestVideoFrameCallback(onFrame);
}

/** Draws `fn` shifted sideways by `dx` px (turn reprojection), darkening the uncovered strip. */
function drawShifted(ctx, W, H, dx, fn) {
  ctx.save();
  if (dx) ctx.translate(dx, 0);
  fn();
  ctx.restore();
  if (dx) {
    ctx.fillStyle = '#020617';
    if (dx > 0) ctx.fillRect(0, 0, dx, H); else ctx.fillRect(W + dx, 0, -dx, H);
  }
}

const hudLag = $('hud-lag');
function updateLagChip(nowMs) {
  if (!hudLag || nowMs - (state.lagChipMs || 0) < 250) return;
  state.lagChipMs = nowMs;
  let text = '';
  if (state.mode === 'sim') {
    if (aids.settings.simLagMs > 0) text = `lag ${aids.settings.simLagMs} ms (simulated)`;
  } else if (aids.clock.rttMs !== null && aids.clock.ready) {
    const stale = state.phoneStatus?.clients?.staleControl || 0;
    const pacing = state.phoneStatus?.ble?.pacingMs;
    text = `link ${Math.round(aids.clock.rttMs)} ms` + (Number.isFinite(pacing) ? ` · pacing ${pacing} ms` : '') + (stale ? ` · ${stale} late dropped` : '');
  } else if (state.wsConnected) text = 'link —';
  // How far the prediction lands from where the truck really was (and an unpredicted picture)
  const sc = aids.settings.predict ? aids.score.summary() : null;
  if (text && sc) text += ` · prediction ${sc.errCm} cm off (${sc.baseCm} without)`;
  hudLag.title = sc ? `Lag prediction, last 10 s of driving (${sc.n} checks): the predicted position was on average ${sc.errCm} cm and ${sc.headDeg}° from where the truck really was when your input reached it; the delayed picture without prediction was ${sc.baseCm} cm and ${sc.headBaseDeg}° off.` : '';
  hudLag.textContent = text;
  hudLag.hidden = !text;
  hudLag.classList.toggle('warn', state.mode === 'live' && aids.clock.rttMs > 300);
}

function syncAutoSwitches(auto) {
  for (const [id, key] of AUTO_SWITCHES) {
    if (typeof auto[key] !== 'boolean') continue;
    vslam.driveConfig[key] = auto[key];
    const el = $(id);
    if (el) el.checked = auto[key];
  }
}

let setAssisted = () => {};
// Driving menu: assisted manual, prediction, glow, simulated lag
{
  const bind = (id, key) => {
    const el = $(id);
    if (!el) return;
    el.checked = Boolean(aids.settings[key]);
    el.addEventListener('change', () => { aids.settings[key] = el.checked; aids.save(); if (key === 'predict' && !el.checked) vslam.ghost = null; });
  };
  bind('chk-assist', 'assist');
  bind('chk-hold-speed', 'holdSpeed');
  // Assisted / Unassisted on the toolbar (and the gamepad's □), kept in step with the menu's box
  const chkAssist = $('chk-assist'), btnAssistOn = $('btn-assist-on'), btnAssistOff = $('btn-assist-off');
  const showAssist = () => {
    const on = Boolean(aids.settings.assist);
    btnAssistOn.classList.toggle('active', on); btnAssistOn.setAttribute('aria-pressed', String(on));
    btnAssistOff.classList.toggle('active', !on); btnAssistOff.setAttribute('aria-pressed', String(!on));
  };
  setAssisted = (on) => {
    aids.settings.assist = Boolean(on); aids.save();
    if (chkAssist) chkAssist.checked = Boolean(on);
    showAssist();
  };
  chkAssist?.addEventListener('change', showAssist);
  btnAssistOn.addEventListener('click', () => setAssisted(true));
  btnAssistOff.addEventListener('click', () => setAssisted(false));
  showAssist();
  // The Capture menu is for development (dataset capture): shown with ?capture in the URL
  if (new URLSearchParams(location.search).has('capture')) $('capture-menu').hidden = false;
  const resp = $('sel-throttle-response');
  if (resp) {
    resp.value = aids.settings.throttleResponse || 'even';
    resp.addEventListener('change', () => { aids.settings.throttleResponse = resp.value; aids.save(); });
  }
  bind('chk-predict', 'predict');
  bind('chk-glow', 'glow');
  // Autonomy switches belong to whatever drives: the truck's brain when it does, else this cockpit
  for (const [id, key] of AUTO_SWITCHES) {
    const el = $(id);
    if (!el) continue;
    el.checked = vslam.driveConfig[key] !== false;
    el.addEventListener('change', () => {
      vslam.driveConfig[key] = el.checked;
      state.autoSetMs = performance.now();
      if (remoteBrain()) sendBrain({ cmd: 'config', [key]: el.checked });
    });
  }
  // Simulator → server mapper (map-feed.js): on unless switched off here, remembered per browser
  const feedChk = $('chk-map-feed');
  if (feedChk) {
    try { mapFeed.enabled = localStorage.getItem('carpresence.mapFeed.v1') !== '0'; } catch { /* default on */ }
    feedChk.checked = mapFeed.enabled;
    feedChk.addEventListener('change', () => {
      mapFeed.enabled = feedChk.checked;
      mapFeed.setActive(state.mode === 'sim');
      try { localStorage.setItem('carpresence.mapFeed.v1', feedChk.checked ? '1' : '0'); } catch { /* storage off */ }
    });
  }
  const lagSel = $('sel-sim-lag');
  if (lagSel) {
    lagSel.value = String(aids.settings.simLagMs);
    lagSel.addEventListener('change', () => { aids.settings.simLagMs = parseInt(lagSel.value, 10) || 0; aids.save(); });
  }
  const curveInfo = $('speed-curve-info');
  setInterval(() => {
    if (!curveInfo) return;
    const fresh = aids.brainFresh(performance.now());
    const sc = fresh ? aids.brain.speedCurve : null;
    const mm = fresh ? aids.brain.motion : null;
    const cm = (m) => (m ? `${Math.round(m * 100)} cm` : '—');
    curveInfo.textContent = !sc
      ? 'Driving model: learned by the brain on the truck while you drive (live mode).'
      : (sc.samples
        ? `Speed: ${sc.fwdBins} fwd / ${sc.revBins} rev bins learned · moves from ±${sc.fwdBreakawayUs}/${sc.revBreakawayUs} µs · top ${sc.fwdTopMs} m/s`
        : 'Speed: not learned yet.')
        + (mm
          ? (mm.samples
            ? ` · Turning: ${mm.bins} of ${mm.binsTotal} steering bins · full lock ${cm(mm.leftRadiusM)} left / ${cm(mm.rightRadiusM)} right radius`
              + (mm.centreDriftDir ? ` · drifts ${mm.centreDriftDir} at centre (${cm(mm.centreDriftRadiusM)})` : '')
            : ' · Turning: not learned yet.')
            + ` · Response: speed up ${mm.tauUpMs} ms${mm.steps.up < 3 ? ' (default)' : ''}, slow down ${mm.tauDownMs} ms${mm.steps.down < 3 ? ' (default)' : ''}, steering ${mm.steerTauMs} ms${mm.steps.steer < 3 ? ' (default)' : ''}`
          : '')
        + ' · Learns while you drive where the lidar sees walls.';
  }, 1000);
}

function runFrameStep(nowMs) {
  try { frameStep(nowMs); }
  catch (err) { if(frameErrorsLogged++<5)console.error('frame error',err); }
}
function frameLoop(nowMs) {
  if(!vrView?.presenting)runFrameStep(nowMs);
  requestAnimationFrame(frameLoop);
}


/** The cockpit's map canvas: the map, the splat, the camera picture and the truck in depth order. */
function drawCockpitMap(nowMs) {
  const mapRect = mapCanvas.getBoundingClientRect();
  const dispW = Math.max(200, Math.round(mapRect.width));
  const dispH = Math.max(200, Math.round(mapRect.height));
  if (mapCanvas.width !== dispW || mapCanvas.height !== dispH) {
    mapCanvas.width = dispW;
    mapCanvas.height = dispH;
  }
  // 3D: the truck is drawn after what's behind it of the camera picture and the splat, and before
  // what's in front of it (truck-occlusion.js), not under both whatever the angle. The splat's far
  // part goes before the camera picture: the live picture covers the scan behind it (drawn over
  // it, the Gaussians made the picture look see-through)
  vslam.renderTopDownMap(mapCtx, mapCanvas.width, mapCanvas.height, { layers: state.mapLayers, deferTruck: true });
  splatLayer.draw(mapCtx, mapCanvas.width, mapCanvas.height, 'far');
  let projectionFront = null;
  // The camera picture laid into the 3D map (floor ahead + 3 m dome), at the pose it was taken
  if (state.mapLayers.camProject !== 'off' && vslam.mapView.is3D && camNav?.frame) {
    // The optional floating camera picture is a reference, never map geometry.
    const cam3 = vslam._get3DCameraParams(mapCanvas.width, mapCanvas.height);
    try {
      let frame = camNav.frame;
      const tofVisible = state.mode === 'live' ? liveTof8Fresh(nowMs) : state.showTofOverlay && vslam.sensorConfig.frontTof8x8;
      if (tofVisible && vslam.projectedTofZones.length) {
        // Composite only the display reference; the camera used for painting stays raw.
        if (projectedCameraCanvas.width !== frame.sw || projectedCameraCanvas.height !== frame.sh) {
          projectedCameraCanvas.width = frame.sw; projectedCameraCanvas.height = frame.sh;
        }
        projectedCameraCtx.clearRect(0,0,frame.sw,frame.sh);
        projectedCameraCtx.drawImage(frame.src,0,0,frame.sw,frame.sh);
        drawToF8x8Overlay(projectedCameraCtx,0,0,frame.sw,frame.sh);
        frame = {...frame,src:projectedCameraCanvas};
      }
      const eye = [cam3.cx + cam3.sinY * cam3.cosP * cam3.dist, cam3.cy - cam3.cosY * cam3.cosP * cam3.dist, cam3.cz + cam3.sinP * cam3.dist];
      projectionFront = drawMapProjection(mapCtx, (x, y, z) => vslam._project3D(x, y, z, cam3), { ...frame, pose: { ...camNav.pose, z: vslam.pose.z || 0 }, attitude: camNav.attitude },
        { floor: false, maxM: state.mapLayers.camProjectM, truck: cam3.truckBoxes ? { eye, boxes: cam3.truckBoxes } : null });
    } catch (err) { console.warn('camera projection', err); }
  }
  vslam.drawDeferredTruck(mapCtx);
  splatLayer.draw(mapCtx, mapCanvas.width, mapCanvas.height, 'near');
  if (typeof projectionFront === 'function') { try { projectionFront(); } catch (err) { console.warn('camera projection', err); } }
  drawPeople(mapCtx, mapCanvas.width, mapCanvas.height, remoteBrain() ? state.brainPeople : peopleTracker.people.map((p) => [p.x, p.y]));
  drawFollow(mapCtx, mapCanvas.width, mapCanvas.height, followNow());
}

function frameStep(nowMs) {
  if(vrLink && state.mode==='live')vrLink.state=state.wsConnected?'open':'down';
  const dt = clamp((nowMs - state.lastFrameMs) / 1000, 0.005, 0.05);
  state.lastFrameMs = nowMs;

  // 1. Input
  const xr=vrActive&&vrView?.presenting;
  // The keyboard's steering self-centres faster the faster the truck goes (gamepad.js)
  const vTop = maxSpeed(state.crawlMode, vslam.vehicle);
  const input=gamepad.poll({gamepads:!xr,dt,speedFrac:vTop>0?Math.abs(vslam.pose.v||0)/vTop:0});
  // Throttle response (Driving menu): what the travel maps to. The raw travel stays in
  // input.throttleTravel for the speed request the hold-speed mode asks for.
  // The on-screen stick with the map locked (compass on Map): it points the way to go on the map
  if (input.source === 'JOYSTICK' && vslam.mapView.orient !== 'car') {
    const m = mapRelativeStick(gamepad.virtual.steering, gamepad.virtual.throttle, vslam.getMapViewYaw(), vslam.pose.theta, state.mapStickGear, vslam.vehicle);
    input.steering = m.steering; input.throttle = m.throttle; state.mapStickGear = m.gear;
  } else state.mapStickGear = null;
  input.throttleTravel = input.throttle;
  input.throttle = aids.shapeThrottle(input.throttle, state.crawlMode);
  if(xr){input.steering=0;input.throttle=0;input.source='VR';input.manualOverride=false;}
  if(xr && performance.now()-vrIntent.t<150){
    input.steering=vrIntent.steering;input.throttle=vrIntent.throttle;
    input.manualOverride=Boolean(input.steering||input.throttle);
  }
  if(vrActive && window.__VR__?.driver.enabled===false){input.steering=0;input.throttle=0;input.manualOverride=false;}
  for (const act of input.actions) {
    if (act === 'toggleCrawl') setCrawlMode(!state.crawlMode);
    if (act === 'estop') toggleEstop();
    if (act === 'resetVslam') btnResetVslam.click();
    if (act === 'toggleCamera') setCameraView(state.cameraView === 'onboard' ? 'chase' : 'onboard');
    // The truck's top camera only streams in a call with the truck
    if (act === 'toggleUpCam') {
      if (truckCall.state === 'connected' && !truckCall.upPending) truckCall.setUpCam(!truckCall.upOn);
      else flashMapMessage(truckCall.upPending ? 'Switching the top camera…' : 'Top camera: start a call with the truck first');
    }
    if (act === 'swapPip' && !vrActive) setCockpitView(state.viewMode === 'map' ? 'split' : 'map');
    if (act === 'toggleMap3D') setMap3D(!vslam.mapView.is3D);
    if (act === 'toggleMapOrient') {
      // Right-stick click: re-centres the chase camera when it is the main view, else map/car lock
      if (state.mode === 'sim' && state.viewMode === 'split' && state.cameraView === 'chase') simWorld.resetChaseCamera();
      else toggleMapOrientation();
    }
    if (act === 'honk') honk();
    if (act === 'toggleAssist') setAssisted(!aids.settings.assist);
    if (act === 'trimLeft') adjustTrim(-5);
    if (act === 'trimRight') adjustTrim(5);
  }

  // Input profile switching (map defaults follow whichever device you're actually using)
  if (input.gamepadActivity) applyInputProfile('gamepad');
  else if (input.keyboardActivity) applyInputProfile('desk');
  else if (state.inputProfile === 'gamepad' && !input.connectedGamepadName) applyInputProfile('desk');

  // Gamepad view camera: right stick orbits, hold R1 / L1 to zoom in / out. With the sim chase
  // camera as the main view it moves that camera around the truck; otherwise the (3D) map.
  const chaseCam = state.mode === 'sim' && state.viewMode === 'split' && state.cameraView === 'chase';
  if (chaseCam) {
    if (input.look.x || input.look.y || input.zoomDir) {
      simWorld.orbitChaseCamera(-input.look.x * 2.2 * dt, input.look.y * 1.3 * dt, Math.exp(-input.zoomDir * 1.4 * dt));
    }
  } else if (vslam.mapView.is3D && (input.look.x || input.look.y)) {
    vslam.orbitMapBy(-input.look.x * 2.2 * dt, input.look.y * 1.3 * dt);
  }
  if (input.zoomDir && !chaseCam) {
    vslam.zoomMap(Math.exp(-input.zoomDir * 1.4 * dt));
  }

  // Human input cancels autonomy immediately
  if (input.manualOverride && (vslam.autonomyActive || follower.active)) {
    follower.stop(vslam);
    if (remoteBrain()) sendBrain({ cmd: 'clearGoal' });
    else vslam.clearGoal();
  }
  const brainDriving = remoteBrain() && vslam.autonomyActive && !input.manualOverride && !state.estop;
  // Autonomy steering: the keys start again from straight when a person takes over
  if (vslam.autonomyActive && !input.manualOverride) gamepad.centreKeyboardSteer();
  aids.tickPing(state.ws, nowMs);
  if (remoteBrain() && captureUi.active()) liveColour.tick(nowMs, vslam);

  // Stick input as the truck receives it (the simulator can add link lag)
  const stick = state.mode === 'sim'
    ? aids.simDelayInput({ steering: input.steering, throttle: input.throttle }, nowMs)
    : { steering: input.steering, throttle: input.throttle };
  // What the operator is asking for right now, as speed + curvature (prediction, assisted manual)
  const opIntent = aids.intent(input.steering, input.throttleTravel ?? input.throttle, state.crawlMode);
  opIntent.throttle = input.throttle;
  // Assisted manual runs where SLAM runs: in the brain on the phone, or here
  const remoteAssist = state.mode === 'live' && aids.settings.assist && remoteBrain() && aids.brainCanDrive(nowMs);
  let assistOut = null;

  let cmdSteering = stick.steering;
  let cmdThrottle = stick.throttle;
  let driveLabel = input.manualOverride ? `Manual · ${input.source}` : 'Idle';

  // 2. Autonomy
  if (brainDriving) {
    // The brain on the truck sends the control frames itself
    const label = MANEUVER_LABELS[vslam.maneuverState];
    driveLabel = `${label ? label[0] : (vslam.autoExplore ? 'Exploring' : 'Driving to goal')} · on truck`;
  } else if (!input.manualOverride && !state.estop && vslam.autonomyActive) {
    vslam.driveConfig.crawl = state.crawlMode;
    const autoCmd = vslam.computeAutonomyCommand(dt);
    if (autoCmd.active) {
      cmdSteering = autoCmd.steering;
      cmdThrottle = autoCmd.throttle;
      const label = MANEUVER_LABELS[autoCmd.maneuverState];
      driveLabel = label ? label[0] : (vslam.autoExplore ? 'Exploring' : 'Driving to goal');
    }
  } else {
    if (remoteAssist) {
      if (input.manualOverride) driveLabel += ' · assisted on truck';
      const hold = aids.brain?.assist?.trailerHold;
      if (hold && input.manualOverride) driveLabel += hold === 'jackknife' ? ' · trailer past the reversing limit: steering is yours, forward straightens it' : ' · trailer angle unknown: steering is yours, slow';
      else if (aids.brain?.assist?.limited && input.manualOverride) driveLabel += ' · held back';
    } else if (aids.settings.assist && !remoteBrain() && !state.estop) {
      assistOut = aids.localAssist(aids.intent(stick.steering, stick.throttle, state.crawlMode), state.crawlMode, dt, nowMs, state.mode === 'sim' ? simTrailer.state : null);
      cmdSteering = assistOut.steering;
      cmdThrottle = assistOut.throttle;
      if (input.manualOverride) driveLabel += assistOut.limited ? ' · assisted · held back' : ' · assisted';
    }
    vslam.lastCmdSteering = cmdSteering;
    vslam.lastCmdThrottle = cmdThrottle;
    if (vslam.collisionDetected) driveLabel = `Collision · ${driveLabel}`;
  }
  if (state.estop) driveLabel = 'E-STOP';
  updateReverseIndicator(nowMs, stick, input.manualOverride, remoteAssist, assistOut, brainDriving);
  // What prediction replays: the operator's intent where the brain on the truck turns it into
  // commands (assisted, autonomy), else what this frame commands, through the truck's ESC and
  // steering response (learned when the brain has)
  // (assisted without hold speed: the stick's throttle goes through as is, so predict that)
  let predIntent = brainDriving || (remoteAssist && opIntent.hold) ? opIntent : aids.commandMotion(cmdSteering, cmdThrottle, state.crawlMode);
  // Assist on the phone: what it will make of the stick (its trailer steering, side push, speed cap)
  if (remoteAssist && !brainDriving && !state.estop) predIntent = aids.remoteAssistMotion(predIntent, stick.steering, stick.throttle, state.crawlMode, nowMs);

  // 3. 8-byte BLE control frame at 50 Hz
  let packetHex = bleHexText.textContent;
  if (nowMs - state.lastPacketSentMs >= 19) {
    state.lastPacketSentMs = nowMs;
    state.seq = (state.seq + 1) & 0xFF;
    const pkt = encodeControlPacket({
      seq: state.seq,
      steering: cmdSteering,
      throttle: cmdThrottle,
      armed: !state.estop,
      crawlMode: state.crawlMode,
      estop: state.estop,
      trim: state.trimUs,
    });
    packetHex = formatPacketHex(pkt);
    if (state.mode === 'sim') {
      // A VR viewer can drive the simulator unless someone steers here
      const remote = simShare.remotePacket(nowMs);
      espEmulator.receivePacket(remote && !input.manualOverride && !state.estop ? remote : pkt, nowMs);
    } else if (state.ws && state.ws.readyState === WebSocket.OPEN && !brainDriving && (!remoteAssist || state.estop)) {
      // Stamped with the phone's clock: the phone drops packets that arrive too late
      state.ws.send(JSON.stringify(aids.stamp({ type: 'control', packet: Array.from(pkt) })));
    }
  }
  // Assisted manual on the truck: send the stick as a speed + turn request instead (E-STOP stays raw)
  if (remoteAssist && !state.estop && !brainDriving && state.ws?.readyState === WebSocket.OPEN && nowMs - (state.lastDriveSentMs || 0) >= 33) {
    state.lastDriveSentMs = nowMs;
    state.ws.send(JSON.stringify(aids.stamp({
      type: 'drive', v: +opIntent.v.toFixed(4), k: +opIntent.k.toFixed(3), steering: +input.steering.toFixed(3), throttle: +opIntent.throttle.toFixed(3), hold: opIntent.hold, crawl: state.crawlMode,
    })));
  }

  let vslamMetrics;
  let espSnap;
  let imuSample;
  let speedMs = 0;
  let pitchDeg = 0;
  let rollDeg = 0;

  // The simulator's learned steering stays with the simulator (live: the brain's, from brain_model)
  if (state.mode !== 'sim' && vslam.vehicle.motion === simMotion) delete vslam.vehicle.motion;
  if (state.mode === 'sim') {
    espSnap = espEmulator.step(dt * 1000, nowMs);
    const simStep = simWorld.step(espSnap.escPwmUs, espSnap.servoPwmUs, dt, { crawlMode: state.crawlMode });
    imuSample = simStep.imu;
    speedMs = simStep.vehicle.v;
    pitchDeg = (simStep.vehicle.pitch * 180) / Math.PI;
    rollDeg = (simStep.vehicle.roll * 180) / Math.PI;

    simWorld.renderOnboardCamera(onboardCtx, onboardCanvas.width, onboardCanvas.height);
    const samples = simSensors.sample(nowMs / 1000, vslam.sensorConfig);
    const { tofZones, d500Partial } = samples;
    const perimRaw = simSensors.perimeter || {};
    vslam.lastImuGyroZ = imuSample.gyro.z;
    const d500Scan = simTrailerStep(samples.d500Scan, perimRaw, nowMs / 1000, dt);
    const perimeterToF = simTrailer.on ? withoutRear(samples.perimeterToF) : samples.perimeterToF;
    if (tofZones) feedTofFloorCal(tofZones.filter((z) => z.hitType !== 'max'));
    // Flag people's legs on each fresh 450-point revolution before mapping it.
    if (d500Scan) {
      if (simWorld.walkers?.length) {
        const pr = peopleTracker.update(d500Scan, vslam.pose, nowMs / 1000, (x, y) => vslam.isSeenFree(x, y));
        vslam.setPeople(pr.people, pr.forget);
      }
    }
    const previousRangeFrame = vslam.rangeFrameId;
    vslamMetrics = vslam.processFrame(
      onboardCanvas,
      imuSample,
      { v: simStep.vehicle.v, omega: simStep.vehicle.omega },
      dt,
      { ...simStep.vehicle, tofZones, perimeterToF, d500Scan, d500Partial }
    );
    simSensors.observe(nowMs / 1000, imuSample.gyro.z, vslam.pose.v);
    if (vslam.vehicle.motion !== simMotion) { vslam.vehicle.motion = simMotion; vslam.vehicle.steerTauS = simMotion.taus().steer; }
    if (simMotion.update(vslam._clockS, espSnap.servoPwmUs, espSnap.escPwmUs, imuSample.gyro.z, vslam.drainScanFixes())) vslam.vehicle.steerTauS = simMotion.taus().steer;
    if (captureUi.active()) capture.update(onboardCanvas, vslam, { t: nowMs / 1000, scanFresh: vslam.rangeFrameId !== previousRangeFrame });
    // As on the phone, follow mode receives the same fresh scan; no synthetic extra scan.
    if (follower.active) follower.step(vslam, d500Scan, nowMs / 1000);
    // The truck's own side/rear ToFs (fitted on the real truck whatever the SLAM sensor set):
    // the firmware twin's reflex stops and the proximity glow / assisted driving use them
    const perim = simSensors.perimeter || {};
    const mm = (r) => (r && r.hit ? Math.round(r.distM * 1000) : 4000);
    espEmulator.tofMm = { left: mm(perim.left), right: mm(perim.right), rear: mm(perim.rear) };
    simShare.tick(nowMs, { vslam, camera: onboardCanvas,follow:follower.showing?follower.summary():null });
    // The simulated truck's raw sensors for the server mapper (map-feed.js), like a phone sends them
    mapFeed.setActive(true); // simulator running (setMode switches it off for live)
    // Stamped on the simulation's own clock: physics steps at most 0.05 s a frame, so on a slow
    // frame rate (a busy or headless browser) wall time runs ahead of the truck and the IMU and
    // the lidar would disagree about how fast it moves. At normal frame rates the two are equal.
    mapFeed.simT = (mapFeed.simT ?? nowMs / 1000) + dt;
    if (simSensors.rawD500) { mapFeed.lidar(simSensors.rawD500.turn, mapFeed.simT); simSensors.rawD500 = null; }
    mapFeed.imu(mapFeed.simT, imuSample);
    mapFeed.flush(nowMs);
    if(vrActive&&vrLink){
      const data={sim:true,pose:{...vslam.pose},attitude:{...vslam.attitude},
        cameraCalibration:simCameraCal(simWorld.cameraModel),autoExplore:vslam.autoExplore,autonomyActive:vslam.autonomyActive,
        navigationResult:vslam.navigationResult,follow:followNow(),tof:espEmulator.tofMm};
      vrLink.pushState(data,nowMs);vrLink.tofAt=nowMs;
      if(nowMs-vrLink.last.frame>65)vrLink.pushSharedFrame(onboardCanvas,nowMs,null,{...data.pose,...data.attitude});
      vrLink.mapSeq++;vrLink.counts.maps++;vrLink.last.map=nowMs;
    }
    aids.obstacles.setToF(tofFromSim(simTrailer.on ? withoutRear(perim) : perim), vslam.pose, nowMs);
    if (d500Scan) aids.obstacles.setLidar(d500Scan, vslam.pose, nowMs);
    if (espSnap.reflex && input.manualOverride) driveLabel = `Reflex stop (${espSnap.reflex}) · ${driveLabel}`;

    const W = cameraCanvas.width;
    const H = cameraCanvas.height;
    cameraCtx.clearRect(0, 0, W, H);
    // What the operator sees, simulated link lag included, and the prediction through it
    const seen = aids.simDelayFrame(onboardCanvas, vslam.pose, nowMs);
    aids.predict(seen.pose, seen.ageMs, aids.settings.simLagMs / 2, predIntent, nowMs);
    if (state.cameraView === 'onboard') {
      const simShift = aids.pictureShift(W);
      drawShifted(cameraCtx, W, H, simShift, () => {
        cameraCtx.drawImage(seen.canvas, 0, 0, W, H);
        cameraNavOverlay(cameraCtx, W, H, seen.pose, simShift, seen.canvas);
        if (state.showTofOverlay && vslam.sensorConfig.frontTof8x8) drawToF8x8Overlay(cameraCtx, 0, 0, W, H);
        if (state.showKltOverlay && vslam.sensorConfig.nx1Camera && !seen.ageMs) {
          drawKltOverlay(cameraCtx, 0, 0, W, H, simStep.vehicle.pitch, simStep.vehicle.roll);
        }
      });
      aids.drawPath(cameraCtx, W, H, assistOut?.free);
    } else {
      simWorld.renderChaseCamera(cameraCtx, W, H, { plannedPath: vslam.plannedPath, goal: vslam.goal });
    }
  } else {
    const W = cameraCanvas.width;
    const H = cameraCanvas.height;
    cameraCtx.fillStyle = '#020617';
    cameraCtx.fillRect(0, 0, W, H);

    let frameSource = null;
    if (liveVideo.readyState >= 2 && liveVideo.videoWidth > 0) frameSource = liveVideo;
    else if (state.liveImgFallback) frameSource = state.liveImgFallback;

    // Prediction: the pose shown is `age` old (brain_state carries the phone's time) and input
    // reaches the truck half a round trip from now
    const oneWay = aids.lagMs('live') ?? 0;
    const age = (remoteBrain() ? aids.clock.ageOf(aids.brain?.t) : null) ?? oneWay;
    // Where the brain reports what it really sent (assisted, autonomy), that is what's in flight
    aids.predict(vslam.pose, age, aids.uplinkMs(state.phoneStatus) ?? oneWay, predIntent, nowMs,
      remoteBrain() ? aids.brainActual(nowMs, state.phoneStatus, state.crawlMode) : null);
    // The truck's top camera (switched on in a call) takes over the vehicle camera view; the
    // driving camera is paused meanwhile, so its overlays (path, reprojection) don't apply
    const upView = truckCall.upOn ? $('call-up-view') : null;
    const topCam = Boolean(upView && upView.readyState >= 2 && upView.videoWidth > 0);
    const frameT = frameSource === liveVideo && Number.isFinite(state.videoFrameT) && nowMs - state.videoFrameT < 2000 ? state.videoFrameT : null;
    if(vrActive && vrLink && frameSource===liveVideo && !topCam && nowMs-vrLink.last.frame>65)
      vrLink.pushSharedFrame(liveVideo,frameT??nowMs);
    const shift = frameSource && !topCam ? aids.pictureShift(W, frameT) : 0;
    if (remoteBrain()) {
      if (frameSource && !topCam) drawShifted(cameraCtx, W, H, shift, () => {
        cameraCtx.drawImage(frameSource, 0, 0, W, H);
        cameraNavOverlay(cameraCtx, W, H, vslam.pose, shift, frameSource);
        if (state.showKltOverlay) drawKltOverlay(cameraCtx, 0, 0, W, H, 0, 0);
        if (liveTof8Fresh(nowMs)) drawToF8x8Overlay(cameraCtx, 0, 0, W, H);
      });
      const rs = vslam.remoteStats || {};
      vslamMetrics = {
        pose: vslam.pose,
        trackedCount: vslam.features.length,
        inlierFlowCount: 0,
        keyframeCount: rs.keyframeCount || 0,
        loopClosureCount: rs.loopClosureCount || 0,
        posRmseM: 0,
        headingErrDeg: 0,
        compassHeadingDeg: null,
      };
    } else if (frameSource && !topCam) {
      drawShifted(cameraCtx, W, H, shift, () => { cameraCtx.drawImage(frameSource, 0, 0, W, H); cameraNavOverlay(cameraCtx, W, H, vslam.pose, shift, frameSource); if (liveTof8Fresh(nowMs)) drawToF8x8Overlay(cameraCtx, 0, 0, W, H); });
      const liveSensors = state.liveLidarFresh ? { d500Scan: state.liveLidarScan } : null;
      state.liveLidarFresh = false;
      vslamMetrics = vslam.processFrame(
        frameSource,
        state.liveImu,
        { v: vslam.pose.v, omega: state.liveImu.gyro.z },
        dt,
        liveSensors,
        {
          id: frameSource === liveVideo ? `video:${state.videoFrameId ?? liveVideo.currentTime}` : `jpeg:${state.liveFrameId}`,
          clock: 'arrival',
          timeMs: frameSource === liveVideo ? (state.videoFrameT ?? nowMs) : (state.liveFrameMs ?? nowMs),
          ageMs: nowMs - (frameSource === liveVideo ? (state.videoFrameT ?? nowMs) : (state.liveFrameMs ?? nowMs)),
        }
      );
      if (captureUi.active()) capture.update(frameSource, vslam, { t: nowMs / 1000, scanFresh: Boolean(liveSensors), frameId: frameSource === liveVideo ? state.videoFrameId : state.liveFrameId, frameAgeMs: nowMs - (frameSource === liveVideo ? state.videoFrameT : state.liveFrameMs || 0) });
      if (state.showKltOverlay) drawKltOverlay(cameraCtx, 0, 0, W, H, 0, 0);
    } else if (!topCam) {
      cameraCtx.fillStyle = '#94a3b8';
      cameraCtx.font = '600 15px Inter, sans-serif';
      cameraCtx.textAlign = 'center';
      cameraCtx.fillText(
        state.wsConnected ? 'Waiting for the phone app\'s camera stream…' : 'Connecting to the WebSocket relay…',
        W * 0.5,
        H * 0.5
      );
      vslamMetrics = {
        pose: vslam.pose,
        trackedCount: 0,
        inlierFlowCount: 0,
        keyframeCount: vslam.keyframes.length,
        loopClosureCount: vslam.loopClosures.length,
        posRmseM: 0,
        headingErrDeg: 0,
      };
    }

    if (topCam) drawTopCamera(cameraCtx, W, H, upView);
    else if (frameSource) aids.drawPath(cameraCtx, W, H, remoteAssist ? aids.brain?.assist?.free : assistOut?.free);
    imuSample = state.liveImu;
    speedMs = vslam.pose.v;
    pitchDeg = (vslam.attitude.pitch * 180) / Math.PI;
    rollDeg = (vslam.attitude.roll * 180) / Math.PI;
    espSnap = state.liveTelemetry || {
      state: state.wsConnected ? 'LINKED' : 'OFFLINE',
      armRemainingMs: 0,
      escPwmUs: PWM_NEUTRAL_US,
      servoPwmUs: PWM_NEUTRAL_US,
      rxHz: 0,
      droppedPackets: 0,
      crcErrors: 0,
    };
  }

  // Proximity glow on the camera view (sides, front bumper, rear corners). With the trailer
  // hitched the rear sensor (and anything right behind) is the trailer: no rear warning at all
  const hitched = Boolean(vslam.trailerView) || (state.mode === 'sim' && simTrailer.on);
  let clearNow = aids.clearances(nowMs);
  if (hitched && clearNow) clearNow = { ...clearNow, rear: Infinity };
  aids.drawGlow(cameraCtx, cameraCanvas.width, cameraCanvas.height, clearNow, cmdSteering, speedMs, dt);
  // The truck model on the map shows each ToF's warning and reading
  const tofObs = aids.obstacles.tof;
  let tofNow = nowMs - tofObs.ms < 600 ? tofObs.raw : null;
  if (hitched && tofNow) tofNow = { ...tofNow, rear: null };
  vslam.proximity = { clear: clearNow, tof: tofNow, hideRear: hitched };
  updateLagChip(nowMs);
  document.body.classList.toggle('has-gamepad', gamepad.gamepadIndex !== null && gamepad.gamepadIndex !== undefined);

  // 4. Map (backing store matches CSS size so pixels are square). Not while a headset shows VR:
  // the page is hidden then, and its 3D map's own copy of the splat (another full set of Gaussians
  // and their sorting) would cost the headset's frames. The splat's placement still follows the map.
  splatLayer.tick(nowMs);
  if (!xr) drawCockpitMap(nowMs);
  // Compass needle: north on screen is rotated clockwise by the current view yaw
  compassNeedle.style.transform = `rotate(${vslam.getMapViewYaw()}rad)`;
  syncFollowButton(followNow());

  // 5. Status
  const espState = espSnap.state || 'ARMING';
  espStatusPill.classList.remove('arming', 'ready', 'failsafe', 'connected');
  if (espState === 'READY' || espState === 'LINKED') {
    espStatusPill.classList.add('ready');
    espStatusText.textContent = espState === 'READY' ? 'ESC ready' : 'Link up';
    btnSkipArm.hidden = true;
  } else if (espState === 'ARMING') {
    espStatusPill.classList.add('arming');
    espStatusText.textContent = `ESC arming ${((espSnap.armRemainingMs || 0) / 1000).toFixed(1)} s`;
    btnSkipArm.hidden = state.mode !== 'sim';
  } else {
    espStatusPill.classList.add('failsafe');
    espStatusText.textContent = espState === 'OFFLINE' ? 'Offline' : `ESC ${espState.toLowerCase()}`;
    btnSkipArm.hidden = true;
  }

  if (input.connectedGamepadName) {
    gamepadStatusPill.classList.add('connected');
    gamepadStatusText.textContent = input.connectedGamepadName.slice(0, 22);
  } else {
    gamepadStatusPill.classList.remove('connected');
    gamepadStatusText.textContent = 'Keyboard';
  }

  hudDriveMode.textContent = driveLabel;
  hudSpeed.textContent = `${speedMs.toFixed(2)} m/s`;
  hudTilt.textContent = `pitch ${pitchDeg.toFixed(1)}° · roll ${rollDeg.toFixed(1)}°`;
  if (!remoteBrain() && !(state.mode === 'sim' && simTrailer.on)) { hudTrailer.hidden = true; vslam.trailerView = null; }

  updatePwmBar(escPwmFill, escPwmText, espSnap.escPwmUs, ESC_MIN_US, ESC_MAX_US);
  updatePwmBar(servoPwmFill, servoPwmText, espSnap.servoPwmUs, STEER_MIN_US, STEER_MAX_US);
  bleHexText.textContent = packetHex;
  bleRateText.textContent = `${espSnap.rxHz || 0} Hz`;
  bleDroppedText.textContent = `Dropped ${espSnap.droppedPackets || 0} · CRC errors ${espSnap.crcErrors || 0}`;

  updateSidebar(vslamMetrics, imuSample);
}

// Initialise
vslam.reset({ x: simWorld.vehicle.x, y: simWorld.vehicle.y, theta: simWorld.vehicle.theta });
syncSensorUI();
// Default layout: expanded 3D map that follows the truck. Orientation comes from the input
// profile (gamepad already connected → car heading-up; otherwise north/map-locked).
setCockpitView('map');
setMap3D(true);
vslam.setMapViewMode('follow');
{
  const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
  applyInputProfile(pads.some((p) => p && p.connected) ? 'gamepad' : 'desk', { force: true });
}
syncMapCamButtons();
syncCompass();
// Optional deep links: ?view=map  ?map=3d  ?orient=car  ?mobile=1|0
{
  const q = new URLSearchParams(location.search);
  // Phones (touch, small screen) get the mobile layout; ?mobile=1 / 0 forces it
  const phone = q.has('mobile') ? q.get('mobile') === '1'
    : window.matchMedia?.('(pointer: coarse)').matches && Math.min(screen.width, screen.height) < 820;
  if (phone) {
    document.body.classList.add('mobile');
    setCockpitView(q.get('mview') === 'split' ? 'split' : 'map');
    // The bars live in a drawer (the ▾ arrow); E-STOP floats on its own, always reachable
    btnEstop.classList.add('estop-float');
    document.body.appendChild(btnEstop);
    const mbar = $('btn-mbar');
    mbar.addEventListener('click', () => {
      const open = document.body.classList.toggle('mbar-open');
      mbar.textContent = open ? '▴' : '▾';
      mbar.setAttribute('aria-expanded', String(open));
      mbar.setAttribute('aria-label', open ? 'Hide the controls' : 'Show the controls');
      if (!open) document.querySelectorAll('details.menu[open]').forEach((m) => { m.open = false; });
      bars();
    });
    // The second panel sits under the first (its height changes with the wrapping)
    const bars = () => {
      const t = document.querySelector('.topbar');
      document.documentElement.style.setProperty('--m-bar1', `${Math.round(t.offsetTop + t.offsetHeight + 8)}px`);
    };
    bars();
    window.addEventListener('resize', bars);
    window.addEventListener('orientationchange', () => setTimeout(bars, 300));
    // Where the browser allows it (Android, iPad), the first touch also hides its own bars.
    // iPhone Safari doesn't: there, Share → Add to Home Screen opens it without them.
    const goFull = () => {
      const el = document.documentElement;
      (el.requestFullscreen || el.webkitRequestFullscreen)?.call(el)?.catch?.(() => {});
    };
    window.addEventListener('pointerdown', goFull, { once: true });
  }
  if (q.get('view') === 'map') setCockpitView('map');
  if (q.get('view') === 'camera' || q.get('view') === 'split' || q.get('mview') === 'split') setCockpitView('split');
  if (q.get('map') === '3d') setMap3D(true);
  if (q.get('map') === '2d') setMap3D(false);
  if (q.get('orient') === 'car') { vslam.setMapOrientation('car'); syncCompass(); syncMapCamButtons(); }
}
syncTofCalibrationFromSliders();
// Served by the truck's phone app (its /api/status reports the BLE link): start in live mode.
// Through the internet relay, /api/status has `ble` only while the phone is online: follow it,
// so the same link shows the simulator whenever the truck is offline. Picking a mode by hand stops this.
let autoMode = new URLSearchParams(location.search).get('mode') !== 'sim';
btnModeSim.addEventListener('click', () => { autoMode = false; });
btnModeLive.addEventListener('click', () => { autoMode = false; });
function followTruck(s) {
  if (!autoMode || !s) return;
  const online = !!s.ble && s.relay?.phoneOnline !== false;
  if (online && state.mode !== 'live') setMode('live');
  else if (!online && s.relay && state.mode === 'live' && !(truckCall.active && (truckCall.micOn || truckCall.camOn))) setMode('sim'); // the automatic (muted) call doesn't hold live mode
}
function pollStatus() {
  fetch('/api/status').then((r) => (r.ok ? r.json() : null)).then((s) => {
    setTruckAspect(s?.screen);
    followTruck(s);
    if (s?.relay) setTimeout(pollStatus, 4000);
  }).catch(() => {});
}
pollStatus();
requestAnimationFrame(frameLoop);

if(new URLSearchParams(location.search).get('view')==='vr')openVrView();
