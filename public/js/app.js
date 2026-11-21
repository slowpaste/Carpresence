/**
 * Operator cockpit: input (gamepad / keyboard / virtual stick / click-to-drive), binary BLE
 * protocol, ESP32-C6 emulator, synthetic SCX30 world, live phone bridge and the SLAM map.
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
import { ICON, setIconButton } from './icons.js';
import { MonocularIMUVSLAM, VSLAM_IMG_W, VSLAM_IMG_H } from './vslam.js';
import { GamepadController } from './gamepad.js';
import { TruckCall } from './call.js';
import { makeReplica, dropReplica, applyBrainState, applyBrainMap, isBrainMap, lidarToScan } from './brain-link.js';
import { DrivingAids } from './driving-aids.js';
import { tofFromSim, tofFromTelemetry } from './proximity.js';
import { Honker } from './honk.js';

const $ = (id) => document.getElementById(id);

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
const btnPrimaryCamera = $('btn-primary-camera');
const btnPrimaryMap = $('btn-primary-map');
const btnCamOnboard = $('btn-cam-onboard');
const btnCamChase = $('btn-cam-chase');
const layersMenu = $('layers-menu');
const chkKlt = $('chk-klt');
const chkTofOverlay = $('chk-tof-overlay');
const chkScan = $('chk-scan');
const chkTrajectory = $('chk-trajectory');
const chkLoops = $('chk-loops');
const chkKeyframes = $('chk-keyframes');

// Stage
const viewCameraBox = $('view-camera-box');
const viewMapBox = $('view-map-box');
const btnPipBadgeCam = $('btn-pip-badge-cam');
const btnPipBadgeMap = $('btn-pip-badge-map');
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
const btnMapAutofit = $('btn-map-autofit');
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
const valPose = $('val-pose');
const subPose = $('sub-pose');
const lblLoc = $('lbl-loc');
const valLoc = $('val-loc');
const subLoc = $('sub-loc');
const valMap = $('val-map');
const subMap = $('sub-map');
const valAutonomy = $('val-autonomy');
const subAutonomy = $('sub-autonomy');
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
const sliderTofOffset = $('slider-tof-offset');
const sliderTofFov = $('slider-tof-fov');
const valCalibYaw = $('val-calib-yaw');
const valCalibPitch = $('val-calib-pitch');
const valCalibOffset = $('val-calib-offset');
const valCalibFov = $('val-calib-fov');
const btnResetCalib = $('btn-reset-calib');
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
// The rigid-body MuJoCo truck takes over once its WASM has loaded (kinematic model until then)
simWorld.initPhysics().then((ok) => console.info(ok ? 'Sim physics: MuJoCo rigid-body truck' : 'Sim physics: kinematic fallback'));
const vslam = new MonocularIMUVSLAM();
const espEmulator = new ESP32C6Emulator({ bootArmDelayMs: 1500 });
const gamepad = new GamepadController();
const aids = new DrivingAids(vslam);

const state = {
  mode: 'sim',           // 'sim' | 'live'
  primaryView: 'camera', // 'camera' | 'map'
  cameraView: 'onboard', // 'onboard' | 'chase'
  showKltOverlay: true,
  showTofOverlay: true,
  mapLayers: { scan: true, trajectory: true, loops: true, keyframes: false },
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

window.__SCX30_APP__ = { state, simWorld, vslam, espEmulator, gamepad, aids, applyInputProfile: (...a) => applyInputProfile(...a) };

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
  let phase = 'OK';
  let rolledBackS = null;
  const render = (acked) => {
    const live = state.mode === 'live';
    box.hidden = !live || phase === 'OK';
    if (box.hidden) { course.checked = false; resume.disabled = true; note.textContent = ''; return; }
    const lost = rolledBackS ? ` The last ${rolledBackS.toFixed(1)} s it scanned while falling ${rolledBackS === 1 ? 'was' : 'were'} removed from the map.` : '';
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
  resume.addEventListener('click', () => {
    if (!course.checked || !state.ws || state.ws.readyState !== WebSocket.OPEN) return;
    state.ws.send(JSON.stringify({ type: 'rollover_ack' }));
    resume.disabled = true;
    note.textContent = 'Sending…';
  });
  return {
    fromPhone(s, acked) {
      if (typeof s !== 'string') return;
      if (s !== phase) {
        if (s === 'OK') rolledBackS = null; // resolved: the next fall reports its own
        if (s === 'FALLEN') course.checked = false;
        note.textContent = '';
        phase = s;
      }
      render(Boolean(acked));
    },
    rolledBack(s) { if (Number.isFinite(s) && s > 0) rolledBackS = s; render(false); },
    ackResult(ok) {
      note.textContent = ok ? '' : 'Not yet: it has to stay flat and steady first.';
      if (!ok) resume.disabled = !course.checked;
    },
  };
})();

window.__SCX30_APP__.rolloverUi = rolloverUi;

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
const btnCall = $('btn-call');
const btnCallMic = $('btn-call-mic');
const btnCallCam = $('btn-call-cam');
const btnCallPreview = $('btn-call-preview');
const btnCallUp = $('btn-call-up');
const callStatus = $('call-status');
const truckCall = new TruckCall((msg) => {
  if (!state.ws || state.ws.readyState !== WebSocket.OPEN) return false;
  state.ws.send(JSON.stringify(msg));
  return true;
}, {
  onState: (c) => {
    btnCall.textContent = c.active ? 'Hang up' : 'Call truck';
    btnCall.classList.toggle('in-call', c.state === 'connected');
    // Mic / camera can be set before calling too, so you choose what the room gets from the start
    setIconButton(btnCallMic, c.micOn ? ICON.mic : ICON.micOff, c.micOn ? 'Microphone on (click to mute)' : 'Microphone muted (click to unmute)');
    setIconButton(btnCallCam, c.camOn ? ICON.cam : ICON.camOff, c.camOn ? 'Webcam on the truck screen (click to turn off)' : 'Webcam off (click to turn on)');
    btnCallMic.classList.toggle('off', !c.micOn);
    btnCallCam.classList.toggle('off', !c.camOn);
    btnCallMic.setAttribute('aria-pressed', String(c.micOn));
    btnCallCam.setAttribute('aria-pressed', String(c.camOn));
    callStatus.textContent = c.message;
    $('call-self-wrap').hidden = !((c.active && c.camOn) || c.previewing);
    btnCallPreview.textContent = c.previewing ? 'Close preview' : 'Preview';
    btnCallPreview.disabled = c.active;
    btnCallPreview.classList.toggle('in-call', c.previewing);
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
btnCallUp.addEventListener('click', () => truckCall.setUpCam(!truckCall.upOn));
btnCall.addEventListener('click', () => {
  if (truckCall.active) { truckCall.hangUp('hung up'); return; }
  if (state.mode !== 'live') setMode('live');
  truckCall.start();
});
btnCallMic.addEventListener('click', () => truckCall.setMic(!truckCall.micOn));
btnCallCam.addEventListener('click', () => truckCall.setCam(!truckCall.camOn));
btnCallPreview.addEventListener('click', () => truckCall.togglePreview());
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

function setMode(mode) {
  state.mode = mode;
  document.body.classList.toggle('mode-live', mode === 'live');
  if (mode === 'live') {
    setSeg(btnModeLive, btnModeSim);
    connectLiveRelay();
    vslam.reset({ x: 0, y: 0, theta: 0 });
  } else {
    setSeg(btnModeSim, btnModeLive);
    truckCall.hangUp('', false);
    disconnectLiveRelay();
    dropReplica(vslam);
    aids.applyModel(null, vslam.vehicle); // the simulated truck is the spec one
    rolloverUi.fromPhone('OK');
    resetSimulation();
  }
}

function setCameraView(view) {
  state.cameraView = view;
  if (view === 'onboard') setSeg(btnCamOnboard, btnCamChase);
  else setSeg(btnCamChase, btnCamOnboard);
}

function setPrimaryView(primary) {
  state.primaryView = primary;
  const camIsPrimary = primary === 'camera';
  viewCameraBox.classList.toggle('primary-view', camIsPrimary);
  viewCameraBox.classList.toggle('secondary-pip', !camIsPrimary);
  viewMapBox.classList.toggle('primary-view', !camIsPrimary);
  viewMapBox.classList.toggle('secondary-pip', camIsPrimary);
  if (camIsPrimary) setSeg(btnPrimaryCamera, btnPrimaryMap);
  else setSeg(btnPrimaryMap, btnPrimaryCamera);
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
  simWorld.reset();
  vslam.reset({ x: simWorld.vehicle.x, y: simWorld.vehicle.y, theta: simWorld.vehicle.theta });
  espEmulator.reset(performance.now());
  toggleEstop(false);
}

btnModeSim.addEventListener('click', () => state.mode !== 'sim' && setMode('sim'));
btnModeLive.addEventListener('click', () => state.mode !== 'live' && setMode('live'));
btnSkipArm.addEventListener('click', () => espEmulator.skipArming(performance.now()));
btnSpeedCrawl.addEventListener('click', () => setCrawlMode(true));
btnSpeedFull.addEventListener('click', () => setCrawlMode(false));
btnEstop.addEventListener('click', () => toggleEstop());

btnPrimaryCamera.addEventListener('click', () => setPrimaryView('camera'));
btnPrimaryMap.addEventListener('click', () => setPrimaryView('map'));
btnCamOnboard.addEventListener('click', () => setCameraView('onboard'));
btnCamChase.addEventListener('click', () => setCameraView('chase'));
btnPipBadgeCam.addEventListener('click', (e) => { e.stopPropagation(); setPrimaryView('camera'); });
btnPipBadgeMap.addEventListener('click', (e) => { e.stopPropagation(); setPrimaryView('map'); });

// Layers menu
chkKlt.addEventListener('change', () => { state.showKltOverlay = chkKlt.checked; });
chkTofOverlay.addEventListener('change', () => { state.showTofOverlay = chkTofOverlay.checked; });
for (const [key, el] of [['scan', chkScan], ['trajectory', chkTrajectory], ['loops', chkLoops], ['keyframes', chkKeyframes]]) {
  el.addEventListener('change', () => { state.mapLayers[key] = el.checked; });
}
document.addEventListener('pointerdown', (e) => {
  if (layersMenu.open && !layersMenu.contains(e.target)) layersMenu.open = false;
  const drivingMenu = $('driving-menu');
  if (drivingMenu?.open && !drivingMenu.contains(e.target)) drivingMenu.open = false;
});

// Sensors
const SENSOR_BUDGET = {
  d500Lidar360: { g: 45, ma: 290, tag: 'D500' },
  tof400c3x: { g: 5, ma: 72, tag: '4×ToF' },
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
  vslam.tofCalibration = { yawDeg, pitchDeg, offsetMm, fovDeg };
  valCalibYaw.textContent = `${yawDeg > 0 ? '+' : ''}${yawDeg.toFixed(1)}°`;
  valCalibPitch.textContent = `${pitchDeg > 0 ? '+' : ''}${pitchDeg.toFixed(1)}°`;
  valCalibOffset.textContent = `${offsetMm > 0 ? '+' : ''}${offsetMm} mm`;
  valCalibFov.textContent = `${fovDeg}°`;
}

[sliderTofYaw, sliderTofPitch, sliderTofOffset, sliderTofFov].forEach((el) => {
  el.addEventListener('input', syncTofCalibrationFromSliders);
});
btnResetCalib.addEventListener('click', (e) => {
  e.preventDefault(); // don't toggle the <details>
  sliderTofYaw.value = '0';
  sliderTofPitch.value = '0';
  sliderTofOffset.value = '0';
  sliderTofFov.value = '45';
  syncTofCalibrationFromSliders();
});

btnTrimLeft.addEventListener('click', () => adjustTrim(-5));
btnTrimRight.addEventListener('click', () => adjustTrim(5));

// Action bar
btnAutoExplore.addEventListener('click', () => {
  if (remoteBrain()) {
    if (state.estop && !vslam.autoExplore) toggleEstop(false);
    sendBrain({ cmd: 'explore' });
    return;
  }
  if (vslam.autoExplore) {
    vslam.clearGoal();
    return;
  }
  if (state.estop) toggleEstop(false);
  vslam.startAutoExplore();
});
btnClearGoal.addEventListener('click', () => (remoteBrain() ? sendBrain({ cmd: 'clearGoal' }) : vslam.clearGoal()));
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
  vslam.reset(pose);
});
btnResetWorld.addEventListener('click', resetSimulation);

// --- Map camera controls & interaction ---
function syncMapCamButtons() {
  const mode = vslam.mapView?.mode || 'auto_fit';
  const is3D = Boolean(vslam.mapView?.is3D);
  if (is3D) setSeg(btnMap3D, btnMap2D);
  else setSeg(btnMap2D, btnMap3D);
  if (mode === 'auto_fit') setSeg(btnMapAutofit, btnMapFollow, btnMapFree);
  else if (mode === 'follow') setSeg(btnMapFollow, btnMapAutofit, btnMapFree);
  else setSeg(btnMapFree, btnMapAutofit, btnMapFollow);
  mapHintChip.textContent = is3D
    ? 'Drag: orbit · Shift+drag: pan · Wheel: zoom · Click: drive here'
    : 'Click: drive here · Drag: pan · Wheel: zoom';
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
btnMapAutofit.addEventListener('click', stop(() => vslam.setMapViewMode('auto_fit')));
btnMapFollow.addEventListener('click', stop(() => vslam.setMapViewMode('follow')));
btnMapFree.addEventListener('click', stop(() => vslam.setMapViewMode('manual')));
// Zooming out of Fit keeps tracking the truck (Follow) rather than freezing the camera
btnMapZoomIn.addEventListener('click', stop(() => {
  if (vslam.mapView.mode === 'auto_fit') vslam.setMapViewMode('follow');
  vslam.zoomMap(0.78);
}));
btnMapZoomOut.addEventListener('click', stop(() => {
  if (vslam.mapView.mode === 'auto_fit') vslam.setMapViewMode('follow');
  vslam.zoomMap(1.28);
}));

mapCanvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  applyInputProfile('desk');
  const rect = mapCanvas.getBoundingClientRect();
  const cx = ((e.clientX - rect.left) / rect.width) * mapCanvas.width;
  const cy = ((e.clientY - rect.top) / rect.height) * mapCanvas.height;
  if (vslam.mapView.mode === 'auto_fit') vslam.setMapViewMode('manual');
  vslam.zoomMap(e.deltaY > 0 ? 1.15 : 0.87, cx, cy, mapCanvas.width, mapCanvas.height);
  syncMapCamButtons();
}, { passive: false });

let mapDragState = null;
mapCanvas.addEventListener('pointerdown', (e) => {
  applyInputProfile('desk');
  mapDragState = {
    pointerId: e.pointerId,
    startX: e.clientX,
    startY: e.clientY,
    lastX: e.clientX,
    lastY: e.clientY,
    moved: false,
  };
  try { mapCanvas.setPointerCapture(e.pointerId); } catch { /* pointer already gone */ }
});

mapCanvas.addEventListener('pointermove', (e) => {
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
  if (vslam.mapView.is3D && !e.shiftKey) {
    vslam.orbit3DMapByPixels(dPx, dPy);
  } else {
    vslam.panMapByPixels(dPx, dPy, mapCanvas.width, mapCanvas.height);
  }
  syncMapCamButtons();
});

mapCanvas.addEventListener('pointerup', (e) => {
  if (!mapDragState || mapDragState.pointerId !== e.pointerId) return;
  const wasDrag = mapDragState.moved;
  mapDragState = null;
  if (wasDrag) return;
  // A click on the map while it is the small PiP just enlarges it
  if (state.primaryView !== 'map') {
    setPrimaryView('map');
    return;
  }
  const rect = mapCanvas.getBoundingClientRect();
  const cx = ((e.clientX - rect.left) / rect.width) * mapCanvas.width;
  const cy = ((e.clientY - rect.top) / rect.height) * mapCanvas.height;
  const worldPt = vslam.canvasToWorld(cx, cy, mapCanvas.width, mapCanvas.height);
  if (state.estop) toggleEstop(false);
  if (remoteBrain()) {
    sendBrain({ cmd: 'goto', x: worldPt.x, y: worldPt.y });
    return;
  }
  vslam.autoExplore = false;
  vslam.planPathTo(worldPt.x, worldPt.y);
});

mapCanvas.addEventListener('pointercancel', () => { mapDragState = null; });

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
        makeReplica(vslam);
        applyBrainMap(vslam, event.data);
      } else if (!state.decodingFrame) {
        state.decodingFrame = true;
        createImageBitmap(new Blob([event.data], { type: 'image/jpeg' }))
          .then((bmp) => { state.liveImgFallback?.close?.(); state.liveImgFallback = bmp; })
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
        makeReplica(vslam);
        applyBrainState(vslam, msg.data);
        state.brainLastMs = performance.now();
        return;
      }
      if (msg.type === 'rollover') { rolloverUi.fromPhone(msg.state, msg.acked); return; }
      if (msg.type === 'rollover_ack_result') { rolloverUi.ackResult(msg.ok); return; }
      if (msg.type === 'brain_event' && msg.event === 'rollover') { rolloverUi.rolledBack(msg.rolledBackS); return; }
      if (msg.type === 'phone_status') { if (msg.data?.ble?.rolloverState) rolloverUi.fromPhone(msg.data.ble.rolloverState, msg.data.ble.rolloverAcked); state.phoneStatus = msg.data; setTruckAspect(msg.data?.screen); if (msg.data?.relay) followTruck(msg.data); return; }
      if (typeof msg.type === 'string' && msg.type.startsWith('call_')) { truckCall.onMessage(msg); return; }
      if (msg.type === 'brain_event' && msg.event === 'stitched') {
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
        aids.obstacles.setToF(tofFromTelemetry(msg.data), vslam.pose, performance.now());
      } else if (msg.type === 'lidar') {
        // Only sent while no brain maps: this cockpit then maps with it itself
        const scan = lidarToScan(msg);
        if (scan) { state.liveLidarScan = scan; state.liveLidarFresh = true; aids.obstacles.setLidar(scan, vslam.pose, performance.now()); }
      } else if (msg.type === 'video_frame' && msg.dataUrl) {
        const img = new Image();
        img.onload = () => { state.liveImgFallback = img; };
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
    const px = vx + f.x * sx;
    const py = vy + f.y * sy;
    const tailX = vx + (f.x - f.dx * 2.5) * sx;
    const tailY = vy + (f.y - f.dy * 2.5) * sy;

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
 * Draws the projected ST VL53L5CX 8x8 (64-zone) Multizone ToF LiDAR grid
 * onto the Bluefox NX1 camera feed using the current extrinsic calibration.
 */
function drawToF8x8Overlay(ctx, vx, vy, vw, vh) {
  const zones = vslam.projectedTofZones;
  if (!zones || zones.length === 0) return;

  ctx.save();
  ctx.font = '600 9px "JetBrains Mono", monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';

  // Each zone is a cone from the sensor, so its footprint in the camera image is round: one circle
  // per zone, centred on the projected zone axis, sized to the zone's projected width.
  for (const z of zones) {
    const cx = vx + z.uNorm * vw;
    const cy = vy + z.vNorm * vh;
    const r = Math.max(9, 0.46 * Math.min(z.wNorm * vw, z.hNorm * vh));
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    if (z.isObstacle) {
      ctx.fillStyle = 'rgba(249, 115, 22, 0.28)';
      ctx.strokeStyle = 'rgba(251, 146, 60, 0.88)';
      ctx.lineWidth = 1.5;
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#fed7aa';
      ctx.fillText(`${z.distM.toFixed(2)}m`, cx, cy);
    } else {
      ctx.fillStyle = 'rgba(13, 148, 136, 0.07)';
      ctx.strokeStyle = 'rgba(45, 212, 191, 0.32)';
      ctx.lineWidth = 1;
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = 'rgba(148, 163, 184, 0.78)';
      ctx.fillText(`${z.distM.toFixed(2)}`, cx, cy);
    }
  }
  ctx.restore();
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
  COLLISION_REVERSE: ['Bump · backing off', '#f43f5e'],
  REVERSE: ['Reversing (planned)', '#f59e0b'],
  CUSP: ['Changing direction', '#f59e0b'],
  SETTLE: ['Stopping', '#38bdf8'],
  BLOCKED: ['No path yet', '#f43f5e'],
};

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
    subAutonomy.textContent = `${dist.toFixed(2)} m to goal`;
  } else if (vslam.collisionDetected) {
    valAutonomy.textContent = 'Collision';
    valAutonomy.style.color = '#f43f5e';
    subAutonomy.textContent = `bump marked on map (${vslam.collisionCount})`;
  } else if (vslam.goalReached) {
    valAutonomy.textContent = 'Arrived';
    valAutonomy.style.color = '#10b981';
    subAutonomy.textContent = 'click map to drive';
  } else {
    valAutonomy.textContent = 'Idle';
    valAutonomy.style.color = '';
    subAutonomy.textContent = 'click map to drive';
  }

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
    state.videoFrameT = t;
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
  hudLag.textContent = text;
  hudLag.hidden = !text;
  hudLag.classList.toggle('warn', state.mode === 'live' && aids.clock.rttMs > 300);
}

// Driving menu: assisted manual, prediction, glow, simulated lag
{
  const bind = (id, key) => {
    const el = $(id);
    if (!el) return;
    el.checked = Boolean(aids.settings[key]);
    el.addEventListener('change', () => { aids.settings[key] = el.checked; aids.save(); if (key === 'predict' && !el.checked) vslam.ghost = null; });
  };
  bind('chk-assist', 'assist');
  bind('chk-predict', 'predict');
  bind('chk-glow', 'glow');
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

function frameLoop(nowMs) {
  try {
    frameStep(nowMs);
  } catch (err) {
    if (frameErrorsLogged++ < 5) console.error('frame error', err);
  }
  requestAnimationFrame(frameLoop);
}

function frameStep(nowMs) {
  const dt = clamp((nowMs - state.lastFrameMs) / 1000, 0.005, 0.05);
  state.lastFrameMs = nowMs;

  // 1. Input
  const input = gamepad.poll();
  for (const act of input.actions) {
    if (act === 'toggleCrawl') setCrawlMode(!state.crawlMode);
    if (act === 'estop') toggleEstop();
    if (act === 'resetVslam') btnResetVslam.click();
    if (act === 'toggleCamera') setCameraView(state.cameraView === 'onboard' ? 'chase' : 'onboard');
    if (act === 'swapPip') setPrimaryView(state.primaryView === 'camera' ? 'map' : 'camera');
    if (act === 'toggleMap3D') setMap3D(!vslam.mapView.is3D);
    if (act === 'toggleMapOrient') {
      // Right-stick click: re-centres the chase camera when it is the main view, else map/car lock
      if (state.mode === 'sim' && state.primaryView === 'camera' && state.cameraView === 'chase') simWorld.resetChaseCamera();
      else toggleMapOrientation();
    }
    if (act === 'honk') honk();
    if (act === 'trimLeft') adjustTrim(-5);
    if (act === 'trimRight') adjustTrim(5);
  }

  // Input profile switching (map defaults follow whichever device you're actually using)
  if (input.gamepadActivity) applyInputProfile('gamepad');
  else if (input.keyboardActivity) applyInputProfile('desk');
  else if (state.inputProfile === 'gamepad' && !input.connectedGamepadName) applyInputProfile('desk');

  // Gamepad view camera: right stick orbits, hold R1 / L1 to zoom in / out. With the sim chase
  // camera as the main view it moves that camera around the truck; otherwise the (3D) map.
  const chaseCam = state.mode === 'sim' && state.primaryView === 'camera' && state.cameraView === 'chase';
  if (chaseCam) {
    if (input.look.x || input.look.y || input.zoomDir) {
      simWorld.orbitChaseCamera(-input.look.x * 2.2 * dt, input.look.y * 1.3 * dt, Math.exp(-input.zoomDir * 1.4 * dt));
    }
  } else if (vslam.mapView.is3D && (input.look.x || input.look.y)) {
    vslam.orbitMapBy(-input.look.x * 2.2 * dt, input.look.y * 1.3 * dt);
  }
  if (input.zoomDir && !chaseCam) {
    if (vslam.mapView.mode === 'auto_fit') {
      vslam.setMapViewMode('follow');
      syncMapCamButtons();
    }
    vslam.zoomMap(Math.exp(-input.zoomDir * 1.4 * dt));
  }

  // Human input cancels autonomy immediately
  if (input.manualOverride && vslam.autonomyActive) {
    if (remoteBrain()) sendBrain({ cmd: 'clearGoal' });
    else vslam.clearGoal();
  }
  const brainDriving = remoteBrain() && vslam.autonomyActive && !input.manualOverride && !state.estop;
  aids.tickPing(state.ws, nowMs);

  // Stick input as the truck receives it (the simulator can add link lag)
  const stick = state.mode === 'sim'
    ? aids.simDelayInput({ steering: input.steering, throttle: input.throttle }, nowMs)
    : { steering: input.steering, throttle: input.throttle };
  // What the operator is asking for right now, as speed + curvature (prediction, assisted manual)
  const opIntent = aids.intent(input.steering, input.throttle, state.crawlMode);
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
      if (aids.brain?.assist?.limited && input.manualOverride) driveLabel += ' · held back';
    } else if (aids.settings.assist && !remoteBrain() && !state.estop) {
      assistOut = aids.localAssist(aids.intent(stick.steering, stick.throttle, state.crawlMode), state.crawlMode, dt, nowMs);
      cmdSteering = assistOut.steering;
      cmdThrottle = assistOut.throttle;
      if (input.manualOverride) driveLabel += assistOut.limited ? ' · assisted · held back' : ' · assisted';
    }
    vslam.lastCmdSteering = cmdSteering;
    vslam.lastCmdThrottle = cmdThrottle;
    if (vslam.collisionDetected) driveLabel = `Collision · ${driveLabel}`;
  }
  if (state.estop) driveLabel = 'E-STOP';
  // What prediction replays: the operator's intent where the brain on the truck turns it into
  // commands (assisted, autonomy), else what this frame commands, through the truck's ESC and
  // steering response (learned when the brain has)
  const predIntent = brainDriving || remoteAssist ? opIntent : aids.commandMotion(cmdSteering, cmdThrottle, state.crawlMode);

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
      espEmulator.receivePacket(pkt, nowMs);
    } else if (state.ws && state.ws.readyState === WebSocket.OPEN && !brainDriving && (!remoteAssist || state.estop)) {
      // Stamped with the phone's clock: the phone drops packets that arrive too late
      state.ws.send(JSON.stringify(aids.stamp({ type: 'control', packet: Array.from(pkt) })));
    }
  }
  // Assisted manual on the truck: send the stick as a speed + turn request instead (E-STOP stays raw)
  if (remoteAssist && !state.estop && !brainDriving && state.ws?.readyState === WebSocket.OPEN && nowMs - (state.lastDriveSentMs || 0) >= 33) {
    state.lastDriveSentMs = nowMs;
    state.ws.send(JSON.stringify(aids.stamp({
      type: 'drive', v: +opIntent.v.toFixed(4), k: +opIntent.k.toFixed(3), steering: +input.steering.toFixed(3), crawl: state.crawlMode,
    })));
  }

  let vslamMetrics;
  let espSnap;
  let imuSample;
  let speedMs = 0;
  let pitchDeg = 0;
  let rollDeg = 0;

  if (state.mode === 'sim') {
    espSnap = espEmulator.step(dt * 1000, nowMs);
    const simStep = simWorld.step(espSnap.escPwmUs, espSnap.servoPwmUs, dt, { crawlMode: state.crawlMode });
    imuSample = simStep.imu;
    speedMs = simStep.vehicle.v;
    pitchDeg = (simStep.vehicle.pitch * 180) / Math.PI;
    rollDeg = (simStep.vehicle.roll * 180) / Math.PI;

    simWorld.renderOnboardCamera(onboardCtx, onboardCanvas.width, onboardCanvas.height);
    const tofZones = vslam.sensorConfig.frontTof8x8 ? simWorld.sampleToFGrid8x8() : null;
    const perimeterToF = vslam.sensorConfig.tof400c3x ? simWorld.samplePerimeterToF3() : null;
    const d500Scan = vslam.sensorConfig.d500Lidar360 ? simWorld.sampleD500Lidar360(90) : null;
    vslamMetrics = vslam.processFrame(
      onboardCanvas,
      imuSample,
      { v: simStep.vehicle.v, omega: simStep.vehicle.omega },
      dt,
      { ...simStep.vehicle, tofZones, perimeterToF, d500Scan }
    );
    // The truck's own side/rear ToFs (fitted on the real truck whatever the SLAM sensor set):
    // the firmware twin's reflex stops and the proximity glow / assisted driving use them
    const perim = perimeterToF || simWorld.samplePerimeterToF3();
    const mm = (r) => (r && r.hit ? Math.round(r.distM * 1000) : 4000);
    espEmulator.tofMm = { left: mm(perim.left), right: mm(perim.right), rear: mm(perim.rear) };
    aids.obstacles.setToF(tofFromSim(perim), vslam.pose, nowMs);
    if (d500Scan) aids.obstacles.setLidar(d500Scan, vslam.pose, nowMs);
    if (espSnap.reflex && input.manualOverride) driveLabel = `Reflex stop (${espSnap.reflex}) · ${driveLabel}`;

    const W = cameraCanvas.width;
    const H = cameraCanvas.height;
    cameraCtx.clearRect(0, 0, W, H);
    // What the operator sees, simulated link lag included, and the prediction through it
    const seen = aids.simDelayFrame(onboardCanvas, vslam.pose, nowMs);
    aids.predict(seen.pose, seen.ageMs, aids.settings.simLagMs / 2, predIntent, nowMs);
    if (state.cameraView === 'onboard') {
      drawShifted(cameraCtx, W, H, aids.pictureShift(W), () => {
        cameraCtx.drawImage(seen.canvas, 0, 0, W, H);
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
    aids.predict(vslam.pose, age, aids.uplinkMs(state.phoneStatus) ?? oneWay, predIntent, nowMs);
    // The truck's top camera (switched on in a call) takes over the vehicle camera view; the
    // driving camera is paused meanwhile, so its overlays (path, reprojection) don't apply
    const upView = truckCall.upOn ? $('call-up-view') : null;
    const topCam = Boolean(upView && upView.readyState >= 2 && upView.videoWidth > 0);
    const frameT = frameSource === liveVideo && Number.isFinite(state.videoFrameT) && nowMs - state.videoFrameT < 2000 ? state.videoFrameT : null;
    const shift = frameSource && !topCam ? aids.pictureShift(W, frameT) : 0;
    if (remoteBrain()) {
      if (frameSource && !topCam) drawShifted(cameraCtx, W, H, shift, () => {
        cameraCtx.drawImage(frameSource, 0, 0, W, H);
        if (state.showKltOverlay) drawKltOverlay(cameraCtx, 0, 0, W, H, 0, 0);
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
      drawShifted(cameraCtx, W, H, shift, () => cameraCtx.drawImage(frameSource, 0, 0, W, H));
      const liveSensors = state.liveLidarFresh ? { d500Scan: state.liveLidarScan } : null;
      state.liveLidarFresh = false;
      vslamMetrics = vslam.processFrame(
        frameSource,
        state.liveImu,
        { v: vslam.pose.v, omega: state.liveImu.gyro.z },
        dt,
        liveSensors
      );
      if (state.showKltOverlay) drawKltOverlay(cameraCtx, 0, 0, W, H, 0, 0);
    } else if (!topCam) {
      cameraCtx.fillStyle = '#94a3b8';
      cameraCtx.font = '600 15px Inter, sans-serif';
      cameraCtx.textAlign = 'center';
      cameraCtx.fillText(
        state.wsConnected ? 'Waiting for the phone camera stream (/phone.html)…' : 'Connecting to the WebSocket relay…',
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

  // Proximity glow on the camera view (sides, front bumper, rear corners)
  aids.drawGlow(cameraCtx, cameraCanvas.width, cameraCanvas.height, aids.clearances(nowMs), cmdSteering, speedMs, dt);
  updateLagChip(nowMs);

  // 4. Map (backing store matches CSS size so pixels are square)
  const mapRect = mapCanvas.getBoundingClientRect();
  const dispW = Math.max(200, Math.round(mapRect.width));
  const dispH = Math.max(200, Math.round(mapRect.height));
  if (mapCanvas.width !== dispW || mapCanvas.height !== dispH) {
    mapCanvas.width = dispW;
    mapCanvas.height = dispH;
  }
  vslam.renderTopDownMap(mapCtx, mapCanvas.width, mapCanvas.height, { layers: state.mapLayers });

  // Compass needle: north on screen is rotated clockwise by the current view yaw
  compassNeedle.style.transform = `rotate(${vslam.getMapViewYaw()}rad)`;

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
setPrimaryView('map');
setMap3D(true);
vslam.setMapViewMode('follow');
{
  const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
  applyInputProfile(pads.some((p) => p && p.connected) ? 'gamepad' : 'desk', { force: true });
}
syncMapCamButtons();
syncCompass();
// Optional deep links: ?view=map  ?map=3d  ?orient=car
{
  const q = new URLSearchParams(location.search);
  if (q.get('view') === 'map') setPrimaryView('map');
  if (q.get('view') === 'camera') setPrimaryView('camera');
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
  else if (!online && s.relay && state.mode === 'live' && !truckCall.active) setMode('sim');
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
