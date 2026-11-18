/**
 * Operator Cockpit Application
 * Coordinates Gamepad/Keyboard/Click-to-Drive input, Binary BLE Protocol,
 * ESP32-C6 Emulator, 3D Synthetic SCX30 World, Live WebRTC/WS Bridge, and Monocular+IMU VSLAM.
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
import { MonocularIMUVSLAM, VSLAM_IMG_W, VSLAM_IMG_H } from './vslam.js';
import { GamepadController } from './gamepad.js';

// DOM Elements
const btnModeSim = document.getElementById('btn-mode-sim');
const btnModeLive = document.getElementById('btn-mode-live');
const espStatusPill = document.getElementById('esp-status-pill');
const espStatusText = document.getElementById('esp-status-text');
const btnSkipArm = document.getElementById('btn-skip-arm');
const gamepadStatusPill = document.getElementById('gamepad-status-pill');
const gamepadStatusText = document.getElementById('gamepad-status-text');
const btnCrawlMode = document.getElementById('btn-crawl-mode');
const btnEstop = document.getElementById('btn-estop');

const btnCamOnboard = document.getElementById('btn-cam-onboard');
const btnCamChase = document.getElementById('btn-cam-chase');
const btnKltOverlay = document.getElementById('btn-klt-overlay');
const btnTofOverlay = document.getElementById('btn-tof-overlay');
const btnTofAssist = document.getElementById('btn-tof-assist');
const selectScenePreset = document.getElementById('select-scene-preset');
const btnLoadGlb = document.getElementById('btn-load-glb');
const inputGlbFile = document.getElementById('input-glb-file');

const sliderTofYaw = document.getElementById('slider-tof-yaw');
const sliderTofPitch = document.getElementById('slider-tof-pitch');
const sliderTofOffset = document.getElementById('slider-tof-offset');
const sliderTofFov = document.getElementById('slider-tof-fov');
const valCalibYaw = document.getElementById('val-calib-yaw');
const valCalibPitch = document.getElementById('val-calib-pitch');
const valCalibOffset = document.getElementById('val-calib-offset');
const valCalibFov = document.getElementById('val-calib-fov');
const btnResetCalib = document.getElementById('btn-reset-calib');

const btnHwCamera = document.getElementById('btn-hw-camera');
const btnHwImu = document.getElementById('btn-hw-imu');
const btnHwCompass = document.getElementById('btn-hw-compass');
const btnHwTof400c = document.getElementById('btn-hw-tof400c');
const btnHwD500 = document.getElementById('btn-hw-d500');
const btnHwTof8x8 = document.getElementById('btn-hw-tof8x8');
const loadoutModeTag = document.getElementById('loadout-mode-tag');
const loadoutBudgetText = document.getElementById('loadout-budget-text');

const btnSwapPip = document.getElementById('btn-swap-pip');
const primaryViewLabel = document.getElementById('primary-view-label');
const viewCameraBox = document.getElementById('view-camera-box');
const viewMapBox = document.getElementById('view-map-box');
const btnPipBadgeCam = document.getElementById('btn-pip-badge-cam');
const btnPipBadgeMap = document.getElementById('btn-pip-badge-map');

const cameraCanvas = document.getElementById('camera-canvas');
const cameraCtx = cameraCanvas.getContext('2d');
const liveVideo = document.getElementById('live-video');

const hudDriveMode = document.getElementById('hud-drive-mode');
const hudSpeed = document.getElementById('hud-speed');
const hudTilt = document.getElementById('hud-tilt');

const escPwmText = document.getElementById('esc-pwm-text');
const escPwmFill = document.getElementById('esc-pwm-fill');
const servoPwmText = document.getElementById('servo-pwm-text');
const servoPwmFill = document.getElementById('servo-pwm-fill');
const trimText = document.getElementById('trim-text');
const btnTrimLeft = document.getElementById('btn-trim-left');
const btnTrimRight = document.getElementById('btn-trim-right');
const bleHexText = document.getElementById('ble-hex-text');
const bleRateText = document.getElementById('ble-rate-text');
const bleDroppedText = document.getElementById('ble-dropped-text');

const joystickPad = document.getElementById('joystick-pad');
const joystickKnob = document.getElementById('joystick-knob');

const mapCanvas = document.getElementById('map-canvas');
const mapCtx = mapCanvas.getContext('2d');
const btnMap3DOrbit = document.getElementById('btn-map-3d-orbit');
const btnMapAutofit = document.getElementById('btn-map-autofit');
const btnMapFollow = document.getElementById('btn-map-follow');
const btnMapZoomIn = document.getElementById('btn-map-zoom-in');
const btnMapZoomOut = document.getElementById('btn-map-zoom-out');
const mapHintChip = document.getElementById('map-hint-chip');
const btnAutoExplore = document.getElementById('btn-auto-explore');
const btnStitchMap = document.getElementById('btn-stitch-map');
const btnToggle3D = document.getElementById('btn-toggle-3d');
const btnClearGoal = document.getElementById('btn-clear-goal');
const btnResetVslam = document.getElementById('btn-reset-vslam');
const btnResetWorld = document.getElementById('btn-reset-world');
const btnToggleGt = document.getElementById('btn-toggle-gt');
const btnToggleLandmarks = document.getElementById('btn-toggle-landmarks');

const valFeatures = document.getElementById('val-features');
const subFeatures = document.getElementById('sub-features');
const valPose = document.getElementById('val-pose');
const subPose = document.getElementById('sub-pose');
const valRmse = document.getElementById('val-rmse');
const subRmse = document.getElementById('sub-rmse');
const valScale = document.getElementById('val-scale');
const subScale = document.getElementById('sub-scale');
const valImu = document.getElementById('val-imu');
const subImu = document.getElementById('sub-imu');
const valAutonomy = document.getElementById('val-autonomy');
const subAutonomy = document.getElementById('sub-autonomy');

// Offscreen canvas for Bluefox NX1 onboard camera rendering (consumed by VSLAM + display)
const onboardCanvas = document.createElement('canvas');
onboardCanvas.width = 480;
onboardCanvas.height = 300;
const onboardCtx = onboardCanvas.getContext('2d');

// Core Subsystems
const simWorld = new SyntheticSCX30World();
const vslam = new MonocularIMUVSLAM();
const espEmulator = new ESP32C6Emulator({ bootArmDelayMs: 1500 });
const gamepad = new GamepadController();

// Application State
const state = {
  mode: 'sim',          // 'sim' | 'live'
  primaryView: 'camera', // 'camera' | 'map' (Picture-in-Picture swap)
  cameraView: 'onboard', // 'onboard' | 'chase'
  showKltOverlay: true,
  showTofOverlay: true,
  showGroundTruth: true,
  showLandmarks: true,
  crawlMode: true,
  estop: false,
  trimUs: 0,
  seq: 0,
  lastPacketSentMs: 0,
  lastFrameMs: performance.now(),
  // Live hardware link state
  ws: null,
  wsConnected: false,
  rtcPeer: null,
  liveTelemetry: null,
  liveImu: { t: 0, gyro: { x: 0, y: 0, z: 0 }, accel: { x: 0, y: 0, z: 9.81 } },
  liveImgFallback: null,
};

// Expose debug handle for automated inspection if needed
window.__SCX30_APP__ = { state, simWorld, vslam, espEmulator, gamepad };

// --- UI Event Wiring ---
function setMode(mode) {
  state.mode = mode;
  btnModeSim.classList.toggle('active', mode === 'sim');
  btnModeLive.classList.toggle('active', mode === 'live');
  if (mode === 'live') {
    connectLiveRelay();
    vslam.reset({ x: 0, y: 0, theta: 0 });
  } else {
    disconnectLiveRelay();
    resetSimulation();
  }
}

function setCameraView(view) {
  state.cameraView = view;
  btnCamOnboard.classList.toggle('active', view === 'onboard');
  btnCamChase.classList.toggle('active', view === 'chase');
}

function setPrimaryView(primary) {
  state.primaryView = primary;
  const camIsPrimary = primary === 'camera';
  viewCameraBox.classList.toggle('primary-view', camIsPrimary);
  viewCameraBox.classList.toggle('secondary-pip', !camIsPrimary);
  viewMapBox.classList.toggle('primary-view', !camIsPrimary);
  viewMapBox.classList.toggle('secondary-pip', camIsPrimary);
  if (primaryViewLabel) {
    primaryViewLabel.textContent = camIsPrimary ? 'Camera Primary' : 'VSLAM Map Primary';
  }
}

function swapPipViews() {
  setPrimaryView(state.primaryView === 'camera' ? 'map' : 'camera');
}

function toggleCrawlMode() {
  state.crawlMode = !state.crawlMode;
  btnCrawlMode.classList.toggle('active-toggle', state.crawlMode);
  btnCrawlMode.textContent = state.crawlMode ? 'Crawl: ON (45%)' : 'Sport: 5000KV (100%)';
}

function toggleEstop(forceState = null) {
  state.estop = forceState !== null ? forceState : !state.estop;
  if (state.estop) {
    vslam.clearGoal();
  }
  btnEstop.textContent = state.estop ? 'E-STOP ACTIVE (Resume)' : 'E-STOP';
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
  state.estop = false;
  toggleEstop(false);
}

btnModeSim.addEventListener('click', () => setMode('sim'));
btnModeLive.addEventListener('click', () => setMode('live'));
btnSkipArm.addEventListener('click', () => espEmulator.skipArming(performance.now()));
btnCrawlMode.addEventListener('click', toggleCrawlMode);
btnEstop.addEventListener('click', () => toggleEstop());

btnCamOnboard.addEventListener('click', () => setCameraView('onboard'));
btnCamChase.addEventListener('click', () => setCameraView('chase'));
if (btnSwapPip) {
  btnSwapPip.addEventListener('click', swapPipViews);
}
if (btnPipBadgeCam) {
  btnPipBadgeCam.addEventListener('click', (e) => {
    e.stopPropagation();
    setPrimaryView('camera');
  });
}
if (btnPipBadgeMap) {
  btnPipBadgeMap.addEventListener('click', (e) => {
    e.stopPropagation();
    setPrimaryView('map');
  });
}
function syncHardwareLoadoutUI() {
  const cfg = vslam.sensorConfig;
  if (btnHwCamera) btnHwCamera.classList.toggle('active-toggle', cfg.nx1Camera);
  if (btnHwImu) btnHwImu.classList.toggle('active-toggle', cfg.nx1Imu);
  if (btnHwCompass) btnHwCompass.classList.toggle('active-toggle', Boolean(cfg.nx1Compass));
  if (btnHwTof400c) btnHwTof400c.classList.toggle('active-toggle', cfg.tof400c3x);
  if (btnHwD500) btnHwD500.classList.toggle('active-toggle', cfg.d500Lidar360);
  if (btnHwTof8x8) btnHwTof8x8.classList.toggle('active-toggle', cfg.frontTof8x8);

  if (btnTofAssist) {
    btnTofAssist.classList.toggle('active-toggle', cfg.frontTof8x8);
    btnTofAssist.textContent = cfg.frontTof8x8 ? 'ToF Depth Assist: ON' : 'ToF Depth Assist: OFF';
  }

  // Calculate live payload mass (g) and 5V BEC current draw (mA)
  // Base: XIAO ESP32-C6 + wiring (~4g, 80mA), Bluefox NX1 (106g if camera, IMU, or compass mounted)
  let grams = 4 + ((cfg.nx1Camera || cfg.nx1Imu || cfg.nx1Compass) ? 106 : 0);
  let ma = 80;
  if (cfg.tof400c3x) { grams += 5; ma += 72; }
  if (cfg.d500Lidar360) { grams += 45; ma += 290; }
  if (cfg.frontTof8x8) { grams += 2; ma += 35; }

  const parts = [];
  if (cfg.nx1Camera) parts.push('Mono');
  if (cfg.nx1Imu) parts.push('IMU');
  if (cfg.nx1Compass) parts.push('Mag');
  if (cfg.d500Lidar360) parts.push('D500-360°');
  if (cfg.tof400c3x) parts.push('4×VL53L1X');
  if (cfg.frontTof8x8) parts.push('8×8-ToF');

  if (loadoutModeTag) {
    loadoutModeTag.textContent = parts.length > 0 ? parts.join('+') : 'No Sensors!';
  }
  if (loadoutBudgetText) {
    loadoutBudgetText.innerHTML =
      `<span>Payload: <strong>+${grams}g</strong> (on 141g SCX30)</span>` +
      `<span>5V BEC: <strong>${ma} / 2000 mA</strong></span>`;
  }
}

if (btnHwCamera) {
  btnHwCamera.addEventListener('click', () => {
    vslam.sensorConfig.nx1Camera = !vslam.sensorConfig.nx1Camera;
    syncHardwareLoadoutUI();
  });
}
if (btnHwImu) {
  btnHwImu.addEventListener('click', () => {
    vslam.sensorConfig.nx1Imu = !vslam.sensorConfig.nx1Imu;
    syncHardwareLoadoutUI();
  });
}
if (btnHwCompass) {
  btnHwCompass.addEventListener('click', () => {
    vslam.sensorConfig.nx1Compass = !vslam.sensorConfig.nx1Compass;
    syncHardwareLoadoutUI();
  });
}
if (btnHwTof400c) {
  btnHwTof400c.addEventListener('click', () => {
    vslam.sensorConfig.tof400c3x = !vslam.sensorConfig.tof400c3x;
    syncHardwareLoadoutUI();
  });
}
if (btnHwD500) {
  btnHwD500.addEventListener('click', () => {
    vslam.sensorConfig.d500Lidar360 = !vslam.sensorConfig.d500Lidar360;
    syncHardwareLoadoutUI();
  });
}
if (btnHwTof8x8) {
  btnHwTof8x8.addEventListener('click', () => {
    vslam.sensorConfig.frontTof8x8 = !vslam.sensorConfig.frontTof8x8;
    vslam.tofAssistEnabled = vslam.sensorConfig.frontTof8x8;
    syncHardwareLoadoutUI();
  });
}

if (btnTofOverlay) {
  btnTofOverlay.addEventListener('click', () => {
    state.showTofOverlay = !state.showTofOverlay;
    btnTofOverlay.classList.toggle('active-toggle', state.showTofOverlay);
    btnTofOverlay.textContent = state.showTofOverlay ? 'ToF 8×8 Overlay: ON' : 'ToF 8×8 Overlay: OFF';
  });
}
if (btnTofAssist) {
  btnTofAssist.addEventListener('click', () => {
    vslam.sensorConfig.frontTof8x8 = !vslam.sensorConfig.frontTof8x8;
    vslam.tofAssistEnabled = vslam.sensorConfig.frontTof8x8;
    syncHardwareLoadoutUI();
  });
}

function syncTofCalibrationFromSliders() {
  const yawDeg = parseFloat(sliderTofYaw?.value || '0');
  const pitchDeg = parseFloat(sliderTofPitch?.value || '0');
  const offsetMm = parseFloat(sliderTofOffset?.value || '-15');
  const fovDeg = parseFloat(sliderTofFov?.value || '45');
  vslam.tofCalibration = { yawDeg, pitchDeg, offsetMm, fovDeg };
  if (valCalibYaw) valCalibYaw.textContent = `${yawDeg > 0 ? '+' : ''}${yawDeg.toFixed(1)}°`;
  if (valCalibPitch) valCalibPitch.textContent = `${pitchDeg > 0 ? '+' : ''}${pitchDeg.toFixed(1)}°`;
  if (valCalibOffset) valCalibOffset.textContent = `${offsetMm > 0 ? '+' : ''}${offsetMm} mm`;
  if (valCalibFov) valCalibFov.textContent = `${fovDeg}°`;
}

[sliderTofYaw, sliderTofPitch, sliderTofOffset, sliderTofFov].forEach((el) => {
  if (el) el.addEventListener('input', syncTofCalibrationFromSliders);
});

if (btnResetCalib) {
  btnResetCalib.addEventListener('click', () => {
    if (sliderTofYaw) sliderTofYaw.value = '0';
    if (sliderTofPitch) sliderTofPitch.value = '0';
    if (sliderTofOffset) sliderTofOffset.value = '-15';
    if (sliderTofFov) sliderTofFov.value = '45';
    syncTofCalibrationFromSliders();
  });
}
if (selectScenePreset) {
  selectScenePreset.addEventListener('change', async (e) => {
    const val = e.target.value;
    if (val === 'scanned_glb') {
      try {
        const resp = await fetch('/assets/scanned_crawler_room.glb');
        const buf = await resp.arrayBuffer();
        const info = await simWorld.loadCustomGlb(buf, 'scanned_crawler_room.glb');
        if (btnLoadGlb) {
          btnLoadGlb.textContent = `GLB: ${info.triangles} tris`;
          btnLoadGlb.classList.add('active-toggle');
        }
      } catch (err) {
        console.error('Failed to fetch preloaded .glb:', err);
      }
    } else {
      simWorld.setEnvironmentPreset(val);
    }
  });
}
if (btnLoadGlb && inputGlbFile) {
  btnLoadGlb.addEventListener('click', () => inputGlbFile.click());
  inputGlbFile.addEventListener('change', async (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    try {
      const buf = await file.arrayBuffer();
      const info = await simWorld.loadCustomGlb(buf, file.name);
      btnLoadGlb.textContent = `GLB: ${info.fileName.slice(0, 12)} (${info.triangles}t)`;
      btnLoadGlb.classList.add('active-toggle');
    } catch (err) {
      console.error('Failed to load .glb:', err);
      btnLoadGlb.textContent = 'GLB Error';
    }
  });
}
btnKltOverlay.addEventListener('click', () => {
  state.showKltOverlay = !state.showKltOverlay;
  btnKltOverlay.classList.toggle('active-toggle', state.showKltOverlay);
  btnKltOverlay.textContent = state.showKltOverlay ? 'KLT Flow: ON' : 'KLT Flow: OFF';
});

btnTrimLeft.addEventListener('click', () => adjustTrim(-5));
btnTrimRight.addEventListener('click', () => adjustTrim(5));

btnAutoExplore.addEventListener('click', () => {
  if (state.estop) toggleEstop(false);
  vslam.startAutoExplore();
});

if (btnStitchMap) {
  btnStitchMap.addEventListener('click', () => {
    vslam.stitchMapNow();
  });
}

if (btnToggle3D) {
  btnToggle3D.addEventListener('click', () => {
    vslam.show3DOverlay = !vslam.show3DOverlay;
    btnToggle3D.classList.toggle('active-toggle', vslam.show3DOverlay);
    btnToggle3D.textContent = vslam.show3DOverlay ? '3D Height Map: ON' : '3D Height Map: OFF';
  });
}

btnClearGoal.addEventListener('click', () => vslam.clearGoal());
btnResetVslam.addEventListener('click', () => {
  const pose = state.mode === 'sim'
    ? { x: simWorld.vehicle.x, y: simWorld.vehicle.y, theta: simWorld.vehicle.theta }
    : { x: 0, y: 0, theta: 0 };
  vslam.reset(pose);
});
btnResetWorld.addEventListener('click', resetSimulation);

btnToggleGt.addEventListener('click', () => {
  state.showGroundTruth = !state.showGroundTruth;
  btnToggleGt.classList.toggle('active-toggle', state.showGroundTruth);
  btnToggleGt.textContent = state.showGroundTruth ? 'Ground Truth: ON' : 'Ground Truth: OFF';
});

btnToggleLandmarks.addEventListener('click', () => {
  state.showLandmarks = !state.showLandmarks;
  btnToggleLandmarks.classList.toggle('active-toggle', state.showLandmarks);
  btnToggleLandmarks.textContent = state.showLandmarks ? 'Landmarks: ON' : 'Landmarks: OFF';
});

// Map Camera Mode Buttons + Interactive 3D Orbit / 2D Drag-Pan, Wheel-Zoom & Click-to-Drive
function syncMapCamButtons() {
  const mode = vslam.mapView?.mode || 'auto_fit';
  const is3D = Boolean(vslam.mapView?.is3D);
  if (btnMap3DOrbit) {
    btnMap3DOrbit.classList.toggle('active', is3D);
    btnMap3DOrbit.textContent = is3D ? '🗺️ 2D Top' : '🧊 3D View';
  }
  if (btnMapAutofit) btnMapAutofit.classList.toggle('active', mode === 'auto_fit');
  if (btnMapFollow) btnMapFollow.classList.toggle('active', mode === 'follow');
  if (mapHintChip) {
    mapHintChip.textContent = is3D
      ? 'Drag → Orbit 3D · Shift+Drag → Pan · Wheel → Zoom · Click → Goal'
      : 'Click → A* Goal · Drag → Pan · Wheel → Zoom';
  }
}

if (btnMap3DOrbit) {
  btnMap3DOrbit.addEventListener('click', (e) => {
    e.stopPropagation();
    vslam.setMap3DMode(!vslam.mapView.is3D);
    syncMapCamButtons();
  });
}

if (btnMapAutofit) {
  btnMapAutofit.addEventListener('click', (e) => {
    e.stopPropagation();
    vslam.setMapViewMode('auto_fit');
    syncMapCamButtons();
  });
}
if (btnMapFollow) {
  btnMapFollow.addEventListener('click', (e) => {
    e.stopPropagation();
    vslam.setMapViewMode('follow');
    syncMapCamButtons();
  });
}
if (btnMapZoomIn) {
  btnMapZoomIn.addEventListener('click', (e) => {
    e.stopPropagation();
    if (vslam.mapView.mode === 'auto_fit') vslam.setMapViewMode('follow');
    vslam.zoomMap(0.78);
    syncMapCamButtons();
  });
}
if (btnMapZoomOut) {
  btnMapZoomOut.addEventListener('click', (e) => {
    e.stopPropagation();
    if (vslam.mapView.mode === 'auto_fit') vslam.setMapViewMode('manual');
    vslam.zoomMap(1.28);
    syncMapCamButtons();
  });
}

mapCanvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const rect = mapCanvas.getBoundingClientRect();
  const cx = ((e.clientX - rect.left) / rect.width) * mapCanvas.width;
  const cy = ((e.clientY - rect.top) / rect.height) * mapCanvas.height;
  if (vslam.mapView.mode === 'auto_fit') {
    vslam.setMapViewMode('manual');
  }
  vslam.zoomMap(e.deltaY > 0 ? 1.15 : 0.87, cx, cy, mapCanvas.width, mapCanvas.height);
  syncMapCamButtons();
}, { passive: false });

let mapDragState = null;
mapCanvas.addEventListener('pointerdown', (e) => {
  mapDragState = {
    pointerId: e.pointerId,
    startX: e.clientX,
    startY: e.clientY,
    lastX: e.clientX,
    lastY: e.clientY,
    moved: false,
  };
  mapCanvas.setPointerCapture(e.pointerId);
});

mapCanvas.addEventListener('pointermove', (e) => {
  if (!mapDragState || mapDragState.pointerId !== e.pointerId) return;
  const totalMove = Math.hypot(e.clientX - mapDragState.startX, e.clientY - mapDragState.startY);
  if (totalMove > 5) {
    mapDragState.moved = true;
  }
  if (mapDragState.moved) {
    const rect = mapCanvas.getBoundingClientRect();
    const scalePxX = mapCanvas.width / Math.max(1, rect.width);
    const scalePxY = mapCanvas.height / Math.max(1, rect.height);
    const dPx = (e.clientX - mapDragState.lastX) * scalePxX;
    const dPy = (e.clientY - mapDragState.lastY) * scalePxY;
    mapDragState.lastX = e.clientX;
    mapDragState.lastY = e.clientY;
    if (vslam.mapView.is3D && !e.shiftKey) {
      vslam.orbit3DMapByPixels(dPx, dPy);
    } else {
      vslam.panMapByPixels(dPx, dPy, mapCanvas.width, mapCanvas.height);
    }
    syncMapCamButtons();
  }
});

mapCanvas.addEventListener('pointerup', (e) => {
  if (!mapDragState || mapDragState.pointerId !== e.pointerId) return;
  const wasDrag = mapDragState.moved;
  mapDragState = null;
  if (!wasDrag) {
    const rect = mapCanvas.getBoundingClientRect();
    const cx = ((e.clientX - rect.left) / rect.width) * mapCanvas.width;
    const cy = ((e.clientY - rect.top) / rect.height) * mapCanvas.height;
    const worldPt = vslam.canvasToWorld(cx, cy, mapCanvas.width, mapCanvas.height);

    vslam.autoExplore = false;
    if (state.estop) toggleEstop(false);
    vslam.planPathTo(worldPt.x, worldPt.y);
  }
});

mapCanvas.addEventListener('pointercancel', () => {
  mapDragState = null;
});

// On-screen Virtual Joystick Pointer Handling
let joystickDragging = false;
function updateVirtualJoystick(clientX, clientY) {
  const rect = joystickPad.getBoundingClientRect();
  const cx = rect.left + rect.width * 0.5;
  const cy = rect.top + rect.height * 0.5;
  const maxR = rect.width * 0.42;

  let dx = clientX - cx;
  let dy = clientY - cy;
  const dist = Math.hypot(dx, dy);
  if (dist > maxR) {
    dx = (dx / dist) * maxR;
    dy = (dy / dist) * maxR;
  }

  joystickKnob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
  const steer = dx / maxR;
  const throt = -dy / maxR;
  gamepad.setVirtualStick(steer, throt);
}

joystickPad.addEventListener('pointerdown', (e) => {
  joystickDragging = true;
  joystickPad.setPointerCapture(e.pointerId);
  updateVirtualJoystick(e.clientX, e.clientY);
});

joystickPad.addEventListener('pointermove', (e) => {
  if (!joystickDragging) return;
  updateVirtualJoystick(e.clientX, e.clientY);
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
  state.ws = ws;

  ws.onopen = () => {
    state.wsConnected = true;
  };

  ws.onmessage = async (event) => {
    try {
      const msg = JSON.parse(event.data);
      if (msg.type === 'rtc_offer') {
        await handleRtcOffer(msg.sdp);
      } else if (msg.type === 'rtc_ice' && state.rtcPeer && msg.candidate) {
        await state.rtcPeer.addIceCandidate(msg.candidate);
      } else if (msg.type === 'imu' && msg.data) {
        state.liveImu = msg.data;
      } else if (msg.type === 'ble_telemetry' && msg.data) {
        state.liveTelemetry = msg.data;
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

  for (const z of zones) {
    const cx = vx + z.uNorm * vw;
    const cy = vy + z.vNorm * vh;
    const cw = Math.max(18, z.wNorm * vw * 0.92);
    const ch = Math.max(18, z.hNorm * vh * 0.92);
    const x0 = cx - cw * 0.5;
    const y0 = cy - ch * 0.5;

    if (z.isObstacle) {
      ctx.fillStyle = 'rgba(249, 115, 22, 0.28)';
      ctx.strokeStyle = 'rgba(251, 146, 60, 0.88)';
      ctx.lineWidth = 1.5;
      ctx.fillRect(x0, y0, cw, ch);
      ctx.strokeRect(x0, y0, cw, ch);
      ctx.fillStyle = '#fed7aa';
      ctx.fillText(`${z.distM.toFixed(2)}m`, cx, cy);
    } else {
      ctx.fillStyle = 'rgba(13, 148, 136, 0.07)';
      ctx.strokeStyle = 'rgba(45, 212, 191, 0.32)';
      ctx.lineWidth = 1;
      ctx.fillRect(x0, y0, cw, ch);
      ctx.strokeRect(x0, y0, cw, ch);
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

// --- Main 60Hz Telepresence Loop ---
function frameLoop(nowMs) {
  const dt = clamp((nowMs - state.lastFrameMs) / 1000, 0.005, 0.05);
  state.lastFrameMs = nowMs;

  // 1. Poll Gamepad / Keyboard / Virtual Stick
  const input = gamepad.poll();
  for (const act of input.actions) {
    if (act === 'toggleCrawl') toggleCrawlMode();
    if (act === 'estop') toggleEstop();
    if (act === 'resetVslam') btnResetVslam.click();
    if (act === 'toggleCamera') {
      setCameraView(state.cameraView === 'onboard' ? 'chase' : 'onboard');
    }
    if (act === 'swapPip') {
      swapPipViews();
    }
    if (act === 'trimLeft') adjustTrim(-5);
    if (act === 'trimRight') adjustTrim(5);
  }

  // Human input cancels autonomy immediately
  if (input.manualOverride && vslam.autonomyActive) {
    vslam.clearGoal();
  }

  let cmdSteering = input.steering;
  let cmdThrottle = input.throttle;
  let driveLabel = input.manualOverride ? `MANUAL (${input.source})` : 'IDLE';

  // 2. Pure Pursuit Autonomy (with Collision Recovery & Reverse K-Turn) when active
  if (!input.manualOverride && !state.estop && vslam.autonomyActive) {
    const autoCmd = vslam.computeAutonomyCommand(dt);
    if (autoCmd.active) {
      cmdSteering = autoCmd.steering;
      cmdThrottle = autoCmd.throttle;
      if (autoCmd.maneuverState === 'COLLISION_REVERSE') {
        driveLabel = '⚠️ COLLISION -> REVERSING';
      } else if (autoCmd.maneuverState === 'REVERSE_CLEARANCE') {
        driveLabel = '◀ REVERSE FOR TURN CLEARANCE';
      } else if (autoCmd.maneuverState === 'REVERSE_LONG_PATH') {
        driveLabel = '◀ LONG REVERSE (NARROW CORRIDOR)';
      } else if (autoCmd.maneuverState === 'REVERSE_K_TURN') {
        driveLabel = '◀ REVERSE ALIGN (K-TURN)';
      } else if (autoCmd.maneuverState === 'REVERSE_TO_GOAL') {
        driveLabel = '◀ REVERSE TO GOAL';
      } else {
        driveLabel = vslam.autoExplore ? 'AUTONOMY (EXPLORE)' : 'AUTONOMY (PURSUIT)';
      }
    }
  } else {
    vslam.lastCmdSteering = cmdSteering;
    vslam.lastCmdThrottle = cmdThrottle;
    if (vslam.collisionDetected) {
      driveLabel = `⚠️ COLLISION (${driveLabel})`;
    }
  }

  // 3. Encode 8-byte binary BLE control frame at 50 Hz (every >= 20ms)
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
    } else if (state.ws && state.ws.readyState === WebSocket.OPEN) {
      state.ws.send(JSON.stringify({ type: 'control', packet: Array.from(pkt) }));
    }
  }

  let vslamMetrics;
  let espSnap;
  let imuSample;
  let speedMs = 0;
  let pitchDeg = 0;
  let rollDeg = 0;

  if (state.mode === 'sim') {
    // Step virtual ESP32-C6 firmware + 3D SCX30 simulation
    espSnap = espEmulator.step(dt * 1000, nowMs);
    const simStep = simWorld.step(espSnap.escPwmUs, espSnap.servoPwmUs, dt, {
      crawlMode: state.crawlMode,
    });
    imuSample = simStep.imu;
    speedMs = simStep.vehicle.v;
    pitchDeg = (simStep.vehicle.pitch * 180) / Math.PI;
    rollDeg = (simStep.vehicle.roll * 180) / Math.PI;

    // Render onboard Bluefox NX1 view, sample active LiDAR/ToF sensors, and run VSLAM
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

    // Render chosen camera viewport (Primary or PiP)
    const W = cameraCanvas.width;
    const H = cameraCanvas.height;
    cameraCtx.clearRect(0, 0, W, H);

    if (state.cameraView === 'onboard') {
      cameraCtx.drawImage(onboardCanvas, 0, 0, W, H);
      if (state.showTofOverlay && vslam.sensorConfig.frontTof8x8) {
        drawToF8x8Overlay(cameraCtx, 0, 0, W, H);
      }
      if (state.showKltOverlay && vslam.sensorConfig.nx1Camera) {
        drawKltOverlay(cameraCtx, 0, 0, W, H, simStep.vehicle.pitch, simStep.vehicle.roll);
      }
    } else {
      simWorld.renderChaseCamera(cameraCtx, W, H, {
        plannedPath: vslam.plannedPath,
        goal: vslam.goal,
      });
    }
  } else {
    // Live Bluefox NX1 + XIAO ESP32-C6 Hardware Mode
    const W = cameraCanvas.width;
    const H = cameraCanvas.height;
    cameraCtx.fillStyle = '#020617';
    cameraCtx.fillRect(0, 0, W, H);

    let frameSource = null;
    if (liveVideo.readyState >= 2 && liveVideo.videoWidth > 0) {
      frameSource = liveVideo;
    } else if (state.liveImgFallback) {
      frameSource = state.liveImgFallback;
    }

    if (frameSource) {
      cameraCtx.drawImage(frameSource, 0, 0, W, H);
      vslamMetrics = vslam.processFrame(
        frameSource,
        state.liveImu,
        { v: vslam.pose.v, omega: state.liveImu.gyro.z },
        dt,
        null
      );
      if (state.showKltOverlay) {
        drawKltOverlay(cameraCtx, 0, 0, W, H, 0, 0);
      }
    } else {
      cameraCtx.fillStyle = '#94a3b8';
      cameraCtx.font = '600 15px Inter, sans-serif';
      cameraCtx.textAlign = 'center';
      cameraCtx.fillText(
        state.wsConnected
          ? 'Waiting for Bluefox NX1 camera stream (/phone.html)...'
          : 'Connecting to WebSocket relay...',
        W * 0.5,
        H * 0.5
      );
      vslamMetrics = {
        pose: vslam.pose,
        trackedCount: 0,
        inlierFlowCount: 0,
        landmarkCount: vslam.landmarks.length,
        posRmseM: 0,
        headingErrDeg: 0,
      };
    }

    imuSample = state.liveImu;
    speedMs = vslam.pose.v;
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

  // 4. Sync Map Canvas backing resolution to its actual displayed CSS dimensions
  // so 1 canvas pixel === 1 CSS pixel with zero aspect-ratio / letterbox distortion
  const mapRect = mapCanvas.getBoundingClientRect();
  const dispW = Math.max(200, Math.round(mapRect.width));
  const dispH = Math.max(200, Math.round(mapRect.height));
  if (mapCanvas.width !== dispW || mapCanvas.height !== dispH) {
    mapCanvas.width = dispW;
    mapCanvas.height = dispH;
  }

  // Render Top-Down VSLAM Map
  vslam.renderTopDownMap(mapCtx, mapCanvas.width, mapCanvas.height, {
    groundTruth: state.mode === 'sim' ? simWorld.vehicle : null,
    gtObstacles: state.mode === 'sim' ? simWorld.obstacles : null,
    gtTrail: state.mode === 'sim' ? simWorld.gtTrail : null,
    showGroundTruth: state.mode === 'sim' && state.showGroundTruth,
    showLandmarks: state.showLandmarks,
  });

  // 5. Update DOM Telemetry & Status Pills
  const espState = espSnap.state || 'ARMING';
  espStatusPill.classList.remove('arming', 'ready', 'failsafe', 'connected');
  if (espState === 'READY' || espState === 'LINKED') {
    espStatusPill.classList.add('ready');
    espStatusText.textContent = `ESP32: ${espState}`;
    btnSkipArm.style.display = 'none';
  } else if (espState === 'ARMING') {
    espStatusPill.classList.add('arming');
    const remSec = ((espSnap.armRemainingMs || 0) / 1000).toFixed(1);
    espStatusText.textContent = `ESP32: ARMING (${remSec}s)`;
    btnSkipArm.style.display = state.mode === 'sim' ? 'inline-flex' : 'none';
  } else {
    espStatusPill.classList.add('failsafe');
    espStatusText.textContent = `ESP32: ${espState}`;
    btnSkipArm.style.display = 'none';
  }

  if (input.connectedGamepadName) {
    gamepadStatusPill.classList.add('connected');
    const shortName = input.connectedGamepadName.slice(0, 22);
    gamepadStatusText.textContent = `Pad: ${shortName}`;
  } else {
    gamepadStatusPill.classList.remove('connected');
    gamepadStatusText.textContent = 'Input: Keyboard / Stick';
  }

  hudDriveMode.textContent = `DRIVE: ${driveLabel}`;
  hudSpeed.textContent = `VEL: ${speedMs.toFixed(2)} m/s`;
  hudTilt.textContent = `PITCH ${pitchDeg.toFixed(1)}° · ROLL ${rollDeg.toFixed(1)}°`;

  updatePwmBar(escPwmFill, escPwmText, espSnap.escPwmUs, ESC_MIN_US, ESC_MAX_US);
  updatePwmBar(servoPwmFill, servoPwmText, espSnap.servoPwmUs, STEER_MIN_US, STEER_MAX_US);

  bleHexText.textContent = packetHex;
  bleRateText.textContent = `TX/RX: ${espSnap.rxHz || 0} Hz`;
  bleDroppedText.textContent = `Dropped: ${espSnap.droppedPackets || 0} | CRC Err: ${espSnap.crcErrors || 0}`;

  // VSLAM Telemetry Cards
  valFeatures.textContent = `${vslamMetrics.trackedCount} tracked`;
  subFeatures.textContent = `${vslamMetrics.inlierFlowCount} ground inliers`;

  const deg = ((vslamMetrics.pose.theta * 180) / Math.PI).toFixed(1);
  valPose.textContent = `${vslamMetrics.pose.x.toFixed(2)}m, ${vslamMetrics.pose.y.toFixed(2)}m`;
  subPose.textContent = `Heading ${deg}°`;

  if (state.mode === 'sim') {
    valRmse.textContent = `${(vslamMetrics.posRmseM * 100).toFixed(1)} cm`;
    subRmse.textContent = `Δθ ${vslamMetrics.headingErrDeg.toFixed(1)}°`;
  } else {
    valRmse.textContent = 'Live Mode';
    subRmse.textContent = 'No GT in live';
  }

  const kfCount = vslamMetrics.keyframeCount || 0;
  const lcCount = vslamMetrics.loopClosureCount || 0;
  const stitchCount = vslamMetrics.mapStitchCount || 0;
  if (vslamMetrics.loopClosureActive && vslamMetrics.lastLoopClosure) {
    const modeLabel = vslamMetrics.lastLoopClosure.mode === 'SUBMAP_ICP' ? 'MAP STITCHED' : 'LOOP CLOSED';
    valScale.textContent = `${modeLabel} (#${lcCount})`;
    valScale.style.color = '#10b981';
    subScale.textContent = `Δ ${vslamMetrics.lastLoopClosure.corrCm.toFixed(1)}cm · ${kfCount} KFs`;
  } else {
    valScale.textContent = `${kfCount} KFs · ${lcCount} Loops`;
    valScale.style.color = '';
    const vox3d = vslamMetrics.voxel3DCount || 0;
    subScale.textContent = `${vox3d} 3D Voxels · ${stitchCount} Stitches`;
  }

  valImu.textContent = `ωz ${(imuSample?.gyro?.z || 0).toFixed(2)} rad/s`;
  const compassStr = vslamMetrics.compassHeadingDeg !== null && vslamMetrics.compassHeadingDeg !== undefined
    ? ` · Ψ ${vslamMetrics.compassHeadingDeg.toFixed(0)}°`
    : ' · Ψ OFF';
  subImu.textContent = `ax ${(imuSample?.accel?.x || 0).toFixed(2)} m/s²${compassStr}`;

  if (vslam.autonomyActive && vslam.goal) {
    const dist = Math.hypot(vslam.goal.x - vslam.pose.x, vslam.goal.y - vslam.pose.y);
    if (vslam.maneuverState === 'COLLISION_REVERSE') {
      valAutonomy.textContent = 'COLLISION REV';
      valAutonomy.style.color = '#f43f5e';
    } else if (vslam.maneuverState === 'REVERSE_CLEARANCE') {
      valAutonomy.textContent = 'REV CLEARANCE';
      valAutonomy.style.color = '#f59e0b';
    } else if (vslam.maneuverState === 'REVERSE_LONG_PATH') {
      valAutonomy.textContent = 'REV CORRIDOR';
      valAutonomy.style.color = '#f59e0b';
    } else if (vslam.maneuverState === 'REVERSE_K_TURN') {
      valAutonomy.textContent = 'REV K-TURN';
      valAutonomy.style.color = '#f59e0b';
    } else if (vslam.maneuverState === 'REVERSE_TO_GOAL') {
      valAutonomy.textContent = 'REV TO GOAL';
      valAutonomy.style.color = '#f59e0b';
    } else {
      valAutonomy.textContent = vslam.autoExplore ? 'EXPLORING' : 'PURSUIT (FWD)';
      valAutonomy.style.color = '';
    }
    subAutonomy.textContent = `-> (${vslam.goal.x.toFixed(2)}, ${vslam.goal.y.toFixed(2)}) · ${dist.toFixed(2)}m`;
  } else if (vslam.collisionDetected) {
    valAutonomy.textContent = 'COLLISION!';
    valAutonomy.style.color = '#f43f5e';
    subAutonomy.textContent = `Obstacle stamped (${vslam.collisionCount})`;
  } else if (vslam.goalReached) {
    valAutonomy.textContent = 'ARRIVED';
    valAutonomy.style.color = '#10b981';
    subAutonomy.textContent = 'Goal reached!';
  } else {
    valAutonomy.textContent = 'IDLE';
    valAutonomy.style.color = '';
    subAutonomy.textContent = 'Click map for goal';
  }

  requestAnimationFrame(frameLoop);
}

// Initialize and start loop
vslam.reset({ x: simWorld.vehicle.x, y: simWorld.vehicle.y, theta: simWorld.vehicle.theta });
syncHardwareLoadoutUI();
requestAnimationFrame(frameLoop);
