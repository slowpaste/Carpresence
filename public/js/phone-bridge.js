/**
 * Bluefox NX1 Truck Bridge
 * Runs in Chrome on the phone mounted to the Axial SCX30:
 *   1. Connects to the XIAO ESP32-C6 via WebBluetooth (GATT writeValueWithoutResponse)
 *   2. Captures Rear Camera (WebRTC video + JPEG fallback) and DeviceMotionEvent IMU
 *   3. Connects over Wi-Fi or 4G LTE via WebSocket relay (/ws?role=phone) to the Operator Cockpit
 */

import {
  BLE_SERVICE_UUID,
  BLE_CONTROL_CHAR_UUID,
  BLE_TELEMETRY_CHAR_UUID,
  decodeControlPacket,
  decodeTelemetryPacket,
} from './protocol.js';
import { BLE_TOF8_CHAR_UUID, decodeTof8Packet } from './tof8x8.js';

const btnBleConnect = document.getElementById('btn-ble-connect');
const bleStatusBadge = document.getElementById('ble-status-badge');
const bleStatusText = document.getElementById('ble-status-text');

const btnStartStream = document.getElementById('btn-start-stream');
const btnStopStream = document.getElementById('btn-stop-stream');
const wsStatusBadge = document.getElementById('ws-status-badge');
const wsStatusText = document.getElementById('ws-status-text');

const phoneVideo = document.getElementById('phone-video');
const phoneHzText = document.getElementById('phone-hz-text');
const phoneSteerUs = document.getElementById('phone-steer-us');
const phoneEscUs = document.getElementById('phone-esc-us');
const phoneEspState = document.getElementById('phone-esp-state');
const phoneImuText = document.getElementById('phone-imu-text');
const phoneLog = document.getElementById('phone-log');

let bleDevice = null;
let bleControlChar = null;
let bleTelemetryChar = null;
let bleWriteBusy = false;

let ws = null;
let rtcPeer = null;
let mediaStream = null;
let fallbackInterval = null;
let rxCounter = 0;

function logMsg(msg) {
  const line = document.createElement('div');
  line.textContent = `[${new Date().toLocaleTimeString()}] ${msg}`;
  phoneLog.prepend(line);
  while (phoneLog.children.length > 25) {
    phoneLog.removeChild(phoneLog.lastChild);
  }
}

setInterval(() => {
  phoneHzText.textContent = `${rxCounter} Hz`;
  rxCounter = 0;
}, 1000);

// 1. WebBluetooth Connection to XIAO ESP32-C6
btnBleConnect.addEventListener('click', async () => {
  if (!navigator.bluetooth) {
    logMsg('ERROR: WebBluetooth unavailable. Use Chrome over HTTPS.');
    return;
  }
  try {
    logMsg('Scanning for SCX30-XIAO-C6...');
    bleDevice = await navigator.bluetooth.requestDevice({
      filters: [{ services: [BLE_SERVICE_UUID] }],
      optionalServices: [BLE_SERVICE_UUID],
    });

    bleDevice.addEventListener('gattserverdisconnected', () => {
      bleControlChar = null;
      bleTelemetryChar = null;
      bleStatusBadge.className = 'status-pill failsafe';
      bleStatusText.textContent = 'BLE: Disconnected';
      logMsg('BLE disconnected! ESP32 failsafe active.');
    });

    const server = await bleDevice.gatt.connect();
    const service = await server.getPrimaryService(BLE_SERVICE_UUID);
    bleControlChar = await service.getCharacteristic(BLE_CONTROL_CHAR_UUID);
    bleTelemetryChar = await service.getCharacteristic(BLE_TELEMETRY_CHAR_UUID);

    await bleTelemetryChar.startNotifications();
    bleTelemetryChar.addEventListener('characteristicvaluechanged', (ev) => {
      const u8 = new Uint8Array(ev.target.value.buffer);
      const tel = decodeTelemetryPacket(u8);
      if (!tel) return;
      phoneSteerUs.textContent = `${tel.servoPwmUs} µs`;
      phoneEscUs.textContent = `${tel.escPwmUs} µs`;
      phoneEspState.textContent = tel.state;
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ type: 'ble_telemetry', data: tel }));
      }
    });
    // Optional: older firmware has no 8x8 characteristic.
    try {
      const tof = await service.getCharacteristic(BLE_TOF8_CHAR_UUID);
      await tof.startNotifications();
      tof.addEventListener('characteristicvaluechanged', ev => {
        const data = decodeTof8Packet(ev.target.value);
        if (data && ws?.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ type: 'tof8x8', data }));
      });
    } catch { /* no fitted 8x8 sensor */ }

    bleStatusBadge.className = 'status-pill ready';
    bleStatusText.textContent = `BLE: ${bleDevice.name || 'XIAO-C6'}`;
    logMsg('Connected to XIAO ESP32-C6 GATT service!');
  } catch (err) {
    logMsg(`BLE Error: ${err.message}`);
  }
});

async function forwardControlToBle(packetArray) {
  if (!packetArray || packetArray.length !== 8) return;
  const u8 = new Uint8Array(packetArray);
  const decoded = decodeControlPacket(u8);
  if (!decoded) return;
  rxCounter++;

  if (!bleControlChar || bleWriteBusy) return;
  bleWriteBusy = true;
  try {
    if (bleControlChar.writeValueWithoutResponse) {
      await bleControlChar.writeValueWithoutResponse(u8);
    } else {
      await bleControlChar.writeValue(u8);
    }
  } catch {
    // Drop busy frame; next 50Hz packet arrives in 20ms
  } finally {
    bleWriteBusy = false;
  }
}

// 2. Camera + IMU + WebSocket / WebRTC Relay
btnStartStream.addEventListener('click', async () => {
  try {
    if (typeof DeviceMotionEvent !== 'undefined' && typeof DeviceMotionEvent.requestPermission === 'function') {
      await DeviceMotionEvent.requestPermission();
    }

    mediaStream = await navigator.mediaDevices.getUserMedia({
      video: {
        facingMode: { ideal: 'environment' },
        width: { ideal: 640 },
        height: { ideal: 400 },
        frameRate: { ideal: 30 },
      },
      audio: false,
    });
    phoneVideo.srcObject = mediaStream;
    logMsg('Rear camera active.');

    startWebSocketRelay();
    startImuListener();
  } catch (err) {
    logMsg(`Stream start error: ${err.message}`);
  }
});

btnStopStream.addEventListener('click', () => {
  if (fallbackInterval) {
    clearInterval(fallbackInterval);
    fallbackInterval = null;
  }
  if (rtcPeer) {
    rtcPeer.close();
    rtcPeer = null;
  }
  if (ws) {
    ws.close();
    ws = null;
  }
  if (mediaStream) {
    mediaStream.getTracks().forEach((t) => t.stop());
    mediaStream = null;
  }
  wsStatusBadge.className = 'status-pill';
  wsStatusText.textContent = 'Relay: Offline';
  logMsg('Stopped camera & relay.');
});

function startWebSocketRelay() {
  const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  ws = new WebSocket(`${proto}//${window.location.host}/ws?role=phone`);

  ws.onopen = async () => {
    wsStatusBadge.className = 'status-pill connected';
    wsStatusText.textContent = 'Relay: Connected';
    logMsg('Connected to signaling relay.');
    await startRtcOffer();
    startJpegFallback();
  };

  ws.onmessage = async (ev) => {
    try {
      const msg = JSON.parse(ev.data);
      if (msg.type === 'control') {
        await forwardControlToBle(msg.packet);
      } else if (msg.type === 'rtc_answer' && rtcPeer) {
        await rtcPeer.setRemoteDescription(msg.sdp);
        logMsg('WebRTC video session established!');
      } else if (msg.type === 'rtc_ice' && rtcPeer && msg.candidate) {
        await rtcPeer.addIceCandidate(msg.candidate);
      }
    } catch {
      // Ignore malformed frame
    }
  };

  ws.onclose = () => {
    wsStatusBadge.className = 'status-pill failsafe';
    wsStatusText.textContent = 'Relay: Closed';
  };
}

async function startRtcOffer() {
  if (!mediaStream || !ws) return;
  rtcPeer = new RTCPeerConnection({
    iceServers: [{ urls: 'stun:stun.l.google.com:19302' }],
  });

  mediaStream.getTracks().forEach((track) => rtcPeer.addTrack(track, mediaStream));

  rtcPeer.onicecandidate = (ev) => {
    if (ev.candidate && ws?.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'rtc_ice', candidate: ev.candidate }));
    }
  };

  const offer = await rtcPeer.createOffer();
  await rtcPeer.setLocalDescription(offer);
  ws.send(JSON.stringify({ type: 'rtc_offer', sdp: offer }));
}

function startJpegFallback() {
  // Lightweight 10 fps JPEG fallback only while WebRTC isn't yet connected
  const snapCanvas = document.createElement('canvas');
  snapCanvas.width = 320;
  snapCanvas.height = 200;
  const snapCtx = snapCanvas.getContext('2d');

  fallbackInterval = setInterval(() => {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    if (rtcPeer && rtcPeer.connectionState === 'connected') return;
    if (phoneVideo.readyState < 2) return;
    snapCtx.drawImage(phoneVideo, 0, 0, 320, 200);
    const dataUrl = snapCanvas.toDataURL('image/jpeg', 0.55);
    ws.send(JSON.stringify({ type: 'video_frame', dataUrl }));
  }, 100);
}

let lastImuSendMs = 0;
let latestCompassHeadingRad = null;
let latestCompassAccuracyDeg = 12;

function handleOrientationEvent(ev) {
  // Prefer absolute geomagnetic heading:
  //   - iOS Safari: webkitCompassHeading (degrees clockwise from Magnetic North)
  //   - Android Chrome (deviceorientationabsolute / absolute=true): alpha (degrees CCW from North)
  if (typeof ev.webkitCompassHeading === 'number' && Number.isFinite(ev.webkitCompassHeading)) {
    const cwRad = (ev.webkitCompassHeading * Math.PI) / 180;
    latestCompassHeadingRad = -cwRad; // Convert CW from North to standard CCW yaw
    latestCompassAccuracyDeg = typeof ev.webkitCompassAccuracy === 'number' && ev.webkitCompassAccuracy > 0
      ? ev.webkitCompassAccuracy
      : 10;
  } else if (typeof ev.alpha === 'number' && Number.isFinite(ev.alpha)) {
    latestCompassHeadingRad = (ev.alpha * Math.PI) / 180;
    latestCompassAccuracyDeg = ev.absolute ? 8 : 15;
  }
}

function startImuListener() {
  if (
    typeof DeviceOrientationEvent !== 'undefined' &&
    typeof DeviceOrientationEvent.requestPermission === 'function'
  ) {
    DeviceOrientationEvent.requestPermission().catch(() => {});
  }
  window.addEventListener('deviceorientationabsolute', handleOrientationEvent, true);
  window.addEventListener('deviceorientation', handleOrientationEvent, true);

  window.addEventListener('devicemotion', (ev) => {
    const now = performance.now();
    if (now - lastImuSendMs < 18) return; // ~50 Hz cap
    lastImuSendMs = now;

    const acc = ev.accelerationIncludingGravity || ev.acceleration || {};
    const rot = ev.rotationRate || {};
    const degToRad = Math.PI / 180;

    const imuSample = {
      t: now / 1000,
      gyro: {
        x: (rot.beta || 0) * degToRad,
        y: (rot.gamma || 0) * degToRad,
        z: (rot.alpha || 0) * degToRad,
      },
      accel: {
        x: acc.x || 0,
        y: acc.y || 0,
        z: acc.z || 9.81,
      },
      compassHeadingRad: latestCompassHeadingRad,
      compassAccuracyDeg: latestCompassAccuracyDeg,
    };

    const magStr = latestCompassHeadingRad !== null
      ? ` | Ψ ${(((latestCompassHeadingRad * 180) / Math.PI + 360) % 360).toFixed(0)}°`
      : '';
    phoneImuText.textContent = `ωz ${imuSample.gyro.z.toFixed(2)} rad/s | ax ${imuSample.accel.x.toFixed(2)} m/s²${magStr}`;
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'imu', data: imuSample }));
    }
  });
}
