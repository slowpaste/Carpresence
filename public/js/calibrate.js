/**
 * calibrate.html: calibrate the truck's driving camera against a ChArUco board drawn on this
 * screen (calibrate-core.js does the maths).
 *
 *   1. Screen size: match an outline to a bank card held on the screen → CSS pixels per mm, so the
 *      board's squares have a known size.
 *   2. Lens: views of the board taken automatically from the truck's camera stream while it is
 *      moved around → focal length, image centre, distortion.
 *   3. Mount: the truck on a level surface facing the screen → camera pitch, roll and yaw on the
 *      truck; position typed in from a ruler.
 *   4. Result: saved in this browser (camera-model.js reads it), copy for vehicle-spec.js.
 *
 * Frames: the same JPEG stream the cockpit and brain get (/ws?role=operator), at its own size.
 * ?synth=1: a simulated camera with a known lens and mount instead (for trying the page without
 * the truck; the true numbers are shown next to the result). &auto=1 also runs every step by
 * itself and posts the result as bench_result (headless test).
 */

import { loadOpenCv, Charuco, calibrateLens, boardPose, mountFromBoardPose } from './calibrate-core.js';
import { renderView, randomBoardPose, mountBoardPose } from './calibrate-synth.js';
import { cameraCal, saveCameraCal, clearCameraCal, normalizeCameraCal, CAL_KEY } from './camera-model.js';
import { LAYOUT } from './vehicle-spec.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const SYNTH = params.get('synth') === '1';
const AUTO = SYNTH && params.get('auto') === '1';
const SCALE_KEY = 'teleplisence.screenScale.v1';
const CARD_MM = [85.6, 53.98];
const LENS_TARGET_VIEWS = 18;
const MOUNT_VIEWS = 15;
const deg = (r) => (r * 180) / Math.PI;
const rad = (d) => (d * Math.PI) / 180;

const store = {
  get(k) { try { return JSON.parse(localStorage.getItem(k)); } catch { return null; } },
  set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* private window */ } },
};

const state = {
  step: 'screen',
  cv: null,
  board: null,
  pxPerMm: null,          // CSS px per mm on this screen
  pxPerSquare: 0,         // CSS px per board square as drawn
  squareM: 0,
  frameW: 0, frameH: 0,
  views: [],              // lens views {ids, pts, f: diversity features}
  lens: null,             // {K, dist, rms, w, h, views}
  mountSamples: [],
  mount: null,
  result: null,
  lastDet: null,          // previous detection (stillness check)
  busy: false,
  status: '',
  frames: 0,
};

// --- Screen scale ----------------------------------------------------------------------------
function screenSig() { return `${screen.width}x${screen.height}@${devicePixelRatio}`; }
{
  const s = store.get(SCALE_KEY);
  if (s && s.sig === screenSig() && s.pxPerMm > 0) state.pxPerMm = s.pxPerMm;
}
if (SYNTH && !state.pxPerMm) state.pxPerMm = 96 / 25.4;

const card = $('card');
let cardW = (state.pxPerMm || 96 / 25.4) * CARD_MM[0];
function layoutCard() {
  const st = $('stage').getBoundingClientRect();
  const h = cardW * (CARD_MM[1] / CARD_MM[0]);
  card.style.width = `${cardW}px`; card.style.height = `${h}px`;
  card.style.left = `${(st.width - cardW) / 2}px`; card.style.top = `${(st.height - h) / 2}px`;
}
{
  let drag = null;
  const grip = card.querySelector('.grip');
  grip.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, w: cardW }; grip.setPointerCapture(e.pointerId); });
  grip.addEventListener('pointermove', (e) => { if (drag) { cardW = Math.max(100, drag.w + 2 * (e.clientX - drag.x)); layoutCard(); } });
  grip.addEventListener('pointerup', () => { drag = null; });
  $('card-minus').onclick = () => { cardW -= 1; layoutCard(); };
  $('card-plus').onclick = () => { cardW += 1; layoutCard(); };
  addEventListener('keydown', (e) => {
    if (state.step !== 'screen') return;
    const d = e.shiftKey ? 5 : 0.5;
    if (e.key === 'ArrowRight' || e.key === 'ArrowUp') { cardW += d; layoutCard(); e.preventDefault(); }
    if (e.key === 'ArrowLeft' || e.key === 'ArrowDown') { cardW -= d; layoutCard(); e.preventDefault(); }
  });
  $('card-done').onclick = () => {
    state.pxPerMm = cardW / CARD_MM[0];
    store.set(SCALE_KEY, { pxPerMm: state.pxPerMm, sig: screenSig() });
    setStep('lens');
  };
}

// --- Board -------------------------------------------------------------------------------------
const boardCanvas = $('board');
let boardImg = null; // ImageData at 1 device px per board px (for the synthetic camera too)
function drawBoard() {
  if (!state.board || !state.pxPerMm) return;
  const st = $('stage').getBoundingClientRect();
  // Biggest whole board that leaves a white margin of a square and stays clear of the panel
  const panelW = window.innerWidth > 700 ? 350 : 0;
  const availW = st.width - panelW, availH = st.height;
  const pps = Math.floor(Math.min(availW / (state.board.sx + 1.4), availH / (state.board.sy + 1.4)));
  state.pxPerSquare = pps;
  state.squareM = pps / state.pxPerMm / 1000;
  const dpr = devicePixelRatio || 1;
  const devPps = Math.max(8, Math.round(pps * dpr));
  boardImg = state.board.image(devPps);
  boardCanvas.width = boardImg.width; boardCanvas.height = boardImg.height;
  boardCanvas.getContext('2d').putImageData(boardImg, 0, 0);
  boardCanvas.style.width = `${pps * state.board.sx}px`;
  boardCanvas.style.height = `${pps * state.board.sy}px`;
  boardCanvas.style.marginRight = `${panelW}px`;
}
addEventListener('resize', () => {
  const before = state.squareM;
  drawBoard(); layoutCard();
  if (before && Math.abs(state.squareM - before) > 1e-6 && state.views.length) {
    // Views taken at another square size no longer match: start the lens step again
    state.views = [];
    state.status = 'The board changed size (window resized): lens views cleared.';
  }
});
$('btn-full').onclick = () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen()).catch(() => {});

// --- Steps -------------------------------------------------------------------------------------
function setStep(s) {
  if (s !== 'screen' && !state.pxPerMm) s = 'screen';
  state.step = s;
  document.querySelectorAll('.step[data-step]').forEach((b) => {
    b.classList.toggle('on', b.dataset.step === s);
    const d = b.dataset.step;
    b.classList.toggle('done', (d === 'screen' && state.pxPerMm) || (d === 'lens' && state.lens) || (d === 'mount' && state.mount) || (d === 'result' && state.result));
  });
  document.querySelectorAll('.sec').forEach((el) => { el.style.display = el.id === `step-${s}` ? '' : 'none'; });
  card.style.display = s === 'screen' ? 'block' : 'none';
  boardCanvas.style.visibility = s === 'screen' ? 'hidden' : 'visible';
  if (s === 'screen') layoutCard();
  else drawBoard();
  if (s === 'mount') state.mountSamples = [];
  if (s === 'result') showResult();
  state.lastDet = null;
}
document.querySelectorAll('.step[data-step]').forEach((b) => { b.onclick = () => setStep(b.dataset.step); });

// Mount inputs: from the calibration in use
{
  const m = cameraCal().mount;
  $('m-x').value = Math.round(m.x * 1000);
  $('m-y').value = Math.round(m.y * 1000);
  $('m-z').value = Math.round(m.z * 1000);
}

// --- Frames ------------------------------------------------------------------------------------
const work = document.createElement('canvas');
const wctx = work.getContext('2d', { willReadFrequently: true });
const preview = $('preview');
const pctx = preview.getContext('2d');
let lastImage = null;

function onFrame(img) {
  state.frames++;
  lastImage = img;
  state.frameW = img.width; state.frameH = img.height;
  if (state.busy || !state.cv || state.step === 'screen' || state.step === 'result') { drawPreview(null); return; }
  state.busy = true;
  try {
    const det = state.board.detect(img);
    drawPreview(det);
    if (state.step === 'lens') lensFrame(det);
    else if (state.step === 'mount') mountFrame(det);
  } catch (err) {
    state.status = `detector error: ${err?.message || err}`;
  } finally {
    state.busy = false;
  }
}

function drawPreview(det) {
  if (!lastImage) return;
  const w = lastImage.width, h = lastImage.height;
  if (work.width !== w || work.height !== h) { work.width = w; work.height = h; }
  wctx.putImageData(lastImage, 0, 0);
  preview.height = Math.round((preview.width * h) / w);
  pctx.drawImage(work, 0, 0, preview.width, preview.height);
  const s = preview.width / w;
  // Coverage: every corner of every kept view (the lens step wants these out to the edges)
  if (state.step === 'lens') {
    pctx.fillStyle = 'rgba(56, 189, 248, 0.55)';
    for (const v of state.views) for (let i = 0; i < v.pts.length; i += 2) pctx.fillRect(v.pts[i] * s - 1, v.pts[i + 1] * s - 1, 2, 2);
  }
  if (det) {
    pctx.fillStyle = '#22c55e';
    for (let i = 0; i < det.pts.length; i += 2) pctx.fillRect(det.pts[i] * s - 2, det.pts[i + 1] * s - 2, 4, 4);
  }
}

/** Median corner movement since the last frame (px): a view is only taken when the camera is still. */
function stillness(det) {
  const prev = state.lastDet;
  state.lastDet = det;
  if (!det || !prev) return Infinity;
  const at = new Map();
  prev.ids.forEach((id, i) => at.set(id, i));
  const d = [];
  det.ids.forEach((id, i) => {
    const j = at.get(id);
    if (j !== undefined) d.push(Math.hypot(det.pts[i * 2] - prev.pts[j * 2], det.pts[i * 2 + 1] - prev.pts[j * 2 + 1]));
  });
  if (d.length < 6) return Infinity;
  d.sort((a, b) => a - b);
  return d[d.length >> 1];
}

// --- Lens --------------------------------------------------------------------------------------
function roughK(w, h) {
  // Starting guess for telling views apart: the calibration in use, at this frame size
  const c = cameraCal();
  return { fx: (c.K.fx * w) / c.w, fy: (c.K.fy * h) / c.h, cx: w / 2, cy: h / 2 };
}

function viewFeatures(det) {
  const w = state.frameW, h = state.frameH;
  let mx = 0, my = 0, x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  const n = det.pts.length / 2;
  for (let i = 0; i < n; i++) {
    const x = det.pts[i * 2], y = det.pts[i * 2 + 1];
    mx += x; my += y; x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
  }
  const p = boardPose(state.cv, state.board, det, roughK(w, h), { k1: 0, k2: 0, p1: 0, p2: 0, k3: 0 }, state.squareM);
  const nrm = p ? [p.R[0][2], p.R[1][2]] : [0, 0]; // board normal in the camera: tilt
  return [mx / n / w, my / n / h, Math.sqrt(((x1 - x0) * (y1 - y0)) / (w * h)), nrm[0], nrm[1]];
}

function isNewView(f) {
  for (const v of state.views) {
    const g = v.f;
    const d = Math.hypot(f[0] - g[0], f[1] - g[1]) / 0.12 + Math.abs(f[2] - g[2]) / 0.12 + Math.hypot(f[3] - g[3], f[4] - g[4]) / 0.18;
    if (d < 1) return false;
  }
  return true;
}

function lensFrame(det) {
  const still = stillness(det);
  const n = state.views.length;
  if (!det) { state.status = `Lens: ${n}/${LENS_TARGET_VIEWS} views · board not seen`; return; }
  if (det.ids.length < 10) { state.status = `Lens: ${n}/${LENS_TARGET_VIEWS} views · only ${det.ids.length} corners: get more of the board in view`; return; }
  if (still > 0.8) { state.status = `Lens: ${n}/${LENS_TARGET_VIEWS} views · hold still…`; return; }
  const f = viewFeatures(det);
  if (!isNewView(f)) { state.status = `Lens: ${n}/${LENS_TARGET_VIEWS} views · seen this one: move or tilt somewhere new`; return; }
  state.views.push({ ids: det.ids, pts: det.pts, f });
  state.status = `Lens: ${state.views.length}/${LENS_TARGET_VIEWS} views · taken ✓`;
  $('lens-solve').disabled = state.views.length < 8;
  if (state.views.length >= LENS_TARGET_VIEWS) solveLens();
}

function solveLens() {
  if (state.views.length < 8) return;
  const w = state.frameW, h = state.frameH;
  const r = calibrateLens(state.cv, state.board, state.views, w, h, state.squareM);
  state.lens = { ...r, w, h, views: r.used.length };
  const hfov = deg(2 * Math.atan(w / 2 / r.K.fx));
  state.status = `Lens solved: ${r.used.length} views, error ${r.rms.toFixed(2)} px${r.rms > 1 ? ' (high: take views again, holding still)' : ''}\n` +
    `fx ${r.K.fx.toFixed(1)} fy ${r.K.fy.toFixed(1)} · centre ${r.K.cx.toFixed(1)}, ${r.K.cy.toFixed(1)} · ${hfov.toFixed(1)}° across\n` +
    `k1 ${r.dist.k1.toFixed(4)} k2 ${r.dist.k2.toFixed(4)} p1 ${r.dist.p1.toFixed(5)} p2 ${r.dist.p2.toFixed(5)}`;
  setStep('mount');
}
$('lens-solve').onclick = solveLens;
$('lens-clear').onclick = () => { state.views = []; state.lens = null; $('lens-solve').disabled = true; };

// --- Mount -------------------------------------------------------------------------------------
let measuring = false;
$('mount-go').onclick = () => { state.mountSamples = []; measuring = true; };

function mountFrame(det) {
  const lens = state.lens || storedLens();
  if (!lens) { state.status = 'Mount: solve the lens first (step 2).'; return; }
  if (!measuring) { state.status = det ? `Mount: board seen (${det.ids.length} corners). Set the numbers, then Measure.` : 'Mount: board not seen.'; return; }
  const still = stillness(det);
  if (!det || det.ids.length < 12 || still > 0.6) { state.status = `Mount: ${state.mountSamples.length}/${MOUNT_VIEWS} · ${!det ? 'board not seen' : det.ids.length < 12 ? 'get the whole board in view' : 'hold still'}`; return; }
  const sx = state.frameW / lens.w, sy = state.frameH / lens.h;
  const K = { fx: lens.K.fx * sx, fy: lens.K.fy * sy, cx: lens.K.cx * sx, cy: lens.K.cy * sy };
  const p = boardPose(state.cv, state.board, det, K, lens.dist, state.squareM);
  if (!p) return;
  const tilt = rad(+$('m-tilt').value || 0);
  state.mountSamples.push(mountFromBoardPose(p, tilt));
  state.status = `Mount: ${state.mountSamples.length}/${MOUNT_VIEWS}`;
  if (state.mountSamples.length >= MOUNT_VIEWS) finishMount(lens);
}

function median(a) { const s = [...a].sort((x, y) => x - y); return s[s.length >> 1]; }
function spread(a) { const m = a.reduce((s, v) => s + v, 0) / a.length; return Math.sqrt(a.reduce((s, v) => s + (v - m) ** 2, 0) / a.length); }

function finishMount(lens) {
  measuring = false;
  const S = state.mountSamples;
  const pitch = median(S.map((m) => m.pitchUpRad)), roll = median(S.map((m) => m.rollRad));
  const yaw = $('m-noyaw').checked ? 0 : median(S.map((m) => m.yawRad));
  const dist = median(S.map((m) => m.distanceToScreenM));
  state.mount = {
    x: (+$('m-x').value || 0) / 1000, y: (+$('m-y').value || 0) / 1000, z: (+$('m-z').value || 0) / 1000,
    pitchUpRad: pitch, rollRad: roll, yawRad: yaw,
  };
  const sp = Math.max(spread(S.map((m) => m.pitchUpRad)), spread(S.map((m) => m.rollRad)));
  state.status = `Mount: pitch ${deg(pitch).toFixed(2)}° up, roll ${deg(roll).toFixed(2)}°, yaw ${deg(yaw).toFixed(2)}° left · ${(dist * 100).toFixed(0)} cm from the screen` +
    (deg(sp) > 0.3 ? `\nwobbly (±${deg(sp).toFixed(2)}°): was the truck still?` : '');
  state.result = {
    source: `calibrate.html ${new Date().toISOString().slice(0, 10)}`,
    w: lens.w, h: lens.h,
    K: lens.K, dist: lens.dist,
    rmsPx: +lens.rms.toFixed(3), views: lens.views, squareMm: +(state.squareM * 1000).toFixed(2),
    mount: state.mount,
    mountCheck: { screenTiltDeg: +$('m-tilt').value || 0, distanceToScreenM: +dist.toFixed(3) },
  };
  saveCameraCal(state.result);
  state.phoneCalStatus = null;
  setStep('result');
}

function storedLens() {
  const c = store.get(CAL_KEY);
  return c && c.K && c.dist ? { K: c.K, dist: c.dist, w: c.w, h: c.h, rms: c.rmsPx || 0, views: c.views || 0 } : null;
}

// --- Result ------------------------------------------------------------------------------------
function round(o) {
  return JSON.parse(JSON.stringify(o, (k, v) => (typeof v === 'number' ? +v.toPrecision(6) : v)));
}
function showResult() {
  const r = state.result || store.get(CAL_KEY);
  if (!r) { $('result').textContent = 'Nothing yet: do steps 2 and 3.'; return; }
  let text = JSON.stringify(round(r), null, 2);
  if (SYNTH) text += `\n\nsimulated truth:\n${JSON.stringify(round({ K: SYN.K, dist: SYN.dist, mount: SYN.mount }), null, 2)}`;
  $('result').textContent = text;
}
$('res-copy').onclick = async () => {
  const r = state.result || store.get(CAL_KEY);
  if (!r) return;
  const text = `export const CAMERA_CAL = ${JSON.stringify(round(r), null, 2)};\n`;
  try { await navigator.clipboard.writeText(text); state.status = 'Copied: replace "export const CAMERA_CAL = null;" in vehicle-spec.js.'; } catch { $('result').textContent = text; }
};
$('res-download').onclick = () => {
  const r = state.result || store.get(CAL_KEY);
  if (!r) return;
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify(round(r), null, 2)], { type: 'application/json' }));
  a.download = 'camera-calibration.json';
  a.click();
};
$('res-forget').onclick = () => { clearCameraCal(); state.result = null; state.phoneCalStatus = null; showResult(); };
$('res-apply-phone').onclick = () => {
  const cal = normalizeCameraCal(state.result || store.get(CAL_KEY));
  if (!cal || !state.brainAt || !state.phoneCalibration || state.ws?.readyState !== WebSocket.OPEN || performance.now()-state.brainAt > 2000) {
    state.status = 'A saved calibration and connected phone are required.'; return;
  }
  state.ws.send(JSON.stringify({ type:'brain_cmd', cmd:'cameraCalibration', cal }));
  state.status = state.phoneCalStatus = 'Applying calibration to the phone…';
};

// --- Sources -----------------------------------------------------------------------------------
// Simulated camera: a lens with some barrel distortion, mounted a little crooked
const SYN = {
  w: 640, h: 400,
  K: { fx: 492, fy: 490.5, cx: 323, cy: 196.5 },
  dist: { k1: -0.12, k2: 0.03, p1: 0.001, p2: -0.0005, k3: 0 },
  mount: { x: LAYOUT.camera[0], y: 0, z: LAYOUT.camera[2], pitchUpRad: rad(3.5), rollRad: rad(-1.2), yawRad: rad(1.5) },
  tiltDeg: 4,
};

function startSynth() {
  $('src').textContent = 'camera: simulated (synth=1)';
  let seed = 7;
  const rnd = () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
  let pose = null, poseAt = 0, k = 0;
  const K = { w: SYN.w, h: SYN.h, ...SYN.K, ...SYN.dist };
  const tick = () => {
    if (state.board && boardImg && state.step !== 'screen') {
      const B = { img: boardImg, pxPerSquare: boardImg.width / state.board.sx, squareM: state.squareM };
      const now = performance.now();
      if (state.step === 'lens' && (!pose || now - poseAt > 600)) { pose = randomBoardPose(B, rnd); poseAt = now; }
      if (state.step === 'mount') {
        $('m-tilt').value = SYN.tiltDeg;
        const bw = state.board.sx * state.squareM, bh = state.board.sy * state.squareM;
        // Board centred ahead at ~1.6 × its width, its centre a little above the lens
        const d = Math.max(0.3, bw * 1.6);
        pose = mountBoardPose(SYN.mount, [SYN.mount.x + d, bw / 2 + (rnd() - 0.5) * 0.004, SYN.mount.z + 0.02 + bh / 2], rad(SYN.tiltDeg));
      }
      if (pose) onFrame(renderView(B, K, SYN.w, SYN.h, pose, { seed: ++k }));
    }
    setTimeout(tick, 120);
  };
  tick();
}

function startLive() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  let decoding = false;
  const connect = () => {
    const ws = new WebSocket(`${proto}//${location.host}/ws?role=operator`);
    state.ws = ws;
    ws.binaryType = 'arraybuffer';
    ws.onopen = () => { $('src').textContent = 'camera: waiting for frames…'; };
    ws.onclose = () => { $('src').textContent = 'camera: disconnected, retrying…'; setTimeout(connect, 1500); };
    ws.onmessage = (e) => {
      if (typeof e.data === 'string') {
        let msg; try { msg = JSON.parse(e.data); } catch { return; }
        if (msg.type === 'brain_state') {
          state.brainAt = performance.now();
          state.phoneCalibration = normalizeCameraCal(msg.data?.cameraCalibration);
        }
        if (msg.type === 'brain_event' && msg.event === 'cameraCalibration') {
          state.status = state.phoneCalStatus = msg.ok ? (msg.persisted ? 'Phone calibration saved. Map cleared.' : 'Phone calibration applied for this session. Map cleared.') : 'Phone rejected the calibration.';
        }
        return;
      }
      if (!(e.data instanceof ArrayBuffer) || decoding) return;
      const b = new Uint8Array(e.data, 0, Math.min(2, e.data.byteLength));
      if (b[0] !== 0xff || b[1] !== 0xd8) return; // JPEG frames only (not the brain's map)
      decoding = true;
      createImageBitmap(new Blob([e.data], { type: 'image/jpeg' })).then((bmp) => {
        if (work.width !== bmp.width || work.height !== bmp.height) { work.width = bmp.width; work.height = bmp.height; }
        wctx.drawImage(bmp, 0, 0);
        bmp.close?.();
        $('src').textContent = `camera: ${work.width} × ${work.height} · ${state.frames} frames`;
        onFrame(wctx.getImageData(0, 0, work.width, work.height));
      }).catch(() => {}).finally(() => { decoding = false; });
    };
  };
  connect();
}

// --- Status + start ------------------------------------------------------------------------------
setInterval(() => {
  const targetCal = normalizeCameraCal(state.result || store.get(CAL_KEY));
  const phoneReady = state.brainAt && state.ws?.readyState === WebSocket.OPEN && performance.now()-state.brainAt <= 2000;
  const sameCal = targetCal && JSON.stringify(targetCal) === JSON.stringify(state.phoneCalibration);
  $('res-apply-phone').disabled = SYNTH || !phoneReady || !state.phoneCalibration || !targetCal || sameCal;
  $('res-phone-status').textContent = SYNTH ? 'Synthetic results stay in this browser.' :
    !targetCal ? 'Finish calibration before applying.' : !phoneReady ? 'Connect the phone to apply this calibration.' :
    !state.phoneCalibration ? 'Update the phone app before applying calibration.' :
    sameCal ? (state.phoneCalStatus || 'The phone already uses this calibration.') : (state.phoneCalStatus || 'Ready to apply to the phone.');
  const warn = state.step !== 'screen' && state.lens && state.frameW && (state.frameW !== state.lens.w || state.frameH !== state.lens.h)
    ? `\nThe stream is ${state.frameW} × ${state.frameH} but the lens was solved at ${state.lens.w} × ${state.lens.h}.` : '';
  $('status').textContent = (state.cv ? '' : 'Loading OpenCV…\n') + state.status + warn +
    (state.squareM ? `\nboard squares ${(state.squareM * 1000).toFixed(2)} mm` : '');
}, 200);

setStep(state.pxPerMm ? 'lens' : 'screen');
if (!SYNTH) startLive(); // Saved calibrations can be applied while the board detector loads.
loadOpenCv().then((cv) => {
  state.cv = cv;
  state.board = new Charuco(cv);
  drawBoard();
  setStep(state.step);
  if (SYNTH) startSynth();
  if (AUTO) runAuto();
}).catch((err) => { state.status = `${err.message}`; });

// Headless test: every step by itself, then the result vs the simulated truth
function runAuto() {
  const t0 = performance.now();
  const wait = () => {
    if (state.step === 'mount' && !measuring && !state.mount) measuring = true;
    if (state.result || performance.now() - t0 > 150000) {
      const r = state.result;
      const out = r ? {
        views: r.views, rmsPx: r.rmsPx, squareMm: r.squareMm,
        fx: [+r.K.fx.toFixed(2), SYN.K.fx], cx: [+r.K.cx.toFixed(2), SYN.K.cx], cy: [+r.K.cy.toFixed(2), SYN.K.cy],
        k1: [+r.dist.k1.toFixed(4), SYN.dist.k1], k2: [+r.dist.k2.toFixed(4), SYN.dist.k2],
        pitchUpDeg: [+deg(r.mount.pitchUpRad).toFixed(2), 3.5], rollDeg: [+deg(r.mount.rollRad).toFixed(2), -1.2], yawDeg: [+deg(r.mount.yawRad).toFixed(2), 1.5],
        savedAndRead: cameraCal().source === r.source,
        seconds: +((performance.now() - t0) / 1000).toFixed(1),
      } : { error: `timed out in step ${state.step}: ${state.status}` };
      const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
      ws.onopen = () => { ws.send(JSON.stringify({ type: 'bench_result', result: out, shots: { board: boardCanvas.toDataURL('image/png'), preview: preview.toDataURL('image/png') } })); setTimeout(() => ws.close(), 500); };
      return;
    }
    setTimeout(wait, 300);
  };
  wait();
}
