/**
 * desktop.html: the truck's brain (brain.js: SLAM + navigation) on a stronger computer, plus
 * camera colours and splat capture (splat-capture.js) on the frames it maps with.
 *
 * Connects as /ws?role=brain to whatever served the page:
 *   - the phone (https://<phone>:8443/desktop.html), with the phone's own brain switched off
 *     (⚙ → SLAM: elsewhere);
 *   - or server.py, fed by the cockpit's simulator ("Be the truck for desktop.html") for testing.
 */

import { brainHooks } from './brain.js';
import { SplatCapture, cameraPose, cameraIntrinsics } from './splat-capture.js';
import { wireCaptureUi } from './capture-ui.js';
import { setCameraCalOverride, simCameraCal, cameraCal } from './camera-model.js';
import { LiveSplatClient, SplatReceiver } from './live-splat.js';
import { SplatView, cloudToSplats } from './splat-view.js';
import { distortToPixel } from './camera-model.js';

const { vslam } = window.__BRAIN__;
// ?sim=1: fed by the cockpit's simulator, whose camera is the estimated one
if (new URLSearchParams(location.search).get('sim') === '1') setCameraCalOverride(simCameraCal());
const $ = (id) => document.getElementById(id);

const capture = new SplatCapture();
vslam.colorCloud = capture;
const layers = { trajectory: true, scan: true, loops: true, camColour: true };
const ui = wireCaptureUi({ capture, layers });
window.__DESKTOP__ = { capture, layers };
const TOF_CAL_KEY = new URLSearchParams(location.search).get('sim') === '1' ? 'carpresence.tof8Cal.sim.v1' : 'carpresence.tof8Cal.v1';
try {
  const saved = JSON.parse(localStorage.getItem(TOF_CAL_KEY));
  if (saved && ['yawDeg','pitchDeg','offsetMm','fovDeg'].every(k => Number.isFinite(saved[k]))) {
    vslam.tofCalibration = saved; vslam.tofFovAuto = saved.autoFov !== false;
  }
} catch { /* use the mount defaults */ }
for (const [id,key] of [['tof-yaw','yawDeg'],['tof-pitch','pitchDeg'],['tof-height','offsetMm'],['tof-fov','fovDeg']]) $(id).value = vslam.tofCalibration[key];
$('tof-auto-fov').checked = vslam.tofFovAuto !== false;
$('tof-fov').disabled = $('tof-auto-fov').checked;
$('tof-auto-fov').addEventListener('change', () => { $('tof-fov').disabled = $('tof-auto-fov').checked; });
$('tof-apply').addEventListener('click', () => {
  const fields = [['tof-yaw','yawDeg'],['tof-pitch','pitchDeg'],['tof-height','offsetMm'],['tof-fov','fovDeg']];
  if (fields.some(([id]) => !$(id).reportValidity())) return;
  const cal = Object.fromEntries(fields.map(([id,key]) => [key, Number($(id).value)]));
  cal.autoFov = $('tof-auto-fov').checked;
  vslam.tofCalibration = cal; vslam.tofFovAuto = cal.autoFov;
  localStorage.setItem(TOF_CAL_KEY, JSON.stringify(cal));
  capture.clear(); // prior depth points were reconstructed using the previous extrinsics
});

let lastFrame = null;
let depthPoints = [], depthAt = -1e9;
// Frames from a tipping truck (past the brain's TIP_DEG) would colour the map with the wrong view
const COLOUR_MAX_TILT_DEG = 12;
brainHooks.onMapCleared = () => capture.clear(); // its colours were in the old map's frame
brainHooks.onFrame = ({ frame, vslam: v, scanFresh, now, frameId, frameAgeMs, tiltDeg = 0 }) => {
  lastFrame = frame;
  if (scanFresh) {
    const points = [];
    for (let i=0; i<v.lastScanWorld.length; i+=5) if (v.lastScanWorld[i+4] === 2) points.push(v.lastScanWorld.slice(i,i+3));
    if (points.length) { depthPoints = points; depthAt = now; }
  }
  if (ui.active() && tiltDeg <= COLOUR_MAX_TILT_DEG) capture.update(frame, v, { t: now / 1000, scanFresh, frameId, frameAgeMs });
};

const showStatus = s => { $('splat-status').textContent = s.error || `${s.phase} · ${s.frames || 0} frames · ${(s.splats || 0).toLocaleString()} splats · batch ${s.batches || 0}`; };
const live = new LiveSplatClient(capture, showStatus);
let view = null, receiver = null;
$('btn-live-splat').addEventListener('click', async () => {
  const button = $('btn-live-splat'); button.disabled = true;
  try {
    if (live.active) await live.stop(); else await live.start();
    button.textContent = live.active ? 'Pause live mapping' : 'Start live mapping';
    live.tick();
  } catch (e) { showStatus({ error: e.message }); }
  finally { button.disabled = false; }
});
$('map-layer').addEventListener('change', () => {
  const mode = $('map-layer').value;
  try {
    if (mode !== 'map' && !view) { view = new SplatView($('splat-map')); receiver = new SplatReceiver(view, showStatus); }
    if (receiver) { receiver.setEnabled(mode === 'trained'); view.clear(); }
    $('map').style.display = mode === 'map' ? 'block' : 'none';
    $('splat-map').style.display = mode === 'map' ? 'none' : 'block';
    refreshSplats();
  } catch (e) { showStatus({ error: e.message }); $('map-layer').value = 'map'; }
});
function refreshSplats() {
  const depth = vslam.tof8Stats;
  $('depth-status').textContent = depth && performance.now()-depth.at<1000 ? `8×8 depth: ${depth.valid}/64 valid zones` : '8×8 depth: waiting for sensor';
  if ($('tof-auto-fov').checked) $('tof-fov').value = vslam.tofCalibration.fovDeg;
  if (!view) return;
  const mode = $('map-layer').value;
  if (mode === 'trained') receiver.poll();
  if (mode === 'painted') {
    const s = capture.liveSnapshot(160, 40000);
    view.setData(cloudToSplats(s.measured, s.floor), !view.count);
  }
}
setInterval(() => { live.tick(); refreshSplats(); }, 2000);
window.__DESKTOP__.live = live;

// Commands straight into this brain (the same ones a cockpit sends as brain_cmd)
$('btn-explore').addEventListener('click', () => { if (!vslam.autoExplore) vslam.startAutoExplore(); });
$('btn-stop').addEventListener('click', () => vslam.clearGoal());

// Map: 3D, following the truck
const map = $('map');
const mctx = map.getContext('2d');
vslam.setMap3DMode(true);
vslam.setMapViewMode('follow');
let drag = null;
map.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, y: e.clientY }; map.setPointerCapture(e.pointerId); map.style.cursor = 'grabbing'; });
map.addEventListener('pointermove', (e) => {
  if (!drag) return;
  vslam.orbit3DMapByPixels(e.clientX - drag.x, e.clientY - drag.y);
  drag = { x: e.clientX, y: e.clientY };
});
map.addEventListener('pointerup', () => { drag = null; map.style.cursor = 'grab'; });
map.addEventListener('wheel', (e) => { e.preventDefault(); vslam.zoomMap(Math.exp(e.deltaY * 0.0015)); }, { passive: false });

const cam = $('cam');
const cctx = cam.getContext('2d');

(function draw() {
  const r = map.getBoundingClientRect();
  const w = Math.max(200, Math.round(r.width));
  const h = Math.max(200, Math.round(r.height));
  if (map.width !== w || map.height !== h) { map.width = w; map.height = h; }
  try { vslam.renderTopDownMap(mctx, w, h, { layers }); } catch (err) { console.error(err); }
  if (view && $('map-layer').value !== 'map') {
    view.draw();
    const p = view.project([vslam.pose.x,vslam.pose.y,(vslam.pose.z||0)+.05]);
    const marker = $('splat-vehicle');
    marker.hidden = !p;
    if(p) { marker.style.left = `${p[0]*100}%`; marker.style.top = `${p[1]*100}%`; }
  } else $('splat-vehicle').hidden = true;
  if (lastFrame) { try { cctx.drawImage(lastFrame, 0, 0, cam.width, cam.height); } catch { /* frame closed */ } }
  if ($('depth-dots').checked && performance.now()-depthAt<500) {
    const C = cameraPose(vslam.pose,vslam.attitude), K = cameraIntrinsics(cam.width,cam.height);
    for (const p of depthPoints) {
      const d=p.map((x,i)=>x-C.C[i]), z=d.reduce((a,x,i)=>a+x*C.fwd[i],0);
      if (z<.06) continue;
      const [u,v]=distortToPixel(d.reduce((a,x,i)=>a+x*C.right[i],0)/z,d.reduce((a,x,i)=>a+x*C.down[i],0)/z,K);
      if(u<0||v<0||u>=cam.width||v>=cam.height)continue;
      cctx.fillStyle=`hsl(${Math.min(220,z*110)},100%,60%)`;cctx.beginPath();cctx.arc(u,v,2.5,0,Math.PI*2);cctx.fill();
    }
  }
  requestAnimationFrame(draw);
})();
