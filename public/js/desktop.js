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
import { SplatCapture } from './splat-capture.js';
import { wireCaptureUi } from './capture-ui.js';
import { setCameraCalOverride, simCameraCal, cameraCal } from './camera-model.js';

const { vslam } = window.__BRAIN__;
// ?sim=1: fed by the cockpit's simulator, whose camera is the estimated one
if (new URLSearchParams(location.search).get('sim') === '1') setCameraCalOverride(simCameraCal());
const $ = (id) => document.getElementById(id);

const capture = new SplatCapture();
vslam.colorCloud = capture;
const layers = { trajectory: true, scan: true, loops: true, camColour: true };
const ui = wireCaptureUi({ capture, layers });
window.__DESKTOP__ = { capture, layers };

let lastFrame = null;
// Frames from a tipping truck (past the brain's TIP_DEG) would colour the map with the wrong view
const COLOUR_MAX_TILT_DEG = 12;
brainHooks.onMapCleared = () => capture.clear(); // its colours were in the old map's frame
brainHooks.onFrame = ({ frame, vslam: v, scanFresh, now, tiltDeg = 0 }) => {
  lastFrame = frame;
  if (ui.active() && tiltDeg <= COLOUR_MAX_TILT_DEG) capture.update(frame, v, { t: now / 1000, scanFresh });
};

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
  if (lastFrame) { try { cctx.drawImage(lastFrame, 0, 0, cam.width, cam.height); } catch { /* frame closed */ } }
  requestAnimationFrame(draw);
})();
