/**
 * VR view (vr.html): the brain's map as a 3D point cloud, the truck, its trail and the live camera,
 * in WebXR (immersive-vr) or a flat mouse-driven fallback.
 *
 * Scene graph (three.js is y-up; the robot frame is x forward, y left, z up):
 *
 *   scene
 *    ├ worldRoot       the whole world → user transform (the only thing view modes change)
 *    │  └ mapFrame     rotation.x = -90°: children use robot world coordinates directly
 *    │     ├ cloud, trail, plan, grid, truck
 *    │     └ projection (camera frame on its image plane, at the TRUE camera pose of that frame)
 *    ├ camera          (flat mode: the dashboard rides on it as a HUD)
 *    ├ dashboard       (XR: floats in front of the user; grip it to move it)
 *    └ controllers, grips, hands
 *
 * View modes (compass on the dashboard toggles god ↔ driver):
 *   god       tabletop: the world floats in front of you. Grip one controller to drag/turn it, both
 *             to scale/turn it; thumbstick turns (x) and scales (y).
 *   driver    your head sits at the truck's camera (worldRoot = anchor · scale · (Z · camera)⁻¹):
 *     smooth  (default) follows a low-pass filtered, levelled truck pose: the truck's bounce and
 *             jitter show as the camera projection moving around you while you stay still
 *     locked  follows the true position and heading, levelled (no pitch / roll on your head)
 *     raw     follows the true camera including pitch and roll (can cause motion sickness)
 *   In every mode the projection stays at the true camera pose, so it lines up with the map.
 *
 * Driving (vr-drive.js; the same control frames / assisted requests the cockpit sends):
 *   right trigger forward, left trigger reverse / brake, left stick steers. A trigger pulled while
 *   its ray is on the dashboard clicks instead. Point a ray at the ground and press A / X to send
 *   the truck there (brain goal). B: E-STOP on/off. Y: dashboard on/off. Right stick: the view
 *   (god: turn / scale the world; driver: snap turn). Driver view: grip and move the hand to raise /
 *   lower your view above the truck (the world follows the hand, as in god view), for a better look
 *   at the cloud; you stay at the truck. Driver views show only the outline of the truck's base on
 *   the ground and no camera frustum. Right thumbstick click: straight rays or arcs (a thrown
 *   object's path) that land on the ground without having to aim at it; with arcs, right stick
 *   forward / back throws further / shorter (instead of scaling the world in god view).
 *   Flat view: W A S D / arrows or a gamepad (as in the cockpit), Space E-STOP, Shift+click or G on
 *   the map sends a goal.
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { XRControllerModelFactory } from 'three/addons/webxr/XRControllerModelFactory.js';
import { XRHandModelFactory } from 'three/addons/webxr/XRHandModelFactory.js';
import { VrLink, FRAME_POSE_LAG_MS } from './vr-data.js';
import { TruckModel, CameraProjection, Polyline } from './vr-world.js';
import { PointCloud } from './vr-cloud.js';
import { VrSplat, vrCutUniforms, setVrCut } from './vr-splat.js';
import { DioramaWorker, voxelWalls } from './map-cutaway.js';
import { Dashboard, DASH_H_M, DASH_W_M } from './vr-dash.js';
import { cameraCal, forFrame, mountAxes, setCameraCalOverride, simCameraCal } from './camera-model.js';
import { cameraPose } from './splat-capture.js';
import { VrDriver } from './vr-drive.js';
import { GamepadController } from './gamepad.js';
import { drawTofZoneOverlay } from './tof-overlay.js';

/** Mount once inside the cockpit without opening a second connection. */
export function mountVR(options = {}) {
let active = true;
// Unlit scene in display (sRGB) values end to end: no colour conversions anywhere
THREE.ColorManagement.enabled = false;

const params = new URLSearchParams(location.search);
if (params.get('sim') === '1') setCameraCalOverride(simCameraCal('real'));
// ?test=1 (vrtest.html): collect console errors (shader compile errors only go there)
const consoleErrors = [];
if (params.get('test') === '1') {
  const orig = console.error.bind(console);
  console.error = (...a) => { consoleErrors.push(a.map(String).join(' ').slice(0, 400)); orig(...a); };
}

const RENDER_DELAY_MS = 150;     // sample the pose history this far back (brain_state is ~10 Hz, jittery)
const GOD_SCALES = [1 / 50, 1 / 20, 1 / 10, 1 / 5, 1 / 2, 1];
const DRIVER_SCALES = [1, 4, 16];
const TAUS = [0.3, 0.8, 2];
const OPACITIES = [0.3, 0.6, 0.85, 1];
const DISTANCES = [0.5, 1, 1.5, 2, 4];
const SIZES = [0.03, 0.045, 0.07];
const VARIANTS = ['smooth', 'locked', 'raw'];
const VARIANT_LABEL = { smooth: 'smoothed', locked: 'locked, level', raw: 'raw (bounces)' };
const SETTINGS_KEY = 'teleplisence.vr.v2';

const ui = {
  mode: 'god', variant: 'smooth', view: 'map', proj: false, opacity: 1, projDist: 1.5, colour: 'camera', tof: true,
  cutaway: true,      // the walls on the side you look in from, lowered (map-cutaway.js dollhouse)
  trail: true, floor: true, tau: 0.8, driverScale: 1, pointSize: 0.045, drive: true,
  driverLift: 0,      // driver view: your eyes this far above the truck's camera (m, your scale)
  pointer: 'arc',     // 'arc' | 'straight' (right thumbstick click): how rays reach the ground (goals)
  arcSpeed: 5,        // arc launch speed (m/s, scene): right stick forward throws further
};
try { Object.assign(ui, JSON.parse(localStorage.getItem(SETTINGS_KEY) || '{}')); } catch { /* defaults */ }
// The camera picture is opaque now, as on the 3D map (it was 85% by default): once, for saved settings
if (!ui.opaqueV3) { ui.opacity = 1; ui.opaqueV3 = true; }
ui.view='map';ui.proj=true;
if (params.get('mode')) ui.mode = params.get('mode') === 'driver' ? 'driver' : 'god';
if (VARIANTS.includes(params.get('variant'))) ui.variant = params.get('variant');
const save = () => { try { localStorage.setItem(SETTINGS_KEY, JSON.stringify(ui)); } catch { /* private mode */ } };
const cycle = (list, v) => list[(list.indexOf(v) + 1) % list.length];

// ---- Renderer, scene ------------------------------------------------------------------------

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.outputColorSpace = THREE.LinearSRGBColorSpace;
renderer.xr.enabled = true;
(options.host || document.getElementById('stage')).appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x05080f);
const camera = new THREE.PerspectiveCamera(60, window.innerWidth / window.innerHeight, 0.01, 200);
scene.add(camera);

const worldRoot = new THREE.Group();
worldRoot.matrixAutoUpdate = false;
scene.add(worldRoot);
const mapFrame = new THREE.Group();
mapFrame.rotation.x = -Math.PI / 2;
worldRoot.add(mapFrame);
const Z_UP = new THREE.Matrix4().makeRotationX(-Math.PI / 2);

const frameCanvas = document.createElement('canvas');
frameCanvas.width = 640;
frameCanvas.height = 400;
const frameCtx = frameCanvas.getContext('2d');
const frameTex = new THREE.CanvasTexture(frameCanvas);
frameTex.generateMipmaps = false;
frameTex.minFilter = THREE.LinearFilter;

const link = options.link || new VrLink();
const driver = options.driver || new VrDriver(link);
driver.enabled = ui.drive;
if(!options.driver)link.onJson = (msg) => driver.onMessage(msg);
const pad = options.pad || new GamepadController();
const cloud = new PointCloud();
const colours = link.capture;
const truck = new TruckModel();
const proj = new CameraProjection(frameTex);
const trail = new Polyline(0x38bdf8);
const plan = new Polyline(0x7dd3fc, { dashed: true });
const grid = new THREE.GridHelper(16, 32, 0x334155, 0x1e293b);
grid.rotation.x = Math.PI / 2; // GridHelper lies in its x-z plane → robot x-y
grid.material.transparent = true;
grid.material.opacity = 0.5;
// The cutaway (shared by the cloud and the splat), the splat's Gaussians, the solid truck and trailer
const cutU = vrCutUniforms();
cloud.useCut(cutU);
// the dollhouse cutaway: the splat's walls and floor (given when placed) and the map's own (refreshed below)
const diorama = new DioramaWorker();
let wallsAt = -1e9;
const splat = new VrSplat({ shared: options.splat || null, cut: cutU, diorama });
truck.loadSolid(new URL('../models/truck-mesh.tms', import.meta.url).href);
mapFrame.add(grid, cloud.floorPoints, cloud.points, trail.line, plan.line, truck.group, truck.trailer, truck.footprint, truck.sensors, proj.group, splat.mesh);

// Goal markers (robot coordinates): where a ray points on the ground, and the goal sent
function ringMarker(color, r) {
  const g = new THREE.Group();
  const ring = new THREE.Mesh(new THREE.RingGeometry(r * 0.75, r, 40), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthTest: false }));
  ring.renderOrder = 25;
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.06, r * 0.06, r * 2.5, 8), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.7, depthTest: false }));
  pole.rotation.x = Math.PI / 2; // cylinder along y → along robot z
  pole.position.z = r * 1.25;
  pole.renderOrder = 25;
  g.add(ring, pole);
  g.visible = false;
  return g;
}
const aimMarker = ringMarker(0xfacc15, 0.12);
const goalMarker = ringMarker(0x22c55e, 0.16);
mapFrame.add(aimMarker, goalMarker);
const MAX_AIM_M = 25;

/** A ray (scene coordinates) onto the ground under the truck → robot x, y, z, or null. */
function groundHit(origin, dir) {
  const toMap = worldRoot.matrix.clone().multiply(Z_UP).invert();
  const o = origin.clone().applyMatrix4(toMap);
  const d = origin.clone().add(dir).applyMatrix4(toMap).sub(o);
  const gz = pTrueNow?.z || 0;
  // Either side of the ground: in driver view at 1:1 your hands are below the truck's floor
  if (Math.abs(d.z) < 1e-6) return null;
  const t = (gz - o.z) / d.z;
  if (t <= 0) return null;
  const p = o.addScaledVector(d, t);
  const ref = pTrueNow || { x: 0, y: 0 };
  if (Math.hypot(p.x - ref.x, p.y - ref.y) > MAX_AIM_M) return null;
  return { x: p.x, y: p.y, z: gz };
}
function sendGoal(g) {
  if (!g) return false;
  const sent=driver.goTo(g.x, g.y);
  dash.dirty = true;
  return sent;
}

// ---- View state ------------------------------------------------------------------------------

const anchor = { pos: new THREE.Vector3(0, 1.3, 0), yaw: 0 }; // the user's "seat" (head at recentre)
const godM = new THREE.Matrix4();
let godInit = false, godTouched = false;
let godScaleIdx = 2;
const smooth = { p: null };
const flatLook = { yaw: 0, pitch: 0 };
let shownFrame = null, frameK = null, camPoseFrame = null, lastOverlayKey = '';
let lastColourStamp = '';
let lastCloudSeq = -1, lastCloudBuild = -1e9, cloudDirty = true, lastPlanStates = -1;
let needRecenter = 0;
let pTrueNow = null;

const anchorMatrix = (out = new THREE.Matrix4()) =>
  out.makeRotationY(anchor.yaw).setPosition(anchor.pos);

/** The point the tabletop world is centred on, in front of and below the user's seat. */
function godPivot() {
  return new THREE.Vector3(0, -0.5, -0.9).applyAxisAngle(new THREE.Vector3(0, 1, 0), anchor.yaw).add(anchor.pos);
}

function resetGod() {
  const b = cloud.bounds;
  const p = pTrueNow || { x: 0, y: 0, z: 0 };
  const c = b ? new THREE.Vector3((b.minX + b.maxX) / 2, (b.minY + b.maxY) / 2, link.vslam.voxelMap.defaultGround || 0)
    : new THREE.Vector3(p.x, p.y, p.z || 0);
  const extent = b ? Math.max(b.maxX - b.minX, b.maxY - b.minY, 1.5) : 3;
  const s = THREE.MathUtils.clamp(1.1 / extent, 0.02, 1);
  godScaleIdx = GOD_SCALES.reduce((best, v, i) => (Math.abs(Math.log(v / s)) < Math.abs(Math.log(GOD_SCALES[best] / s)) ? i : best), 0);
  const zc = c.clone().applyMatrix4(Z_UP);
  // Robot +x (three +X after Z_UP) turned to point away from the user
  godM.makeTranslation(-zc.x, -zc.y, -zc.z)
    .premultiply(new THREE.Matrix4().makeScale(s, s, s))
    .premultiply(new THREE.Matrix4().makeRotationY(anchor.yaw + Math.PI / 2))
    .premultiply(new THREE.Matrix4().setPosition(godPivot()));
  godInit = true;
  godTouched = false;
  if (!renderer.xr.isPresenting) {
    flatOrbit.target.copy(godPivot());
    flatOrbit.pos.copy(godPivot()).add(new THREE.Vector3(0, 0.7, 1.1).applyAxisAngle(new THREE.Vector3(0, 1, 0), anchor.yaw));
    if (ui.mode === 'god') { camera.position.copy(flatOrbit.pos); controls.target.copy(flatOrbit.target); controls.update(); }
  }
}

/** Scale the tabletop world about the pivot by factor f (and turn it by dyaw). */
function godAbout(pivot, f, dyaw = 0) {
  const cur = new THREE.Vector3().setFromMatrixScale(godM).x;
  f = THREE.MathUtils.clamp(cur * f, 0.004, 2) / cur;
  godM.premultiply(new THREE.Matrix4().makeTranslation(-pivot.x, -pivot.y, -pivot.z))
    .premultiply(new THREE.Matrix4().makeRotationY(dyaw))
    .premultiply(new THREE.Matrix4().makeScale(f, f, f))
    .premultiply(new THREE.Matrix4().makeTranslation(pivot.x, pivot.y, pivot.z));
  godTouched = true;
}

function updateSmooth(p, dt) {
  if (!p) return;
  const s = smooth.p;
  if (!s || Math.hypot(p.x - s.x, p.y - s.y) > 1.5 || Math.abs(p.theta - s.theta) > 2) { smooth.p = { ...p }; return; }
  const a = 1 - Math.exp(-dt / ui.tau);
  for (const k of ['x', 'y', 'z', 'theta']) s[k] += (p[k] - s[k]) * a;
}

/**
 * The driver's head frame in robot coordinates as a matrix with three's camera axes
 * (X right, Y up, Z back), for the current variant. null without a pose.
 */
function driverHeadMatrix(out = new THREE.Matrix4()) {
  const pT = pTrueNow;
  if (!pT) return null;
  const V3 = (a) => new THREE.Vector3(a[0], a[1], a[2]);
  if (ui.variant === 'raw') {
    const cp = cameraPose(pT, pT);
    const right = V3(cp.right), up = V3(cp.down).negate(), back = V3(cp.fwd).negate();
    return out.makeBasis(right, up, back).setPosition(V3(cp.C));
  }
  const p = ui.variant === 'smooth' && smooth.p ? smooth.p : pT;
  const m = cameraCal().mount;
  const ax = mountAxes({ ...m, pitchUpRad: 0, rollRad: 0 });
  const ct = Math.cos(p.theta), st = Math.sin(p.theta);
  const rot = (x, y, z) => new THREE.Vector3(x * ct - y * st, x * st + y * ct, z);
  const fwd = rot(...ax.fwd).setZ(0).normalize();
  const up = new THREE.Vector3(0, 0, 1);
  const back = fwd.clone().negate();
  const right = new THREE.Vector3().crossVectors(up, back);
  const C = rot(m.x, m.y, m.z).add(new THREE.Vector3(p.x, p.y, p.z || 0));
  return out.makeBasis(right, up, back).setPosition(C);
}

function setMode(mode, variant) {
  if (variant) ui.variant = variant;
  const changed = mode !== ui.mode;
  if (changed && !renderer.xr.isPresenting && mode === 'driver') { flatOrbit.pos.copy(camera.position); flatOrbit.target.copy(controls.target); }
  ui.mode = mode;
  if (mode === 'god' && !godInit) resetGod();
  if (changed && !renderer.xr.isPresenting) {
    controls.enabled = mode === 'god';
    if (mode === 'god') { camera.position.copy(flatOrbit.pos); controls.target.copy(flatOrbit.target); controls.update(); }
  }
  save();
  dash.dirty = true;
}

const toggleMode = () => setMode(ui.mode === 'god' ? 'driver' : 'god');

function resetView() {
  setLift(0);
  save();
  if (renderer.xr.isPresenting) recenter();
  else { anchor.pos.set(0, 1.3, 0); anchor.yaw = 0; flatLook.yaw = 0; flatLook.pitch = 0; }
  if (ui.mode === 'god') resetGod();
  placeDash();
}

/** XR: the seat becomes where the head is now, facing where it looks (yaw only). */
function recenter() {
  const xrCam = renderer.xr.getCamera();
  const pos = new THREE.Vector3().setFromMatrixPosition(xrCam.matrixWorld);
  if (pos.lengthSq() === 0) { needRecenter = 2; return; }
  const f = new THREE.Vector3(0, 0, -1).transformDirection(xrCam.matrixWorld);
  anchor.pos.copy(pos);
  anchor.yaw = Math.atan2(-f.x, -f.z);
}

// ---- Dashboard --------------------------------------------------------------------------------

const onOff = (v) => (v ? 'on' : 'off');
const dash = new Dashboard(frameTex, {
  onCompass: toggleMode,
  info: () => {
    const p = pTrueNow;
    const st = link.status();
    const lines = [
      `${cloud.nVox} voxels${ui.floor ? ` + ${cloud.nFloor} floor` : ''}${ui.colour === 'camera' ? ` (${cloud.coloured || 0} coloured)` : ''}`,
      `frames ${link.counts.frames}`,
      p ? `pose ${p.x.toFixed(2)}, ${p.y.toFixed(2)} m` : 'no pose',
      driver.label, link.brain?.navigationResult || '',
      splat.show ? `splat: ${splat.note}` : '',
    ];
    return {
      mode: ui.mode,
      modeLabel: ui.mode === 'god' ? 'GOD VIEW (tabletop)' : `DRIVER · ${VARIANT_LABEL[ui.variant]}`,
      status: st, lines, controllers: renderer.xr.isPresenting ? controllerInfo() : [], heading: p ? p.theta : null, hasFrame: Boolean(shownFrame),showCamera:false,recovery:options.recovery?.status(),
    };
  },
  buttons: [
    {id:'clear-map',label:()=> 'Clear map',onClick:()=>options.clearMap?.()},
    {id:'recover',label:()=>options.recovery?.label() || 'Vehicle upright',
      active:()=>Boolean(options.recovery?.needed()),onClick:()=>options.recovery?.resume()},
    { id: 'opacity', label: () => `Opacity\n${Math.round(ui.opacity * 100)}%`, onClick: () => { ui.opacity = cycle(OPACITIES, ui.opacity); save(); } },
    { id: 'dist', label: () => `Camera sphere\n${ui.projDist} m`, onClick: () => { ui.projDist = cycle(DISTANCES, ui.projDist); save(); } },
    { id: 'colour', label: () => `Colours\n${ui.colour}`, active: () => ui.colour === 'camera', onClick: () => { ui.colour = ui.colour === 'height' ? 'camera' : 'height'; cloudDirty=true; save(); } },
    { id: 'trail', label: () => `Trail\n${onOff(ui.trail)}`, active: () => ui.trail, onClick: () => { ui.trail = !ui.trail; save(); } },
    { id: 'variant', label: () => `Driver view\n${ui.variant}`, active: () => ui.mode === 'driver', onClick: () => { setMode('driver', cycle(VARIANTS, ui.variant)); } },
    { id: 'tau', label: () => `Smoothing\n${ui.tau} s`, onClick: () => { ui.tau = cycle(TAUS, ui.tau); save(); } },
    {
      id: 'scale',
      label: () => (ui.mode === 'god' ? `World scale\n1:${Math.round(1 / new THREE.Vector3().setFromMatrixScale(godM).x)}` : `Driver scale\n${ui.driverScale}×`),
      onClick: () => {
        if (ui.mode === 'god') {
          godScaleIdx = (godScaleIdx + 1) % GOD_SCALES.length;
          godAbout(godPivot(), GOD_SCALES[godScaleIdx] / new THREE.Vector3().setFromMatrixScale(godM).x);
        } else { ui.driverScale = cycle(DRIVER_SCALES, ui.driverScale); save(); }
      },
    },
    { id: 'floor', label: () => `Floor\n${onOff(ui.floor)}`, active: () => ui.floor, onClick: () => { ui.floor = !ui.floor; cloudDirty = true; save(); } },
    { id: 'size', label: () => `Point size\n${(ui.pointSize * 100).toFixed(1)} cm`, onClick: () => { ui.pointSize = cycle(SIZES, ui.pointSize); save(); } },
    { id: 'reset', label: () => 'Reset view', onClick: resetView },
    { id: 'drive', label: () => `Drive here\n${onOff(ui.drive)}`, active: () => ui.drive, onClick: () => { ui.drive = !ui.drive; driver.enabled = ui.drive; save(); } },
    { id: 'estop', label: () => (driver.estop ? 'E-STOP\non: tap to clear' : 'E-STOP'), danger: () => true, active: () => driver.estop, onClick: () => driver.toggleEstop() },
    { id: 'crawl', label: () => `Speed\n${driver.crawl ? 'slow (crawl)' : 'fast'}`, active: () => driver.crawl, onClick: () => { driver.crawl = !driver.crawl; driver.brainCmd({ cmd: 'config', crawl: driver.crawl }); } },
    { id: 'explore', label: () => `Explore\n${link.brain?.autoExplore ? 'on' : 'off'}`, active: () => Boolean(link.brain?.autoExplore), onClick: () => driver.explore() },
    { id: 'stopgoal', label: () => 'Stop\nautonomy', onClick: () => driver.stopAutonomy() },
    { id: 'honk', label: () => 'Honk', onClick: () => driver.honk() },
    { id: 'lift', label: () => `View height\n${ui.driverLift >= 0 ? '+' : ''}${ui.driverLift.toFixed(2)} m · tap: 0`, active: () => ui.driverLift !== 0, onClick: () => { setLift(0); save(); } },
    { id: 'liftup', label: () => 'View\nup 0.25 m', onClick: () => { setLift(ui.driverLift + 0.25); save(); } },
    { id: 'liftdown', label: () => 'View\ndown 0.25 m', onClick: () => { setLift(ui.driverLift - 0.25); save(); } },
    { id: 'tof', label: () => `8×8 zones\n${onOff(ui.tof)}`, active: () => ui.tof, onClick: () => {ui.tof=!ui.tof;save();} },
    { id: 'splat', label: () => `Splat\n${!splat.show ? 'off' : splat.count ? 'on' : 'on · not shown'}`, active: () => splat.show, onClick: () => { splat.setShow(!splat.show); } },
    { id: 'cutaway', label: () => `Cut walls\n${onOff(ui.cutaway)}`, active: () => ui.cutaway, onClick: () => { ui.cutaway = !ui.cutaway; save(); } },
    { id:'follow',label:()=>`Follow\n${link.brain?.follow?.active?'on':'off'}`,active:()=>Boolean(link.brain?.follow?.active),onClick:()=>driver.follow() },
    { id:'assist',label:()=>`Driving assist\n${onOff(driver.aids.settings.assist)}`,active:()=>driver.aids.settings.assist,
      onClick:()=>{driver.aids.settings.assist=!driver.aids.settings.assist;driver.aids.save();} },
  ],
});
camera.add(dash.group);

/** XR: in front of and below the seat, tilted up toward the face. Flat: HUD, bottom right. */
function placeDash() {
  const g = dash.group;
  if (renderer.xr.isPresenting) {
    if (g.parent !== scene) scene.add(g);
    g.position.copy(new THREE.Vector3(0, -0.42, -0.42).applyAxisAngle(new THREE.Vector3(0, 1, 0), anchor.yaw).add(anchor.pos));
    g.quaternion.setFromEuler(new THREE.Euler(-Math.PI / 4, anchor.yaw, 0, 'YXZ'));
    g.scale.setScalar(1);
  } else {
    if (g.parent !== camera) camera.add(g);
    const d = 0.5, halfH = d * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)), halfW = halfH * camera.aspect;
    const s = Math.min(0.75 * halfH / DASH_H_M, 0.55 * halfW / DASH_W_M);
    g.scale.setScalar(s);
    g.position.set(halfW - (DASH_W_M * s) / 2 - 0.01, -halfH + (DASH_H_M * s) / 2 + 0.01, -d);
    g.quaternion.identity();
  }
}

// ---- Flat (mouse) controls ---------------------------------------------------------------------

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
const flatOrbit = { pos: new THREE.Vector3(0, 2, 1.3), target: new THREE.Vector3(0, 0.8, -0.9) };
camera.position.copy(flatOrbit.pos);
controls.target.copy(flatOrbit.target);
const raycaster = new THREE.Raycaster();
let mouseHit = null;
const pointer = { down: null, last: null };

function mouseRay(ev) {
  const r = renderer.domElement.getBoundingClientRect();
  raycaster.setFromCamera(new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1), camera);
  return dash.group.visible ? raycaster.intersectObject(dash.mesh)[0] || null : null;
}

renderer.domElement.addEventListener('pointerdown', (ev) => {
  pointer.down = { x: ev.clientX, y: ev.clientY };
  pointer.last = { ...pointer.down };
  const hit = mouseRay(ev);
  pointer.onDash = Boolean(hit);
  if (hit) controls.enabled = false; // clicks on the dash never orbit or look
});
renderer.domElement.addEventListener('pointermove', (ev) => {
  mouseHit = mouseRay(ev);
  if (pointer.down && !pointer.onDash && ui.mode === 'driver' && !renderer.xr.isPresenting) {
    flatLook.yaw -= (ev.clientX - pointer.last.x) * 0.004;
    flatLook.pitch = THREE.MathUtils.clamp(flatLook.pitch - (ev.clientY - pointer.last.y) * 0.004, -1.4, 1.4);
  }
  if (pointer.down) pointer.last = { x: ev.clientX, y: ev.clientY };
});
function mouseGround(ev) {
  const r = renderer.domElement.getBoundingClientRect();
  raycaster.setFromCamera(new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1), camera);
  return groundHit(raycaster.ray.origin.clone(), raycaster.ray.direction.clone());
}
let lastMouseEv = null;
renderer.domElement.addEventListener('pointermove', (ev) => { lastMouseEv = ev; });
window.addEventListener('pointerup', (ev) => {
  if(!active)return;
  if (pointer.down && Math.hypot(ev.clientX - pointer.down.x, ev.clientY - pointer.down.y) < 5) {
    const hit = mouseRay(ev);
    if (hit) dash.click(hit.uv);
    else if (ev.shiftKey) sendGoal(mouseGround(ev));
  }
  pointer.down = null;
  controls.enabled = ui.mode === 'god' && !renderer.xr.isPresenting;
});
// Flat driver view: the wheel raises / lowers the view (the grip's job in VR)
renderer.domElement.addEventListener('wheel', (ev) => {
  if (ui.mode !== 'driver' || renderer.xr.isPresenting) return;
  ev.preventDefault();
  setLift(ui.driverLift - ev.deltaY * 0.001);
  save();
}, { passive: false });
window.addEventListener('keydown', (ev) => {
  if (!active || ev.target.closest?.('input, textarea')) return;
  const k = ev.key.toLowerCase();
  if(['v','r','1','2','3','g'].includes(k)){
    // These are VR view shortcuts, not the cockpit gamepad keyboard mappings.
    ev.stopImmediatePropagation();if(ev.repeat)return;
  }
  if (k === 'v') toggleMode();
  else if (k === 'r') resetView();
  else if (['1', '2', '3'].includes(k)) setMode('driver', VARIANTS[Number(k) - 1]);
  else if (k === 'g' && lastMouseEv && !ev.repeat) sendGoal(mouseGround(lastMouseEv));
}, {capture:true});

function onResize() {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
  if (!renderer.xr.isPresenting) placeDash();
}
window.addEventListener('resize', onResize);

// ---- XR controllers, hands -----------------------------------------------------------------------

const controllerModels = new XRControllerModelFactory();
const handModels = new XRHandModelFactory();
const grabbers = [];
let grabSnap = null;
let dashGrab = null;
let liftGrab = null;      // driver view: {c, y0, lift0} while a grip raises / lowers the view
const LIFT_RANGE = [-0.3, 4];
function setLift(v) { ui.driverLift = Math.round(THREE.MathUtils.clamp(v, LIFT_RANGE[0], LIFT_RANGE[1]) * 1000) / 1000; dash.dirty = true; }

// Arc pointer: the path of something thrown from the controller (scene metres, ui.arcSpeed m/s
// along the ray, ARC_G down); it lands where it first comes down through the ground
const ARC_G = 9.8, ARC_DT = 0.03, ARC_N = 90, ARC_SPEED_RANGE = [1.5, 12];
const arcMat = new THREE.LineBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.85, depthTest: false });
function makeArcLine() {
  const g = new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array((ARC_N + 1) * 3), 3));
  const l = new THREE.Line(g, arcMat);
  l.frustumCulled = false;
  l.renderOrder = 30;
  l.visible = false;
  scene.add(l);
  return l;
}
/** Arc from origin along dir (scene coords): the landing point (robot x, y, z) or null; drawn into line. */
function arcHit(origin, dir, line) {
  const toMap = worldRoot.matrix.clone().multiply(Z_UP).invert();
  const gz = pTrueNow?.z || 0;
  const arr = line.geometry.attributes.position.array;
  const p = new THREE.Vector3(), prev = origin.clone();
  let prevZ = origin.clone().applyMatrix4(toMap).z, n = 1, hit = null;
  arr[0] = origin.x; arr[1] = origin.y; arr[2] = origin.z;
  for (let i = 1; i <= ARC_N; i++) {
    const t = i * ARC_DT;
    p.copy(origin).addScaledVector(dir, ui.arcSpeed * t);
    p.y -= 0.5 * ARC_G * t * t;
    const m = p.clone().applyMatrix4(toMap);
    // Coming down through the ground (from below it, e.g. hands under the truck's floor, the arc
    // first has to rise through it: that crossing doesn't count)
    if (prevZ > gz && m.z <= gz) {
      const f = (prevZ - gz) / Math.max(1e-9, prevZ - m.z);
      const q = prev.clone().lerp(p, f);
      arr[n * 3] = q.x; arr[n * 3 + 1] = q.y; arr[n * 3 + 2] = q.z; n++;
      const qm = q.applyMatrix4(toMap);
      const ref = pTrueNow || { x: 0, y: 0 };
      if (Math.hypot(qm.x - ref.x, qm.y - ref.y) <= MAX_AIM_M) hit = { x: qm.x, y: qm.y, z: gz };
      break;
    }
    arr[n * 3] = p.x; arr[n * 3 + 1] = p.y; arr[n * 3 + 2] = p.z; n++;
    prev.copy(p);
    prevZ = m.z;
  }
  line.geometry.setDrawRange(0, n);
  line.geometry.attributes.position.needsUpdate = true;
  arcMat.color.setHex(hit ? 0xfacc15 : 0x64748b);
  return hit;
}

function ctrlPose(c) {
  const p = new THREE.Vector3().setFromMatrixPosition(c.matrixWorld);
  const r = new THREE.Vector3(1, 0, 0).transformDirection(c.matrixWorld);
  return { p, yaw: Math.atan2(-r.z, r.x) };
}
function snapGrab() { grabSnap = grabbers.length ? { M0: godM.clone(), poses: grabbers.map(ctrlPose) } : null; }

/** Classic grab: one hand drags + turns (yaw only, the world stays level), two hands also scale. */
function applyGrab() {
  if (!grabSnap || !grabbers.length || ui.mode !== 'god') return;
  const now = grabbers.map(ctrlPose);
  const M = grabSnap.M0.clone();
  let pivot0, pivot1, dyaw, f = 1;
  if (grabbers.length === 1) {
    pivot0 = grabSnap.poses[0].p; pivot1 = now[0].p; dyaw = now[0].yaw - grabSnap.poses[0].yaw;
  } else {
    const [a0, a1] = grabSnap.poses.map((q) => q.p), [b0, b1] = now.map((q) => q.p);
    pivot0 = a0.clone().add(a1).multiplyScalar(0.5);
    pivot1 = b0.clone().add(b1).multiplyScalar(0.5);
    const va = a1.clone().sub(a0), vb = b1.clone().sub(b0);
    dyaw = Math.atan2(-vb.z, vb.x) - Math.atan2(-va.z, va.x);
    const s0 = new THREE.Vector3().setFromMatrixScale(M).x;
    f = THREE.MathUtils.clamp(s0 * (vb.length() / Math.max(0.02, va.length())), 0.004, 2) / s0;
  }
  M.premultiply(new THREE.Matrix4().makeTranslation(-pivot0.x, -pivot0.y, -pivot0.z))
    .premultiply(new THREE.Matrix4().makeScale(f, f, f))
    .premultiply(new THREE.Matrix4().makeRotationY(dyaw))
    .premultiply(new THREE.Matrix4().makeTranslation(pivot1.x, pivot1.y, pivot1.z));
  godM.copy(M);
  godTouched = true;
}

const rayGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, -1)]);
const controllers = [0, 1].map((i) => {
  const c = renderer.xr.getController(i);
  const ray = new THREE.Line(rayGeo, new THREE.LineBasicMaterial({ color: 0x7dd3fc, transparent: true, opacity: 0.7, depthTest: false }));
  ray.renderOrder = 30;
  ray.scale.z = 1.5;
  const cursor = new THREE.Mesh(new THREE.SphereGeometry(0.006, 12, 8), new THREE.MeshBasicMaterial({ color: 0xffffff, depthTest: false }));
  cursor.renderOrder = 31;
  cursor.visible = false;
  scene.add(cursor);
  c.add(ray);
  c.userData = { ray, cursor, source: null, hit: null, pressed: {}, stickLatch: false, arc: makeArcLine() };
  c.addEventListener('connected', (e) => {
    c.userData.source = e.data; ray.visible = e.data.targetRayMode !== 'gaze';
    const gp = e.data.gamepad;
    console.info('[vr] controller', e.data.handedness, e.data.profiles, gp ? `${gp.mapping || 'no mapping'}, ${gp.buttons.length} buttons, ${gp.axes.length} axes` : 'no gamepad');
  });
  c.addEventListener('disconnected', () => { c.userData.source = null; c.userData.selecting = false; releaseGrip(c); cursor.visible = false; c.userData.arc.visible = false; });
  c.addEventListener('selectstart', () => { c.userData.selecting = true; if (c.userData.hit) dash.click(c.userData.hit.uv); });
  c.addEventListener('selectend', () => { c.userData.selecting = false; });
  c.addEventListener('squeezestart', () => {
    if (c.userData.hit) { dashGrab = { c, off: c.matrixWorld.clone().invert().multiply(dash.group.matrixWorld) }; return; }
    if (ui.mode === 'god' && !grabbers.includes(c) && grabbers.length < 2) { grabbers.push(c); snapGrab(); }
    else if (ui.mode === 'driver' && !liftGrab) liftGrab = { c, y0: new THREE.Vector3().setFromMatrixPosition(c.matrixWorld).y, lift0: ui.driverLift };
  });
  c.addEventListener('squeezeend', () => releaseGrip(c));
  scene.add(c);
  const grip = renderer.xr.getControllerGrip(i);
  grip.add(controllerModels.createControllerModel(grip));
  scene.add(grip);
  const hand = renderer.xr.getHand(i);
  hand.add(handModels.createHandModel(hand, 'mesh'));
  scene.add(hand);
  return c;
});

/**
 * A controller's buttons and stick, whatever layout the browser gives it. xr-standard: trigger 0,
 * grip 1, stick click 3, A/X 4, B/Y 5, stick on axes 2/3. Controllers a browser doesn't know (e.g.
 * the Steam Frame's in some browsers) can come with no mapping, the stick on axes 0/1, or fewer
 * buttons: the stick is whichever pair moves, and the trigger falls back to the select event.
 */
function padState(u, gp) {
  const b = gp.buttons, ax = gp.axes;
  const pair = (i) => [ax[i] || 0, ax[i + 1] || 0];
  let [sx, sy] = ax.length >= 4 ? pair(2) : pair(0);
  if (ax.length >= 4) { const [x0, y0] = pair(0); if (Math.hypot(x0, y0) > Math.hypot(sx, sy) + 0.1) { sx = x0; sy = y0; } }
  let trig = b[0] ? (b[0].value || (b[0].pressed ? 1 : 0)) : 0;
  if (u.selecting) trig = Math.max(trig, 1);
  return { trig, sx, sy, stickClick: 3, goal: 4, menu: 5 };
}

/** What each controller reports (dashboard): hand, profile, mapping, buttons, buttons held, axes. */
function controllerInfo() {
  const out = [];
  for (const c of controllers) {
    const src = c.userData.source;
    if (!src) continue;
    const gp = src.gamepad;
    const hand = src.handedness === 'left' ? 'L' : src.handedness === 'right' ? 'R' : '?';
    if (src.hand) { out.push(`${hand} hand`); continue; }
    if (!gp) { out.push(`${hand} ${src.profiles?.[0] || '?'}: no gamepad`); continue; }
    const held = gp.buttons.map((x, i) => (x.pressed || x.value > 0.1 ? i : -1)).filter((i) => i >= 0);
    const ax = gp.axes.map((v) => v.toFixed(1)).join(' ');
    out.push(`${hand} ${src.profiles?.[0] || '?'} ${gp.mapping || 'no-mapping'} ${gp.buttons.length}b [${held.join(',')}] ax ${ax}`);
  }
  return out;
}

function releaseGrip(c) {
  if (dashGrab && dashGrab.c === c) dashGrab = null;
  if (liftGrab && liftGrab.c === c) { liftGrab = null; save(); }
  const i = grabbers.indexOf(c);
  if (i >= 0) { grabbers.splice(i, 1); snapGrab(); }
}

/**
 * Rays → dashboard hover and ground aim; triggers + left stick drive; A/X goal, B E-STOP, Y dash;
 * right stick: the view. Returns the driving input {steering, throttle}.
 */
function xrInput(dt) {
  let hoverUv = null;
  let fwd = 0, rev = 0, steer = 0, aim = null;
  for (const c of controllers) {
    const u = c.userData;
    u.hit = null;
    u.aim = null;
    if (!u.source) continue;
    const left = u.source.handedness === 'left';
    c.updateMatrixWorld(true); // three set this frame's pose on .matrix; world matrices update at render
    raycaster.ray.origin.setFromMatrixPosition(c.matrixWorld);
    raycaster.ray.direction.set(0, 0, -1).transformDirection(c.matrixWorld);
    const hit = dash.group.visible ? raycaster.intersectObject(dash.mesh)[0] : null;
    u.hit = hit || null;
    u.ray.scale.z = hit ? hit.distance : 1.5;
    u.cursor.visible = Boolean(hit);
    const useArc = !hit && ui.pointer === 'arc' && u.source.targetRayMode === 'tracked-pointer';
    u.ray.visible = u.source.targetRayMode !== 'gaze' && !useArc;
    u.arc.visible = useArc;
    if (hit) { u.cursor.position.copy(hit.point); hoverUv = hoverUv || hit.uv; }
    else {
      u.aim = useArc
        ? arcHit(raycaster.ray.origin.clone(), raycaster.ray.direction.clone(), u.arc)
        : groundHit(raycaster.ray.origin.clone(), raycaster.ray.direction.clone());
      if (u.aim && (!aim || !left)) aim = u.aim;
    }
    const gp = u.source.gamepad || { buttons: [], axes: [], mapping: '' };   // (no gamepad: the select event still drives)
    const edge = (i) => { const now = Boolean(gp.buttons[i]?.pressed); const was = u.pressed[i]; u.pressed[i] = now; return now && !was; };
    const pst = padState(u, gp);
    // Trigger: drives, unless it was pulled while pointing at the dashboard (then it clicked)
    const trig = pst.trig;
    if (trig > 0.05 && !u.trigHeld) { u.trigHeld = true; u.trigOnDash = Boolean(hit); }
    else if (trig <= 0.05) { u.trigHeld = false; u.trigOnDash = false; }
    // Controllers only: a tracked hand's pinch is its trigger, and a pinch must never drive
    const isPad = !u.source.hand && u.source.targetRayMode === 'tracked-pointer';
    if (!u.trigOnDash && isPad) { if (left) rev = Math.max(rev, trig); else fwd = Math.max(fwd, trig); }
    if (edge(pst.goal)) sendGoal(u.aim);                            // A / X: go where this ray points
    if (edge(pst.menu)) { if (left) dash.group.visible = !dash.group.visible; else driver.toggleEstop(); } // Y / B
    const { sx, sy } = pst;
    if (left) { if (isPad && Math.abs(sx) > Math.abs(steer)) steer = sx; continue; } // left stick steers
    // Right thumbstick click: arc / straight pointer
    if (edge(pst.stickClick) && isPad) { ui.pointer = ui.pointer === 'arc' ? 'straight' : 'arc'; save(); }
    // Arc pointer: right stick forward / back throws further / shorter (instead of scaling the world)
    const arcStick = ui.pointer === 'arc' && isPad;
    if (arcStick && Math.abs(sy) > 0.2) {
      ui.arcSpeed = THREE.MathUtils.clamp(ui.arcSpeed * Math.exp(-sy * dt * 1.2), ARC_SPEED_RANGE[0], ARC_SPEED_RANGE[1]);
      u.arcAdjusted = true;
    } else if (u.arcAdjusted) { u.arcAdjusted = false; save(); }
    if (ui.mode === 'god' && !grabbers.length) {
      const dz = (v) => (Math.abs(v) > 0.2 ? v : 0);
      const scaleIn = arcStick ? 0 : dz(sy);
      if (dz(sx) || scaleIn) godAbout(godPivot(), Math.exp(-scaleIn * dt * 1.2), -dz(sx) * dt * 1.5);
    } else if (ui.mode === 'driver') {
      // Snap turn (comfort): turn your seat 30° per flick
      if (!u.stickLatch && Math.abs(sx) > 0.7) { anchor.yaw -= Math.sign(sx) * (Math.PI / 6); u.stickLatch = true; }
      else if (Math.abs(sx) < 0.3) u.stickLatch = false;
    }
  }
  dash.setHover(hoverUv);
  aimMarker.visible = Boolean(aim);
  if (aim) aimMarker.position.set(aim.x, aim.y, aim.z + 0.005);
  if (dashGrab) {
    new THREE.Matrix4().multiplyMatrices(dashGrab.c.matrixWorld, dashGrab.off).decompose(dash.group.position, dash.group.quaternion, dash.group.scale);
  }
  applyGrab();
  // Driver view: the world follows the gripping hand up / down (hand down → you rise)
  if (liftGrab && ui.mode === 'driver') {
    const y = new THREE.Vector3().setFromMatrixPosition(liftGrab.c.matrixWorld).y;
    setLift(liftGrab.lift0 + (liftGrab.y0 - y));
  } else if (liftGrab) liftGrab = null;
  return { steering: steer, throttle: fwd - rev };
}

renderer.xr.addEventListener('sessionstart', () => {
  flatOrbit.pos.copy(camera.position);
  flatOrbit.target.copy(controls.target);
  controls.enabled = false;
  needRecenter = 3;
  placeDash();
  dash.group.visible = true;
  vrButton.textContent = 'Exit VR';
});
renderer.xr.addEventListener('sessionend', () => {
  for (const c of controllers) { c.userData.cursor.visible = false; c.userData.arc.visible = false; releaseGrip(c); }
  anchor.pos.set(0, 1.3, 0);
  anchor.yaw = 0;
  camera.position.copy(flatOrbit.pos);
  camera.quaternion.identity();
  controls.target.copy(flatOrbit.target);
  controls.enabled = ui.mode === 'god';
  controls.update();
  dash.group.visible = true;
  placeDash();
  vrButton.textContent = 'Enter VR';
});

// ---- Enter VR button ------------------------------------------------------------------------------

const vrButton = document.getElementById(options.enterId || 'btn-vr');
const vrNote = document.getElementById(options.noteId || 'vr-note');
async function setupVrButton() {
  if (!navigator.xr) {
    vrButton.disabled = true;
    vrNote.textContent = window.isSecureContext ? 'WebXR is not available in this browser.' : 'VR needs https (open this page over https).';
    return;
  }
  let ok = false;
  try { ok = await navigator.xr.isSessionSupported('immersive-vr'); } catch { ok = false; }
  if (!ok) { vrButton.disabled = true; vrNote.textContent = 'No VR headset found (immersive-vr not supported here).'; return; }
  vrButton.disabled = false;
  vrButton.onclick = async () => {
    const cur = renderer.xr.getSession();
    if (cur) { await cur.end(); return; }
    let session = null;
    try {
      session = await navigator.xr.requestSession('immersive-vr', { optionalFeatures: ['local-floor', 'bounded-floor', 'hand-tracking'] });
      const feats = session.enabledFeatures;
      renderer.xr.setReferenceSpaceType(feats && !feats.includes('local-floor') ? 'local' : 'local-floor');
      try {
        await renderer.xr.setSession(session);
      } catch {
        // No floor-level space after all: seated 'local' space (everything is placed relative to the head anyway)
        renderer.xr.setReferenceSpaceType('local');
        await renderer.xr.setSession(session);
      }
      vrNote.textContent = '';
    } catch (e) {
      vrNote.textContent = `Could not start VR: ${e.message || e}`;
      try { await session?.end(); } catch { /* already ended */ }
    }
  };
}
setupVrButton();

// ---- Per-frame update --------------------------------------------------------------------------------

function showFrame(f) {
  if (frameCanvas.width !== f.w || frameCanvas.height !== f.h) {
    frameCanvas.width = f.w;
    frameCanvas.height = f.h;
    frameTex.dispose(); // immutable texture storage: re-allocate at the new size
    dash.setFrameAspect(f.w / f.h);
  }
  try { frameCtx.drawImage(f.bmp, 0, 0); } catch { return; } // bitmap already closed
  if(ui.tof && performance.now()-link.tofAt<600)
    drawTofZoneOverlay(frameCtx,link.vslam.projectedTofZones,0,0,f.w,f.h);
  frameTex.needsUpdate = true;
  shownFrame = f;
  frameK = forFrame(cameraCal(), f.w, f.h);
  proj.setIntrinsics(frameK);
  dash.setLens(frameK);
}

function rebuildCloud(now) {
  cloud.rebuild(link.vslam, { floor: ui.floor, heightRange: link.heightRange, colours: ui.colour === 'camera' ? colours : null });
  trail.set(link.vslam._recentTrail ? link.vslam._recentTrail() : link.vslam.vioTrail);
  grid.position.set(link.vslam.gridOriginX || 0, link.vslam.gridOriginY || 0, (link.vslam.voxelMap.defaultGround || 0) - 0.01);
  lastCloudSeq = link.mapSeq;
  lastCloudBuild = now;
  cloudDirty = false;
  if (cloud.n && !godTouched && (!godInit || link.counts.maps <= 2)) resetGod();
}

const tmpM = new THREE.Matrix4();
const tmpS = new THREE.Matrix4();
let lastT = performance.now();
let frameCount = 0;
let lastDriveLabel = '';
let framePoseForGround = null;
// Which camera the pictures come from: the simulator renders the estimated one (?sim=1, or a
// cockpit sharing its simulator); the real truck's is camera-model.js's calibration
let selectedCalKey = '';
const testXr = { on: false }; // vrtest.html: run the XR input path with synthetic controllers

function tick() {
  if(!active)return;
  const now = performance.now();
  const dt = Math.min(0.1, Math.max(0, (now - lastT) / 1000));
  lastT = now;
  frameCount++;
  const presenting = renderer.xr.isPresenting;
  if(presenting || testXr.on)options.onXRFrame?.(now);
  if (presenting && needRecenter > 0 && --needRecenter === 0) { recenter(); if (!godTouched) resetGod(); placeDash(); }

  const wantSim = params.get('sim') === '1' || Boolean(link.brain?.sim);
  const selectedCal=link.cameraCalibration || (wantSim?simCameraCal('real'):null);
  const calKey=JSON.stringify(selectedCal);
  if (calKey !== selectedCalKey) {
    selectedCalKey = calKey;
    setCameraCalOverride(selectedCal);
    if (shownFrame) { frameK = forFrame(cameraCal(), shownFrame.w, shownFrame.h); proj.setIntrinsics(frameK); dash.setLens(frameK); }
  }
  const renderT = now - RENDER_DELAY_MS;
  pTrueNow = link.sample(renderT);
  updateSmooth(pTrueNow, dt);
  truck.setPose(pTrueNow);
  // Wheels: steering from the driven path, else the steering being commanded (here, or the brain's)
  const cmdSteer = driver.input.source !== 'idle' ? driver.input.steering : link.brain?.lastCmdSteering;
  const wm = pTrueNow ? truck.updateWheels(pTrueNow, renderT / 1000, Number.isFinite(cmdSteer) ? cmdSteer : null) : null;
  // Driver views: just the base's outline on the ground, however high the view
  truck.group.visible = Boolean(pTrueNow);
  truck.setLook(!pTrueNow ? 'none' : ui.mode === 'god' ? 'full' : 'outline');
  // ToF warnings and readings, from the brain (or a shared simulator)
  const bs = link.brain;
  // With the trailer hitched the rear sensor only ever sees the trailer: not shown
  const hitched = Boolean(bs?.trailer);
  truck.setProximity(bs?.prox ? (hitched ? { ...bs.prox, rear: null } : bs.prox) : null,
    bs?.tof ? (hitched ? { ...bs.tof, rear: null } : bs.tof) : null, hitched);
  truck.setCollision(Boolean(link.vslam.collisionDetected));
  // The trailer on its hitch (the cockpit sets trailerView itself; here from the brain's state)
  if (!link.shared) { const t = bs?.trailer; link.vslam.trailerView = t ? { phi: t.fresh ? t.phiDeg * Math.PI / 180 : 0, known: t.fresh && t.zeroKnown, jackknife: t.jackknife } : null; }
  truck.setTrailer(pTrueNow ? link.vslam._trailerOutline(pTrueNow) : null, pTrueNow?.z || 0, wm?.spin || 0);

  // Camera frame matched to the render time; its projection at the true pose it was taken from
  const f = link.frameFor(renderT);
  const overlayKey=`${ui.tof}:${now-link.tofAt<600?link.tofAt:'expired'}`;
  if (f && (f !== shownFrame || overlayKey!==lastOverlayKey)) {showFrame(f);lastOverlayKey=overlayKey;}
  if(!f)shownFrame=null;
  camPoseFrame = null;
  if (shownFrame && link.hasPose()) {
    const fp = link.poseForFrame(shownFrame);
    if(fp)camPoseFrame = cameraPose(fp, fp);
    framePoseForGround = fp;
  }
  dash.camMesh.visible=false;
  proj.group.visible = Boolean(camPoseFrame);
  proj.lines.visible = ui.mode === 'god'; // the yellow camera frustum: god view only
  if (camPoseFrame) proj.setPose(camPoseFrame);
  proj.setOpacity(ui.opacity);
  proj.setSurface('sphere',{radius:ui.projDist});

  if(!link.shared)link.colourFeed.tick(now,link.vslam);
  const colourStamp=colours.renderStamp;
  if (((link.mapSeq !== lastCloudSeq || colourStamp!==lastColourStamp) && now - lastCloudBuild > 250) || cloudDirty) {
    rebuildCloud(now);lastColourStamp=colourStamp;
  }
  if (link.counts.states !== lastPlanStates) {
    lastPlanStates = link.counts.states;
    const pp = link.vslam.plannedPath || [];
    const z = pTrueNow?.z || 0;
    plan.set(pp.map((q) => ({ x: q.x, y: q.y, z })), 0.02);
  }
  trail.line.visible = ui.trail && trail.line.geometry.attributes.position?.count > 1;

  // World → user, and driving input
  let drive;
  if (presenting || testXr.on) drive = xrInput(dt);
  else {
    const g=options.driver?{actions:[],steering:0,throttle:0,source:'IDLE'}:pad.poll();
    for (const a of g.actions) {
      if (a === 'estop') driver.toggleEstop();
      else if (a === 'honk') driver.honk();
      else if (a === 'toggleCrawl') driver.crawl = !driver.crawl;
    }
    drive = { steering: g.steering, throttle: g.throttle, source: g.source === 'IDLE' ? 'flat' : g.source.toLowerCase() };
    aimMarker.visible = false;
    if (lastMouseEv && lastMouseEv.shiftKey && !pointer.down) {
      const a = mouseGround(lastMouseEv);
      aimMarker.visible = Boolean(a);
      if (a) aimMarker.position.set(a.x, a.y, a.z + 0.005);
    }
  }
  if(!options.driver || presenting || testXr.on)driver.tick(now, drive.steering, drive.throttle, drive.source || 'VR controllers');
  if (driver.label !== lastDriveLabel) { lastDriveLabel = driver.label; dash.dirty = true; }
  const g = driver.lastGoal;
  const goalLive = g && (link.brain?.autonomyActive || now - g.t < 3000) && !link.brain?.autoExplore;
  goalMarker.visible = Boolean(goalLive);
  if (goalLive) goalMarker.position.set(g.x, g.y, (pTrueNow?.z || 0) + 0.006);
  if (ui.mode === 'god') {
    worldRoot.matrix.copy(godM);
  } else if (driverHeadMatrix(tmpM)) {
    const k = ui.driverScale;
    worldRoot.matrix.copy(anchorMatrix()).multiply(tmpS.makeScale(k, k, k)).multiply(tmpM.premultiply(Z_UP).invert());
    // Raised view: the world sits lower around you, the truck's camera still straight below
    if (ui.driverLift) worldRoot.matrix.premultiply(tmpS.makeTranslation(0, -ui.driverLift, 0));
  }
  worldRoot.matrixWorldNeedsUpdate = true;
  const worldScale = new THREE.Vector3().setFromMatrixScale(worldRoot.matrix).x;

  if (!presenting) {
    if (ui.mode === 'driver') {
      camera.position.copy(anchor.pos);
      camera.quaternion.setFromEuler(new THREE.Euler(flatLook.pitch, anchor.yaw + flatLook.yaw, 0, 'YXZ'));
    } else controls.update();
    dash.setHover(mouseHit ? mouseHit.uv : null);
  }

  const bl = presenting ? renderer.xr.getSession()?.renderState?.baseLayer : null;
  // The head in the map frame: the splat's sort and the cutaway (both views of a headset share it)
  const head = headInMap(presenting, worldScale);
  const boxes = pTrueNow ? link.vslam.truckBoxes(pTrueNow) : [];
  if (now - wallsAt > 2000) { wallsAt = now; diorama.setSource('map', voxelWalls(link.vslam.voxelMap, pTrueNow?.z || 0)); }
  setVrCut(cutU, diorama, head, pTrueNow?.z || 0, ui.cutaway);
  splat.setFrame(bl ? bl.framebufferWidth / 2 : renderer.domElement.width, bl ? bl.framebufferHeight : renderer.domElement.height, boxes);
  const shownBefore = splat.count;
  splat.tick(now, head, presenting);
  if (splat.count !== shownBefore) dash.dirty = true;
  cloud.uniforms.uPxScale.value = (bl?.framebufferHeight || renderer.domElement.height) / 2;
  cloud.uniforms.uWorldScale.value = worldScale;
  cloud.uniforms.uSize.value = ui.pointSize;
  dash.update(now);
  renderer.render(scene, camera);
}
renderer.setAnimationLoop(tick);

/** The head (XR: between the eyes, last frame's; flat: the camera) in the map frame: {eye, fwd, right, up, mapPerM}. */
const _inv = new THREE.Matrix4(), _v = new THREE.Vector3();
function headInMap(presenting, worldScale) {
  const cam = presenting ? renderer.xr.getCamera() : camera;
  if (!presenting) cam.updateMatrixWorld();
  worldRoot.updateMatrixWorld(true);
  _inv.copy(mapFrame.matrixWorld).invert();
  const eye = _v.setFromMatrixPosition(cam.matrixWorld).applyMatrix4(_inv).toArray();
  const axis = (x, y, z) => new THREE.Vector3(x, y, z).transformDirection(cam.matrixWorld).transformDirection(_inv).toArray();
  return { eye, fwd: axis(0, 0, -1), right: axis(1, 0, 0), up: axis(0, 1, 0), mapPerM: 1 / Math.max(1e-6, worldScale) };
}

// ---- Flat HUD status ----------------------------------------------------------------------------------

const statusEl = document.getElementById(options.statusId || 'status');
setInterval(() => {
  if(!active)return;
  const s = link.status();
  statusEl.textContent = `${s.text} · ${ui.mode === 'god' ? 'god view' : `driver (${ui.variant})`} · map ${cloud.nVox} voxels · ${link.counts.frames} frames`;
  statusEl.dataset.level = s.level;
}, 500);

placeDash();
resetGod(); // tabletop placement around the origin until the first map arrives (then re-fitted)
godInit = false;
controls.enabled = ui.mode === 'god';

// ---- Test / debugging hooks ------------------------------------------------------------------------------

window.__VR__ = {
  link, ui, cloud, dash, colours, setMode, resetView, toggleMode, consoleErrors, driver,
  /** vrtest.html drives the XR input code with synthetic controllers (no headset in CI). */
  _test: { THREE, renderer, controllers, xrInput, godM, worldRoot, anchor, groundHit, aimMarker, goalMarker, testXr, truck, proj, camera, controls, frameCanvas, splat, cutU, diorama, headInMap: () => headInMap(renderer.xr.isPresenting, new THREE.Vector3().setFromMatrixScale(worldRoot.matrix).x), getShownFrame:()=>shownFrame, getFramePose: () => framePoseForGround, getFrameK: () => frameK },
  /** Render now and return the canvas as a PNG data URL (no preserveDrawingBuffer needed). */
  snapshot() { tick(); return renderer.domElement.toDataURL('image/png'); },
  stats() {
    // Driver modes: where the true camera centre ends up relative to the user's seat (0 in raw mode)
    let headToCamM = null;
    if (pTrueNow && ui.mode === 'driver') {
      const C = cameraPose(pTrueNow, pTrueNow).C;
      const p = new THREE.Vector3(...C).applyMatrix4(Z_UP).applyMatrix4(worldRoot.matrix);
      headToCamM = +p.distanceTo(anchor.pos).toFixed(4);
    }
    // Projection: the image centre ray must leave the true camera centre along its axis
    let projAxisErr = null;
    if (camPoseFrame && frameK) {
      proj.group.updateMatrixWorld(true);
      const c0 = new THREE.Vector3(0, 0, 0).applyMatrix4(proj.group.matrix);
      const c1 = new THREE.Vector3(0, 0, 1).applyMatrix4(proj.group.matrix);
      const fwd = c1.sub(c0);
      projAxisErr = +(c0.distanceTo(new THREE.Vector3(...camPoseFrame.C)) + fwd.distanceTo(new THREE.Vector3(...camPoseFrame.fwd))).toFixed(6);
    }
    return {
      link: { ...link.counts, state: link.state, status: link.status().text },
      cloud: { n: cloud.n, vox: cloud.nVox, floor: cloud.nFloor, coloured: cloud.coloured || 0, bounds: cloud.bounds },
      mode: ui.mode, variant: ui.variant, frames: frameCount, shownFrame: shownFrame ? `${shownFrame.w}x${shownFrame.h}` : null,
      pose: pTrueNow && { x: +pTrueNow.x.toFixed(3), y: +pTrueNow.y.toFixed(3), theta: +pTrueNow.theta.toFixed(3) },
      smooth: smooth.p && { x: +smooth.p.x.toFixed(3), y: +smooth.p.y.toFixed(3) },
      worldScale: +new THREE.Vector3().setFromMatrixScale(worldRoot.matrix).x.toFixed(4),
      headToCamM, projAxisErr, projVisible: proj.group.visible,
    };
  },
};

return {
  get presenting(){return renderer.xr.isPresenting || testXr.on;},
  async setActive(on){
    if(!on){
      await renderer.xr.getSession()?.end();
      driver.tick(performance.now(),0,0,'idle');pointer.down=null;lastMouseEv=null;
      testXr.on=false;
      for(const c of controllers){releaseGrip(c);c.userData.pressed={};c.userData.trigHeld=false;}
    }
    active=on;controls.enabled=on&&ui.mode==='god';
    renderer.setAnimationLoop(on?tick:null);
    if(on){lastT=performance.now();onResize();}
  },
};
}
if(document.getElementById('stage'))mountVR();
