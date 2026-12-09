/**
 * Headless navigation benchmark.
 *
 * Runs the *same* control chain as the cockpit: vslam.computeAutonomyCommand → 8-byte BLE packet →
 * ESP32-C6 firmware twin (crawl curve, slew limit) → servo/ESC PWM → SCX30 bicycle model
 * (99 mm wheelbase, ±0.56 rad steer; MuJoCo by default). `inputs=phone` supplies an ESC-speed
 * prior and sensor packets only. The legacy diagnostic control supplies measured speed and
 * physical contact; result metadata distinguishes them. True pose is only used for scoring
 * and the explicit known-pose initialization of each test task.
 *
 * Phase 1 (premap=1): one scripted mapping lap so goals are planned on a built map.
 * Phase 2: a chain of goal tasks (each starts where the previous ended) covering open runs,
 * narrow passages, goals behind the truck, the doorway, corner pockets and precise stops.
 *
 * Per task: success, time, collisions, contact time, driven length vs. the shortest
 * collision-free length, direction changes, min clearance, and final stopping error.
 *
 * URL params: premap=0|1, noise=0|1, crawl=0|1, tasks=comma list of task ids, timeout (s/task),
 *             trace=1 (per-task truth/estimator samples), inputs=phone, maxAutoYawRate (rad/s),
 *             seed=uint32 (IMU/range noise), depthTrace=1 (pre-classification depth diagnostics)
 */

import { SyntheticSCX30World, VEHICLE_RADIUS } from './sim-world.js';
import { MonocularIMUVSLAM, GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { ESP32C6Emulator, encodeControlPacket } from './protocol.js';
import { MAPPING_ROUTE, gauss, gtCollisionClearance, perturbScans, realisticD500, rand, reseed } from './bench-common.js';
import { MotionHistory, prepareD500 } from './lidar-prep.js';
import { SpeedCurve } from './speed-curve.js';
import { setCameraCalOverride, simCameraCal } from './camera-model.js';

const params = new URLSearchParams(location.search);
const USE_NOISE = params.get('noise') !== '0';
const PREMAP = params.get('premap') !== '0';
const LAP_THROTTLE = parseFloat(params.get('lapThrottle') || '1');
const MAP_LAPS = parseInt(params.get('laps') || '2', 10); // 2 laps → loop closure tightens the map
const CRAWL = params.get('crawl') !== '0';
const TASK_TIMEOUT = parseFloat(params.get('timeout') || '60');
const ODOM_SCALE_ERR = parseFloat(params.get('odomScale') || '1.12');
const PHONE_INPUTS = params.get('inputs') === 'phone';
const COCKPIT_INPUTS = params.get('inputs') === 'cockpit';
const USE_CAMERA = params.get('camera') === '1';
const CAMERA_HZ = Math.max(1, Math.min(60, Number(params.get('cameraHz')) || 15));
const CAMERA_DELAY_MS = Math.max(0, Math.min(250, Number(params.get('cameraDelay')) || 0));
const DT = 1 / 60;
const SUCCESS_RADIUS = 0.15;
const TR_FROM = parseFloat(params.get('trFrom') || '-1');
const TR_TO = parseFloat(params.get('trTo') || '-1');
const HB_FRAMES = parseInt(params.get('hb') || '300', 10);

const out = document.getElementById('out');
const log = (s) => { out.textContent += `${s}\n`; };

const MAP_LAP = MAPPING_ROUTE;

// Independent tasks: after the mapping lap the truck is placed at `start` [x, y, headingDeg]
// (simulator and SLAM pose together, like a re-localised robot), then sent to `goal`.
const TASKS = [
  { id: 'south-corridor', start: [-1.15, -1.3, -20], goal: [0.9, -1.6], note: 'run between rock-7 and the south wall' },
  { id: 'behind-narrow', start: [0.9, -1.6, 0], goal: [0.15, -1.62], note: 'goal behind the truck inside a ~0.5 m corridor' },
  { id: 'between-rocks', start: [0.15, -1.62, 180], goal: [0.02, 0.42], note: 'pocket between three rocks' },
  { id: 'doorway', start: [0.02, 0.42, 90], goal: [-0.95, 3.0], note: 'through the 1.0 m doorway into the annex' },
  { id: 'annex-far', start: [-0.95, 3.0, 90], goal: [1.4, 4.1], note: 'far corner of the annex' },
  { id: 'back-through-door', start: [1.4, 4.1, 0], goal: [-0.95, 1.55], note: 'goal behind, back through the doorway' },
  { id: 'corner-pocket', start: [-0.95, 1.55, -90], goal: [-1.72, -1.72], note: 'nose into the SW corner' },
  { id: 'out-of-corner', start: [-1.72, -1.72, -135], goal: [-0.55, -1.45], note: 'leave the corner nose-in (goal behind)' },
  { id: 'rock-gap', start: [-0.55, -1.45, 90], goal: [-1.25, 1.45], note: 'past the 0.31 m gap between rock-8 and rock-5' },
  { id: 'precise-ne', start: [-1.25, 1.45, 0], goal: [1.45, 1.6], note: 'precise stop near the NE corner by rock-6' },
  { id: 'home', start: [1.45, 1.6, -90], goal: [-1.18, -1.05], note: 'return to the start' },
];

// Preserve the original suite (including its unreachable book-overlapping click).
// This version separately exercises reachable destinations around the real furniture.
const FURNITURE_TASKS = TASKS.map(task => ({ ...task,
  ...(task.id === 'south-corridor' ? { goal: [0.9, -1.4] } : {}),
  ...(task.id === 'behind-narrow' ? { start: [0.9, -1.4, 0] } : {}),
}));

// Routes held out from the original controller tuning, in the same room geometry.
const CRAWLER_TASKS = [
  {id:'wood-rug',start:[-.9,-1.25,90],goal:[-.9,-.55]},
  {id:'thick-rug',start:[-1.3,2.1,90],goal:[-1.3,3.13]},
  {id:'threshold',start:[-.95,1.65,90],goal:[-.95,2.3]},
  {id:'ramp-up-down',start:[-1.4,3.02,90],goal:[-1.4,4.4]},
  {id:'ramp-return',start:[-1.4,4.4,-90],goal:[-1.4,3.15]},
];
if(params.get('approaches')==='1') CRAWLER_TASKS.push(
  {id:'threshold-oblique-left',start:[-1.25,1.55,55],goal:[-.70,2.30]},
  {id:'threshold-oblique-right',start:[-.65,1.55,125],goal:[-1.2,2.30]},
  {id:'threshold-close',start:[-.95,1.82,90],goal:[-.95,2.30]},
);
const HELDOUT_TASKS = [
  { id:'reverse-diagonal', start:[1.4,-1.55,120], goal:[0.5,-1.5] },
  { id:'doorway-east', start:[1.45,1.5,135], goal:[-0.8,3.4] },
  { id:'annex-reverse', start:[-0.9,3.4,90], goal:[0.2,2.8] },
  { id:'annex-return', start:[1.35,4.1,-80], goal:[-1.3,1.5] },
  { id:'west-reverse', start:[-1.7,0.7,90], goal:[-1.65,-0.7] },
  { id:'short-offset', start:[-0.6,3.7,100], goal:[-0.4,3.8] },
];

/** Shortest collision-free (holonomic, 2 cm margin) path length from (sx, sy) to (gx, gy). */
function shortestPathLen(sim, sx, sy, gx, gy) {
  const res = 0.025;
  const x0 = -2.0;
  const y0 = -2.0;
  const W = Math.round(4.0 / res);
  const H = Math.round(6.6 / res);
  const free = new Uint8Array(W * H);
  for (let j = 0; j < H; j++) {
    for (let i = 0; i < W; i++) {
      free[j * W + i] = gtCollisionClearance(sim, x0 + (i + 0.5) * res, y0 + (j + 0.5) * res) > 0.02 ? 1 : 0;
    }
  }
  const idx = (x, y) => Math.max(0, Math.min(H - 1, Math.floor((y - y0) / res))) * W
    + Math.max(0, Math.min(W - 1, Math.floor((x - x0) / res)));
  const src = idx(sx, sy);
  const dst = idx(gx, gy);
  free[src] = 1;
  free[dst] = 1;
  const dist = new Float64Array(W * H).fill(Infinity);
  dist[src] = 0;
  // Simple binary-heap Dijkstra
  const heap = [[0, src]];
  const push = (d, k) => {
    heap.push([d, k]);
    let c = heap.length - 1;
    while (c > 0) {
      const p = (c - 1) >> 1;
      if (heap[p][0] <= heap[c][0]) break;
      [heap[p], heap[c]] = [heap[c], heap[p]];
      c = p;
    }
  };
  const pop = () => {
    const top = heap[0];
    const last = heap.pop();
    if (heap.length) {
      heap[0] = last;
      let c = 0;
      for (;;) {
        const l = 2 * c + 1;
        const r = l + 1;
        let m = c;
        if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
        if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
        if (m === c) break;
        [heap[m], heap[c]] = [heap[c], heap[m]];
        c = m;
      }
    }
    return top;
  };
  const nb = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];
  while (heap.length) {
    const [d, k] = pop();
    if (k === dst) return d * res;
    if (d > dist[k]) continue;
    const i = k % W;
    const j = (k / W) | 0;
    for (const [di, dj, c] of nb) {
      const ni = i + di;
      const nj = j + dj;
      if (ni < 0 || nj < 0 || ni >= W || nj >= H) continue;
      const nk = nj * W + ni;
      if (!free[nk]) continue;
      const nd = d + c;
      if (nd < dist[nk]) {
        dist[nk] = nd;
        push(nd, nk);
      }
    }
  }
  return null;
}

// Persistent socket for per-task progress (so a slow worker still reports finished tasks)
let progressWs = null;
const progressQueue = [];
function progress(data) {
  const msg = JSON.stringify({ type: 'bench_progress', data: { ...data, runId: params.get('runId') } });
  if (progressWs && progressWs.readyState === 1) progressWs.send(msg);
  else progressQueue.push(msg);
}
const yieldToEventLoop = () => new Promise((r) => setTimeout(r, 0));

async function run() {
  progressWs = new WebSocket(`ws://${location.host}/ws?role=operator`);
  progressWs.onopen = () => { while (progressQueue.length) progressWs.send(progressQueue.shift()); };
  const noiseSeeds = { simulation: 42069, range: 987654321 };
  if (params.has('seed')) {
    const seed = Number(params.get('seed'));
    if (!Number.isSafeInteger(seed) || seed < 0 || seed > 0xffffffff)
      throw Error('seed must be an unsigned 32-bit integer');
    noiseSeeds.simulation = seed;
    noiseSeeds.range = (seed ^ 0x9e3779b9) >>> 0;
  }
  reseed(noiseSeeds.range);
  const sim = new SyntheticSCX30World({terrain:params.get('terrain')!=='legacy',room:'legacy'});   // its tasks are laid out in the legacy room
  sim.cameraModel = params.get('simlens') === 'ideal' ? 'ideal' : 'real';
  setCameraCalOverride(simCameraCal(sim.cameraModel));
  sim.rng = SyntheticSCX30World.seededRandomFor(noiseSeeds.simulation);
  sim.sensorGeometry = params.get('geometry') === 'mesh' ? 'mesh' : 'analytic';
  const vslam = new MonocularIMUVSLAM();
  if (params.has('crawlerAssist')) vslam.driveConfig.crawlerAssist = params.get('crawlerAssist') !== '0';
  if (params.has('terrainRecovery')) vslam.driveConfig.terrainRecovery = params.get('terrainRecovery') !== '0';
  const lowClearanceCost = Number(params.get('lowClearanceCost'));
  if (params.has('lowClearanceCost') && Number.isFinite(lowClearanceCost) && lowClearanceCost >= 0)
    vslam.driveConfig.lowClearanceCost = lowClearanceCost;
  const terrainEvents=[];
  const checkTilt=vslam._checkTerrainTilt.bind(vslam);
  vslam._checkTerrainTilt=(dt,imu)=>{
    const supported=vslam._crawlerSupport.expectedContact(vslam.pose,vslam._clockS);
    const hit=checkTilt(dt,imu);
    if(hit&&params.get('suite')==='crawler')terrainEvents.push({t,pose:{...vslam.pose},attitude:{...vslam.attitude},supported,actual:{x:sim.vehicle.x,y:sim.vehicle.y,z:sim.vehicle.z,pitch:sim.vehicle.pitch,roll:sim.vehicle.roll}});
    return hit;
  };
  let depthInput = null;
  if (params.get('depthTrace') === '1') {
    const collect = vslam._collectRays.bind(vslam);
    vslam._collectRays = (...args) => {
      const n = collect(...args);
      if (args[0]?.length) {
        const p = vslam.pose, c = Math.cos(p.theta), s = Math.sin(p.theta), points = [];
        for (let i=0;i<n;i++) {
          const o=i*8, ray=vslam._rays;
          if (ray[o+7] !== 2 || !ray[o+6]) continue;
          const x=p.x+ray[o+3]*c-ray[o+4]*s, y=p.y+ray[o+3]*s+ray[o+4]*c, z=p.z+ray[o+5];
          const col=vslam.voxelMap.worldToCol(x,y);
          const g=col>=0&&Number.isFinite(vslam.voxelMap.groundZ[col])?vslam.voxelMap.groundZ[col]:p.z;
          points.push({x,y,z,ground:g,aboveGround:z-g});
        }
        depthInput = { pose:{...p}, points };
      }
      return n;
    };
  }
  if (params.get('legacyRangeGuard') === '1') vslam.driveConfig.frontRangeGuard = false;
  if(params.get('legacyReference')==='1')vslam.vehicle.referenceOffsetM=0;
  const yawRate = Number(params.get('maxAutoYawRate'));
  if (Number.isFinite(yawRate) && yawRate > 0) vslam.driveConfig.maxAutoYawRate = yawRate;
  if(params.get('legacyStationary')==='1')vslam._hasRecentVisualMotion=()=>false;
  // Rigid-body MuJoCo truck unless `physics=0` (kinematic model)
  if (params.get('physics') !== '0' && !await sim.initPhysics()) throw Error('MuJoCo initialization failed');
  sim.reset();
  vslam.sensorConfig.nx1Camera = USE_CAMERA;
  vslam.driveConfig.liveAvoid = params.get('live') !== '0';
  vslam.driveConfig.blindDrive = params.get('blind') !== '0';
  vslam.driveConfig.partialPaths = params.get('partial') !== '0';
  // Fitted truck sensors; explicit subsets remain useful diagnostic controls.
  const sensors = (new URLSearchParams(location.search).get('sensors') || 'd500,tof4,tof8').split(',');
  vslam.sensorConfig.d500Lidar360 = sensors.includes('d500');
  vslam.sensorConfig.tof400c3x = sensors.includes('tof4');
  vslam.sensorConfig.frontTof8x8 = sensors.includes('tof8');
  vslam.reset({ x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta });
  const speedCurve = PHONE_INPUTS ? new SpeedCurve() : null;
  if (speedCurve) vslam.vehicle.speedCurve = speedCurve;
  const esp = new ESP32C6Emulator({ bootArmDelayMs: 0 });
  esp.reset(0);
  let t = 0;
  let seq = 0;
  let procMs = 0;
  let planMs = 0;
  let frames = 0;
  const realisticSensors = params.get('lidarReal') === '1';
  const motionHistory = new MotionHistory();
  if(params.get('legacyReference')==='1')motionHistory.referenceOffsetM=0;
  const poseHistory = [];
  let nextLidar = 0, nextDepth = 0, nextPerimeter = 0;
  let lidarTurns = 0;
  const cam = document.createElement('canvas');
  cam.width = 320;
  cam.height = 200;
  const renderCamera = document.createElement('canvas');
  renderCamera.width = cam.width; renderCamera.height = cam.height;
  const cameraCtx = cam.getContext('2d'), renderCtx = renderCamera.getContext('2d', { willReadFrequently: true });
  const cameraQueue = [];
  let nextCamera = 0, cameraSequence = 0, cameraFrame = null;

  // One simulation frame through the full app chain. `cmd` = {steering, throttle} in -1..1.
  const frame = (cmd) => {
    seq = (seq + 1) & 0xff;
    const pkt = encodeControlPacket({ seq, steering: cmd.steering, throttle: cmd.throttle, armed: true, crawlMode: CRAWL });
    const nowMs = t * 1000;
    esp.receivePacket(pkt, nowMs);
    const snap = esp.step(DT * 1000, nowMs);
    const step = sim.step(snap.escPwmUs, snap.servoPwmUs, DT, { crawlMode: CRAWL });
    if (USE_CAMERA && t >= nextCamera) {
      nextCamera += 1 / CAMERA_HZ;
      sim.renderOnboardCamera(renderCtx, cam.width, cam.height);
      cameraQueue.push({ at: t + CAMERA_DELAY_MS / 1000, id: ++cameraSequence,
        timeMs: step.imu.t * 1000, pixels: renderCtx.getImageData(0, 0, cam.width, cam.height) });
    }
    while (cameraQueue.length && cameraQueue[0].at <= t) {
      const ready = cameraQueue.shift(); cameraCtx.putImageData(ready.pixels, 0, 0);
      cameraFrame = { id: ready.id, clock: 'sensor', timeMs: ready.timeMs };
    }
    const tofZones = !realisticSensors || t >= nextDepth ? sim.sampleToFGrid8x8() : null;
    if (tofZones) nextDepth += .2; // physical 8x8 stream: 5 Hz
    const perimeterToF = !realisticSensors || t >= nextPerimeter ? sim.samplePerimeterToF3() : null;
    if (perimeterToF) nextPerimeter += .05;
    let d500Scan = null, d500Partial = false;
    if (realisticSensors) {
      const V = sim.vehicle;
      poseHistory.push({t, x:V.x, y:V.y, z:V.z, theta:V.theta, pitch:V.pitch, roll:V.roll, R:V.R?.slice()});
      while (poseHistory.length > 2 && t - poseHistory[0].t > .5) poseHistory.shift();
      if (t >= nextLidar) {
        nextLidar += .1;
        d500Scan = realisticD500(sim, poseHistory, t, {n:450,rand});
        lidarTurns++;
      }
    } else d500Scan = sim.sampleD500Lidar360(90);
    perturbScans(d500Scan, perimeterToF, tofZones, USE_NOISE);
    if (realisticSensors && d500Scan) {
      const prep = prepareD500(d500Scan, motionHistory, {tScan:d500Scan.t,tRef:t,typicalCount:d500Scan.count});
      d500Scan = prep.rays; d500Partial = prep.partial;
    }
    const p0 = performance.now();
    vslam.processFrame(
      USE_CAMERA && !cameraFrame ? null : cam,
      step.imu,
      PHONE_INPUTS
        ? { v: speedCurve.speed(snap.escPwmUs), omega: step.imu.gyro.z }
        : { v: COCKPIT_INPUTS ? step.vehicle.v : step.vehicle.v * ODOM_SCALE_ERR + (USE_NOISE ? gauss() * 0.03 : 0), omega: step.vehicle.omega },
      DT,
      // Phone has range/IMU data and ESC telemetry, but no measured speed or contact switch.
      PHONE_INPUTS ? { tofZones, perimeterToF, d500Scan, d500Partial }
        : { ...step.vehicle, tofZones, perimeterToF, d500Scan, d500Partial },
      cameraFrame ? { ...cameraFrame, ageMs: step.imu.t * 1000 - cameraFrame.timeMs } : null
    );
    if (speedCurve) speedCurve.update(DT, snap.escPwmUs, vslam.drainScanFixes());
    motionHistory.push(t, step.imu?.gyro?.z ?? step.vehicle.omega, vslam.pose.v);
    if (params.get('depthTrace') === '1' && tofZones && vslam.sensorConfig.frontTof8x8) {
      step.depthDiagnostic = { ...depthInput, actual:{...step.vehicle,R:step.vehicle.R?.slice()},
        raw:tofZones.map(z=>[z.row,z.col,z.distM]), guardCount:vslam._frontRangeHits.size,
        mapLost:vslam.mapLost };
    }
    procMs += performance.now() - p0;
    frames++;
    t += DT;
    return step;
  };

  const wall0 = performance.now();
  const phase = {};
  // Phase 1: scripted mapping lap (simple heading controller, full app chain)
  let mapLapSeconds = 0;
  if (PREMAP) {
    let wp = 0;
    const t0 = t;
    const route = Array.from({ length: MAP_LAPS }, () => MAP_LAP).flat();
    while (wp < route.length && t - t0 < 600) {
      const v = sim.vehicle;
      const [gx, gy] = route[wp];
      if (Math.hypot(gx - v.x, gy - v.y) < 0.18) { wp++; continue; }
      let a = Math.atan2(gy - v.y, gx - v.x) - v.theta;
      while (a > Math.PI) a -= 2 * Math.PI;
      while (a < -Math.PI) a += 2 * Math.PI;
      const mappedStep = frame({ steering: Math.max(-1, Math.min(1, -a * 1.8)), throttle: (Math.abs(a) > 1.2 ? 0.75 : 1.0) * LAP_THROTTLE });
      if (mappedStep.vehicle.collision) phase.mapLapContactS = (phase.mapLapContactS || 0) + DT;
      // Yield regularly: headless Firefox's slow-script watchdog otherwise freezes the page
      if (frames % 60 === 0) await yieldToEventLoop();
      if (params.get('lapTrace') === '1' && frames % 480 === 0) {
        let he = vslam.pose.theta - v.theta;
        while (he > Math.PI) he -= 2 * Math.PI;
        while (he < -Math.PI) he += 2 * Math.PI;
        progress({ lap: +(t - t0).toFixed(0), headDeg: +((he * 180) / Math.PI).toFixed(2), compInnov: vslam.lastCompassInnovationDeg != null ? +(+vslam.lastCompassInnovationDeg).toFixed(1) : null, errCm: +(Math.hypot(vslam.pose.x - v.x, vslam.pose.y - v.y) * 100).toFixed(1),
          v: +v.v.toFixed(3), vEst: +vslam.pose.v.toFixed(3), odomScale: +(vslam.odomScale || 1).toFixed(3),
          sm: vslam.scanMatch ? [vslam.scanMatch.ok, +vslam.scanMatch.inlierFrac.toFixed(2), vslam.scanMatch.weakAxis] : null,
          kfs: vslam.keyframes.length, loops: vslam.loopClosures.length });
      }
    }
    for (let i = 0; i < 60; i++) frame({ steering: 0, throttle: 0 });
    mapLapSeconds = +(t - t0).toFixed(1);
    phase.mapLapComplete = wp === route.length;
    phase.mapLapWaypoints = [wp, route.length];
    phase.mapLapContactS = +(phase.mapLapContactS || 0).toFixed(2);
  }
  phase.mapLapWallMs = Math.round(performance.now() - wall0);
  phase.slamErrAfterLapCm = +(Math.hypot(vslam.pose.x - sim.vehicle.x, vslam.pose.y - sim.vehicle.y) * 100).toFixed(1);
  progress({ phase: 'maplap-done', ...phase });
  await yieldToEventLoop();

  // Explore mode: press "Explore" from a fresh map and watch for stalls (truck barely moving)
  if (params.get('explore')) {
    const dur = parseFloat(params.get('explore')) || 240;
    if (vslam.driveConfig) vslam.driveConfig.crawl = CRAWL;
    vslam.startAutoExplore();
    const t0 = t;
    const stalls = [];
    const collLog = [];
    const states = {};
    let collisions = 0;
    let wasColliding = false;
    let driven = 0;
    let px = sim.vehicle.x;
    let py = sim.vehicle.y;
    const hist = []; // [t, x, y] once per 0.5 s
    let stall = null;
    let lastCmd = null;
    let inactiveS = 0;
    while (t - t0 < dur) {
      const cmd = vslam.autonomyActive ? vslam.computeAutonomyCommand(DT) : { active: false, steering: 0, throttle: 0, maneuverState: 'INACTIVE' };
      lastCmd = cmd;
      if (!cmd.active) { vslam.lastCmdSteering = 0; vslam.lastCmdThrottle = 0; inactiveS += DT; }
      const st = cmd.maneuverState || '-';
      states[st] = (states[st] || 0) + 1;
      const step = frame(cmd.active ? cmd : { steering: 0, throttle: 0 });
      const v = step.vehicle;
      driven += Math.hypot(v.x - px, v.y - py);
      px = v.x; py = v.y;
      if (v.collision && !wasColliding) {
        collisions++;
        let near = null, nd = Infinity;
        for (const ob of sim.obstacles) { const d = Math.hypot(v.x - ob.x, v.y - ob.y) - ob.radius; if (d < nd) { nd = d; near = ob; } }
        const f = vslam._refreshNavField();
        const col = vslam.voxelMap.worldToCol(near.x, near.y);
        // Mapped evidence at the rock's near edge (toward the truck)
        const ex = near.x + (v.x - near.x) / Math.hypot(v.x - near.x, v.y - near.y) * (near.radius - 0.03);
        const ey = near.y + (v.y - near.y) / Math.hypot(v.x - near.x, v.y - near.y) * (near.radius - 0.03);
        const ec = vslam.voxelMap.worldToCol(ex, ey);
        collLog.push({ t: +(t - t0).toFixed(1), x: +v.x.toFixed(2), y: +v.y.toFixed(2), hdg: Math.round(v.theta * 57.3), speed: +v.v.toFixed(2),
          obj: nd < 0.2 ? (near.id || 'bump') : 'wall', objH: near.height, gtClr: +(gtCollisionClearance(sim, v.x, v.y) * 100).toFixed(1),
          mapClrCm: +((f.at(vslam.pose.x, vslam.pose.y) - vslam.vehicle.footprintRadius) * 100).toFixed(1),
          edgeLo: +vslam.logOdds[ec].toFixed(2), edgeTopCm: +((vslam.voxelMap.maxZ[ec] - vslam.voxelMap.groundAt(ec)) * 100).toFixed(1),
          state: lastCmd.maneuverState, thr: +(lastCmd.throttle || 0).toFixed(2) });
      }
      wasColliding = v.collision;
      {
        const tr = t - t0;
        if (tr >= TR_FROM && tr <= TR_TO && frames % 6 === 0) {
          const f = vslam._navField;
          const seg = vslam.navPlan && vslam.navPlan.segments[vslam.navSeg];
          const cp = seg && seg.pts[Math.min(vslam.navIdx, seg.pts.length - 1)];
          progress({ tr: +tr.toFixed(2), gt: [+v.x.toFixed(3), +v.y.toFixed(3), Math.round(v.theta * 57.3)], v: +v.v.toFixed(3),
            slam: [+vslam.pose.x.toFixed(3), +vslam.pose.y.toFixed(3)], st: st, thr: +(cmd.throttle || 0).toFixed(3), str: +(cmd.steering || 0).toFixed(2),
            mapClr: f ? +((f.at(vslam.pose.x, vslam.pose.y) - 0.11) * 100).toFixed(1) : null, gtClr: +(gtCollisionClearance(sim, v.x, v.y) * 100).toFixed(1),
            seg: seg ? [vslam.navSeg, seg.dir, vslam.navIdx, seg.pts.length] : null, cp: cp ? [+cp.x.toFixed(3), +cp.y.toFixed(3), seg.clr ? +((seg.clr[Math.min(vslam.navIdx, seg.pts.length - 1)] - 0.11) * 100).toFixed(1) : null] : null,
            coll: v.collision, plans: vslam.navStats.plans });
        }
      }
      if (frames % 30 === 0) {
        hist.push([t, v.x, v.y]);
        // Stalled = moved < 4 cm over the last 4 s
        const old = hist.find((h) => h[0] >= t - 4);
        const moved = old ? Math.hypot(v.x - old[1], v.y - old[2]) : 1;
        if (t - t0 > 5 && moved < 0.04) {
          if (!stall) {
            stall = { tStart: +(t - t0 - 4).toFixed(1), x: +v.x.toFixed(2), y: +v.y.toFixed(2),
              state: st, active: vslam.autonomyActive, explore: vslam.autoExplore,
              goal: vslam.goal ? [+vslam.goal.x.toFixed(2), +vslam.goal.y.toFixed(2)] : null,
              navTarget: vslam.navTarget ? [+vslam.navTarget.x.toFixed(2), +vslam.navTarget.y.toFixed(2)] : null,
              frontier: vslam.activeFrontier ? [+vslam.activeFrontier.x.toFixed(2), +vslam.activeFrontier.y.toFixed(2), vslam.activeFrontier.isLoopTarget] : null,
              plan: vslam.navPlan ? { segs: vslam.navPlan.segments.length, seg: vslam.navSeg, idx: vslam.navIdx, n: vslam.navPlan.segments[vslam.navSeg]?.pts.length, fallback: !!vslam.navPlan.fallback } : null,
              cmd: { s: +(cmd.steering || 0).toFixed(2), th: +(cmd.throttle || 0).toFixed(3) },
              vEst: +(vslam.pose.v || 0).toFixed(3), slamErrCm: +(Math.hypot(vslam.pose.x - v.x, vslam.pose.y - v.y) * 100).toFixed(1),
              clrCm: +(gtCollisionClearance(sim, v.x, v.y) * 100).toFixed(1),
              navStats: { plans: vslam.navStats.plans, failures: vslam.navStats.failures, fallbacks: vslam.navStats.fallbacks, reasons: { ...vslam.navStats.replanReasons } },
              stallTimer: vslam._stallTimer, step: vslam._exploreStep };
          }
          stall.dur = +(t - t0 - stall.tStart).toFixed(1);
        } else if (stall) {
          stall.endState = st;
          stalls.push(stall);
          progress({ stall });
          stall = null;
        }
      }
      if (frames % 60 === 0) await yieldToEventLoop();
      if (frames % 600 === 0) progress({ hb: 'explore', t: +(t - t0).toFixed(0), x: +v.x.toFixed(2), y: +v.y.toFixed(2), state: st, goal: vslam.goal ? [+vslam.goal.x.toFixed(2), +vslam.goal.y.toFixed(2)] : null, driven: +driven.toFixed(1) });
    }
    if (stall) { stall.endState = 'still stalled at end'; stalls.push(stall); progress({ stall }); }
    // Coverage: fraction of reachable floor (GT clearance > 0, 10 cm grid) seen as free in the map
    let reach = 0, seen = 0;
    for (let y = -1.95; y < 4.55; y += 0.1) {
      for (let x = -1.95; x < 1.95; x += 0.1) {
        if (gtCollisionClearance(sim, x, y) <= 0) continue;
        reach++;
        const c = vslam.voxelMap.worldToCol(x, y);
        if (c >= 0 && vslam.logOdds[c] < -0.18) seen++;
      }
    }
    const result = { noiseSeeds, explore: { durS: dur, coverage: +(seen / Math.max(1, reach)).toFixed(3), drivenM: +driven.toFixed(1), collisions,
      stallCount: stalls.length, stallS: +stalls.reduce((a, b) => a + b.dur, 0).toFixed(1), inactiveS: +inactiveS.toFixed(1),
      states, exploreSteps: vslam._exploreStep, navStats: vslam.navStats && { plans: vslam.navStats.plans, failures: vslam.navStats.failures, fallbacks: vslam.navStats.fallbacks, reasons: vslam.navStats.replanReasons },
      collLog, stalls: stalls.slice(0, 25), lastState: lastCmd && lastCmd.maneuverState } };
    log(JSON.stringify(result, null, 2));
    window.__BENCH_RESULT__ = result;
    const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
    ws.onopen = () => { ws.send(JSON.stringify({ type: 'bench_result', result })); setTimeout(() => ws.close(), 300); };
    return;
  }

  // Phase 2: goal chain
  const only = params.get('tasks') ? params.get('tasks').split(',') : null;
  const results = [];
  const taskSuite = params.get('suite') === 'crawler' ? CRAWLER_TASKS : params.get('suite') === 'heldout' ? HELDOUT_TASKS : params.get('suite') === 'furniture' ? FURNITURE_TASKS : TASKS;
  for (const task of taskSuite) {
    if (only && !only.includes(task.id)) continue;
    const [gx, gy] = task.goal;
    // Teleport (sim + SLAM pose), then let SLAM settle for 0.5 s
    vslam.clearGoal();
    cameraQueue.length = 0; cameraFrame = null; vslam.visualFrames.previous = null;
    // The known pose was discontinuously replaced; old velocity evidence is unrelated.
    vslam.lastVisualMotion = null;
    const [sx, sy, sDeg] = task.start;
    if(params.get('suite')==='crawler') {
      // Independent fixtures: a previous task's fall, map or actuator slew must
      // not contaminate the next crossing. No truth is injected during driving.
      sim.reset();vslam.reset({x:sx,y:sy,theta:sDeg*Math.PI/180});esp.reset(t*1000);
      nextCamera=t;
    }
    Object.assign(sim.vehicle, { x: sx, y: sy, theta: (sDeg * Math.PI) / 180, v: 0, omega: 0, steerAngle: 0, collision: false });
    poseHistory.length = 0; motionHistory.s.length = 0;
    nextLidar = nextDepth = nextPerimeter = t;
    Object.assign(vslam.pose, { x: sx, y: sy, theta: (sDeg * Math.PI) / 180, v: 0 });
    // Each task explicitly supplies a known pose. Failure evidence from the previous
    // location cannot describe this new fixture; ordinary driving never clears it here.
    vslam._lastMatchPose = null;
    vslam._lastGoodMatchS = null;
    vslam._frontRangeHits.clear();
    vslam._crawlerSupport.clear();
    vslam._navRangeChanged = false;
    vslam._matchFailStreak = 0;
    vslam._lostSince = null;
    vslam.mapLost = false;
    progress({ hb: task.id, phase: 'teleport', slamErrBeforeCm: +(Math.hypot(vslam.pose.x - sim.vehicle.x, vslam.pose.y - sim.vehicle.y) * 100).toFixed(1) });
    await yieldToEventLoop();
    for (let i = 0; i < 30; i++) frame({ steering: 0, throttle: 0 });
    const slamErrStartCm = +(Math.hypot(vslam.pose.x - sim.vehicle.x, vslam.pose.y - sim.vehicle.y) * 100).toFixed(1);
    progress({ hb: task.id, phase: 'settled', slamErrStartCm });
    await yieldToEventLoop();
    const startClearCm = +(gtCollisionClearance(sim, sx, sy) * 100).toFixed(1);
    const start = { x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta };
    const refLen = shortestPathLen(sim, start.x, start.y, gx, gy);
    progress({ hb: task.id, phase: 'ref', refLen });
    await yieldToEventLoop();
    const w1 = performance.now();
    const startAngleDeg = Math.round(Math.abs(Math.atan2(Math.sin(Math.atan2(gy - start.y, gx - start.x) - start.theta), Math.cos(Math.atan2(gy - start.y, gx - start.x) - start.theta))) * 180 / Math.PI);

    if (vslam.navStats) { vslam.navStats.plans = 0; vslam.navStats.replanReasons = {}; vslam.navStats.failures = 0; vslam.navStats.fallbacks = 0; vslam.navStats.lastFailure = null; }
    if (vslam.driveConfig) vslam.driveConfig.crawl = CRAWL;
    const pp0 = performance.now();
    const planTrace = [];
    const setPlan = vslam._setNavPlan;
    if (params.get('trace') === '1') vslam._setNavPlan = function(plan) {
      planTrace.push({ t: +t.toFixed(3), correction: this._navArriveTries, pose: { ...this.pose }, target: { ...this.navTarget },
        segments: plan.segments.map(s => ({ dir: s.dir, pts: s.pts.map(p => ({ ...p })) })) });
      return setPlan.call(this, plan);
    };
    vslam.planPathTo(gx, gy);
    planMs = Math.max(planMs, performance.now() - pp0);

    const t0 = t;
    let driven = 0;
    let collisions = 0;
    let contactS = 0;
    let wasColliding = false;
    let minClear = Infinity;
    let maxBodyRoll = 0, maxBodyPitch = 0;
    const terrainBefore = vslam.terrainRecoveries;
    let minAt = null;
    let dirChanges = 0;
    let lastDir = 0;
    let arrivedT = null;
    let stoppedT = null;
    let maxCmdPlanMs = 0;
    const states = {};
    const traj = [];
    const estimatorTrace = [];
    const depthTrace = [];
    let px = sim.vehicle.x;
    let py = sim.vehicle.y;

    while (t - t0 < TASK_TIMEOUT) {
      const c0 = performance.now();
      const cmd = vslam.autonomyActive ? vslam.computeAutonomyCommand(DT) : { active: false, steering: 0, throttle: 0 };
      maxCmdPlanMs = Math.max(maxCmdPlanMs, performance.now() - c0);
      if (cmd.maneuverState) states[cmd.maneuverState] = (states[cmd.maneuverState] || 0) + 1;
      if (!cmd.active) {
        vslam.lastCmdSteering = 0;
        vslam.lastCmdThrottle = 0;
      }
      const step = frame(cmd.active ? cmd : { steering: 0, throttle: 0 });
      if (step.depthDiagnostic) depthTrace.push({t:+(t-t0).toFixed(3),...step.depthDiagnostic});
      const v = step.vehicle;
      maxBodyRoll = Math.max(maxBodyRoll, Math.abs(v.roll || 0));
      maxBodyPitch = Math.max(maxBodyPitch, Math.abs(v.pitch || 0));
      driven += Math.hypot(v.x - px, v.y - py);
      px = v.x;
      py = v.y;
      if (v.collision) {
        contactS += DT;
        if (!wasColliding) collisions++;
      }
      wasColliding = v.collision;
      {
        const c = gtCollisionClearance(sim, v.x, v.y);
        if (c < minClear) {
          minClear = c;
          const f = vslam._navField;
          // What the planner believed: clearance (minus footprint) at the SLAM pose, and at the true pose
          minAt = { x: +v.x.toFixed(3), y: +v.y.toFixed(3), slamErrCm: +(Math.hypot(vslam.pose.x - v.x, vslam.pose.y - v.y) * 100).toFixed(1),
            mapClrAtSlamCm: f ? +((f.at(vslam.pose.x, vslam.pose.y)) * 100).toFixed(1) : null,
            mapClrAtTrueCm: f ? +(f.at(v.x, v.y) * 100).toFixed(1) : null,
            state: vslam.autonomyState || null };
        }
      }
      const dir = v.v > 0.015 ? 1 : (v.v < -0.015 ? -1 : 0);
      if (dir !== 0) {
        if (lastDir !== 0 && dir !== lastDir) dirChanges++;
        lastDir = dir;
      }
      if (params.get('trace') === '1' && frames % 30 === 0) {
        estimatorTrace.push({ t: +(t - t0).toFixed(2), pose: {...vslam.pose},
          prior: {...vslam.lastControlPrior}, attitude: {...vslam.attitude},
          crawler: params.get('suite')==='crawler' ? {stats:vslam._crawlerSupport.stats,cells:vslam._crawlerSupport.cells.size,
            expected:vslam._crawlerSupport.expectedContact(vslam.pose,vslam._clockS),
            blocked:[...vslam._frontRangeHits.values()].filter(p=>vslam._clockS-p.t<.8&&!vslam._crawlerCanCross(p.x,p.y,p.z)).slice(0,16)} : undefined,
          actual: {x:v.x,y:v.y,z:v.z,theta:v.theta,v:v.v,pitch:v.pitch,roll:v.roll,R:v.R?.slice()},
          mapLost: vslam.mapLost, match: {...vslam.scanMatch},
          matchFailures: vslam._matchFailStreak, visual: {...vslam.lastVisualMotion} });
        traj.push([+(t - t0).toFixed(1), +v.x.toFixed(2), +v.y.toFixed(2), +(v.theta * 180 / Math.PI).toFixed(0), +v.v.toFixed(2), cmd.maneuverState || '-']);
      }
      if (!vslam.autonomyActive && stoppedT === null) stoppedT = t - t0;
      if (!vslam.autonomyActive && vslam.goalReached && arrivedT === null) arrivedT = t - t0;
      if (frames % 60 === 0) await yieldToEventLoop();
      if (frames % HB_FRAMES === 0) {
        progress({ hb: task.id, t: +(t - t0).toFixed(1), wallS: +((performance.now() - w1) / 1000).toFixed(1),
          x: +v.x.toFixed(2), y: +v.y.toFixed(2), state: cmd.maneuverState || '-', plans: vslam.navStats?.plans,
          lastPlanMs: vslam.navStats ? +vslam.navStats.lastPlanMs.toFixed(1) : null });
        await yieldToEventLoop();
      }
      if (stoppedT !== null && t - t0 > stoppedT + 1.0) break;
    }
    const v = sim.vehicle;
    const finalErr = Math.hypot(v.x - gx, v.y - gy);
    const slamErr = Math.hypot(vslam.pose.x - v.x, vslam.pose.y - v.y);
    const ctrlErr = Math.hypot(vslam.pose.x - gx, vslam.pose.y - gy); // where the truck *believes* it stopped
    results.push({
      id: task.id,
      terrainEvents: params.get('suite')==='crawler' ? terrainEvents.splice(0) : undefined,
      startClearCm,
      requestedGoalClearCm: +(gtCollisionClearance(sim, gx, gy) * 100).toFixed(1),
      goalFixtureWarning: gtCollisionClearance(sim, gx, gy) < 0 ? 'requested footprint overlaps collision proxy' : undefined,
      slamErrStartCm,
      plans: vslam.navStats ? vslam.navStats.plans : null,
      failedPlans: vslam.navStats?.failures || 0,
      lastPlanFailure: vslam.navStats?.lastFailure || null,
      failureMap: params.get('trace') === '1' && (vslam.navigationResult === 'unreachable' || vslam.navigationResult === 'stopped-short') ? {
        dim: GRID_DIM, res: GRID_RES_M,
        origin: [vslam.gridOriginX - MAP_HALF_M, vslam.gridOriginY - MAP_HALF_M],
        occupied: Array.from(vslam.logOdds.keys()).filter(i => vslam.logOdds[i] > 0.75),
        pose: { ...vslam.pose }, target: { ...vslam.navTarget }, vehicle: { ...vslam.vehicle },
      } : undefined,
      ok: startClearCm >= 0 && arrivedT !== null && finalErr <= SUCCESS_RADIUS,
      fixtureWarning: startClearCm < 0 ? 'start overlaps analytic collision model' : undefined,
      navigationResult: vslam.navigationResult || null,
      targetAdjustmentCm: vslam.navTarget ? +(Math.hypot(vslam.navTarget.x - gx, vslam.navTarget.y - gy) * 100).toFixed(1) : null,
      targetErrorCm: vslam.navTarget ? +(Math.hypot(vslam.pose.x - vslam.navTarget.x, vslam.pose.y - vslam.navTarget.y) * 100).toFixed(1) : null,
      timeS: +(stoppedT ?? TASK_TIMEOUT).toFixed(1),
      finalErrCm: +(finalErr * 100).toFixed(1),
      ctrlErrCm: +(ctrlErr * 100).toFixed(1),
      slamErrCm: +(slamErr * 100).toFixed(1),
      collisions,
      contactS: +contactS.toFixed(2),
      minClearCm: +(minClear * 100).toFixed(1),
      maxBodyRollDeg: +(maxBodyRoll * 180 / Math.PI).toFixed(1),
      maxBodyPitchDeg: +(maxBodyPitch * 180 / Math.PI).toFixed(1),
      terrainRecoveries: vslam.terrainRecoveries - terrainBefore,
      minAt,
      blocks: (vslam.navStats.blocks || []).slice(-6),
      drivenM: +driven.toFixed(2),
      refM: refLen === null ? null : +refLen.toFixed(2),
      efficiency: refLen ? +(refLen / Math.max(driven, 1e-3)).toFixed(2) : null,
      dirChanges,
      startAngleDeg,
      replans: vslam.navStats ? { ...vslam.navStats.replanReasons } : undefined,
      maxCmdMs: +maxCmdPlanMs.toFixed(1),
      driveWallMs: Math.round(performance.now() - w1),
      states,
      traj: traj.length ? traj : undefined,
      estimatorTrace: estimatorTrace.length ? estimatorTrace : undefined,
      depthTrace: depthTrace.length ? depthTrace : undefined,
      planTrace: planTrace.length ? planTrace : undefined,
    });
    vslam._setNavPlan = setPlan;
    progress({ task: results[results.length - 1] });
    await yieldToEventLoop();
  }

  const n = results.length;
  const sum = (f) => results.reduce((a, r) => a + (f(r) || 0), 0);
  const okRuns = results.filter((r) => r.ok);
  const summary = {
    tasks: n,
    success: okRuns.length,
    contactFreeArrivals: okRuns.filter(r => r.collisions === 0).length,
    successRate: +(okRuns.length / Math.max(1, n)).toFixed(2),
    totalTimeS: +sum((r) => r.timeS).toFixed(1),
    collisions: sum((r) => r.collisions),
    contactS: +sum((r) => r.contactS).toFixed(2),
    meanEfficiency: +(sum((r) => r.efficiency) / Math.max(1, n)).toFixed(2),
    dirChanges: sum((r) => r.dirChanges),
    meanFinalErrCm: +(sum((r) => r.finalErrCm) / Math.max(1, n)).toFixed(1),
    worstMinClearCm: Math.min(...results.map((r) => r.minClearCm)),
    maxPlanMs: +Math.max(planMs, vslam.navStats.maxPlanMs || 0).toFixed(1),
    maxCmdMs: Math.max(...results.map((r) => r.maxCmdMs)),
    meanSlamMs: +(procMs / Math.max(1, frames)).toFixed(2),
  };
  const result = { camera: { enabled: USE_CAMERA, hz: CAMERA_HZ, delayMs: CAMERA_DELAY_MS, captured: cameraSequence, stats: { ...vslam.visualFrames.stats }, motionDecisions: { ...vslam.visualMotionCounts } }, fixtureVersion: sim.terrainFixtures.length ? 'crawler-transitions-v1' : 'room-solids-v2', validBaseline: !PREMAP || phase.mapLapComplete === true, suite: params.get('suite') || 'original', physics: Boolean(sim.physics), phase, premap: PREMAP, crawl: CRAWL, noise: USE_NOISE, geometry:sim.sensorGeometry, realisticSensors, lidarTurns, mapLapSeconds, vehicleRadius: VEHICLE_RADIUS, summary, results };
  result.legacyStationary = params.get('legacyStationary') === '1';
  result.camera.model = sim.cameraModel;
  result.camera.calibration = simCameraCal(sim.cameraModel);
  result.sensors = { ...vslam.sensorConfig };
  result.noiseSeeds = noiseSeeds;
  result.lowClearanceCost = vslam.navigationClearanceCost();
  result.terrainRecovery = vslam.driveConfig.terrainRecovery !== false;
  result.inputs = PHONE_INPUTS ? 'phone-esc-prior-no-contact' : COCKPIT_INPUTS ? 'cockpit-exact-speed-contact-control' : 'measured-speed-contact-control';
  result.frontRangeGuard = vslam.driveConfig.frontRangeGuard !== false;
  result.speedCurve = speedCurve?.summary() ?? null;
  result.maxAutoYawRate = vslam.driveConfig.maxAutoYawRate ?? .65;
  result.kinematics = params.get('legacyReference') === '1' ? 'rear-reference-control' : 'wheelbase-midpoint-v1';
  log(JSON.stringify(result, null, 2));
  window.__BENCH_RESULT__ = result;
  const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
  ws.onopen = () => {
    ws.send(JSON.stringify({ type: 'bench_result', result }));
    setTimeout(() => ws.close(), 300);
  };
}

run().catch((err) => {
  log(`NAVBENCH ERROR: ${err?.stack || err}`);
  const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
  ws.onopen = () => ws.send(JSON.stringify({ type: 'bench_result', error: String(err?.stack || err) }));
});
