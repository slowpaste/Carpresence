/**
 * Headless mapping benchmark.
 *
 * Drives the synthetic SCX30 along a fixed ground-truth waypoint route (two laps through the
 * main room and the north annex), feeds the sensors to the VSLAM at a fixed time step and
 * scores the result against ground truth:
 *   - trajectory error (RMSE / max / final)
 *   - occupancy precision: share of occupied cells within 7.5 cm of a real surface
 *   - occupancy recall: share of real wall / rock outline samples with an occupied cell within 7.5 cm
 *
 * URL params: seconds (sim time cap), camera=0|1, noise=0|1, report=ws|dom
 * Results are posted to the WebSocket relay as {type:'bench_result'} and written into #out.
 */

import { SyntheticSCX30World, ARENA_HALF_SIZE, ANNEX_NORTH_Y, DOORWAY_X_MIN, DOORWAY_X_MAX } from './sim-world.js';
import { MonocularIMUVSLAM, GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { gauss, gtSurfaceDistance, perturbScans as perturbScansWith, reseed } from './bench-common.js';

const perturbScans = (d500, perim, tof) => perturbScansWith(d500, perim, tof, USE_NOISE);

const params = new URLSearchParams(location.search);
// Debug knobs for the MuJoCo model: pd_<name>=<number>
globalThis.__physDbg = Object.fromEntries([...params].filter(([k]) => k.startsWith('pd_')).map(([k, v]) => [k.slice(3), +v]));
const MAX_SECONDS = parseFloat(params.get('seconds') || '260');
const USE_CAMERA = params.get('camera') === '1';
const USE_NOISE = params.get('noise') !== '0';
// No wheel encoder on the SCX30: the speed prior is an ESC-throttle estimate with scale error + jitter
const ODOM_SCALE_ERR = parseFloat(params.get('odomScale') || '1.12');
const DT = 1 / 60;

const out = document.getElementById('out');
const log = (s) => { out.textContent += `${s}\n`; };

const LAP = [
  [-0.6, -1.55], [0.9, -1.6], [1.55, -1.2], [1.55, 0.2], [1.5, 1.5], [0.4, 1.55],
  [-0.95, 1.5], [-0.95, 2.6], [-1.4, 3.6], [-0.9, 4.15], [0.3, 4.15], [1.5, 4.1],
  [1.5, 2.6], [0.3, 2.5], [-0.95, 2.45], [-0.95, 1.45], [-1.72, 1.2], [-1.72, -0.6],
  [-1.2, -1.25],
];
const LAPS = parseInt(params.get('laps') || '2', 10);
const ROUTE = Array.from({ length: LAPS }, () => LAP).flat();
// Pose "hiccups": kick=t:dx:dy:dthDeg[,t:...] shifts the SLAM pose (not the truck) at sim time t,
// like a wheel slip, a bump or a bad match; the map must recover without being corrupted.
const KICKS = (params.get('kick') || '').split(',').filter(Boolean).map((k) => {
  const [kt, dx, dy, dth] = k.split(':').map(Number);
  return { t: kt, dx: dx || 0, dy: dy || 0, dth: ((dth || 0) * Math.PI) / 180, done: false };
});

function gtOutlineSamples(sim) {
  const S = ARENA_HALF_SIZE;
  const NY = ANNEX_NORTH_Y;
  const pts = [];
  const seg = (x0, y0, x1, y1, inset = 0.0) => {
    const len = Math.hypot(x1 - x0, y1 - y0);
    const n = Math.max(1, Math.round(len / 0.05));
    for (let i = 0; i <= n; i++) {
      pts.push([x0 + ((x1 - x0) * i) / n, y0 + ((y1 - y0) * i) / n]);
    }
  };
  seg(-S, -S, 1.58, -S);
  seg(S, -S, S, -0.88);
  seg(S, 0.68, S, NY);
  seg(S, NY, -S, NY);
  seg(-S, NY, -S, -S);
  seg(-S, S, DOORWAY_X_MIN, S);
  seg(DOORWAY_X_MAX, S, S, S);
  for (const o of sim.obstacles) {
    const r = o.radius * 0.92;
    const n = Math.round((2 * Math.PI * r) / 0.05);
    for (let i = 0; i < n; i++) {
      const a = (i / n) * Math.PI * 2;
      pts.push([o.x + r * Math.cos(a), o.y + r * Math.sin(a)]);
    }
  }
  return pts;
}

function occupiedCells(vslam) {
  const cells = [];
  for (let gy = 0; gy < GRID_DIM; gy++) {
    for (let gx = 0; gx < GRID_DIM; gx++) {
      if (vslam.logOdds[gy * GRID_DIM + gx] > 0.65) {
        cells.push([
          vslam.gridOriginX - MAP_HALF_M + (gx + 0.5) * GRID_RES_M,
          vslam.gridOriginY - MAP_HALF_M + (gy + 0.5) * GRID_RES_M,
        ]);
      }
    }
  }
  return cells;
}

function scoreMap(sim, vslam) {
  const cells = occupiedCells(vslam);
  let good = 0;
  let ghost = 0;
  let sumErr = 0;
  for (const [x, y] of cells) {
    const d = gtSurfaceDistance(sim, x, y);
    sumErr += Math.min(d, 0.5);
    if (d <= 0.075) good++;
    if (d > 0.15) ghost++;
  }
  const outline = gtOutlineSamples(sim);
  const cellSet = new Set();
  for (let gy = 0; gy < GRID_DIM; gy++) {
    for (let gx = 0; gx < GRID_DIM; gx++) {
      if (vslam.logOdds[gy * GRID_DIM + gx] > 0.65) cellSet.add(gy * GRID_DIM + gx);
    }
  }
  let found = 0;
  for (const [x, y] of outline) {
    const gx0 = Math.floor((x - vslam.gridOriginX + MAP_HALF_M) / GRID_RES_M);
    const gy0 = Math.floor((y - vslam.gridOriginY + MAP_HALF_M) / GRID_RES_M);
    let hit = false;
    for (let dy = -2; dy <= 2 && !hit; dy++) {
      for (let dx = -2; dx <= 2 && !hit; dx++) {
        if (cellSet.has((gy0 + dy) * GRID_DIM + gx0 + dx)) {
          const cx = vslam.gridOriginX - MAP_HALF_M + (gx0 + dx + 0.5) * GRID_RES_M;
          const cy = vslam.gridOriginY - MAP_HALF_M + (gy0 + dy + 0.5) * GRID_RES_M;
          if (Math.hypot(cx - x, cy - y) <= 0.075) hit = true;
        }
      }
    }
    if (hit) found++;
  }
  return {
    occupiedCells: cells.length,
    precision: cells.length ? good / cells.length : 0,
    ghostFrac: cells.length ? ghost / cells.length : 0,
    meanCellErrCm: cells.length ? (sumErr / cells.length) * 100 : 0,
    recall: found / outline.length,
    ...scoreFloor(sim, vslam),
  };
}

/**
 * Floor quality. Open floor = > 15 cm from any wall/rock/furniture surface (and inside the house).
 *   floorFreeFrac   share of open floor mapped as free (known floor)
 *   floorObstFrac   share of open floor mapped as obstacle (phantom obstacles)
 *   bumpObstFrac    same, restricted to the drivable 2-3 cm terrain mounds
 *   groundRmseCm    learned ground height vs true terrain height, columns with ground evidence
 *   phantomVoxels   occupied non-floor voxels over open floor (what the 3D view draws as stuff)
 */
function scoreFloor(sim, vslam) {
  const vm = vslam.voxelMap;
  let open = 0, free = 0, obst = 0, bump = 0, bumpObst = 0, gN = 0, gSum = 0;
  for (let y = -1.975; y < 4.6; y += 0.05) {
    for (let x = -1.975; x < 2.0; x += 0.05) {
      if (gtSurfaceDistance(sim, x, y) <= 0.15) continue;
      const col = vm.worldToCol(x, y);
      if (col < 0) continue;
      open++;
      const lo = vslam.logOdds[col];
      if (lo < -0.18) free++;
      if (lo > 0.65) obst++;
      const onBump = sim.terrainBumps.some((b) => Math.hypot(x - b.x, y - b.y) < b.radius);
      if (onBump) { bump++; if (lo > 0.65) bumpObst++; }
      const g = vm.groundZ[col];
      if (!Number.isNaN(g)) { const e = g - sim.getGroundElevation(x, y); gSum += e * e; gN++; }
    }
  }
  let phantom = 0;
  vm.forEachOccupied(-2, -2, 2, 4.6, (x, y, z, l, isFloor) => {
    if (!isFloor && gtSurfaceDistance(sim, x, y) > 0.15) phantom++;
  });
  return {
    floorFreeFrac: open ? free / open : 0,
    floorObstFrac: open ? obst / open : 0,
    bumpObstFrac: bump ? bumpObst / bump : 0,
    groundRmseCm: gN ? Math.sqrt(gSum / gN) * 100 : 0,
    groundKnownFrac: open ? gN / open : 0,
    phantomVoxels: phantom,
  };
}

// Progress socket (per-lap rows reach the runner even if a long run times out)
let progressWs = null;
const progressQueue = [];
function reportProgress(data) {
  const msg = JSON.stringify({ type: 'bench_progress', data });
  if (progressWs && progressWs.readyState === 1) progressWs.send(msg);
  else progressQueue.push(msg);
}
const yieldToEventLoop = () => new Promise((r) => setTimeout(r, 0));

async function run() {
  progressWs = new WebSocket(`ws://${location.host}/ws?role=operator`);
  progressWs.onopen = () => { while (progressQueue.length) progressWs.send(progressQueue.shift()); };
  let frameNo = 0;
  const sim = new SyntheticSCX30World();
  const vslam = new MonocularIMUVSLAM();
  if (params.get('seed')) {
    // Different noise realisation for both the bench perturbations and the simulator IMU
    const sd = parseInt(params.get('seed'), 10);
    reseed(987654321 + sd * 7919);
    sim.rng = sim.constructor.seededRandomFor ? sim.constructor.seededRandomFor(42069 + sd) : sim.rng;
  }
  // Rigid-body MuJoCo truck unless `physics=0` (kinematic model)
  if ((new URLSearchParams(location.search)).get('physics') !== '0') await sim.initPhysics();
  sim.reset();
  vslam.sensorConfig.nx1Camera = USE_CAMERA;
  const sensorList = (params.get('sensors') || 'd500,tof4,tof8').split(',');
  vslam.sensorConfig.d500Lidar360 = sensorList.includes('d500');
  vslam.sensorConfig.tof400c3x = sensorList.includes('tof4');
  vslam.sensorConfig.frontTof8x8 = sensorList.includes('tof8');
  if (params.get('voMax')) vslam.mapConfig.voMaxRangeM = parseFloat(params.get('voMax'));
  if (params.get('planeTol')) vslam.mapConfig.matchPlaneTolM = parseFloat(params.get('planeTol'));
  if (params.get('attK')) vslam.mapConfig.attitudeGain = parseFloat(params.get('attK'));
  if (params.get('keep')) vslam.mapConfig.keepPerPlace = parseInt(params.get('keep'), 10);
  if (params.get('rebuildEvery')) vslam.mapConfig.rebuildEveryKf = parseInt(params.get('rebuildEvery'), 10);
  if (params.get('chassis') === 'simple') sim.simpleChassis = true;
  if (params.get('tiltBias') === '0') sim.noTiltGyroBias = true;
  if (params.get('realism') === '1') {
    // A lidar mounted nose-down by a degree that the SLAM does not know about
    sim.realism = { d500MountPitchRad: (parseFloat(params.get('mountPitchDeg') || '-1.0') * Math.PI) / 180 };
  }
  vslam.reset({ x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta });

  const cam = document.createElement('canvas');
  cam.width = 480;
  cam.height = 300;
  const camCtx = cam.getContext('2d');

  let wp = 0;
  let t = 0;
  let errSum = 0;
  let errN = 0;
  let errMax = 0;
  let headSum = 0;
  let procMs = 0;
  let procMaxMs = 0;
  const lap1End = { done: false, score: null };
  const lapScores = [];
  const lapProc = { ms: 0, n: 0, max: 0 };
  const kickLog = [];
  const trace = [];
  let nextTrace = 0;
  let smOk = 0;
  let smTry = 0;
  const t0 = performance.now();

  while (t < MAX_SECONDS && wp < ROUTE.length) {
    const v = sim.vehicle;
    const [gx, gy] = ROUTE[wp];
    const dist = Math.hypot(gx - v.x, gy - v.y);
    if (dist < 0.18) {
      wp++;
      if (wp === LAP.length && !lap1End.done) {
        lap1End.done = true;
        lap1End.score = scoreMap(sim, vslam);
      }
      if (wp % LAP.length === 0) {
        const sc = scoreMap(sim, vslam);
        const lapRow = { lap: wp / LAP.length, t: +t.toFixed(0), precision: +sc.precision.toFixed(3), ghost: +sc.ghostFrac.toFixed(3),
          recall: +sc.recall.toFixed(3), cellErrCm: +sc.meanCellErrCm.toFixed(2), occCells: sc.occupiedCells,
          kfs: vslam.keyframes.length, pruned: vslam.mapStats ? vslam.mapStats.prunedKeyframes : 0, maintMs: vslam.mapStats ? +vslam.mapStats.maintenanceMs.toFixed(0) : 0, unrel: vslam.mapStats?.unreliableKeyframes, lostF: vslam.mapStats?.lostFrames, rebuilds: vslam.mapStats?.rebuilds, rbWork: vslam.mapStats?.lastRebuildWorkMs, rbWall: vslam.mapStats?.lastRebuildWallMs, optMaxMs: +Math.max(0, ...vslam.loopClosures.map((l) => l.elapsedMs || 0)).toFixed(0), lcMaxMs: +(vslam.mapStats?.lcSearchMaxMs || 0).toFixed(0), rays: vslam.keyframes.reduce((a, k) => a + k.rayCount, 0), edges: vslam.poseEdges.length, loops: vslam.loopClosures.length, trail: vslam.vioTrail.length,
          poseErrCm: +(Math.hypot(vslam.pose.x - sim.vehicle.x, vslam.pose.y - sim.vehicle.y) * 100).toFixed(1),
          floorFree: +sc.floorFreeFrac.toFixed(3), floorObst: +sc.floorObstFrac.toFixed(4), bumpObst: +sc.bumpObstFrac.toFixed(3),
          groundRmseCm: +sc.groundRmseCm.toFixed(2), phantomVox: sc.phantomVoxels,
          lapMeanMs: +(lapProc.ms / Math.max(1, lapProc.n)).toFixed(2), lapMaxMs: +lapProc.max.toFixed(1) };
        lapScores.push(lapRow);
        lapProc.ms = 0; lapProc.n = 0; lapProc.max = 0;
        if (reportProgress) reportProgress({ lap: lapRow });
      }
      continue;
    }
    const desired = Math.atan2(gy - v.y, gx - v.x);
    let alpha = desired - v.theta;
    while (alpha > Math.PI) alpha -= 2 * Math.PI;
    while (alpha < -Math.PI) alpha += 2 * Math.PI;
    // Sim steering sign: positive servo -> negative omega
    const steerNorm = Math.max(-1, Math.min(1, -alpha * 1.8));
    const throtNorm = Math.abs(alpha) > 1.2 ? 0.35 : 0.65;
    const step = sim.step(1500 + throtNorm * 500, 1500 + steerNorm * 350, DT, { crawlMode: true });

    if (USE_CAMERA) sim.renderOnboardCamera(camCtx, cam.width, cam.height);
    const tofZones = sim.sampleToFGrid8x8();
    const perimeterToF = sim.samplePerimeterToF3();
    const d500Scan = sim.sampleD500Lidar360(90);
    perturbScans(d500Scan, perimeterToF, tofZones);
    for (const r of d500Scan) if (r.hitType === 'floor') run._floorHits = (run._floorHits || 0) + 1;
    run._maxPitch = Math.max(run._maxPitch || 0, Math.abs(sim.vehicle.pitch), Math.abs(sim.vehicle.roll));

    for (const k of KICKS) {
      if (!k.done && t >= k.t) {
        k.done = true;
        vslam.pose.x += k.dx;
        vslam.pose.y += k.dy;
        vslam.pose.theta += k.dth;
        kickLog.push({ t: +t.toFixed(1), ...k });
      }
    }
    const p0 = performance.now();
    vslam.processFrame(
      cam,
      step.imu,
      { v: step.vehicle.v * ODOM_SCALE_ERR + (USE_NOISE ? gauss() * 0.03 : 0), omega: step.vehicle.omega },
      DT,
      { ...step.vehicle, tofZones, perimeterToF, d500Scan }
    );
    const pMs = performance.now() - p0;
    procMs += pMs;
    lapProc.ms += pMs; lapProc.n++; lapProc.max = Math.max(lapProc.max, pMs);
    procMaxMs = Math.max(procMaxMs, pMs);

    const e = Math.hypot(vslam.pose.x - sim.vehicle.x, vslam.pose.y - sim.vehicle.y);
    {
      const ep = vslam.attitude.pitch - sim.vehicle.pitch;
      const er = vslam.attitude.roll - sim.vehicle.roll;
      const ez = vslam.pose.z - sim.vehicle.z;
      run._att = run._att || { p2: 0, r2: 0, z2: 0, pMax: 0, rMax: 0, zMax: 0, n: 0 };
      const A = run._att;
      A.p2 += ep * ep; A.r2 += er * er; A.z2 += ez * ez; A.n++;
      A.dx = (A.dx || 0) + (vslam.pose.x - sim.vehicle.x); A.dy = (A.dy || 0) + (vslam.pose.y - sim.vehicle.y);
      A.e2 = (A.e2 || 0) + (vslam.pose.x - sim.vehicle.x) ** 2 + (vslam.pose.y - sim.vehicle.y) ** 2;
      A.pMax = Math.max(A.pMax, Math.abs(ep)); A.rMax = Math.max(A.rMax, Math.abs(er)); A.zMax = Math.max(A.zMax, Math.abs(ez));
    }
    let he = vslam.pose.theta - sim.vehicle.theta;
    while (he > Math.PI) he -= 2 * Math.PI;
    while (he < -Math.PI) he += 2 * Math.PI;
    errSum += e * e;
    headSum += he * he;
    {
      const C = (run._phys = run._phys || { coll: 0, belly: 0, lift: 0, collT: [], hdMax: 0, hdT: 0, hdLog: [] });
      if (sim.vehicle.collision) { C.coll++; if (C.collT.length < 12 && (!C.collT.length || t - C.collT[C.collT.length - 1] > 1)) C.collT.push(+t.toFixed(1)); }
      if (sim.vehicle.bellyContact) C.belly++;
      if ((sim.vehicle.wheelsDown ?? 4) < 3) C.lift++;
      const tilt = Math.max(Math.abs(sim.vehicle.pitch), Math.abs(sim.vehicle.roll));
      if (tilt > 0.035 && (!C.tiltLog || C.tiltLog.length < 30) && (!C._lastTiltT || t - C._lastTiltT > 0.5)) {
        C._lastTiltT = t;
        let near = null, nd = 9;
        for (const ob of sim.obstacles) { const d = Math.hypot(sim.vehicle.x - ob.x, sim.vehicle.y - ob.y) - ob.radius; if (d < nd) { nd = d; near = ob.id; } }
        (C.tiltLog = C.tiltLog || []).push([+t.toFixed(1), +(sim.vehicle.pitch * 57.3).toFixed(1), +(sim.vehicle.roll * 57.3).toFixed(1), near, +nd.toFixed(3), +sim.vehicle.x.toFixed(2), +sim.vehicle.y.toFixed(2)]);
      }
      if (Math.abs(he) > C.hdMax) { C.hdMax = Math.abs(he); C.hdT = +t.toFixed(1); }
      if (C._t != null && sim.lastImu) {
        // Integrated (bias-free) gyro yaw against ground truth: separates sensor from estimator error
        C.gz = (C.gz || 0) + (sim.lastImu.gyro.z - sim.gyroBiasZ) * (sim.time - C._t);
        let d = sim.vehicle.theta - C._th;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        C.th = (C.th || 0) + d;
      }
      C._t = sim.time; C._th = sim.vehicle.theta;
      if (frameNo % 250 === 0) C.hdLog.push([+t.toFixed(0), +(he * 57.3).toFixed(2), +(e * 100).toFixed(1), +(((C.gz || 0) - (C.th || 0)) * 57.3).toFixed(2)]);
    }
    errN++;
    errMax = Math.max(errMax, e);
    if (vslam.loopClosures.length > (run._lc || 0)) {
      for (let k = run._lc || 0; k < vslam.loopClosures.length; k++) {
        const lc = vslam.loopClosures[k];
        trace.push(['LC', +t.toFixed(1), lc.mode, +(lc.corrCm || 0).toFixed(1), +(lc.corrDeg || 0).toFixed(1), lc.a?.id, lc.b?.id, +(e * 100).toFixed(1)]);
      }
      run._lc = vslam.loopClosures.length;
    }
    if (vslam.scanMatch?.attempted) { smTry++; if (vslam.scanMatch.ok) smOk++; }
    if (t >= nextTrace) {
      nextTrace += +(params.get('traceDt') || 4);
      trace.push([+t.toFixed(0), +(e * 100).toFixed(1), +((he * 180) / Math.PI).toFixed(1),
        vslam.scanMatch ? +vslam.scanMatch.score.toFixed(2) : null,
        vslam.scanMatch ? +vslam.scanMatch.inlierFrac.toFixed(2) : null,
        vslam.odomScale ? +vslam.odomScale.toFixed(3) : null, vslam.rangeRateStats ? `w${vslam.rangeRateStats.windows}/r${vslam.rangeRateStats.rejected}/t${vslam.rangeRateStats.turn || 0}/j${vslam.rangeRateStats.jump || 0}/n${vslam.rangeRateStats.noBeam || 0}` : (vslam.scanMatch?.weakAxis ?? null),
        vslam.attitude ? +((vslam.attitude.pitch - sim.vehicle.pitch) * 180 / Math.PI).toFixed(2) : null, vslam.attitude ? +((vslam.attitude.roll - sim.vehicle.roll) * 180 / Math.PI).toFixed(2) : null, +(((vslam.pose.z || 0) - sim.vehicle.z) * 100).toFixed(2), 'v', +sim.vehicle.v.toFixed(3), +(vslam.pose.v || 0).toFixed(3), 'p', +(sim.vehicle.pitch * 57.3).toFixed(2), +(sim.vehicle.roll * 57.3).toFixed(2), 'ax', +(sim.lastImu?.accel.x ?? 0).toFixed(2), 'om', +(sim.vehicle.omega || 0).toFixed(2)]);
    }
    t += DT;
    if (++frameNo % 120 === 0) await yieldToEventLoop();
  }

  let stitch = null;
  if (params.get('stitch') === '1') {
    const before = scoreMap(sim, vslam);
    const r = vslam.stitchMapNow();
    stitch = { added: r.stitched, elapsedMs: +r.elapsedMs.toFixed(1), rebuildMs: +(r.rebuildMs || 0).toFixed(1), precisionBefore: +before.precision.toFixed(3) };
  }
  const finalScore = scoreMap(sim, vslam);
  const finalErr = Math.hypot(vslam.pose.x - sim.vehicle.x, vslam.pose.y - sim.vehicle.y);
  const result = {
    simSeconds: +t.toFixed(1),
    physics: sim.physics ? 'mujoco' : 'kinematic',
    contacts: run._phys ? { collisionFrames: run._phys.coll, collisionAt: run._phys.collT, bellyFrames: run._phys.belly, liftFrames: run._phys.lift, headingMaxDeg: +(run._phys.hdMax * 57.3).toFixed(2), headingMaxAt: run._phys.hdT, headingLog: run._phys.hdLog, tiltLog: run._phys.tiltLog } : null,
    routeCompleted: wp >= ROUTE.length,
    waypointsReached: wp,
    camera: USE_CAMERA,
    noise: USE_NOISE,
    wallMs: Math.round(performance.now() - t0),
    meanProcMs: +(procMs / Math.max(1, errN)).toFixed(3),
    maxProcMs: +procMaxMs.toFixed(1),
    poseRmseCm: +(Math.sqrt(errSum / Math.max(1, errN)) * 100).toFixed(2),
    poseMaxCm: +(errMax * 100).toFixed(2),
    poseFinalCm: +(finalErr * 100).toFixed(2),
    headingRmseDeg: +((Math.sqrt(headSum / Math.max(1, errN)) * 180) / Math.PI).toFixed(2),
    keyframes: vslam.keyframes.length,
    loopClosures: vslam.loopClosures.length,
    lap1: lap1End.score,
    d500FloorHits: run._floorHits || 0,
    maxTiltDeg: +((run._maxPitch || 0) * 57.3).toFixed(2),
    attitudeErr: run._att ? {
      pitchRmsDeg: +(Math.sqrt(run._att.p2 / run._att.n) * 57.3).toFixed(2), pitchMaxDeg: +(run._att.pMax * 57.3).toFixed(2),
      rollRmsDeg: +(Math.sqrt(run._att.r2 / run._att.n) * 57.3).toFixed(2), rollMaxDeg: +(run._att.rMax * 57.3).toFixed(2),
      zRmsCm: +(Math.sqrt(run._att.z2 / run._att.n) * 100).toFixed(2), zMaxCm: +(run._att.zMax * 100).toFixed(2),
      // Trajectory error with the constant map offset removed: a whole map shifted a few cm is
      // harmless to the truck (pose and map agree); this is the error navigation actually sees.
      meanOffsetCm: [+(run._att.dx / run._att.n * 100).toFixed(2), +(run._att.dy / run._att.n * 100).toFixed(2)],
      poseRmseAlignedCm: +(Math.sqrt(Math.max(0, run._att.e2 / run._att.n - (run._att.dx / run._att.n) ** 2 - (run._att.dy / run._att.n) ** 2)) * 100).toFixed(2),
    } : null,
    laps: lapScores,
    kicks: kickLog,
    final: finalScore,
    stitch,
    loopStats: vslam.loopStats,
    scanMatchOkFrac: smTry ? +(smOk / smTry).toFixed(3) : null,
    trace: params.get('trace') === '1' ? trace : undefined,
  };
  for (const k of ['lap1', 'final']) {
    if (result[k]) {
      for (const f of Object.keys(result[k])) {
        result[k][f] = +(+result[k][f]).toFixed(3);
      }
    }
  }
  log(JSON.stringify(result, null, 2));
  window.__BENCH_RESULT__ = result;
  try {
    const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
    ws.onopen = () => {
      ws.send(JSON.stringify({ type: 'bench_result', result }));
      setTimeout(() => ws.close(), 200);
    };
  } catch (err) {
    log(`ws error ${err}`);
  }
}

run().catch((err) => {
  log(`BENCH ERROR: ${err?.stack || err}`);
  try {
    const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
    ws.onopen = () => ws.send(JSON.stringify({ type: 'bench_result', error: String(err?.stack || err) }));
  } catch {
    // ignore
  }
});
