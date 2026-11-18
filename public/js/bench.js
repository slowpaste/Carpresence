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

const params = new URLSearchParams(location.search);
const MAX_SECONDS = parseFloat(params.get('seconds') || '260');
const USE_CAMERA = params.get('camera') === '1';
const USE_NOISE = params.get('noise') !== '0';
// No wheel encoder on the SCX30: the speed prior is an ESC-throttle estimate with scale error + jitter
const ODOM_SCALE_ERR = parseFloat(params.get('odomScale') || '1.12');
const DT = 1 / 60;

const out = document.getElementById('out');
const log = (s) => { out.textContent += `${s}\n`; };

// Deterministic gaussian noise for sensor perturbation (identical across code versions)
let seed = 987654321;
function rand() {
  seed = (seed * 1664525 + 1013904223) >>> 0;
  return seed / 4294967296;
}
function gauss() {
  const u = Math.max(1e-9, rand());
  const v = rand();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

const LAP = [
  [-0.6, -1.55], [0.9, -1.6], [1.55, -1.2], [1.55, 0.2], [1.5, 1.5], [0.4, 1.55],
  [-0.95, 1.5], [-0.95, 2.6], [-1.4, 3.6], [-0.9, 4.15], [0.3, 4.15], [1.5, 4.1],
  [1.5, 2.6], [0.3, 2.5], [-0.95, 2.45], [-0.95, 1.45], [-1.72, 1.2], [-1.72, -0.6],
  [-1.2, -1.25],
];
const ROUTE = [...LAP, ...LAP];

function gtSurfaceDistance(sim, x, y) {
  const S = ARENA_HALF_SIZE;
  const NY = ANNEX_NORTH_Y;
  let d = Infinity;
  const seg = (x0, y0, x1, y1) => {
    const vx = x1 - x0;
    const vy = y1 - y0;
    const t = Math.max(0, Math.min(1, ((x - x0) * vx + (y - y0) * vy) / (vx * vx + vy * vy)));
    d = Math.min(d, Math.hypot(x - (x0 + t * vx), y - (y0 + t * vy)));
  };
  seg(-S, -S, S, -S);
  seg(S, -S, S, NY);
  seg(S, NY, -S, NY);
  seg(-S, NY, -S, -S);
  seg(-S, S, DOORWAY_X_MIN, S);
  seg(DOORWAY_X_MAX, S, S, S);
  for (const o of sim.obstacles) {
    d = Math.min(d, Math.max(0, Math.hypot(x - o.x, y - o.y) - o.radius * 0.92));
  }
  if (sim.preset === 'living_room') {
    const dx = Math.max(1.58 - x, 0, x - 1.96);
    const dy = Math.max(-0.88 - y, 0, y - 0.68);
    d = Math.min(d, Math.hypot(dx, dy));
  }
  return d;
}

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
  };
}

function perturbScans(d500, perim, tof) {
  if (!USE_NOISE) return;
  if (d500) {
    for (const r of d500) {
      if (r.hit) r.distM = Math.max(0.03, r.distM + gauss() * (0.008 + 0.004 * r.distM));
    }
  }
  if (perim) {
    for (const k of Object.keys(perim)) {
      const b = perim[k];
      if (b.hit) b.distM = Math.max(0.03, b.distM + gauss() * 0.012);
    }
  }
  if (tof) {
    for (const z of tof) z.distM = Math.max(0.03, z.distM + gauss() * 0.01);
  }
}

async function run() {
  const sim = new SyntheticSCX30World();
  const vslam = new MonocularIMUVSLAM();
  sim.reset();
  vslam.sensorConfig.nx1Camera = USE_CAMERA;
  const sensorList = (params.get('sensors') || 'd500,tof4,tof8').split(',');
  vslam.sensorConfig.d500Lidar360 = sensorList.includes('d500');
  vslam.sensorConfig.tof400c3x = sensorList.includes('tof4');
  vslam.sensorConfig.frontTof8x8 = sensorList.includes('tof8');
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
    procMaxMs = Math.max(procMaxMs, pMs);

    const e = Math.hypot(vslam.pose.x - sim.vehicle.x, vslam.pose.y - sim.vehicle.y);
    let he = vslam.pose.theta - sim.vehicle.theta;
    while (he > Math.PI) he -= 2 * Math.PI;
    while (he < -Math.PI) he += 2 * Math.PI;
    errSum += e * e;
    headSum += he * he;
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
        vslam.odomScale ? +vslam.odomScale.toFixed(3) : null, vslam.scanMatch?.weakAxis ?? null,
        vslam.attitude ? +((vslam.attitude.pitch - sim.vehicle.pitch) * 180 / Math.PI).toFixed(2) : null, vslam.attitude ? +((vslam.attitude.roll - sim.vehicle.roll) * 180 / Math.PI).toFixed(2) : null, +(((vslam.pose.z || 0) - sim.vehicle.z) * 100).toFixed(2)]);
    }
    t += DT;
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
