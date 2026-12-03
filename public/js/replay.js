/**
 * Offline replay of a recorded run (RunRecorder.kt) through the brain's SLAM pipeline, faster
 * than real time, to tune the lidar against a real room.
 *
 * The step mirrors brain.js tick() (33 ms, IMU averaged per tick, the ESP32's actual ESC pulse as
 * the speed prior, lidar turns prepared by lidar-prep.js, the perimeter ToFs, the camera while its
 * frames keep coming, the speed curve and motion model learning). Keep the two in step when the
 * brain changes.
 *
 * There is no ground truth, so the map is scored on its own consistency:
 *  - crossCm / crossIn5: every D500 hit stored in a keyframe (at the keyframe's final, optimised
 *    pose) against the hits of keyframes recorded at least FAR_KF keyframes apart: the median distance
 *    to the nearest one, and the fraction within 5 cm. Drift, smear and a bad calibration all
 *    spread the same wall into several, so these rise; a sharp, consistent map keeps them low.
 *  - wallCells: occupied 2.5 cm cells for the same room: fewer = thinner, sharper walls.
 *  - matchOk / matchScore: how often and how well turns lock onto the map.
 */

import { MonocularIMUVSLAM, GRID_DIM, GRID_RES_M } from './vslam.js';
import { lidarToScan } from './brain-link.js';
import { MotionHistory, prepareD500 } from './lidar-prep.js';
import { SpeedCurve } from './speed-curve.js';
import { MotionModel } from './motion-model.js';
import { tofFromTelemetry } from './proximity.js';
import { LAYOUT } from './vehicle-spec.js';
import { PeopleTracker } from './people.js';
import { prepareTof8 } from './tof8x8.js';

const TICK_MS = 33;
const TELEMETRY_FRESH_MS = 300;
const FAR_KF = 15;

/**
 * events: parsed run lines ({t, m} | {t, k:'frame', f} | {t, k:'control', …}), in order.
 * frameAt(path) → Promise<ImageBitmap|null> (owned by replay; null skips the camera).
 * cfg: {prep, deskew, ghosts, strays, minIntensity, lidarShiftMs, yawDeg, matchEven, matchCellM,
 *       camera, startS, endS}
 */
export async function replayRun(events, frameAt, cfg = {}) {
  const vslam = new MonocularIMUVSLAM();
  vslam.reset({ x: 0, y: 0, theta: 0 });
  const speedCurve = new SpeedCurve();
  vslam.vehicle.speedCurve = speedCurve;
  const motion = new MotionModel();
  vslam.vehicle.motion = motion; vslam.vehicle.steerTauS = motion.taus().steer;
  Object.assign(vslam.sensorConfig, { nx1Camera: false, nx1Imu: true, frontTof8x8: false, tof400c3x: false, d500Lidar360: false });
  if (cfg.matchEven === false) vslam.mapConfig.matchEven = false;
  if (Number.isFinite(cfg.matchCellM)) vslam.mapConfig.matchCellM = cfg.matchCellM;

  const hist = new MotionHistory(2);
  const people = cfg.people === false ? null : new PeopleTracker();
  const st = { imuAcc: null, lastImu: null, telemetry: null, telemetryMs: -1e9, tofRaw: null, tofFresh: false,
    lidarScan: null, lidarMs: -1e9, lidarFresh: false, lidarTypical: 0, frame: null, frameMs: -1e9, frameRecord: null };
  const stats = { ticks: 0, scans: 0, partial: 0, weak: 0, ghost: 0, stray: 0, matchTry: 0, matchOk: 0, scoreSum: 0, procMs: 0 };
  const yaw = ((cfg.yawDeg || 0) * Math.PI) / 180;
  const shiftS = (cfg.lidarShiftMs || 0) / 1000;
  const t0 = events[0].t;
  const tStart = t0 + (cfg.startS || 0) * 1000, tEnd = cfg.endS ? t0 + cfg.endS * 1000 : Infinity;
  let i = 0, lastTick = null, pendingFrame = null;
  const trail = [];

  try {
  for (let now = tStart; now < tEnd && i < events.length; now += TICK_MS) {
    // Everything that had arrived by this tick
    while (i < events.length && events[i].t <= now) {
      const e = events[i++];
      const m = e.m;
      if (e.k === 'frame') { if (cfg.camera !== false) pendingFrame = e; continue; }
      if (!m) continue;
      if (m.type === 'imu') {
        const s = m.data;
        if (!s?.gyro || !s?.accel) continue;
        if (Number.isFinite(s.t)) hist.push(s.t, s.gyro.z, vslam.pose.v || 0);
        const a = st.imuAcc || (st.imuAcc = { n: 0, gx: 0, gy: 0, gz: 0, ax: 0, ay: 0, az: 0 });
        a.n++; a.gx += s.gyro.x; a.gy += s.gyro.y; a.gz += s.gyro.z; a.ax += s.accel.x; a.ay += s.accel.y; a.az += s.accel.z;
        st.lastImu = s;
      } else if (m.type === 'ble_telemetry') {
        st.telemetry = m.data; st.telemetryMs = e.t;
        st.tofRaw = tofFromTelemetry(m.data); st.tofFresh = true;
      } else if (m.type === 'tof8x8') {
        st.tof8Data = m.data; st.tof8Ms = e.t; st.tof8Fresh = true;
        if (Number.isFinite(m.data?.fovDeg) && m.data.fovDeg >= 20 && m.data.fovDeg <= 100) vslam.tofCalibration.fovDeg = m.data.fovDeg;
      } else if (m.type === 'lidar') {
        const scan = lidarToScan(m);
        if (!scan) continue;
        if (yaw) for (const r of scan) r.relAngle = Math.atan2(Math.sin(r.relAngle + yaw), Math.cos(r.relAngle + yaw));
        if (Number.isFinite(scan.t)) scan.t += shiftS;
        st.lidarTypical = st.lidarTypical ? st.lidarTypical * 0.95 + scan.count * 0.05 : scan.count;
        st.lidarScan = scan; st.lidarMs = e.t; st.lidarFresh = true;
      }
    }
    if (pendingFrame) {
      const record = pendingFrame;
      pendingFrame = null;
      const bmp = await frameAt(record.f);
      if (bmp) {
        if (st.frame !== bmp) st.frame?.close?.();
        st.frame = bmp; st.frameMs = record.t; st.frameRecord = record;
      }
    }
    if (!st.lastImu) { lastTick = now; continue; }
    const dt = lastTick === null ? TICK_MS / 1000 : Math.min(0.08, Math.max(0.005, (now - lastTick) / 1000));
    lastTick = now;

    const telFresh = st.telemetry && now - st.telemetryMs < TELEMETRY_FRESH_MS;
    const escUs = telFresh ? st.telemetry.escPwmUs : 1500;
    const a = st.imuAcc, L = st.lastImu;
    st.imuAcc = null;
    const imu = !a || a.n === 0 ? L : { t: L.t, gyro: { x: a.gx / a.n, y: a.gy / a.n, z: a.gz / a.n }, accel: { x: a.ax / a.n, y: a.ay / a.n, z: a.az / a.n }, compassHeadingRad: L.compassHeadingRad, compassAccuracyDeg: L.compassAccuracyDeg };

    vslam.sensorConfig.nx1Camera = Boolean(st.frame) && now - st.frameMs < 700;
    vslam.sensorConfig.d500Lidar360 = now - st.lidarMs < 1000;
    vslam.sensorConfig.tof400c3x = now - st.telemetryMs < 1000;
    let perimeterToF = null;
    if (st.tofFresh && st.tofRaw) {
      for (const [k, d] of Object.entries(st.tofRaw)) {
        const mnt = LAYOUT.tofs?.[k];
        if (!mnt || !(d > 0.03)) continue;
        (perimeterToF = perimeterToF || {})[k] = { relAngle: mnt.yawRad, distM: d, hit: true };
      }
    }
    st.tofFresh = false;
    vslam.sensorConfig.frontTof8x8 = now - (st.tof8Ms ?? -1e9) < 500;
    const tofZones = st.tof8Fresh && vslam.sensorConfig.frontTof8x8 ? prepareTof8(st.tof8Data, hist) : null;
    st.tof8Fresh = false;
    let d500 = null;
    if (st.lidarFresh) {
      if (cfg.prep === false) d500 = { rays: st.lidarScan, partial: false };
      else {
        d500 = prepareD500(st.lidarScan, hist, {
          tScan: st.lidarScan.t, typicalCount: st.lidarTypical, deskew: cfg.deskew !== false,
          filter: { ghosts: cfg.ghosts !== false, strays: cfg.strays !== false, ...(Number.isFinite(cfg.minIntensity) ? { minIntensity: cfg.minIntensity } : {}) },
        });
        if (people) { const r = people.update(d500.rays, vslam.pose, now / 1000, (x, y) => vslam.isSeenFree(x, y)); vslam.setPeople(r.people, r.forget); stats.peopleMarked = (stats.peopleMarked || 0) + r.marked; }
        stats.weak += d500.stats.weak; stats.ghost += d500.stats.ghost; stats.stray += d500.stats.stray;
        if (d500.partial) stats.partial++;
      }
      stats.scans++;
    }
    st.lidarFresh = false;
    const sensors = d500 || perimeterToF || tofZones ? { ...(d500 ? { d500Scan: d500.rays, d500Partial: d500.partial } : {}), ...(perimeterToF ? { perimeterToF } : {}), ...(tofZones ? { tofZones } : {}) } : null;
    const p0 = performance.now();
    // RunRecorder's ts is the same sensor-clock exposure used by the live phone.
    // Reusing the cached bitmap between ticks is not another camera observation.
    const record = st.frameRecord;
    const cameraFrame = record && Number.isFinite(record.ts) ? {
      id: record.f, clock: 'sensor', timeMs: record.ts * 1000,
      ageMs: imu.t * 1000 - record.ts * 1000,
    } : record ? {
      id: record.f, clock: 'arrival', timeMs: record.t, ageMs: now - record.t,
    } : null;
    vslam.processFrame(st.frame, imu, { v: speedCurve.speed(escUs), omega: imu.gyro.z }, dt, sensors, cameraFrame);
    stats.procMs += performance.now() - p0;
    stats.ticks++;
    if (vslam.scanMatch?.attempted) { stats.matchTry++; if (vslam.scanMatch.ok) { stats.matchOk++; stats.scoreSum += vslam.scanMatch.score; } }
    const fixes = vslam.drainScanFixes();
    if (telFresh) speedCurve.update(dt, st.telemetry.escPwmUs, fixes);
    if (motion.update(vslam._clockS, telFresh ? st.telemetry.servoPwmUs : null, telFresh ? st.telemetry.escPwmUs : null, imu.gyro.z, fixes)) vslam.vehicle.steerTauS = motion.taus().steer;
    if (stats.ticks % 15 === 0) trail.push([+vslam.pose.x.toFixed(3), +vslam.pose.y.toFixed(3)]);
    // Let the page breathe now and then (headless runs time out a frozen page)
    if (stats.ticks % 600 === 0) await new Promise((r) => setTimeout(r, 0));
  }
  } finally {
    st.frame?.close?.();
  }
  stats.camera = { ...vslam.visualFrames.stats };
  if (people) stats.peopleLog = people.log;
  return { vslam, stats, trail, score: scoreMap(vslam, stats) };
}

/** World D500 hits of every keyframe, at its final pose: [{x, y, kf}]. */
export function keyframeHits(vslam) {
  const out = [];
  for (const kf of vslam.keyframes) {
    if (kf.unreliable) continue; // kept out of the map by SLAM too
    const c = Math.cos(kf.pose.theta), s = Math.sin(kf.pose.theta);
    const R = kf.rays, n = kf.rayCount;
    for (let k = 0; k < n; k++) {
      const o = k * 8, flags = R[o + 6];
      if (!(flags & 1) || ((flags >> 4) & 7) !== 0) continue; // D500 hits only
      const ex = R[o + 3], ey = R[o + 4];
      out.push({ x: kf.pose.x + ex * c - ey * s, y: kf.pose.y + ex * s + ey * c, kf: kf.id });
    }
  }
  return out;
}

function scoreMap(vslam, stats) {
  const hits = keyframeHits(vslam);
  // "Far apart": recorded FAR_KF keyframes or more apart (keyframes come every ~0.3 m / turn)
  const kfT = new Map();
  vslam.keyframes.forEach((kf, idx) => kfT.set(kf.id, idx));
  const far = FAR_KF;
  const C = 0.05, grid = new Map();
  const key = (ix, iy) => ix * 100003 + iy;
  for (const h of hits) {
    const k = key(Math.floor(h.x / C), Math.floor(h.y / C));
    let b = grid.get(k); if (!b) grid.set(k, (b = [])); b.push(h);
  }
  const ds = [];
  let in5 = 0, seen = 0;
  // Sample (every 3rd point keeps it quick)
  for (let q = 0; q < hits.length; q += 3) {
    const h = hits[q], th = kfT.get(h.kf);
    const ix = Math.floor(h.x / C), iy = Math.floor(h.y / C);
    let best = Infinity;
    for (let dx = -3; dx <= 3; dx++) for (let dy = -3; dy <= 3; dy++) {
      const b = grid.get(key(ix + dx, iy + dy));
      if (!b) continue;
      for (const o of b) {
        if (Math.abs(kfT.get(o.kf) - th) < far) continue;
        const d = Math.hypot(o.x - h.x, o.y - h.y);
        if (d < best) best = d;
      }
    }
    if (!Number.isFinite(best)) continue; // never seen again from afar
    seen++;
    ds.push(best);
    if (best < 0.05) in5++;
  }
  ds.sort((a, b) => a - b);
  const cells = new Set();
  for (const h of hits) cells.add(key(Math.floor(h.x / 0.025), Math.floor(h.y / 0.025)));
  // SLAM's own 2D map: occupied cells (as the cockpit draws them), and lone ones (speckle)
  const G = vslam.logOdds, N = GRID_DIM;
  let occ = 0, lone = 0;
  for (let y = 1; y < N - 1; y++) for (let x = 1; x < N - 1; x++) {
    if (!(G[y * N + x] > 0.75)) continue;
    occ++;
    let nb = 0;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) if ((dx || dy) && G[(y + dy) * N + x + dx] > 0.75) nb++;
    if (nb === 0) lone++;
  }
  return {
    camera: stats.camera,
    gridOcc: occ, gridLone: lone,
    crossCm: ds.length ? +(ds[ds.length >> 1] * 100).toFixed(2) : null,
    cross90Cm: ds.length ? +(ds[Math.floor(ds.length * 0.9)] * 100).toFixed(1) : null,
    crossIn5: seen ? +(in5 / seen).toFixed(3) : null,
    revisited: hits.length ? +((seen * 3) / hits.length).toFixed(3) : 0,
    wallCells: cells.size,
    hits: hits.length,
    keyframes: vslam.keyframes.length,
    loops: vslam.loopClosures.length,
    matchOk: stats.matchTry ? +(stats.matchOk / stats.matchTry).toFixed(3) : null,
    matchScore: stats.matchOk ? +(stats.scoreSum / stats.matchOk).toFixed(3) : null,
    peoplePts: stats.peopleMarked || 0,
    peopleLog: stats.peopleLog || null,
    perTurn: stats.scans ? { weak: +(stats.weak / stats.scans).toFixed(1), ghost: +(stats.ghost / stats.scans).toFixed(1), stray: +(stats.stray / stats.scans).toFixed(1), partial: stats.partial } : null,
    slamMs: stats.ticks ? +(stats.procMs / stats.ticks).toFixed(2) : null,
    finalPose: { x: +vslam.pose.x.toFixed(3), y: +vslam.pose.y.toFixed(3), thDeg: +((vslam.pose.theta * 180) / Math.PI).toFixed(1) },
  };
}

/** The map's D500 hits as an image (white on black), for looking at. */
export function drawHits(vslam, size = 900) {
  const hits = keyframeHits(vslam);
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const h of hits) { x0 = Math.min(x0, h.x); x1 = Math.max(x1, h.x); y0 = Math.min(y0, h.y); y1 = Math.max(y1, h.y); }
  const span = Math.max(1, x1 - x0, y1 - y0) * 1.05;
  const cv = document.createElement('canvas');
  cv.width = cv.height = size;
  const g = cv.getContext('2d');
  g.fillStyle = '#000'; g.fillRect(0, 0, size, size);
  g.fillStyle = 'rgba(255,255,255,0.35)';
  const sc = size / span, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  for (const h of hits) g.fillRect(size / 2 + (h.x - cx) * sc, size / 2 - (h.y - cy) * sc, 1.5, 1.5);
  // 1 m scale bar
  g.fillStyle = '#f59e0b'; g.fillRect(20, size - 30, sc, 4);
  return cv.toDataURL('image/png');
}

/** SLAM's own 2D occupancy map: occupied white, seen-free dark grey, unknown black. */
export function drawGrid(vslam) {
  const N = GRID_DIM, G = vslam.logOdds;
  const cv = document.createElement('canvas');
  cv.width = cv.height = N * 2;
  const g = cv.getContext('2d');
  const img = g.createImageData(N, N);
  for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
    const v = G[y * N + x], o = ((N - 1 - y) * N + x) * 4;
    const c = v > 0.75 ? 255 : v < -0.18 ? 45 : 0;
    img.data[o] = img.data[o + 1] = img.data[o + 2] = c; img.data[o + 3] = 255;
  }
  const tmp = document.createElement('canvas');
  tmp.width = tmp.height = N;
  tmp.getContext('2d').putImageData(img, 0, 0);
  g.imageSmoothingEnabled = false;
  g.drawImage(tmp, 0, 0, N * 2, N * 2);
  g.fillStyle = '#f59e0b'; g.fillRect(10, N * 2 - 16, (1 / GRID_RES_M) * 2, 4); // 1 m
  return cv.toDataURL('image/png');
}
