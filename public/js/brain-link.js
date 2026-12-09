/**
 * Brain ↔ cockpit link. The SLAM + navigation "brain" (brain.html) can run on the phone itself
 * (inside the Android app) or on any machine serving the cockpit; operators then show a replica
 * of its state instead of running their own SLAM.
 *
 *   brain → operators   {type:'brain_state', data}    ~10 Hz: pose, attitude, plan, autonomy state
 *                       binary 'MAP1'/'MAP2' message    ~1 Hz: grids, voxels, trail, keyframes, loops, cleared surfaces
 *   operators → brain   {type:'brain_cmd', cmd, ...}    goto / explore / clearGoal / reset / stitch / config
 *
 * Both sides import this file, so the packing and unpacking stay in step.
 */

import { GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { SPEC, DERIVED } from './vehicle-spec.js';
import { Z_DIM, surfaceCell } from './mapping.js';

export const MAP_MAGIC = 0x3150414d; // 'MAP1' little-endian
export const MAP_MAGIC_V2 = 0x3250414d; // 'MAP2': MAP1 body + cleared-surface count and voxel addresses

const r3 = (v) => Math.round(v * 1000) / 1000;

/** Small, frequent state (JSON). */
export function brainStateSnapshot(vslam, extra = {}) {
  return {
    pose: { x: r3(vslam.pose.x), y: r3(vslam.pose.y), z: r3(vslam.pose.z || 0), theta: r3(vslam.pose.theta), v: r3(vslam.pose.v || 0) },
    attitude: { pitch: r3(vslam.attitude.pitch), roll: r3(vslam.attitude.roll) },
    goal: vslam.goal ? { x: r3(vslam.goal.x), y: r3(vslam.goal.y) } : null,
    goalReached: Boolean(vslam.goalReached),
    navTarget: vslam.navTarget ? { x: r3(vslam.navTarget.x), y: r3(vslam.navTarget.y) } : null,
    navigationResult: vslam.navigationResult || null,
    navigationDiagnostics: {
      replanReason: vslam.navStats?.lastReason || null,
      replanReasons: {...vslam.navStats?.replanReasons},
      lastBlock: vslam.navStats?.lastBlock || null,
      stallMs: Math.round((vslam._stallTimer || 0)*1000),
      searching: Boolean(vslam._navSearch),
      searchReason: vslam._navSearch?.reason || null,
      lastFailure: vslam.navStats?.lastFailure ? {
        reason: vslam.navStats.lastFailure.reason,
        timedOut: Boolean(vslam.navStats.lastFailure.timedOut),
        exhausted: vslam.navStats.lastFailure.exhausted || null,
        pose: vslam.navStats.lastFailure.pose, target: vslam.navStats.lastFailure.target,
        startEvidence: vslam.navStats.lastFailure.startEvidence,
        targetEvidence: vslam.navStats.lastFailure.targetEvidence,
      } : null,
      frontGuardPoints: vslam._frontRangeHits?.size || 0,
      terrainHazards: vslam._terrainHazards?.length || 0,
    },
    autonomyActive: Boolean(vslam.autonomyActive),
    autoExplore: Boolean(vslam.autoExplore),
    maneuverState: vslam.maneuverState,
    collisionDetected: Boolean(vslam.collisionDetected),
    collisionCount: vslam.collisionCount || 0,
    lastCollisionPoint: vslam.lastCollisionPoint ? { x: r3(vslam.lastCollisionPoint.x), y: r3(vslam.lastCollisionPoint.y), ...(vslam.lastCollisionPoint.terrain ? {terrain:true} : {}) } : null,
    plannedPath: (vslam.plannedPath || []).map((p) => ({ x: r3(p.x), y: r3(p.y), ...(p.dir !== undefined ? { dir: p.dir } : {}) })),
    lastCmdSteering: r3(vslam.lastCmdSteering || 0),
    lastCmdThrottle: r3(vslam.lastCmdThrottle || 0),
    scanMatch: { attempted: Boolean(vslam.scanMatch?.attempted), inlierFrac: r3(vslam.scanMatch?.inlierFrac || 0) },
    odomScale: r3(vslam.odomScale || 1),
    keyframeCount: vslam.keyframes.length,
    loopClosureCount: vslam.loopClosures.length,
    mapRevision: vslam.mapRevision || 0,
    mapLost: Boolean(vslam.mapLost),
    cameraStats: { ...vslam.visualFrames.stats },
    visualMotion: vslam.lastVisualMotion ? { ...vslam.lastVisualMotion,
      ageMs: Math.max(0, Math.round((vslam._clockS-vslam.lastVisualMotion.atS)*1000)) } : null,
    visualMotionCounts: { ...vslam.visualMotionCounts },
    voxel3DCount: vslam.voxel3DCount || 0,
    heightRange: { lo: r3(vslam.heightRange.lo), hi: r3(vslam.heightRange.hi) },
    lastScanWorld: Array.from(vslam.lastScanWorld || [], r3),
    features: (vslam.features || []).slice(0, 80).map((f) => [Math.round(f.x), Math.round(f.y)]),
    ...extra,
  };
}

/** Big, slow state (binary): the explored window of the 2D layers plus the 3D voxels. */
export function encodeBrainMap(vslam) {
  const b = vslam.voxelMap.observedBounds?.() || vslam.exploredBounds;
  const toG = (w, o) => Math.floor((w - o + MAP_HALF_M) / GRID_RES_M);
  // Bounds already cover observed cells. Extra metres of unknown padding cost
  // bandwidth without adding evidence; the decoder clears cells outside this rectangle.
  const gx0 = Math.max(0, toG(b.minX, vslam.gridOriginX));
  const gy0 = Math.max(0, toG(b.minY, vslam.gridOriginY));
  const gx1 = Math.min(GRID_DIM - 1, toG(b.maxX, vslam.gridOriginX));
  const gy1 = Math.min(GRID_DIM - 1, toG(b.maxY, vslam.gridOriginY));
  const w = Math.max(0, gx1 - gx0 + 1);
  const h = Math.max(0, gy1 - gy0 + 1);

  const vox = [];
  vslam.voxelMap.forEachOccupied(b.minX - 0.5, b.minY - 0.5, b.maxX + 0.5, b.maxY + 0.5, (x, y, z, l, ground) => {
    vox.push(x, y, z, l, ground ? 1 : 0);
  });
  const nVox = vox.length / 5;
  const trail = vslam._recentTrail();
  const kfs = vslam.keyframes.filter((k) => !k.pruned);
  const loops = vslam.loopClosures.filter((lc) => lc.a && lc.b);

  const cleared = [...(vslam.voxelMap.clearedSurfaces || [])];
  const bytes = 68 + w * h * 5 + nVox * 8 + trail.length * 12 + kfs.length * 8 + loops.length * 24 + (cleared.length ? 4 + cleared.length * 4 : 0);
  const buf = new ArrayBuffer(bytes + 8);
  const dv = new DataView(buf);
  let o = 0;
  const u32 = (v) => { dv.setUint32(o, v, true); o += 4; };
  const f32 = (v) => { dv.setFloat32(o, v, true); o += 4; };
  u32(cleared.length ? MAP_MAGIC_V2 : MAP_MAGIC);
  u32(vslam.voxelMap.version >>> 0);
  f32(vslam.gridOriginX); f32(vslam.gridOriginY);
  u32(gx0); u32(gy0); u32(w); u32(h);
  f32(b.minX); f32(b.maxX); f32(b.minY); f32(b.maxY);
  u32(nVox); u32(trail.length); u32(kfs.length); u32(loops.length);
  f32(vslam.voxelMap.defaultGround || 0);
  for (let gy = gy0; gy < gy0 + h; gy++) {
    for (let gx = gx0; gx < gx0 + w; gx++) {
      dv.setInt8(o++, Math.max(-127, Math.min(127, Math.round(vslam.logOdds[gy * GRID_DIM + gx] * 20))));
    }
  }
  for (let gy = gy0; gy < gy0 + h; gy++) {
    for (let gx = gx0; gx < gx0 + w; gx++) {
      dv.setInt16(o, Math.max(-32767, Math.min(32767, Math.round((vslam.maxHeightGrid[gy * GRID_DIM + gx] || 0) * 1000))), true);
      o += 2;
    }
  }
  // Per-column ground height (the 3D view lays the free floor on it); unknown = -32768
  const gz = vslam.voxelMap.groundZ;
  for (let gy = gy0; gy < gy0 + h; gy++) {
    for (let gx = gx0; gx < gx0 + w; gx++) {
      const g = gz[gy * GRID_DIM + gx];
      dv.setInt16(o, Number.isNaN(g) ? -32768 : Math.max(-32767, Math.min(32767, Math.round(g * 1000))), true);
      o += 2;
    }
  }
  for (let i = 0; i < vox.length; i += 5) {
    dv.setInt16(o, Math.round(vox[i] * 1000), true);
    dv.setInt16(o + 2, Math.round(vox[i + 1] * 1000), true);
    dv.setInt16(o + 4, Math.round(vox[i + 2] * 1000), true);
    dv.setUint8(o + 6, Math.max(0, Math.min(255, Math.round(vox[i + 3] * 20))));
    dv.setUint8(o + 7, vox[i + 4]);
    o += 8;
  }
  for (const p of trail) { f32(p.x); f32(p.y); f32(p.z || 0); }
  for (const k of kfs) { f32(k.pose.x); f32(k.pose.y); }
  for (const lc of loops) {
    f32(lc.a.pose.x); f32(lc.a.pose.y); f32(lc.a.z || 0);
    f32(lc.b.pose.x); f32(lc.b.pose.y); f32(lc.b.z || 0);
  }
  if (cleared.length) { u32(cleared.length); for (const cell of cleared) u32(cell); }
  return buf.slice(0, o);
}

export function isBrainMap(buf) {
  return buf.byteLength >= 4 && [MAP_MAGIC, MAP_MAGIC_V2].includes(new DataView(buf).getUint32(0, true));
}

/** Stand-in for VoxelMap on the cockpit: what the 2D/3D renderers read (voxels, ground heights). */
class VoxelReplica {
  constructor() {
    this.dim = GRID_DIM; this.res = GRID_RES_M; this.half = MAP_HALF_M;
    this.originX = 0; this.originY = 0; this.clearedSurfaces = new Set();
    this.occupiedSurfaceCells = new Set();
    this.version = 0; this.vox = new Int16Array(0); this.q = new Uint8Array(0); this.g = new Uint8Array(0); this.n = 0;
    this.groundZ = new Float32Array(GRID_DIM * GRID_DIM).fill(NaN);
    this.defaultGround = 0;
  }
  worldToCol(wx, wy) {   // as mapping.js VoxelMap
    const gx = Math.floor((wx - this.originX + this.half) / this.res);
    const gy = Math.floor((wy - this.originY + this.half) / this.res);
    if (gx < 0 || gy < 0 || gx >= this.dim || gy >= this.dim) return -1;
    return gy * this.dim + gx;
  }
  groundAt(col) {
    const g = this.groundZ[col];
    return Number.isNaN(g) ? this.defaultGround : g;
  }
  forEachOccupied(minX, minY, maxX, maxY, cb, stride = 1) {
    const { vox, q, g } = this;
    for (let i = 0; i < this.n; i += stride) {
      const x = vox[i * 3] / 1000;
      const y = vox[i * 3 + 1] / 1000;
      if (x < minX || x > maxX || y < minY || y > maxY) continue;
      cb(x, y, vox[i * 3 + 2] / 1000, q[i] / 20, g[i] === 1);
    }
  }
}

/** Turns a cockpit MonocularIMUVSLAM instance into a display replica of a remote brain. */
export function makeReplica(vslam) {
  if (vslam.remote) return;
  vslam.remote = true;
  vslam._localVoxelMap = vslam.voxelMap;
  vslam.voxelMap = new VoxelReplica();
  vslam.logOdds = new Float32Array(GRID_DIM * GRID_DIM);
  vslam.maxHeightGrid = new Float32Array(GRID_DIM * GRID_DIM);
  vslam.voxelMap.maxZ = vslam.maxHeightGrid;   // each column's top, as the brain's VoxelMap.maxZ (the cutaway's walls)
  vslam.keyframes = [];
  vslam.loopClosures = [];
  vslam.vioTrail = [];
  vslam.features = [];
  vslam._mapImageKey = null;
}

export function applyBrainState(vslam, s) {
  Object.assign(vslam.pose, s.pose);
  vslam.attitude.pitch = s.attitude.pitch;
  vslam.attitude.roll = s.attitude.roll;
  vslam.goal = s.goal;
  vslam.goalReached = s.goalReached;
  vslam.navTarget = s.navTarget || null;
  vslam.navigationResult = s.navigationResult || null;
  vslam.mapRevision = s.mapRevision || 0;
  vslam.mapLost = Boolean(s.mapLost);
  vslam.autonomyActive = s.autonomyActive;
  vslam.autoExplore = s.autoExplore;
  vslam.maneuverState = s.maneuverState;
  vslam.collisionDetected = s.collisionDetected;
  vslam.collisionCount = s.collisionCount;
  vslam.lastCollisionPoint = s.lastCollisionPoint;
  vslam.plannedPath = s.plannedPath;
  vslam.lastCmdSteering = s.lastCmdSteering;
  vslam.lastCmdThrottle = s.lastCmdThrottle;
  vslam.scanMatch = { ...vslam.scanMatch, ...s.scanMatch };
  vslam.lastVisualMotion = s.visualMotion || null;
  vslam.visualMotionCounts = { ...s.visualMotionCounts };
  vslam.odomScale = s.odomScale;
  vslam.voxel3DCount = s.voxel3DCount;
  vslam.lastScanWorld = s.lastScanWorld;
  vslam.features = s.features.map(([x, y]) => ({ x, y }));
  vslam.remoteStats = { keyframeCount: s.keyframeCount, loopClosureCount: s.loopClosureCount, perf: s.perf, imuHz: s.imuHz };
}

export function applyBrainMap(vslam, buf) {
  if (!isBrainMap(buf) || buf.byteLength<68) throw Error('Invalid brain map header');
  const dv = new DataView(buf);
  const startX=dv.getUint32(16,true),startY=dv.getUint32(20,true);
  const cols=dv.getUint32(24,true),rows=dv.getUint32(28,true);
  const expectedBytes=68+cols*rows*5+dv.getUint32(48,true)*8+dv.getUint32(52,true)*12+
    dv.getUint32(56,true)*8+dv.getUint32(60,true)*24;
  const v2 = dv.getUint32(0,true) === MAP_MAGIC_V2;
  let clearedCount = 0;
  if (v2) {
    if (expectedBytes + 4 > buf.byteLength) throw Error('Truncated cleared-surface map');
    clearedCount = dv.getUint32(expectedBytes,true);
    if (expectedBytes + 4 + clearedCount * 4 !== buf.byteLength) throw Error('Invalid cleared-surface count');
    for (let i=0;i<clearedCount;i++) {
      if (dv.getUint32(expectedBytes+4+i*4,true) >= GRID_DIM*GRID_DIM*Z_DIM) throw Error('Invalid cleared-surface address');
    }
  }
  if(startX+cols>GRID_DIM||startY+rows>GRID_DIM||(!v2 && expectedBytes!==buf.byteLength) ||
      ![8,12,32,36,40,44,64].every(offset=>Number.isFinite(dv.getFloat32(offset,true)))) {
    throw Error('Invalid brain map dimensions or payload');
  }
  makeReplica(vslam);
  let o = 4;
  const u32 = () => { const v = dv.getUint32(o, true); o += 4; return v; };
  const f32 = () => { const v = dv.getFloat32(o, true); o += 4; return v; };
  const version = u32();
  vslam.gridOriginX = f32(); vslam.gridOriginY = f32();
  const gx0 = u32(), gy0 = u32(), w = u32(), h = u32();
  vslam.exploredBounds = { minX: f32(), maxX: f32(), minY: f32(), maxY: f32() };
  const nVox = u32(), nTrail = u32(), nKf = u32(), nLoop = u32();
  const vm = vslam.voxelMap;
  vm.originX = vslam.gridOriginX; vm.originY = vslam.gridOriginY;
  vm.clearedSurfaces = new Set(Array.from({length:clearedCount},(_,i)=>dv.getUint32(expectedBytes+4+i*4,true)));
  vm.defaultGround = f32();
  vslam.logOdds.fill(0);
  vslam.maxHeightGrid.fill(0);
  for (let gy = gy0; gy < gy0 + h; gy++) {
    for (let gx = gx0; gx < gx0 + w; gx++) vslam.logOdds[gy * GRID_DIM + gx] = dv.getInt8(o++) / 20;
  }
  for (let gy = gy0; gy < gy0 + h; gy++) {
    for (let gx = gx0; gx < gx0 + w; gx++) { vslam.maxHeightGrid[gy * GRID_DIM + gx] = dv.getInt16(o, true) / 1000; o += 2; }
  }
  vm.groundZ.fill(NaN);
  for (let gy = gy0; gy < gy0 + h; gy++) {
    for (let gx = gx0; gx < gx0 + w; gx++) {
      const q = dv.getInt16(o, true); o += 2;
      if (q !== -32768) vm.groundZ[gy * GRID_DIM + gx] = q / 1000;
    }
  }
  vm.vox = new Int16Array(nVox * 3); vm.q = new Uint8Array(nVox); vm.g = new Uint8Array(nVox); vm.n = nVox;
  vm.occupiedSurfaceCells = new Set();
  for (let i = 0; i < nVox; i++) {
    vm.vox[i * 3] = dv.getInt16(o, true);
    vm.vox[i * 3 + 1] = dv.getInt16(o + 2, true);
    vm.vox[i * 3 + 2] = dv.getInt16(o + 4, true);
    vm.q[i] = dv.getUint8(o + 6);
    vm.g[i] = dv.getUint8(o + 7);
    vm.occupiedSurfaceCells.add(surfaceCell(vm,vm.vox[i*3]/1000,vm.vox[i*3+1]/1000,vm.vox[i*3+2]/1000));
    o += 8;
  }
  vm.version = version;
  vslam.vioTrail = Array.from({ length: nTrail }, () => ({ x: f32(), y: f32(), z: f32() }));
  vslam.keyframes = Array.from({ length: nKf }, () => ({ pose: { x: f32(), y: f32() } }));
  vslam.loopClosures = Array.from({ length: nLoop }, () => {
    const a = { pose: { x: f32(), y: f32() } }; a.z = f32();
    const b = { pose: { x: f32(), y: f32() } }; b.z = f32();
    return { a, b };
  });
  vslam._mapImageKey = null; // grids changed in place
}

/**
 * Speed prior from the ESC pulse (telemetry when fresh, else the commanded throttle), through the
 * same calibration the sim uses: speed ∝ duty, no-load speed at full pulse. Crawl mode limits the
 * pulse in the firmware, so the telemetry pulse already includes it.
 */
export function speedFromEscUs(escUs) {
  const duty = Math.max(-1, Math.min(1, (escUs - 1500) / 500));
  return Math.abs(duty) < 0.03 ? 0 : duty * DERIVED.noLoadSpeedMs;
}

export const WHEELBASE_M = SPEC.wheelbaseM;

/** Undo makeReplica (leaving live mode): the caller resets the SLAM afterwards. */
export function dropReplica(vslam) {
  if (!vslam.remote) return;
  vslam.remote = false;
  vslam.voxelMap = vslam._localVoxelMap;
  vslam._aliasMapLayers();
  vslam._mapImageKey = null;
}

/**
 * Where the D500's own 0° points on the truck, as a vehicle-frame angle (CCW from straight ahead).
 * Bench check: put a box 50 cm straight ahead of the truck; its points must land at the front of
 * the map. If they land elsewhere, set this to minus the angle where they appear.
 */
// Measured on the bench (2026-11-19): the truck's front is at 270° on the D500's own clockwise
// scale, so its 0° points at the truck's right: -(270°) + offset = 0 → offset = -90°.
export const D500_ZERO_YAW_RAD = -Math.PI / 2;
const D500_MIN_MM = 100; // closer returns are the truck itself (phone cradle, standoff)

/**
 * One revolution from the phone ({type:'lidar', a: 0.01°, d: mm, i: intensity}, angles clockwise
 * as the D500 reports them) to the ray list vslam takes as `d500Scan` (the simulator's format).
 * Points without a return (distance 0) are skipped rather than treated as free space, so a dark
 * or shiny object can never erase an obstacle from the map.
 */
export function lidarToScan(msg) {
  const { a, d, i } = msg || {};
  if (!Array.isArray(a) || !Array.isArray(d)) return null;
  const n = Math.min(a.length, d.length);
  // Points come in measurement order over one turn (dur s), the last one at msg.t
  const dur = msg.dur > 0 ? msg.dur : msg.rpm > 0 ? 60 / msg.rpm : 0.1;
  const rays = [];
  for (let k = 0; k < n; k++) {
    if (!(d[k] >= D500_MIN_MM)) continue;
    let rel = -(a[k] / 100) * (Math.PI / 180) + D500_ZERO_YAW_RAD;
    rel = Math.atan2(Math.sin(rel), Math.cos(rel));
    const ray = { relAngle: rel, distM: d[k] / 1000, hit: true, tOff: -dur * (1 - (k + 1) / n) };
    if (Array.isArray(i) && Number.isFinite(i[k])) ray.i = i[k];
    rays.push(ray);
  }
  if (!rays.length) return null;
  // Largest angle gap in what the D500 sent (no-return points included): lost batches, not open space
  const raw = a.slice(0, n).sort((x, y) => x - y);
  let gap = raw.length ? raw[0] + 36000 - raw[raw.length - 1] : 36000;
  for (let k = 1; k < raw.length; k++) gap = Math.max(gap, raw[k] - raw[k - 1]);
  rays.maxGapRad = (gap / 100) * (Math.PI / 180);
  rays.t = Number.isFinite(msg.t) ? msg.t : null; // phone sensor clock (s), when the last point was measured
  rays.count = n;
  return rays;
}
