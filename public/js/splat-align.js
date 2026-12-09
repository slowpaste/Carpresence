/**
 * Placing a splat on the truck's map without help: which way is up, how big it is, where it sits.
 *
 * A splat trained from video (Spirula Studio, COLMAP-based trainers) comes in its own frame: any
 * orientation, any scale. The truck's map is 2D (the lidar's plane, 11 cm off the floor), in metres.
 *
 * 1. analyseCloud: the cloud in small voxels; each voxel's covariance says whether it is a patch of
 *    surface and which way it faces. The dominant three perpendicular facing directions are the
 *    room's floor/ceiling and two wall directions (rooms are mostly square-cornered). Each of the
 *    three, either way round, could be "up": six candidate floor plans, each the surfaces just above
 *    its floor (the band a lidar sees), with the floor height and, where there is one, the ceiling's.
 * 2. alignToMap: every candidate plan, at the map's wall directions (4 quarter turns) and a range
 *    of scales (narrow when a ceiling gives the room height: ceilings are 2-3 m), is slid over the
 *    map at 25 cm by FFT correlation: walls on the map's obstacles count for, walls in space the
 *    lidar saw empty count against, normalised so neither a speck nor a giant wins. The best few are
 *    refined at 5 cm (rotation, scale, position) on the map's distance field.
 * 3. refineAlignment: the same refinement from the last answer, cheap enough to follow a map that
 *    grows or bends (loop closures).
 *
 * The answer T is a 3x4 matrix (row-major) taking splat coordinates to map coordinates in metres,
 * z up from the floor.
 */

const OCC_LO = 0.6;
const FREE_LO = -0.3;
const COARSE_M = 0.25;
const BAND_LO = 0.02, BAND_HI = 0.25;          // floor plan: surfaces 2-25 % of the room height up
const FREE_WEIGHT = 0.7;
// Once the scale is known, placements are judged on what the lidar sees: surfaces this high (m).
// Table and chair tops, sofa arms and the like stand over floor the lidar sees as empty.
const LIDAR_BAND_M = [0.03, 0.45];
// Wall directions too weak to set the rotation (a peak this many times the mean, or less): search all round
const WEAK_WALLS = 2.2, ALL_ROUND_STEPS = 72;

// ---------- small linear algebra ----------
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const scale3 = (a, s) => [a[0] * s, a[1] * s, a[2] * s];

/** Eigen decomposition of a symmetric 3x3 (Jacobi). Returns { vals, vecs } with vecs[k] the k-th eigenvector, ascending. */
function eigSym3(xx, xy, xz, yy, yz, zz) {
  const A = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]];
  const V = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let sweep = 0; sweep < 12; sweep++) {
    if (Math.abs(A[0][1]) + Math.abs(A[0][2]) + Math.abs(A[1][2]) < 1e-14 * (Math.abs(A[0][0]) + Math.abs(A[1][1]) + Math.abs(A[2][2]) + 1e-30)) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      const apq = A[p][q];
      if (Math.abs(apq) < 1e-30) continue;
      const theta = (A[q][q] - A[p][p]) / (2 * apq);
      const t = (theta >= 0 ? 1 : -1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 3; k++) { const akp = A[k][p], akq = A[k][q]; A[k][p] = c * akp - s * akq; A[k][q] = s * akp + c * akq; }
      for (let k = 0; k < 3; k++) { const apk = A[p][k], aqk = A[q][k]; A[p][k] = c * apk - s * aqk; A[q][k] = s * apk + c * aqk; }
      for (let k = 0; k < 3; k++) { const vkp = V[k][p], vkq = V[k][q]; V[k][p] = c * vkp - s * vkq; V[k][q] = s * vkp + c * vkq; }
    }
  }
  const idx = [0, 1, 2].sort((a, b) => A[a][a] - A[b][b]);
  return { vals: idx.map((i) => A[i][i]), vecs: idx.map((i) => [V[0][i], V[1][i], V[2][i]]) };
}

function percentile(arr, p) {
  const a = Float64Array.from(arr).sort();
  return a[Math.min(a.length - 1, Math.max(0, Math.floor(p * (a.length - 1))))];
}

// ---------- 1. the cloud ----------
export function analyseCloud(pos, rgba, n) {
  // Robust bounds: splats from video carry floaters far outside the room
  const step = Math.max(1, Math.floor(n / 60000));
  const sx = [], sy = [], sz = [];
  for (let i = 0; i < n; i += step) if (rgba[i * 4 + 3] >= 64) { sx.push(pos[i * 3]); sy.push(pos[i * 3 + 1]); sz.push(pos[i * 3 + 2]); }
  if (sx.length < 200) throw new Error('Too few solid points in the splat');
  const lo = [], hi = [];
  for (const s of [sx, sy, sz]) {
    const a = percentile(s, 0.01), b = percentile(s, 0.99), pad = (b - a) * 0.15;
    lo.push(a - pad); hi.push(b + pad);
  }
  const span = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]);
  const vs = span / 160;                          // voxel size (splat units)
  // Accumulate per voxel: weight, mean, second moments
  const index = new Map();
  const acc = [];
  for (let i = 0; i < n; i++) {
    const x = pos[i * 3], y = pos[i * 3 + 1], z = pos[i * 3 + 2];
    if (!(x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1] && z >= lo[2] && z <= hi[2])) continue;
    const w = rgba[i * 4 + 3] / 255;
    const key = Math.floor((x - lo[0]) / vs) + 256 * (Math.floor((y - lo[1]) / vs) + 256 * Math.floor((z - lo[2]) / vs));
    let k = index.get(key);
    if (k === undefined) { k = acc.length; index.set(key, k); acc.push(new Float64Array(11)); }
    const a = acc[k];
    a[0] += w; a[1] += w * x; a[2] += w * y; a[3] += w * z;
    a[4] += w * x * x; a[5] += w * x * y; a[6] += w * x * z; a[7] += w * y * y; a[8] += w * y * z; a[9] += w * z * z; a[10]++;
  }
  const m = acc.length;
  const cx = new Float32Array(m), cy = new Float32Array(m), cz = new Float32Array(m), wt = new Float32Array(m), cnt = new Uint16Array(m);
  const nx = new Float32Array(m), ny = new Float32Array(m), nz = new Float32Array(m), planar = new Uint8Array(m);
  for (let k = 0; k < m; k++) {
    const a = acc[k], w = a[0];
    cx[k] = a[1] / w; cy[k] = a[2] / w; cz[k] = a[3] / w; wt[k] = Math.min(w, 8); cnt[k] = Math.min(a[10], 65535);
    if (a[10] < 5) continue;
    const mx = cx[k], my = cy[k], mz = cz[k];
    const e = eigSym3(a[4] / w - mx * mx, a[5] / w - mx * my, a[6] / w - mx * mz, a[7] / w - my * my, a[8] / w - my * mz, a[9] / w - mz * mz);
    const [l0, l1, l2] = e.vals;
    if (l1 > 0.12 * l2 && l0 < 0.1 * l1) {
      planar[k] = 1; nx[k] = e.vecs[0][0]; ny[k] = e.vecs[0][1]; nz[k] = e.vecs[0][2];
    }
  }
  const frame = manhattanFrame(nx, ny, nz, planar, wt);
  const vox = { m, cx, cy, cz, wt, nx, ny, nz, planar, vs, cnt };
  const plans = [], why = [];
  for (let a = 0; a < 3; a++) for (const sign of [1, -1]) {
    const p = floorPlan(vox, frame, a, sign);
    if (p && !p.reject) plans.push(p); else why.push(`${a}${sign > 0 ? '+' : '-'}: ${p ? p.reject : '?'}`);
  }
  if (!plans.length) throw new Error('No floor found in the splat');
  return { n, voxels: m, voxelSize: vs, frame, plans, rejected: why };
}

/** The three perpendicular directions most surface patches face. */
function manhattanFrame(nx, ny, nz, planar, wt) {
  const N = [];
  for (let k = 0; k < planar.length; k++) if (planar[k]) N.push(k);
  const step = Math.max(1, Math.floor(N.length / 12000));
  const ns = [], ws = [];
  for (let i = 0; i < N.length; i += step) { const k = N[i]; ns.push([nx[k], ny[k], nz[k]]); ws.push(wt[k]); }
  if (ns.length < 50) throw new Error('The splat has too few flat surfaces to find walls and floor');
  const cosTol = Math.cos(8 * Math.PI / 180);
  const support = (d) => { let s = 0; for (let i = 0; i < ns.length; i++) if (Math.abs(dot(ns[i], d)) > cosTol) s += ws[i]; return s; };
  const refine = (d) => {          // mean of the patches facing it (sign-aligned)
    let sum = [0, 0, 0];
    for (let i = 0; i < ns.length; i++) { const c = dot(ns[i], d); if (Math.abs(c) > cosTol) sum = [sum[0] + ns[i][0] * Math.sign(c) * ws[i], sum[1] + ns[i][1] * Math.sign(c) * ws[i], sum[2] + ns[i][2] * Math.sign(c) * ws[i]]; }
    return norm(sum);
  };
  // d1: best of ~2500 directions over a hemisphere
  let best = null, bestS = -1;
  const K = 2500, golden = Math.PI * (3 - Math.sqrt(5));
  for (let i = 0; i < K; i++) {
    const z = 1 - i / (K - 1), r = Math.sqrt(1 - z * z), ph = i * golden;
    const d = [r * Math.cos(ph), r * Math.sin(ph), z];
    const s = support(d);
    if (s > bestS) { bestS = s; best = d; }
  }
  const d1 = refine(refine(best));
  // d2: best perpendicular direction
  const t0 = norm(Math.abs(d1[0]) < 0.9 ? cross(d1, [1, 0, 0]) : cross(d1, [0, 1, 0]));
  const t1 = cross(d1, t0);
  let d2 = t0, s2 = -1;
  for (let i = 0; i < 360; i++) {
    const a = i * Math.PI / 360;
    const d = [t0[0] * Math.cos(a) + t1[0] * Math.sin(a), t0[1] * Math.cos(a) + t1[1] * Math.sin(a), t0[2] * Math.cos(a) + t1[2] * Math.sin(a)];
    const s = support(d);
    if (s > s2) { s2 = s; d2 = d; }
  }
  d2 = refine(d2);
  d2 = norm([d2[0] - d1[0] * dot(d1, d2), d2[1] - d1[1] * dot(d1, d2), d2[2] - d1[2] * dot(d1, d2)]);
  const d3 = cross(d1, d2);
  return { axes: [d1, d2, d3], support: [bestS, s2, support(d3)] };
}

/** Floor plan if axis `a` of the frame, pointing `sign`, is up. */
function floorPlan(vox, frame, a, sign) {
  const { m, cx, cy, cz, wt, nx, ny, nz, planar } = vox;
  let A = scale3(frame.axes[a], sign);
  // Up from the horizontal patches themselves (the frame's third axis inherits the others' errors,
  // and a degree of tilt smears a 6 m floor over 10 cm of height)
  for (const tol of [0.9, 0.97, 0.99]) {
    let sum = [0, 0, 0];
    for (let k = 0; k < m; k++) {
      if (!planar[k]) continue;
      const d = nx[k] * A[0] + ny[k] * A[1] + nz[k] * A[2];
      if (Math.abs(d) < tol) continue;
      const w = wt[k] * Math.sign(d);
      sum = [sum[0] + nx[k] * w, sum[1] + ny[k] * w, sum[2] + nz[k] * w];
    }
    if (sum[0] || sum[1] || sum[2]) A = norm(sum);
  }
  let h = new Float32Array(m);
  for (let k = 0; k < m; k++) h[k] = cx[k] * A[0] + cy[k] * A[1] + cz[k] * A[2];
  // Horizontal surfaces (facing up or down) by height: the floor is the lowest strong layer
  const BINS = 160;
  let hLo, hHi, range, fb, cb;
  const levels = () => {
    hLo = percentile(h, 0.005); hHi = percentile(h, 0.995); range = hHi - hLo;
    if (!(range > 0)) return 'flat';
    const hist = new Float64Array(BINS);
    for (let k = 0; k < m; k++) {
      if (!planar[k] || Math.abs(nx[k] * A[0] + ny[k] * A[1] + nz[k] * A[2]) < 0.9) continue;
      const b = Math.floor((h[k] - hLo) / range * BINS);
      if (b >= 0 && b < BINS) hist[b] += wt[k];
    }
    const peak = Math.max(...hist);
    if (!(peak > 0)) return 'no horizontal surfaces';
    fb = hist.findIndex((v) => v >= 0.3 * peak);
    // A kitchen counter or a table can be the strongest flat surface in a splat while the floor
    // (dark, plain, half hidden) is much weaker. The floor is the lowest layer that is a layer at
    // all (a local peak with a tenth of the strongest, spread wide) with little of the splat below it.
    const s3 = (b) => (hist[b - 1] || 0) + hist[b] + (hist[b + 1] || 0);
    let peak3 = 0;
    for (let b = 0; b < BINS; b++) peak3 = Math.max(peak3, s3(b));
    const below = new Float64Array(BINS + 1);       // all voxels' weight under each bin
    for (let k = 0; k < m; k++) {
      const b = Math.floor((h[k] - hLo) / range * BINS);
      below[Math.min(BINS, Math.max(0, b + 1))] += wt[k];
    }
    for (let b = 1; b <= BINS; b++) below[b] += below[b - 1];
    const total = below[BINS];
    const P0 = Math.abs(A[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const Pu = norm(cross(A, P0)), Pv = cross(A, Pu);
    const footprint = (b) => {
      const a0 = hLo + (b - 1.5) / BINS * range, a1 = hLo + (b + 1.5) / BINS * range, cells = new Set();
      for (let k = 0; k < m; k++) {
        if (!planar[k] || h[k] < a0 || h[k] > a1 || Math.abs(nx[k] * A[0] + ny[k] * A[1] + nz[k] * A[2]) < 0.9) continue;
        cells.add(Math.floor((cx[k] * Pu[0] + cy[k] * Pu[1] + cz[k] * Pu[2]) / vox.vs) * 4096 +
                  Math.floor((cx[k] * Pv[0] + cy[k] * Pv[1] + cz[k] * Pv[2]) / vox.vs));
      }
      return cells.size;
    };
    const fpTop = footprint(fb);
    for (let b = 1; b < fb - 1; b++) {
      const v = s3(b);
      if (v < 0.1 * peak3 || v < s3(b - 1) || v < s3(b + 1)) continue;
      if (below[b] > 0.1 * total) break;            // a layer with a tenth of the splat under it is no floor
      if (footprint(b) >= 0.3 * fpTop) { fb = b; break; }
    }
    cb = BINS - 1; while (cb > 0 && hist[cb] < 0.3 * peak) cb--;
    return '';
  };
  const bad = levels();
  if (bad) return { reject: bad };
  const binH = (b) => hLo + (b + 0.5) / BINS * range;
  // Floor in the lower third, a ceiling (if any) in the upper third
  if (fb > BINS * 0.4) return { reject: `lowest layer at ${(fb / BINS).toFixed(2)} of the height` };
  // The layer's own height: weighted mean of the horizontal patches around that bin
  const layer = (b) => {
    let sw = 0, sh = 0;
    const a0 = binH(b - 1.5), a1 = binH(b + 1.5);
    for (let k = 0; k < m; k++) {
      if (!planar[k] || h[k] < a0 || h[k] > a1 || Math.abs(nx[k] * A[0] + ny[k] * A[1] + nz[k] * A[2]) < 0.9) continue;
      sw += wt[k]; sh += wt[k] * h[k];
    }
    return sw ? sh / sw : binH(b);
  };
  // Fit the floor plane to its patches' centres (its extent makes it the best level there is)
  {
    const a0 = binH(fb - 2), a1 = binH(fb + 2);
    let sw = 0, mx = 0, my = 0, mz = 0;
    const sel = [];
    for (let k = 0; k < m; k++) {
      if (!planar[k] || h[k] < a0 || h[k] > a1 || Math.abs(nx[k] * A[0] + ny[k] * A[1] + nz[k] * A[2]) < 0.9) continue;
      sel.push(k); sw += wt[k]; mx += wt[k] * cx[k]; my += wt[k] * cy[k]; mz += wt[k] * cz[k];
    }
    if (sel.length > 30) {
      mx /= sw; my /= sw; mz /= sw;
      let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
      for (const k of sel) {
        const dx = cx[k] - mx, dy = cy[k] - my, dz = cz[k] - mz, w = wt[k];
        xx += w * dx * dx; xy += w * dx * dy; xz += w * dx * dz; yy += w * dy * dy; yz += w * dy * dz; zz += w * dz * dz;
      }
      let nrm = eigSym3(xx, xy, xz, yy, yz, zz).vecs[0];
      if (dot(nrm, A) < 0) nrm = scale3(nrm, -1);
      if (dot(nrm, A) > Math.cos(5 * Math.PI / 180)) {
        A = norm(nrm);
        for (let k = 0; k < m; k++) h[k] = cx[k] * A[0] + cy[k] * A[1] + cz[k] * A[2];
        const bad2 = levels();                 // heights moved with the new up: find the layers again
        if (bad2) return { reject: bad2 };
        if (fb > BINS * 0.4) return { reject: `lowest layer at ${(fb / BINS).toFixed(2)} of the height` };
      }
    }
  }
  const U0 = frame.axes[(a + 1) % 3];
  const U = norm([U0[0] - A[0] * dot(U0, A), U0[1] - A[1] * dot(U0, A), U0[2] - A[2] * dot(U0, A)]);
  const V = cross(A, U);                       // right-handed: (U, V, up)
  const floor = layer(fb);
  const hasCeil = cb > BINS * 0.6 && (cb - fb) > BINS * 0.35;
  const H = hasCeil ? layer(cb) - floor : (hHi - floor);
  const bandLo = floor + Math.max(BAND_LO * H, 1.5 * vox.vs), bandHi = floor + BAND_HI * H;
  const pts = [], fl = [], ptsZ = [];
  let floorW = 0;
  for (let k = 0; k < m; k++) {
    const vert = planar[k] ? Math.abs(nx[k] * A[0] + ny[k] * A[1] + nz[k] * A[2]) : 0;
    if (planar[k] && vert > 0.9 && Math.abs(h[k] - floor) < 0.03 * H) {     // the floor itself: where the room is
      floorW += wt[k];
      fl.push(cx[k] * U[0] + cy[k] * U[1] + cz[k] * U[2], cx[k] * V[0] + cy[k] * V[1] + cz[k] * V[2], wt[k]);
    }
    if (h[k] < bandLo || h[k] > bandHi) continue;
    if (planar[k] && vert > 0.8) continue;      // tabletops, steps: not what the lidar sees
    if (!planar[k] && vox.cnt[k] < 4) continue; // lone floaters
    pts.push(cx[k] * U[0] + cy[k] * U[1] + cz[k] * U[2], cx[k] * V[0] + cy[k] * V[1] + cz[k] * V[2], wt[k]);
    ptsZ.push(h[k] - floor);
  }
  if (pts.length < 3 * 40 || fl.length < 3 * 30) return { reject: `too few points (plan ${pts.length / 3}, floor ${fl.length / 3})` };
  // Keep the plan to where the room is: the floor's extent (robust), a little wider
  const fu = [], fv = [];
  for (let i = 0; i < fl.length; i += 3) { fu.push(fl[i]); fv.push(fl[i + 1]); }
  const u0 = percentile(fu, 0.01), u1 = percentile(fu, 0.99), v0 = percentile(fv, 0.01), v1 = percentile(fv, 0.99);
  const padU = 0.08 * (u1 - u0) + 2 * vox.vs, padV = 0.08 * (v1 - v0) + 2 * vox.vs;
  const inside = (u, v) => u >= u0 - padU && u <= u1 + padU && v >= v0 - padV && v <= v1 + padV;
  const keep = (arr) => { const out = []; for (let i = 0; i < arr.length; i += 3) if (inside(arr[i], arr[i + 1])) out.push(arr[i], arr[i + 1], arr[i + 2]); return Float32Array.from(out); };
  const P = keep(pts), FL = keep(fl);
  const PZ = [];
  for (let i = 0, j = 0; i < pts.length; i += 3, j++) if (inside(pts[i], pts[i + 1])) PZ.push(ptsZ[j]);
  // How clearly the walls give the rotation: wall-facing patches' directions in the plan, folded to 90°
  const ang = new Float64Array(90);
  for (let k = 0; k < m; k++) {
    if (!planar[k] || h[k] < bandLo || h[k] > floor + 0.8 * H) continue;
    if (Math.abs(nx[k] * A[0] + ny[k] * A[1] + nz[k] * A[2]) > 0.3) continue;
    const nu = nx[k] * U[0] + ny[k] * U[1] + nz[k] * U[2], nv = nx[k] * V[0] + ny[k] * V[1] + nz[k] * V[2];
    let d = Math.atan2(nv, nu) * 180 / Math.PI % 90; if (d < 0) d += 90;
    ang[Math.floor(d) % 90] += wt[k];
  }
  let angMax = 0, angSum = 0;
  for (let i = 0; i < 90; i++) {
    let v = 0; for (let j = -2; j <= 2; j++) v += ang[(i + j + 90) % 90];
    angMax = Math.max(angMax, v / 5); angSum += ang[i];
  }
  const wallClarity = angSum > 0 ? angMax / (angSum / 90) : 0;
  if (P.length < 3 * 40) return { reject: 'too few points inside the floor' };
  const extent = Math.max(u1 - u0, v1 - v0);
  return { axis: a, sign, A, U, V, floor, H, hasCeil, floorWeight: floorW, pts: P, ptsZ: Float32Array.from(PZ), floorPts: FL, extent, wallClarity };
}

// ---------- 2. the map ----------
function prepareMap(map) {
  const { lo, dim, res } = map;
  const occ = new Uint8Array(dim * dim), free = new Uint8Array(dim * dim);
  let nOcc = 0, bx0 = dim, by0 = dim, bx1 = -1, by1 = -1;
  for (let i = 0; i < dim * dim; i++) {
    const v = lo[i];
    if (v > OCC_LO) { occ[i] = 1; nOcc++; } else if (v < FREE_LO) free[i] = 1; else continue;
    const x = i % dim, y = (i / dim) | 0;
    if (x < bx0) bx0 = x; if (x > bx1) bx1 = x; if (y < by0) by0 = y; if (y > by1) by1 = y;
  }
  return { ...map, occ, free, nOcc, bx0, by0, bx1, by1 };
}

/** Wall direction of the map, modulo 90 degrees (gradient angles, folded four times). */
function mapWallAngle(M) {
  const { occ, dim } = M;
  let C = 0, S = 0;
  const at = (x, y) => occ[y * dim + x];
  for (let y = Math.max(2, M.by0); y < Math.min(dim - 2, M.by1); y++) for (let x = Math.max(2, M.bx0); x < Math.min(dim - 2, M.bx1); x++) {
    if (!at(x, y)) continue;
    // Sobel on the occupancy around an obstacle cell
    const gx = (at(x + 1, y - 1) + 2 * at(x + 1, y) + at(x + 1, y + 1)) - (at(x - 1, y - 1) + 2 * at(x - 1, y) + at(x - 1, y + 1));
    const gy = (at(x - 1, y + 1) + 2 * at(x, y + 1) + at(x + 1, y + 1)) - (at(x - 1, y - 1) + 2 * at(x, y - 1) + at(x + 1, y - 1));
    const w = Math.hypot(gx, gy);
    if (!w) continue;
    const phi = Math.atan2(gy, gx);
    C += w * Math.cos(4 * phi); S += w * Math.sin(4 * phi);
  }
  return Math.atan2(S, C) / 4;
}

// FFT (radix-2, in place)
function fft1(re, im, n, inv) {
  for (let i = 1, j = 0; i < n; i++) {
    let bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { let t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (let len = 2; len <= n; len <<= 1) {
    const ang = (inv ? 2 : -2) * Math.PI / len, wr = Math.cos(ang), wi = Math.sin(ang), half = len >> 1;
    for (let i = 0; i < n; i += len) {
      let cr = 1, ci = 0;
      for (let k = 0; k < half; k++) {
        const a = i + k, b = a + half;
        const xr = re[b] * cr - im[b] * ci, xi = re[b] * ci + im[b] * cr;
        re[b] = re[a] - xr; im[b] = im[a] - xi; re[a] += xr; im[a] += xi;
        const t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
      }
    }
  }
}
function fft2(re, im, N, inv) {
  const r = new Float64Array(N), i2 = new Float64Array(N);
  for (let y = 0; y < N; y++) { const o = y * N; fft1(re.subarray(o, o + N), im.subarray(o, o + N), N, inv); }
  for (let x = 0; x < N; x++) {
    for (let y = 0; y < N; y++) { r[y] = re[y * N + x]; i2[y] = im[y * N + x]; }
    fft1(r, i2, N, inv);
    for (let y = 0; y < N; y++) { re[y * N + x] = r[y]; im[y * N + x] = i2[y]; }
  }
  if (inv) { const s = 1 / (N * N); for (let k = 0; k < N * N; k++) { re[k] *= s; im[k] *= s; } }
}

function coarseMap(M) {
  const f = Math.max(1, Math.round(COARSE_M / M.res));
  const c = f * M.res;
  const W = Math.ceil((M.bx1 - M.bx0 + 1) / f), H = Math.ceil((M.by1 - M.by0 + 1) / f);
  let N = 64; while (N < 2 * Math.max(W, H)) N *= 2;
  if (N > 256) N = 256;
  const O = new Float64Array(N * N), K = new Float64Array(N * N), F = new Float64Array(N * N);
  let nOcc = 0;
  for (let cy = 0; cy < H && cy < N; cy++) for (let cx = 0; cx < W && cx < N; cx++) {
    let o = 0, fr = 0, kn = 0;
    for (let dy = 0; dy < f; dy++) for (let dx = 0; dx < f; dx++) {
      const x = M.bx0 + cx * f + dx, y = M.by0 + cy * f + dy;
      if (x > M.bx1 || y > M.by1) continue;
      const i = y * M.dim + x;
      if (M.occ[i]) o++; else if (M.free[i]) fr++;
    }
    kn = o + fr;
    const k = cy * N + cx;
    if (o) { O[k] = 1; nOcc++; }
    if (kn) K[k] = 1;
    if (!o && fr * 2 >= f * f) F[k] = 1;
  }
  // Attraction: obstacles, and half for their neighbours (25 cm cells are coarse)
  const A = new Float64Array(N * N);
  for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
    const k = y * N + x;
    if (O[k]) { A[k] = 1; continue; }
    let nb = 0;
    if (x > 0 && O[k - 1]) nb = 1; else if (x < N - 1 && O[k + 1]) nb = 1; else if (y > 0 && O[k - N]) nb = 1; else if (y < N - 1 && O[k + N]) nb = 1;
    if (nb) A[k] = 0.5;
  }
  const spec = (img) => { const re = Float64Array.from(img), im = new Float64Array(N * N); fft2(re, im, N, false); return { re, im }; };
  let nFree = 0;
  for (let k = 0; k < N * N; k++) nFree += F[k];
  return { f, c, W, H, N, nOcc, nFree, A: spec(A), K: spec(K), F: spec(F),
    x0: M.x0 + M.bx0 * M.res, y0: M.y0 + M.by0 * M.res };
}

/** Distance (m) to the nearest obstacle, two-pass chamfer. */
function distanceField(M) {
  const { dim, occ, res } = M;
  const D = new Float32Array(dim * dim).fill(1e9);
  for (let i = 0; i < dim * dim; i++) if (occ[i]) D[i] = 0;
  const d1 = res, d2 = res * Math.SQRT2;
  for (let y = 0; y < dim; y++) for (let x = 0; x < dim; x++) {
    const i = y * dim + x; let v = D[i];
    if (x > 0) v = Math.min(v, D[i - 1] + d1);
    if (y > 0) { v = Math.min(v, D[i - dim] + d1); if (x > 0) v = Math.min(v, D[i - dim - 1] + d2); if (x < dim - 1) v = Math.min(v, D[i - dim + 1] + d2); }
    D[i] = v;
  }
  for (let y = dim - 1; y >= 0; y--) for (let x = dim - 1; x >= 0; x--) {
    const i = y * dim + x; let v = D[i];
    if (x < dim - 1) v = Math.min(v, D[i + 1] + d1);
    if (y < dim - 1) { v = Math.min(v, D[i + dim] + d1); if (x < dim - 1) v = Math.min(v, D[i + dim + 1] + d2); if (x > 0) v = Math.min(v, D[i + dim - 1] + d2); }
    D[i] = v;
  }
  return D;
}

/** Up to `max` plan points, the heavier first (deterministic). */
function samplePlan(plan, max, scale = 0) {
  let idx = null;
  if (scale > 0 && plan.ptsZ) {                 // only what the lidar sees, when enough of it is there
    idx = [];
    for (let i = 0; i < plan.ptsZ.length; i++) { const z = plan.ptsZ[i] * scale; if (z >= LIDAR_BAND_M[0] && z <= LIDAR_BAND_M[1]) idx.push(i); }
    if (idx.length < 150) idx = null;
  }
  const n = idx ? idx.length : plan.pts.length / 3;
  const step = Math.max(1, Math.floor(n / max));
  const out = [];
  for (let j = 0; j < n; j += step) { const i = idx ? idx[j] : j; out.push(plan.pts[i * 3], plan.pts[i * 3 + 1], Math.min(1, plan.pts[i * 3 + 2])); }
  return Float32Array.from(out);
}

function fineScore(pts, M, D, th, s, tx, ty, sigma) {
  const c = Math.cos(th) * s, sn = Math.sin(th) * s, { dim, res, x0, y0, free, lo } = M;
  let wK = 0, wAll = 0, wA = 0, wF = 0, wNear = 0;
  const inv2s2 = 1 / (2 * sigma * sigma);
  for (let i = 0; i < pts.length; i += 3) {
    const u = pts[i], v = pts[i + 1], w = pts[i + 2];
    wAll += w;
    const x = c * u - sn * v + tx, y = sn * u + c * v + ty;
    const gx = Math.floor((x - x0) / res), gy = Math.floor((y - y0) / res);
    if (gx < 0 || gy < 0 || gx >= dim || gy >= dim) continue;
    const k = gy * dim + gx;
    const l = lo[k];
    if (l <= OCC_LO && l >= FREE_LO) continue;   // unknown: no evidence either way
    wK += w;
    const d = D[k];
    wA += w * Math.exp(-d * d * inv2s2);
    if (d < 0.1) wNear += w;
    if (free[k] && d > 0.1) wF += w;
  }
  const known = wAll ? wK / wAll : 0;
  if (wK <= 0 || known < 0.1) return { score: -1, known, precision: 0, freeHits: 1 };
  return { score: (wA - FREE_WEIGHT * wF) / wK * Math.min(1, known / 0.25), known, precision: wNear / wK, freeHits: wF / wK };
}

/**
 * Full score of a placement: wall precision (as fineScore) times how much of the space the map saw
 * empty the splat's floor covers, and how many of the map's obstacles inside that floor have a
 * splat surface next to them. A wrong "up" (a wall taken for the floor: a room's cross-section is a
 * rectangle too) can line a few walls up, but its "floor" is a strip and it explains little.
 */
function fullScore(ctx, pts, fpts, p) {
  const { M } = ctx, { dim, res, x0, y0, free, occ } = M;
  const base = fineScore(pts, M, ctx.D, p.th, p.s, p.tx, p.ty, 0.06);
  const gen = ++ctx.gen;
  const c = Math.cos(p.th) * p.s, sn = Math.sin(p.th) * p.s;
  let footKnown = 0;
  const stamp = (arr, P, r, countFree) => {
    let covered = 0;
    for (let i = 0; i < P.length; i += 3) {
      const x = c * P[i] - sn * P[i + 1] + p.tx, y = sn * P[i] + c * P[i + 1] + p.ty;
      const gx = Math.floor((x - x0) / res), gy = Math.floor((y - y0) / res);
      for (let dy = -r; dy <= r; dy++) {
        const yy = gy + dy; if (yy < 0 || yy >= dim) continue;
        for (let dx = -r; dx <= r; dx++) {
          const xx = gx + dx; if (xx < 0 || xx >= dim) continue;
          const k = yy * dim + xx;
          if (arr[k] === gen) continue;
          arr[k] = gen;
          if (countFree && free[k]) covered++;
          if (countFree && (free[k] || occ[k])) footKnown++;
        }
      }
    }
    return covered;
  };
  stamp(ctx.wallStamp, pts, 2, false);
  const coveredFree = stamp(ctx.floorStamp, fpts, 3, true);
  let inFoot = 0, explained = 0;
  for (const k of ctx.occList) {
    if (ctx.floorStamp[k] !== gen) continue;
    inFoot++;
    if (ctx.wallStamp[k] === gen) explained++;
  }
  const floorCover = ctx.nFree ? coveredFree / ctx.nFree : 0;
  const floorOnFree = footKnown ? coveredFree / footKnown : 0;     // a splat of part of the map: its floor on free space
  const recall = inFoot >= 20 ? explained / inFoot : 0.3;
  const score = Math.max(0, base.score) * recall * Math.sqrt(floorCover);
  return { ...base, wallScore: base.score, score, recall, floorCover, floorOnFree };
}

function scoringContext(M, D) {
  const occList = [];
  let nFree = 0;
  for (let i = 0; i < M.dim * M.dim; i++) { if (M.occ[i]) occList.push(i); else if (M.free[i]) nFree++; }
  return { M, D, occList, nFree, gen: 0, wallStamp: new Uint32Array(M.dim * M.dim), floorStamp: new Uint32Array(M.dim * M.dim) };
}

function refine(pts, M, D, start, opts = {}) {
  let { th, s, tx, ty } = start;
  let best = null;
  for (const sigma of opts.sigmas || [0.25, 0.12, 0.06]) {
    let stTh = (opts.thStep ?? 2) * Math.PI / 180, stS = opts.sStep ?? 0.04, stT = opts.tStep ?? 0.15;
    let cur = fineScore(pts, M, D, th, s, tx, ty, sigma).score;
    for (let it = 0; it < 80 && stT > 0.008; it++) {
      let moved = false;
      for (const [dth, ds, dx, dy] of [[1, 0, 0, 0], [-1, 0, 0, 0], [0, 1, 0, 0], [0, -1, 0, 0], [0, 0, 1, 0], [0, 0, -1, 0], [0, 0, 0, 1], [0, 0, 0, -1]]) {
        const nth = th + dth * stTh, ns = s * Math.exp(ds * stS), nx = tx + dx * stT, ny = ty + dy * stT;
        const sc = fineScore(pts, M, D, nth, ns, nx, ny, sigma).score;
        if (sc > cur + 1e-6) { cur = sc; th = nth; s = ns; tx = nx; ty = ny; moved = true; }
      }
      if (!moved) { stTh /= 2; stS /= 2; stT /= 2; }
    }
  }
  best = fineScore(pts, M, D, th, s, tx, ty, 0.06);
  return { th, s, tx, ty, ...best };
}

function makeT(plan, th, s, tx, ty, groundZ = 0) {
  const { A, U, V, floor } = plan;
  const c = Math.cos(th), sn = Math.sin(th);
  const rx = [0, 1, 2].map((i) => s * (c * U[i] - sn * V[i]));
  const ry = [0, 1, 2].map((i) => s * (sn * U[i] + c * V[i]));
  const rz = [0, 1, 2].map((i) => s * A[i]);
  return [...rx, tx, ...ry, ty, ...rz, groundZ - s * floor];
}

export function transformPoint(T, x, y, z) {
  return [T[0] * x + T[1] * y + T[2] * z + T[3], T[4] * x + T[5] * y + T[6] * z + T[7], T[8] * x + T[9] * y + T[10] * z + T[11]];
}

const MIN_OCC_CELLS = 80;

/**
 * Place the splat on the map. map: { lo: Float32Array(dim*dim) log-odds, dim, res, x0, y0 } with
 * cell (gx, gy)'s corner at (x0 + gx*res, y0 + gy*res). Returns { ok, T, quality, pose, reason }.
 */
export function alignToMap(an, map, opts = {}) {
  const t0 = performance.now();
  const M = prepareMap(map);
  if (M.nOcc < MIN_OCC_CELLS) return { ok: false, reason: `map too small to match yet (${M.nOcc} obstacle cells)` };
  const theta0 = mapWallAngle(M);
  const C = coarseMap(M);
  const mapExtent = Math.max(M.bx1 - M.bx0 + 1, M.by1 - M.by0 + 1) * M.res;
  const N = C.N, NN = N * N;
  const Sre = new Float64Array(NN), Sim = new Float64Array(NN);
  const cr = new Float64Array(NN), ci = new Float64Array(NN);
  const corr = (spec, out) => {
    for (let k = 0; k < NN; k++) {          // conj(S) * M
      cr[k] = Sre[k] * spec.re[k] + Sim[k] * spec.im[k];
      ci[k] = Sre[k] * spec.im[k] - Sim[k] * spec.re[k];
    }
    fft2(cr, ci, N, true);
    out.set(cr);
  };
  const cA = new Float64Array(NN), cK = new Float64Array(NN), cF = new Float64Array(NN), cFl = new Float64Array(NN);
  const Fre = new Float64Array(NN), Fim = new Float64Array(NN);
  const found = [];
  let tried = 0;
  for (let pi = 0; pi < an.plans.length; pi++) {
    const plan = an.plans[pi];
    const pts = samplePlan(plan, 6000), fpts = samplePlan({ pts: plan.floorPts }, 6000);
    let sMin, sMax, sStep;
    if (plan.hasCeil) { const base = 2.5 / plan.H; sMin = base / 1.45; sMax = base * 1.45; sStep = 0.04; }
    else { const base = mapExtent / plan.extent; sMin = base / 5; sMax = base * 3; sStep = 0.05; }
    if (opts.scale) { sMin = opts.scale / 1.1; sMax = opts.scale * 1.1; }
    const nRot = opts.rotSteps || (plan.wallClarity < WEAK_WALLS ? ALL_ROUND_STEPS : 4);   // quarter turns from the walls, or all round
    for (let q = 0; q < nRot; q++) {
      const th = theta0 + q * 2 * Math.PI / nRot, c = Math.cos(th), sn = Math.sin(th);
      for (let ls = Math.log(sMin); ls <= Math.log(sMax) + 1e-9; ls += sStep) {
        const s = Math.exp(ls);
        // Rasterise the plan at 25 cm
        let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
        for (let i = 0; i < pts.length; i += 3) {
          const x = s * (c * pts[i] - sn * pts[i + 1]), y = s * (sn * pts[i] + c * pts[i + 1]);
          if (x < minX) minX = x; if (x > maxX) maxX = x; if (y < minY) minY = y; if (y > maxY) maxY = y;
        }
        const Ws = Math.floor((maxX - minX) / C.c) + 1, Hs = Math.floor((maxY - minY) / C.c) + 1;
        if (Ws + C.W > N || Hs + C.H > N || Math.max(Ws, Hs) < 4) continue;
        Sre.fill(0); Sim.fill(0);
        let Ns = 0;
        for (let i = 0; i < pts.length; i += 3) {
          const x = s * (c * pts[i] - sn * pts[i + 1]), y = s * (sn * pts[i] + c * pts[i + 1]);
          const k = Math.floor((y - minY) / C.c) * N + Math.floor((x - minX) / C.c);
          if (!Sre[k]) { Sre[k] = 1; Ns++; }
        }
        // The splat's floor, on the same raster origin
        Fre.fill(0); Fim.fill(0);
        let Nfl = 0;
        for (let i = 0; i < fpts.length; i += 3) {
          const x = s * (c * fpts[i] - sn * fpts[i + 1]), y = s * (sn * fpts[i] + c * fpts[i + 1]);
          const ix = Math.floor((x - minX) / C.c), iy = Math.floor((y - minY) / C.c);
          if (ix < 0 || iy < 0 || ix >= N || iy >= N) continue;
          const k = iy * N + ix;
          if (!Fre[k]) { Fre[k] = 1; Nfl++; }
        }
        fft2(Fre, Fim, N, false);
        for (let k = 0; k < NN; k++) {          // conj(floor) * free
          cr[k] = Fre[k] * C.F.re[k] + Fim[k] * C.F.im[k];
          ci[k] = Fre[k] * C.F.im[k] - Fim[k] * C.F.re[k];
        }
        fft2(cr, ci, N, true);
        cFl.set(cr);
        fft2(Sre, Sim, N, false);
        corr(C.A, cA); corr(C.K, cK); corr(C.F, cF);
        tried++;
        let best = -1e9, bk = -1;
        const minKnown = Math.max(0.12 * Ns, 4);
        for (let k = 0; k < NN; k++) {
          if (cK[k] < minKnown) continue;
          // walls on obstacles (cosine-like), times how well the splat's floor covers the space seen empty
          const sc = (cA[k] - FREE_WEIGHT * cF[k]) / Math.sqrt(cK[k] * C.nOcc) * (0.2 + cFl[k] / Math.sqrt(Math.max(1, Nfl) * Math.max(1, C.nFree)));
          if (sc > best) { best = sc; bk = k; }
        }
        if (bk < 0) continue;
        let tx = bk % N, ty = (bk / N) | 0;
        if (tx > N - Ws) tx -= N;
        if (ty > N - Hs) ty -= N;
        found.push({ pi, th, s, score: best, tx: C.x0 + tx * C.c - minX, ty: C.y0 + ty * C.c - minY });
      }
    }
  }
  if (!found.length) return { ok: false, reason: 'no placement fits the map' };
  found.sort((a, b) => b.score - a.score);
  // The best few distinct placements, refined at 5 cm
  const picks = [];
  for (const f of found) {
    if (picks.length >= (opts.refineCount || 8)) break;
    if (picks.some((p) => p.pi === f.pi && Math.abs(Math.log(p.s / f.s)) < 0.12 && Math.abs(((p.th - f.th + Math.PI) % (2 * Math.PI)) - Math.PI) < 0.3 && Math.hypot(p.tx - f.tx, p.ty - f.ty) < 0.8)) continue;
    picks.push(f);
  }
  const D = distanceField(M);
  const ctx = scoringContext(M, D);
  const refined = picks.map((p) => {
    const plan = an.plans[p.pi];
    const r0 = refine(samplePlan(plan, 5000), M, D, p);
    const r = refine(samplePlan(plan, 5000, r0.s), M, D, r0, { sigmas: [0.06], thStep: 0.5, sStep: 0.01, tStep: 0.04 });
    return { pi: p.pi, coarse: p.score, ...r, ...fullScore(ctx, samplePlan(plan, 3000, r.s), samplePlan({ pts: plan.floorPts }, 3000), r) };
  }).sort((a, b) => b.score - a.score);
  const b = refined[0], second = refined[1];
  const plan = an.plans[b.pi];
  let truth = null;
  if (opts.truthT) {                         // tests: how the true placement scores
    const tp = poseFromT(an, opts.truthT);
    if (tp) {
      const tpl = an.plans[tp.plan];
      const coarseHit = found.find((f) => f.pi === tp.plan && Math.abs(Math.log(f.s / tp.s)) < 0.1 && Math.abs(Math.atan2(Math.sin(f.th - tp.th), Math.cos(f.th - tp.th))) < 0.2 && Math.hypot(f.tx - tp.tx, f.ty - tp.ty) < 1);
      const rank = coarseHit ? found.indexOf(coarseHit) : -1;
      const fs = fullScore(ctx, samplePlan(tpl, 3000), samplePlan({ pts: tpl.floorPts }, 3000), tp);
      const sT = Math.hypot(opts.truthT[8], opts.truthT[9], opts.truthT[10]);
      truth = { plan: tp.plan, floorZ: +(sT * tpl.floor + opts.truthT[11]).toFixed(3), H: +(sT * tpl.H).toFixed(2), hasCeil: tpl.hasCeil, nPts: tpl.pts.length / 3, coarseRank: rank, coarseScore: coarseHit && +coarseHit.score.toFixed(3), score: +fs.score.toFixed(3), P: +fs.precision.toFixed(3), R: +fs.recall.toFixed(3), Fl: +fs.floorCover.toFixed(3), free: +fs.freeHits.toFixed(3) };
    } else truth = { plan: -1 };
  }
  const quality = { score: +b.score.toFixed(3), precision: +b.precision.toFixed(3), freeHits: +b.freeHits.toFixed(3), known: +b.known.toFixed(3),
    recall: +b.recall.toFixed(3), floorCover: +b.floorCover.toFixed(3), floorOnFree: +b.floorOnFree.toFixed(3),
    margin: second ? +(b.score - second.score).toFixed(3) : null, candidates: tried, ms: Math.round(performance.now() - t0) };
  const ok = b.precision >= 0.5 && b.freeHits <= 0.2 && b.known >= 0.3 && b.recall >= 0.6 && (b.floorCover >= 0.3 || (b.floorCover >= 0.12 && b.floorOnFree >= 0.75));
  return { ok, reason: ok ? '' : 'no confident match yet', T: makeT(plan, b.th, b.s, b.tx, b.ty, map.groundZ || 0),
    pose: { plan: b.pi, th: b.th, s: b.s, tx: b.tx, ty: b.ty }, quality, truth,
    alternatives: refined.slice(0, 4).map((r) => ({ T: makeT(an.plans[r.pi], r.th, r.s, r.tx, r.ty, map.groundZ || 0), s: r.s, th: r.th,
      score: +r.score.toFixed(3), precision: +r.precision.toFixed(3), freeHits: +r.freeHits.toFixed(3), recall: +r.recall.toFixed(3), floorCover: +r.floorCover.toFixed(3) })), winnerCoarseRank: found.findIndex((f) => f.score === b.coarse), scaleMPerUnit: b.s, plan: { hasCeil: plan.hasCeil, heightM: plan.H * b.s, floor: plan.floor } };
}

/** Follow the map from the last placement (cheap). */
export function refineAlignment(an, map, pose, opts = {}) {
  const M = prepareMap(map);
  if (M.nOcc < MIN_OCC_CELLS || !an.plans[pose.plan]) return { ok: false, reason: 'map too small' };
  const D = distanceField(M);
  const plan = an.plans[pose.plan];
  const r0 = refine(samplePlan(plan, 5000, pose.s), M, D, pose, { sigmas: [0.12, 0.06], thStep: 1, sStep: 0.015, tStep: 0.08 });
  const r = { ...r0, ...fullScore(scoringContext(M, D), samplePlan(plan, 3000, r0.s), samplePlan({ pts: plan.floorPts }, 3000), r0) };
  // A placement a person accepted, or a best guess in use until a confident one (opts.loose), is kept
  // while the map still roughly agrees with it; confident: it passes the full test too
  const confident = r.precision >= 0.5 && r.freeHits <= 0.2 && r.known >= 0.3 && r.recall >= 0.6 && (r.floorCover >= 0.3 || (r.floorCover >= 0.12 && r.floorOnFree >= 0.75));
  const ok = opts.accepted || opts.loose ? r.precision >= 0.45 && r.freeHits <= 0.45 && r.recall >= 0.5 : confident;
  return { ok, confident, reason: ok ? '' : 'the match no longer fits', T: makeT(plan, r.th, r.s, r.tx, r.ty, map.groundZ || 0),
    pose: { plan: pose.plan, th: r.th, s: r.s, tx: r.tx, ty: r.ty },
    quality: { score: +r.score.toFixed(3), precision: +r.precision.toFixed(3), freeHits: +r.freeHits.toFixed(3), known: +r.known.toFixed(3), recall: +r.recall.toFixed(3), floorCover: +r.floorCover.toFixed(3), floorOnFree: +r.floorOnFree.toFixed(3) },
    scaleMPerUnit: r.s, plan: { hasCeil: plan.hasCeil, heightM: plan.H * r.s, floor: plan.floor } };
}

/** Pose (for refineAlignment) back from a stored T, for the plan whose up axis it uses. */
export function poseFromT(an, T) {
  const s = Math.hypot(T[8], T[9], T[10]);
  if (!(s > 0)) return null;
  const up = [T[8] / s, T[9] / s, T[10] / s];
  let pi = -1, bestDot = 0.95;
  an.plans.forEach((p, i) => { const d = dot(p.A, up); if (d > bestDot) { bestDot = d; pi = i; } });
  if (pi < 0) return null;
  const p = an.plans[pi];
  // T row x = s*(c U - sn V): c = (row x . U)/s, sn = -(row x . V)/s
  const rx = [T[0], T[1], T[2]];
  const th = Math.atan2(-dot(rx, p.V) / s, dot(rx, p.U) / s);
  return { plan: pi, th, s, tx: T[3], ty: T[7] };
}
