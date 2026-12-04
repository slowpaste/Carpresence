/**
 * 8x8 ToF floor calibration: with the truck standing still on a flat floor, the zones that see the
 * floor give the sensor's pitch and height (the "Pitch" and "Height trim" alignment settings).
 *
 * The fit is done in the levelled frame the mapping uses (the body's pitch and roll from the IMU
 * applied, roll about forward then pitch nose-up, floor at height 0), so a body sitting nose-down
 * on its suspension isn't mistaken for a sensor tilt. Yaw (left/right aim) can't be seen in a floor
 * and is left as it is.
 *
 * Steps: per-zone median distance over a few seconds (the truck must be still), points in the
 * sensor frame, the floor found as the plane with the most zones (deterministic RANSAC over zone
 * triples, its normal within 25° of where "up" should be), then a 1-D search for the pitch trim
 * that makes those floor points flattest. The height trim follows in closed form.
 *
 * Uses the exact transform of vslam.projectToFZones() and the 8x8 rays in vslam's range mapping
 * (sensor x right, y down, z forward; yaw trim, then pitch trim, then the mount's pitch-down).
 */
import { LAYOUT } from './vehicle-spec.js';

const DEG = Math.PI / 180;

/** Unit ray of zone (row, col) in the sensor frame. */
function zoneRay(row, col, fovRad) {
  const tx = Math.tan(((col + 0.5) / 8 - 0.5) * fovRad);
  const ty = Math.tan(((row + 0.5) / 8 - 0.5) * fovRad);
  const inv = 1 / Math.hypot(tx, ty, 1);
  return [tx * inv, ty * inv, inv];
}

/**
 * Sensor-frame point → truck frame relative to the sensor: { fwd, left, up }. rollRad: the mount's
 * lean about the truck's forward axis (+ = leaning left), undone last.
 */
export function tof8ToVehicle([lx, ly, lz], yawRad, pitchTrimRad, mountPitchDownRad = LAYOUT.tof8x8PitchDownRad, rollRad = 0) {
  const cy = Math.cos(yawRad), sy = Math.sin(yawRad);
  const cp = Math.cos(pitchTrimRad), sp = Math.sin(pitchTrimRad);
  const c8 = Math.cos(mountPitchDownRad), s8 = Math.sin(mountPitchDownRad);
  const rx = lx * cy + lz * sy;
  const rz1 = -lx * sy + lz * cy;
  const ry = ly * cp - rz1 * sp;
  const rz = ly * sp + rz1 * cp;
  const fwd = rz * c8 - ry * s8, left = -rx, up = -rz * s8 - ry * c8;
  if (!rollRad) return { fwd, left, up };
  const cr = Math.cos(rollRad), sr = Math.sin(rollRad);
  return { fwd, left: left * cr + up * sr, up: up * cr - left * sr };
}

const median = (a) => {
  const s = [...a].sort((x, y) => x - y), m = s.length >> 1;
  return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2;
};

export class Tof8FloorCalibration {
  constructor({ frames = 15 } = {}) {
    this.target = frames;
    this.frames = 0;
    this.byZone = Array.from({ length: 64 }, () => []);
  }

  /** One frame of valid zones: [{ row, col, distM }] (tof8x8.js validTofZones() output). */
  add(zones) {
    for (const z of zones) if (Number.isFinite(z.distM)) this.byZone[z.row * 8 + z.col].push(z.distM);
    this.frames++;
  }

  get done() { return this.frames >= this.target; }

  /**
   * Fit against the current alignment `cal` ({ yawDeg, pitchDeg, offsetMm, fovDeg }).
   * Returns { ok: true, pitchDeg, offsetMm, heightMm, rollDeg, rmsMm, floorZones, warnings }; rollDeg
   * is the sensor's lean (+ = left), measured without any roll trim: it is the Roll trim to set.
   * or { ok: false, reason }.
   */
  solve(cal, { attitude = { pitch: 0, roll: 0 }, mountX = LAYOUT.tof8x8[0], mountZ = LAYOUT.tof8x8Z,
    mountPitchDownRad = LAYOUT.tof8x8PitchDownRad } = {}) {
    const cr = Math.cos(attitude.roll || 0), sr = Math.sin(attitude.roll || 0);
    const cpa = Math.cos(attitude.pitch || 0), spa = Math.sin(attitude.pitch || 0);
    // Body-frame offset from the sensor → levelled frame (as vslam._collectRays does)
    const level = ({ fwd, left, up }) => {
      const z = left * sr + up * cr;
      return { left: left * cr - up * sr, up: fwd * spa + z * cpa };
    };
    if (this.frames < 5) return { ok: false, reason: 'too few 8x8 frames' };
    const fovRad = cal.fovDeg * DEG, yawRad = cal.yawDeg * DEG;

    // Zones seen in most frames, steady (a moving truck or a hand in view spreads them)
    const pts = [];
    let unsteady = 0;
    for (let i = 0; i < 64; i++) {
      const d = this.byZone[i];
      if (d.length < this.frames * 0.6) continue;
      const m = median(d);
      const spread = median(d.map((x) => Math.abs(x - m)));
      if (spread > 0.006 + 0.01 * m) { unsteady++; continue; }
      const ray = zoneRay(i >> 3, i & 7, fovRad);
      pts.push({ row: i >> 3, col: i & 7, d: m, ray, p: ray.map((c) => c * m) });
    }
    if (unsteady > 8) return { ok: false, reason: `the readings keep changing (${unsteady} zones): hold the truck still and keep hands out of view` };
    if (pts.length < 10) return { ok: false, reason: `only ${pts.length} zones give steady readings: is the floor in front clear and in range?` };

    // Where "up" points in the sensor frame with the current alignment
    const up = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map((e) => tof8ToVehicle(e, yawRad, cal.pitchDeg * DEG, mountPitchDownRad).up);

    // The floor: the plane through the most zones, facing up (within 25°) and below the sensor
    const tol = 0.012;
    const findPlane = (upDir) => {
      let best = null;
      for (let a = 0; a < pts.length; a++) for (let b = a + 1; b < pts.length; b++) for (let c = b + 1; c < pts.length; c++) {
        const A = pts[a].p, B = pts[b].p, C = pts[c].p;
        const u = [B[0] - A[0], B[1] - A[1], B[2] - A[2]], v = [C[0] - A[0], C[1] - A[1], C[2] - A[2]];
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        const len = Math.hypot(...n);
        if (len < 1e-4) continue;
        n = n.map((x) => x / len);
        if (n[0] * upDir[0] + n[1] * upDir[1] + n[2] * upDir[2] < 0) n = n.map((x) => -x);
        if (n[0] * upDir[0] + n[1] * upDir[1] + n[2] * upDir[2] < Math.cos(25 * DEG)) continue;
        const off = -(n[0] * A[0] + n[1] * A[1] + n[2] * A[2]); // sensor's height above this plane
        if (off < 0.01) continue;
        // MSAC: each zone costs its squared distance, capped at tol² (so outliers cost the same),
        // which prefers a tight fit to the floor over a slanted plane catching box edges too
        let count = 0, cost = 0;
        for (const q of pts) {
          const r = Math.abs(n[0] * q.p[0] + n[1] * q.p[1] + n[2] * q.p[2] + off);
          if (r < tol) { count++; cost += r * r; } else cost += tol * tol;
        }
        // Lower cost wins; on a tie the lower plane (the floor, not a step or box top)
        if (!best || cost < best.cost - 1e-12 || (Math.abs(cost - best.cost) <= 1e-12 && off > best.off)) best = { count, cost, off, n };
      }
      return best;
    };
    const best = findPlane(up);
    if (!best || best.count < 10) {
      // A floor above the sensor: the picture is upside down (firmware TOF8_FLIP_ROWS / mounting)
      const flipped = findPlane(up.map((x) => -x));
      if (flipped && flipped.count >= 10) return { ok: false, upsideDown: true, reason: 'the 8×8 picture is upside down (the floor shows in its top rows): fix its orientation in the firmware (tof8_config.h) or the mount' };
      return { ok: false, reason: 'no floor found in front of the sensor: set the truck on flat, open floor' };
    }
    let floor = pts.filter((q) => Math.abs(best.n[0] * q.p[0] + best.n[1] * q.p[1] + best.n[2] * q.p[2] + best.off) < tol);
    if (new Set(floor.map((q) => q.row)).size < 3) return { ok: false, reason: 'the floor shows in too few rows of zones to measure the tilt: give it more open floor ahead' };

    // Pitch trim: the one that makes the floor flattest. The floor's sideways slope (a leaning
    // sensor, which the alignment doesn't model) is fitted alongside, so a lean doesn't skew the
    // pitch; then the floor zones are picked again with that model and everything refitted.
    // The floor looks higher on the side the sensor leans towards: rising to the left = leaning left.
    const fit = (set, pitchRad) => {
      const vs = set.map((q) => level(tof8ToVehicle(q.p, yawRad, pitchRad, mountPitchDownRad)));
      const n = vs.length, ml = vs.reduce((s, v) => s + v.left, 0) / n, mu = vs.reduce((s, v) => s + v.up, 0) / n;
      const sll = vs.reduce((s, v) => s + (v.left - ml) ** 2, 0);
      const slope = sll > 1e-6 ? vs.reduce((s, v) => s + (v.left - ml) * (v.up - mu), 0) / sll : 0;
      const a = mu - slope * ml; // floor height (relative to the sensor) straight below it
      const sse = vs.reduce((s, v) => s + (v.up - a - slope * v.left) ** 2, 0);
      return { a, slope, sse: sse / n };
    };
    const search = (set) => {
      let lo = -45 * DEG, hi = 45 * DEG, best = 0, bestS = Infinity;
      const step = 0.5 * DEG;
      for (let p = lo; p <= hi; p += step) { const e = fit(set, p).sse; if (e < bestS) { bestS = e; best = p; } }
      lo = best - step; hi = best + step;
      for (let i = 0; i < 60; i++) { // golden-section refine
        const a = hi - (hi - lo) * 0.618, b = lo + (hi - lo) * 0.618;
        if (fit(set, a).sse < fit(set, b).sse) hi = b; else lo = a;
      }
      return (lo + hi) / 2;
    };
    let pitchRad = search(floor);
    // Each zone is a median of many frames, so true floor zones sit within a few mm of the fit:
    // tighten to 3x the fit's own error (at least 5 mm) to drop edge zones on boxes and skirting
    for (let iter = 0; iter < 5; iter++) {
      const m = fit(floor, pitchRad);
      const t = Math.min(tol, Math.max(0.005, 3 * Math.sqrt(m.sse)));
      const again = pts.filter((q) => {
        const v = level(tof8ToVehicle(q.p, yawRad, pitchRad, mountPitchDownRad));
        return Math.abs(v.up - m.a - m.slope * v.left) < t;
      });
      if (again.length < 10 || (again.length === floor.length && again.every((q, k) => q === floor[k]))) break;
      floor = again;
      pitchRad = search(floor);
    }
    if (new Set(floor.map((q) => q.row)).size < 3) return { ok: false, reason: 'the floor shows in too few rows of zones to measure the tilt: give it more open floor ahead' };
    const model = fit(floor, pitchRad);
    const height = -model.a; // sensor above the floor
    // Body-frame mount height that puts it there: levelled height of (mountX, 0, z) = height
    const bodyZ = (height - mountX * spa) / (cr * cpa);
    const rmsMm = 1000 * Math.sqrt(model.sse);
    const rollDeg = Math.atan(model.slope) / DEG;

    if (rmsMm > 10) return { ok: false, reason: `the floor doesn't fit a flat plane (±${rmsMm.toFixed(0)} mm): check the floor is flat and clear` };
    const warnings = [];
    // The lean is measured with no roll trim applied (absolute) and becomes the Roll trim
    if (Math.abs(rollDeg) > 15) return { ok: false, reason: `the sensor leans ${Math.abs(rollDeg).toFixed(1)}° to the ${rollDeg > 0 ? 'left' : 'right'}, more than the Roll trim allows (15°): check the mount` };
    return {
      ok: true,
      pitchDeg: +(pitchRad / DEG).toFixed(2),
      offsetMm: Math.round((bodyZ - mountZ) * 1000),
      heightMm: Math.round(height * 1000),
      rollDeg: +rollDeg.toFixed(1),
      rmsMm: +rmsMm.toFixed(1),
      floorZones: floor.length,
      warnings,
    };
  }
}
