// Timed range stream for the interactive cockpit. Uses the same sweep/noise model as the benches.
import { realisticD500, perturbScans } from './bench-common.js';
import { MotionHistory, prepareD500 } from './lidar-prep.js';

export class SimSensorStream {
  constructor(world, { noise = true, seed = 20261123 } = {}) {
    this.world = world;
    this.noise = noise;
    this.seed = seed;
    this.reset();
  }
  reset() {
    this.poses = [];
    this.motion = new MotionHistory();
    this.next = {};
    this.last = null;
    this.perimeter = null;
    this.randomState = this.seed >>> 0;
    this.stats = { lidar: 0, depth: 0, perimeter: 0, partial: 0, filtered: 0 };
  }
  random = () => {
    this.randomState = (1664525 * this.randomState + 1013904223) >>> 0;
    return this.randomState / 4294967296;
  };
  gaussian = () => Math.sqrt(-2 * Math.log(Math.max(1e-9, this.random()))) * Math.cos(2 * Math.PI * this.random());
  due(name, t, period) {
    const next = this.next[name] ?? t;
    if (t + 1e-8 < next) return false;
    this.next[name] = next + (Math.floor(Math.max(0, t - next + 1e-8) / period) + 1) * period;
    return true; // A missed interval is skipped, never backfilled with repeated observations.
  }
  sample(t, config) {
    if (t === this.last)
      return { d500Scan: null, d500Partial: false, tofZones: null, perimeterToF: null, fresh: false };
    if (this.last !== null && (t < this.last || t - this.last > 0.5)) this.reset();
    this.last = t;
    const v = this.world.vehicle;
    this.poses.push({ t, x: v.x, y: v.y, z: v.z, theta: v.theta, pitch: v.pitch, roll: v.roll, R: v.R?.slice() });
    while (this.poses.length > 2 && t - this.poses[0].t > 0.5) this.poses.shift();
    let perimeterToF = null,
      tofZones = null,
      d500Scan = null,
      d500Partial = false;
    // Perimeter sensors also serve firmware reflexes when excluded from SLAM.
    if (this.due('perimeter', t, 0.05)) {
      const readings = this.world.samplePerimeterToF3();
      perturbScans(null, readings, null, this.noise, this.gaussian);
      this.perimeter = readings;
      if (config.tof400c3x) perimeterToF = readings;
      this.stats.perimeter++;
    }
    if (this.due('depth', t, 0.2) && config.frontTof8x8) {
      tofZones = this.world.sampleToFGrid8x8();
      perturbScans(null, null, tofZones, this.noise, this.gaussian);
      this.stats.depth++;
    }
    if (this.due('lidar', t, 0.1) && config.d500Lidar360) {
      const rays = realisticD500(this.world, this.poses, t, {
        n: 450,
        rand: this.random,
        gaussian: this.gaussian,
        off: this.noise ? [] : ['weak', 'ghost', 'stray', 'drop', 'gap'],
      });
      perturbScans(rays, null, null, this.noise, this.gaussian);
      // The raw turn as the phone would forward it (map-feed.js): before preparation, misses included
      this.rawD500 = { t: rays.t, turn: rays.map((r) => [r.relAngle, r.hit ? r.distM : 0, r.i || 0]) };
      const prep = prepareD500(rays, this.motion, { tScan: rays.t, tRef: t, typicalCount: rays.count });
      d500Scan = prep.rays;
      d500Partial = prep.partial;
      this.stats.lidar++;
      this.stats.partial += Number(prep.partial);
      this.stats.filtered += rays.length - d500Scan.length;
    }
    return { d500Scan, d500Partial, tofZones, perimeterToF, fresh: Boolean(d500Scan || tofZones || perimeterToF) };
  }
  observe(t, omega, speed) {
    this.motion.push(t, omega, speed);
  }
}
