// Experimental sparse floor evidence. Not connected to the production painter.
// Uses only image tracks, calibrated cameras and a proposed local ground plane.
import { pixelToNormalised, distortToPixel } from './camera-model.js';

const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);

export class GroundFlowEvidence {
  constructor(K) {
    this.K = K;
    this.history = new Map();
  }

  update(features, camera) {
    const stats = this.stats = {
      observations: features.length, shortHistory: 0, ray: 0, range: 0,
      baseline: 0, residual: 0, parallax: 0, height: 0, accepted: 0,
    };
    const current = new Map(),
      accepted = [];
    for (const f of features) {
      const observations = [...(this.history.get(f.id) || []), { u: f.x, v: f.y, camera }].slice(-12);
      current.set(f.id, observations);
      if (observations.length < 4) {
        stats.shortHistory++;
        continue;
      }
      const first = observations[0],
        [x, y] = pixelToNormalised(first.u, first.v, this.K);
      const ray = first.camera.fwd.map((a, i) => a + x * first.camera.right[i] + y * first.camera.down[i]);
      if (ray[2] >= -0.03) {
        stats.ray++;
        continue;
      }
      const groundT = -first.camera.C[2] / ray[2];
      if (groundT < 0.08 || groundT > 1.4) {
        stats.range++;
        continue;
      }
      const baseline = Math.max(
        ...observations.map((o) => Math.hypot(...o.camera.C.map((a, i) => a - first.camera.C[i]))),
      );
      if (baseline < 0.08) {
        stats.baseline++;
        continue;
      } // Turning in place supplies no depth evidence.
      const error = (height) => {
        const t = (height - first.camera.C[2]) / ray[2];
        if (t <= 0) return { rms: Infinity, max: Infinity };
        const point = first.camera.C.map((a, i) => a + t * ray[i]);
        let sum = 0,
          max = 0;
        for (const o of observations.slice(1)) {
          const d = point.map((a, i) => a - o.camera.C[i]),
            z = dot(d, o.camera.fwd);
          if (z <= 0.04) return { rms: Infinity, max: Infinity };
          const uv = distortToPixel(dot(d, o.camera.right) / z, dot(d, o.camera.down) / z, this.K);
          const e = Math.hypot(uv[0] - o.u, uv[1] - o.v);
          sum += e * e;
          max = Math.max(max, e);
        }
        return { rms: Math.sqrt(sum / (observations.length - 1)), max, point };
      };
      const floor = error(0);
      if (!Number.isFinite(floor.rms) || floor.rms > 0.35 || floor.max > 0.65) {
        stats.residual++;
        continue;
      }
      // Require that a surface 2 cm above/below the plane would be observably different.
      // Consistent rotation or tiny distant parallax cannot certify a floor surface.
      if (!(error(0.02).rms > 1 && error(-0.02).rms > 1)) {
        stats.parallax++;
        continue;
      }
      let bestHeight = 0,
        bestError = floor.rms;
      for (let h = -0.04; h <= 0.12; h += 0.004) {
        const e = error(h).rms;
        if (e < bestError) {
          bestError = e;
          bestHeight = h;
        }
      }
      if (Math.abs(bestHeight) > 0.0081) {
        stats.height++;
        continue;
      }
      stats.accepted++;
      const fitted = error(bestHeight);
      accepted.push({ id: f.id, x: f.x, y: f.y, point: fitted.point, height: bestHeight, residual: fitted.rms });
    }
    this.history = current; // Lost tracks cannot transfer confidence to a new feature.
    return accepted;
  }
}
