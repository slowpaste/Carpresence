// Experimental sparse plane evidence; never used by navigation or the live painter.
// Compare perspective-warped patches at competing heights, using ordinary images/poses only.
import { pixelToNormalised, distortToPixel } from './camera-model.js';

const dot = (a,b) => a.reduce((s,v,i) => s+v*b[i],0);
const HEIGHTS = Array.from({length: 41}, (_,i) => (i-10)*.004);
const FLOOR = 10;

export class GroundPatchEvidence {
  constructor(K, width, height) {
    this.K = {...K}; this.width = width; this.height = height;
    this.candidates = []; this.nextId = 1;
  }

  _sample(gray,u,v) {
    if (u < 1 || v < 1 || u >= this.width-2 || v >= this.height-2) return NaN;
    const x = Math.floor(u), y = Math.floor(v), fx = u-x, fy = v-y, i = y*this.width+x;
    return (gray[i]*(1-fx)+gray[i+1]*fx)*(1-fy)+(gray[i+this.width]*(1-fx)+gray[i+this.width+1]*fx)*fy;
  }

  _point(candidate, height, ray = candidate.rays[12]) {
    const t = (height-candidate.camera.C[2])/ray[2];
    return t > 0 ? candidate.camera.C.map((v,i) => v+t*ray[i]) : null;
  }

  _project(point, camera) {
    if (!point) return null;
    const d = point.map((v,i) => v-camera.C[i]), z = dot(d,camera.fwd);
    return z > .04 ? distortToPixel(dot(d,camera.right)/z,dot(d,camera.down)/z,this.K) : null;
  }

  _error(candidate, height, gray, camera) {
    let sum = 0, sum2 = 0, cross = 0;
    for (let i = 0; i < candidate.rays.length; i++) {
      const uv = this._project(this._point(candidate,height,candidate.rays[i]),camera);
      const value = uv ? this._sample(gray,...uv) : NaN;
      if (!Number.isFinite(value)) return Infinity;
      sum += value; sum2 += value*value; cross += candidate.template[i]*value;
    }
    const energy = sum2-sum*sum/25;
    if (energy < 25*16) return Infinity;
    const correlation = (cross-candidate.mean*sum)/Math.sqrt(candidate.energy*energy);
    return Math.sqrt(Math.max(0,2-2*Math.max(-1,Math.min(1,correlation))));
  }

  _seed(feature, gray, camera) {
    const template = [], rays = [];
    for (let y = -2; y <= 2; y++) for (let x = -2; x <= 2; x++) {
      const u = feature.x+x, v = feature.y+y, value = this._sample(gray,u,v);
      const [nx,ny] = pixelToNormalised(u,v,this.K);
      const ray = camera.fwd.map((v,i) => v+nx*camera.right[i]+ny*camera.down[i]);
      if (!Number.isFinite(value) || ray[2] >= -.03) return null;
      const t = -camera.C[2]/ray[2];
      if (t < .08 || t > 1.4) return null;
      template.push(value); rays.push(ray);
    }
    const mean = template.reduce((s,v) => s+v,0)/25;
    const energy = template.reduce((s,v) => s+(v-mean)**2,0);
    if (energy < 25*64) return null;
    const snapshot = Object.fromEntries(['C','fwd','right','down'].map(k=>[k,[...camera[k]]]));
    return {id: this.nextId++, camera:snapshot, template, rays, mean, energy, age: 0,
      observations: 0, lastC: [...camera.C], errors: new Float64Array(HEIGHTS.length)};
  }

  update(features, gray, camera) {
    const accepted = [], retained = [], centres = [];
    const stats = this.stats = { candidates: this.candidates.length, baseline: 0, residual: 0,
      parallax: 0, height: 0, accepted: 0, lost: 0, seeded: 0 };
    for (const c of this.candidates) {
      const point = this._point(c,0), uv = this._project(point,camera);
      c.age++;
      if (!uv || !Number.isFinite(this._sample(gray,...uv)) || c.age > 20) { stats.lost++; continue; }
      centres.push(uv); retained.push(c);
      const distance = Math.hypot(...camera.C.map((v,i) => v-c.camera.C[i]));
      const spacing = Math.hypot(...camera.C.map((v,i) => v-c.lastC[i]));
      if (distance < .04 || spacing < .02) { stats.baseline++; continue; }
      for (let i = 0; i < HEIGHTS.length; i++) c.errors[i] += this._error(c,HEIGHTS[i],gray,camera);
      c.observations++; c.lastC = [...camera.C];
      if (distance < .08 || c.observations < 3) { stats.baseline++; continue; }
      const floorError = c.errors[FLOOR]/c.observations;
      if (!Number.isFinite(floorError) || floorError > .35) { stats.residual++; continue; }
      // Both alternatives must be distinguishable across the observed translation.
      if (!Number.isFinite(c.errors[FLOOR-5]) || !Number.isFinite(c.errors[FLOOR+5]) ||
          c.errors[FLOOR-5]/c.observations < floorError+.2 ||
          c.errors[FLOOR+5]/c.observations < floorError+.2) { stats.parallax++; continue; }
      let best = FLOOR;
      for (let i = 0; i < HEIGHTS.length; i++) if (c.errors[i] < c.errors[best]) best = i;
      if (Math.abs(HEIGHTS[best]) > .0081) { stats.height++; continue; }
      // A rug a few millimetres above the plane can be valid ground, but its
      // fitted depth must not be flattened: grazing rays amplify that error.
      const fittedPoint = this._point(c,HEIGHTS[best]), fittedPixel = this._project(fittedPoint,camera);
      if (!fittedPixel || !Number.isFinite(this._sample(gray,...fittedPixel))) {
        retained.pop(); centres.pop(); stats.lost++; continue;
      }
      stats.accepted++;
      accepted.push({id:c.id,x:fittedPixel[0],y:fittedPixel[1],point:fittedPoint,
        height:HEIGHTS[best],residual:c.errors[best]/c.observations});
    }
    for (const f of features) {
      if (retained.length >= 48) break;
      if (centres.some(uv => Math.hypot(uv[0]-f.x,uv[1]-f.y) < 8)) continue;
      const c = this._seed(f,gray,camera);
      if (c) { retained.push(c); centres.push([f.x,f.y]); stats.seeded++; }
    }
    this.candidates = retained;
    return accepted;
  }
}
