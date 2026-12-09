/**
 * Mapping core for the SCX30 VSLAM:
 *
 *   VoxelMap        Dense 3D log-odds voxel grid (5 cm x 5 cm x 4 cm) with 3D DDA ray casting.
 *                   A 2D navigation grid (log-odds, top/bottom obstacle height) is *derived* from it
 *                   per column, so sensors at different heights never erase each other's evidence
 *                   (a D500 beam passing over a low rock does not clear what a 40 mm ToF saw).
 *   LikelihoodField Gaussian-blurred distance field for scan-to-map / scan-to-submap matching.
 *   matchScan       Correlative coarse search + Gauss-Newton refinement (Hector/Cartographer style).
 *   optimizePoseGraph  SE(2) Gauss-Newton pose-graph optimizer using matrix-free preconditioned CG.
 *   heightColor     Continuous Turbo colormap used for every height-coded rendering.
 */

export const Z_MIN = -0.30;   // lowest voxel floor (m, world z)
export const Z_RES = 0.04;    // vertical voxel size (m)
export const Z_DIM = 40;      // levels -> covers -0.30 .. +1.30 m

// Obstacle band relative to local ground: anything in here blocks the SCX30 (top of D500 turret ~0.148 m)
export const BAND_LO = 0.025;
export const BAND_HI = 0.165;

// Log-odds are stored quantised in Int8: 16 units == 1.0 log-odds
const LO_Q = 16;
const Q_HIT = 14;   // +0.875  (p ~ 0.70)
const Q_MISS = -6;  // -0.375  (p ~ 0.41)
const Q_MIN = -32;  // -2.0
const Q_MAX = 56;   // +3.5
export const OCC_Q = 7; // voxel counts as occupied above +0.44 log-odds

/** Shared local/replica address for explicit, height-specific cleared-surface evidence. */
export function surfaceCell(map, x, y, z) {
  const gx = Math.floor((x - map.originX + map.half) / map.res);
  const gy = Math.floor((y - map.originY + map.half) / map.res);
  const gz = Math.floor((z - Z_MIN) / Z_RES);
  return gx < 0 || gy < 0 || gx >= map.dim || gy >= map.dim || gz < 0 || gz >= Z_DIM
    ? -1 : (gy * map.dim + gx) * Z_DIM + gz;
}

/** Preserve paint near a surviving measured surface, allowing one cell of registration error. */
export function surfaceWasCleared(map, x, y, z) {
  const cell = surfaceCell(map,x,y,z);
  if (!map.clearedSurfaces?.has(cell)) return false;
  const col = Math.floor(cell/Z_DIM), gx = col%map.dim, gy = Math.floor(col/map.dim), gz = cell%Z_DIM;
  for (let dy=-1;dy<=1;dy++) for (let dx=-1;dx<=1;dx++) for (let dz=-1;dz<=1;dz++) {
    if(gx+dx<0||gy+dy<0||gx+dx>=map.dim||gy+dy>=map.dim||gz+dz<0||gz+dz>=Z_DIM)continue;
    const near=((gy+dy)*map.dim+gx+dx)*Z_DIM+gz+dz;
    if (map.lo ? map.lo[near]>OCC_Q : map.occupiedSurfaceCells?.has(near)) return false;
  }
  return true;
}

export class VoxelMap {
  constructor(gridDim, resM) {
    this.dim = gridDim;
    this.res = resM;
    this.half = (gridDim * resM) / 2;
    this.originX = 0;
    this.originY = 0;
    const nCol = gridDim * gridDim;
    const nVox = nCol * Z_DIM;
    this.lo = new Int8Array(nVox);
    this.hits = new Uint8Array(nVox);
    this.frac = new Uint8Array(nVox); // mean hit height inside voxel (0..255 of Z_RES)
    // Observed height interval, independent of the rendering centroid. A floor return
    // must not become a 4 cm tall obstacle, nor may averaging hide a thin raised edge.
    this.heightSpan = new Uint16Array(nVox); // low byte min fraction, high byte max fraction

    // Derived 2D layers (aliased by the VSLAM as logOdds / maxHeightGrid / minHeightGrid)
    this.logOdds2D = new Float32Array(nCol);
    this.maxZ = new Float32Array(nCol);           // highest occupied surface above ground (0 = none)
    this.minZ = new Float32Array(nCol).fill(99);  // lowest occupied surface above ground (99 = none)
    this.colOcc = new Uint8Array(nCol);           // number of occupied voxels in column (incl. floor)
    this.colFx = new Uint8Array(nCol).fill(128);  // sub-cell centroid of obstacle-band hits (0..255)
    this.colFy = new Uint8Array(nCol).fill(128);
    this.colHits = new Uint8Array(nCol);
    this.groundZ = new Float32Array(nCol).fill(NaN);
    // Routing preference only: fraction of the vehicle-height column not observed free.
    // A horizontal free ray must not imply clearance at the other heights.
    this.clearanceRisk = new Float32Array(nCol).fill(1);
    this.defaultGround = 0;

    this._dirty = new Uint8Array(nCol);
    this._dirtyList = new Int32Array(nCol);
    this._dirtyCount = 0;
    this.version = 0;
    this.clearedSurfaces = new Set();
  }

  clear() {
    this.clearedSurfaces.clear();
    this.lo.fill(0);
    this.hits.fill(0);
    this.frac.fill(0);
    this.heightSpan.fill(0);
    this.logOdds2D.fill(0);
    this.maxZ.fill(0);
    this.minZ.fill(99);
    this.colOcc.fill(0);
    this.colFx.fill(128);
    this.colFy.fill(128);
    this.colHits.fill(0);
    this.groundZ.fill(NaN);
    this.clearanceRisk.fill(1);
    this._dirty.fill(0);
    this._dirtyCount = 0;
    this.version++;
  }

  _markDirty(col) {
    if (!this._dirty[col]) {
      this._dirty[col] = 1;
      this._dirtyList[this._dirtyCount++] = col;
    }
  }

  groundAt(col) {
    const g = this.groundZ[col];
    return Number.isNaN(g) ? this.defaultGround : g;
  }

  /** Observed active-grid extent, independent of whether a map view has been rendered. */
  observedBounds() {
    const cache=this._observedBounds;
    if(cache?.version===this.version && cache.x===this.originX && cache.y===this.originY) return cache.bounds;
    let x0=this.dim,y0=this.dim,x1=-1,y1=-1;
    for(let i=0;i<this.logOdds2D.length;i++) {
      if(!this.colOcc[i] && this.logOdds2D[i]===0 && this.maxZ[i]===0 && !Number.isFinite(this.groundZ[i])) continue;
      const x=i%this.dim,y=Math.floor(i/this.dim);
      x0=Math.min(x0,x);y0=Math.min(y0,y);x1=Math.max(x1,x);y1=Math.max(y1,y);
    }
    const bounds=x1<0 ? null : {
      minX:this.originX-this.half+x0*this.res,maxX:this.originX-this.half+(x1+1)*this.res,
      minY:this.originY-this.half+y0*this.res,maxY:this.originY-this.half+(y1+1)*this.res,
    };
    this._observedBounds={version:this.version,x:this.originX,y:this.originY,bounds};
    return bounds;
  }

  worldToCol(wx, wy) {
    const gx = Math.floor((wx - this.originX + this.half) / this.res);
    const gy = Math.floor((wy - this.originY + this.half) / this.res);
    if (gx < 0 || gy < 0 || gx >= this.dim || gy >= this.dim) return -1;
    return gy * this.dim + gx;
  }

  /** Records a ground height sample (robot footprint or confirmed floor return) for a column. */
  setGround(wx, wy, z, blend = 0.3) {
    const col = this.worldToCol(wx, wy);
    if (col < 0) return;
    const g = this.groundZ[col];
    this.groundZ[col] = Number.isNaN(g) ? z : g + (z - g) * blend;
    this._markDirty(col);
  }

  /**
   * Casts one 3D ray. Voxels from origin up to (length - carveStop) receive a miss; if `hit`,
   * the end voxel receives a hit and its sub-voxel height is refined.
   * `weight` scales the update (1 = full).
   */
  insertRay(ox, oy, oz, ex, ey, ez, hit, carveStop = 0.06, weight = 1) {
    const dim = this.dim;
    const res = this.res;
    const base = this.half;
    // Continuous grid coordinates (cells)
    const sx = (ox - this.originX + base) / res;
    const sy = (oy - this.originY + base) / res;
    const sz = (oz - Z_MIN) / Z_RES;
    const tx = (ex - this.originX + base) / res;
    const ty = (ey - this.originY + base) / res;
    const tz = (ez - Z_MIN) / Z_RES;

    const lenM = Math.hypot(ex - ox, ey - oy, ez - oz);
    const missQ = Math.round(Q_MISS * weight) || -1;
    const hitQ = Math.max(1, Math.round(Q_HIT * weight));

    // Free-space traversal
    const freeLen = hit ? Math.max(0, lenM - carveStop) : lenM;
    if (freeLen > 1e-3) {
      const f = freeLen / Math.max(1e-6, lenM);
      const fx = sx + (tx - sx) * f;
      const fy = sy + (ty - sy) * f;
      const fz = sz + (tz - sz) * f;
      const dx = fx - sx;
      const dy = fy - sy;
      const dz = fz - sz;
      let ix = Math.floor(sx);
      let iy = Math.floor(sy);
      let iz = Math.floor(sz);
      const endX = Math.floor(fx);
      const endY = Math.floor(fy);
      const endZ = Math.floor(fz);
      const stepX = dx > 0 ? 1 : -1;
      const stepY = dy > 0 ? 1 : -1;
      const stepZ = dz > 0 ? 1 : -1;
      const tDeltaX = dx !== 0 ? Math.abs(1 / dx) : Infinity;
      const tDeltaY = dy !== 0 ? Math.abs(1 / dy) : Infinity;
      const tDeltaZ = dz !== 0 ? Math.abs(1 / dz) : Infinity;
      let tMaxX = dx !== 0 ? (dx > 0 ? (ix + 1 - sx) : (sx - ix)) * tDeltaX : Infinity;
      let tMaxY = dy !== 0 ? (dy > 0 ? (iy + 1 - sy) : (sy - iy)) * tDeltaY : Infinity;
      let tMaxZ = dz !== 0 ? (dz > 0 ? (iz + 1 - sz) : (sz - iz)) * tDeltaZ : Infinity;
      const maxSteps = Math.abs(endX - ix) + Math.abs(endY - iy) + Math.abs(endZ - iz) + 1;

      for (let s = 0; s < maxSteps; s++) {
        if (ix < 0 || iy < 0 || ix >= dim || iy >= dim) break;
        if (iz >= 0 && iz < Z_DIM) {
          const col = iy * dim + ix;
          const v = col * Z_DIM + iz;
          const old = this.lo[v];
          if (old > Q_MIN) {
            const nv = old + missQ;
            this.lo[v] = nv < Q_MIN ? Q_MIN : nv;
            this._markDirty(col);
          }
        }
        if (ix === endX && iy === endY && iz === endZ) break;
        if (tMaxX < tMaxY) {
          if (tMaxX < tMaxZ) { ix += stepX; tMaxX += tDeltaX; } else { iz += stepZ; tMaxZ += tDeltaZ; }
        } else if (tMaxY < tMaxZ) {
          iy += stepY; tMaxY += tDeltaY;
        } else {
          iz += stepZ; tMaxZ += tDeltaZ;
        }
      }
    }

    if (hit) this.addHit(ex, ey, ez, hitQ);
  }

  /** Adds hit evidence for one world point (with sub-voxel height tracking). */
  addHit(ex, ey, ez, q = Q_HIT) {
    const ux = (ex - this.originX + this.half) / this.res;
    const uy = (ey - this.originY + this.half) / this.res;
    const gx = Math.floor(ux);
    const gy = Math.floor(uy);
    const zc = (ez - Z_MIN) / Z_RES;
    const gz = Math.floor(zc);
    if (gx < 0 || gy < 0 || gx >= this.dim || gy >= this.dim || gz < 0 || gz >= Z_DIM) return;
    const col = gy * this.dim + gx;
    const v = col * Z_DIM + gz;
    const previousLo = this.lo[v];
    const nv = previousLo + q;
    this.lo[v] = nv > Q_MAX ? Q_MAX : nv;
    const fr = Math.round((zc - gz) * 255);
    const h = this.hits[v];
    const low = Math.floor((zc - gz) * 255), high = Math.ceil((zc - gz) * 255);
    const span = this.heightSpan[v];
    // Several free-space observations retire the old interval along with its surface.
    this.heightSpan[v] = h === 0 || previousLo <= -12 ? low | (high << 8)
      : Math.min(span & 255, low) | (Math.max(span >>> 8, high) << 8);
    if (h === 0) {
      this.frac[v] = fr;
    } else {
      const n = h < 8 ? h + 1 : 8;
      this.frac[v] = Math.round(this.frac[v] + (fr - this.frac[v]) / n);
    }
    if (h < 255) this.hits[v] = h + 1;
    // Sub-cell XY centroid of obstacle-band returns (used for sub-cell accurate scan matching)
    const zRel = ez - this.groundAt(col);
    if (zRel >= BAND_LO && zRel <= BAND_HI) {
      const fx = Math.round((ux - gx) * 255);
      const fy = Math.round((uy - gy) * 255);
      const ch = this.colHits[col];
      if (ch === 0) {
        this.colFx[col] = fx;
        this.colFy[col] = fy;
      } else {
        const k = ch < 12 ? ch + 1 : 12;
        this.colFx[col] = Math.round(this.colFx[col] + (fx - this.colFx[col]) / k);
        this.colFy[col] = Math.round(this.colFy[col] + (fy - this.colFy[col]) / k);
      }
      if (ch < 255) this.colHits[col] = ch + 1;
    }
    this._markDirty(col);
  }

  /** Forces a column's obstacle band to "occupied" (collision bumper stamp). */
  stampObstacle(wx, wy, strength = 1) {
    const col = this.worldToCol(wx, wy);
    if (col < 0) return;
    const g = this.groundAt(col);
    for (let l = 0; l < Z_DIM; l++) {
      const zc = Z_MIN + (l + 0.5) * Z_RES;
      if (zc < g + BAND_LO || zc > g + 0.10) continue;
      const v = col * Z_DIM + l;
      const span = this.heightSpan[v], reset = this.hits[v] === 0 || this.lo[v] <= -12;
      const nv = this.lo[v] + Math.round(Q_HIT * strength);
      this.lo[v] = nv > Q_MAX ? Q_MAX : nv;
      if (this.hits[v] === 0) this.frac[v] = 128;
      this.heightSpan[v] = reset ? 128 | (128 << 8)
        : Math.min(span & 255, 128) | (Math.max(span >>> 8, 128) << 8);
      if (this.hits[v] < 255) this.hits[v]++;
    }
    this._markDirty(col);
  }

  /** Clears the obstacle band of a column (robot body currently occupies it). */
  clearFootprint(wx, wy) {
    const col = this.worldToCol(wx, wy);
    if (col < 0) return;
    const g = this.groundAt(col);
    const base = col * Z_DIM;
    let changed = false;
    for (let l = 0; l < Z_DIM; l++) {
      const zc = Z_MIN + (l + 0.5) * Z_RES;
      if (zc < g + BAND_LO || zc > g + BAND_HI) continue;
      if (this.lo[base + l] > Q_MIN + 8) {
        this.lo[base + l] = Math.min(this.lo[base + l], -16);
        changed = true;
      } else if (this.lo[base + l] === 0) {
        this.lo[base + l] = -16;
        changed = true;
      }
    }
    if (changed) this._markDirty(col);
  }

  /** Recomputes derived 2D layers for every column touched since the last call. */
  updateDerived() {
    const n = this._dirtyCount;
    for (let i = 0; i < n; i++) {
      const col = this._dirtyList[i];
      this._dirty[col] = 0;
      this._updateColumn(col);
    }
    this._dirtyCount = 0;
    if (n > 0) this.version++;
    return n;
  }

  updateAllColumns() {
    const nCol = this.dim * this.dim;
    for (let c = 0; c < nCol; c++) this._updateColumn(c);
    this._dirty.fill(0);
    this._dirtyCount = 0;
    this.version++;
  }

  /** Measured occupied interval, independent of the estimated floor/navigation band. */
  hasOccupiedHeight(col, low, high) {
    const first=Math.max(0,Math.floor((low-Z_MIN)/Z_RES));
    const last=Math.min(Z_DIM-1,Math.floor((high-Z_MIN)/Z_RES));
    for(let l=first;l<=last;l++) {
      const i=col*Z_DIM+l;
      if(this.lo[i]<=OCC_Q)continue;
      const span=this.heightSpan[i],measured=this.hits[i]>0;
      const zLow=Z_MIN+(l+(measured?(span&255)/255:.5))*Z_RES;
      const zHigh=Z_MIN+(l+(measured?(span>>>8)/255:.5))*Z_RES;
      if(zHigh>=low&&zLow<=high)return true;
    }
    return false;
  }

  _updateColumn(col) {
    const base = col * Z_DIM;
    const g = this.groundAt(col);
    const bandLo = g + BAND_LO;
    const bandHi = g + BAND_HI;
    let maxBand = -127;
    let minBand = 127;
    let known = false;
    let topZ = 0;
    let botZ = 99;
    let occCount = 0;
    let bandLevels = 0, freeLevels = 0;
    const groundKnown = Number.isFinite(this.groundZ[col]);
    for (let l = 0; l < Z_DIM; l++) {
      const q = this.lo[base + l];
      const zc = Z_MIN + (l + 0.5) * Z_RES;
      if (groundKnown && zc >= bandLo && zc <= bandHi) {
        bandLevels++;
        if (q <= -12) freeLevels++;
      }
      // A prior measured endpoint, now contradicted by several free-space rays.
      // Unknown cells and free rays at other heights cannot retire its paint.
      if (q <= -12 && this.hits[base + l] > 0) this.clearedSurfaces.add(base + l);
      else this.clearedSurfaces.delete(base + l);
      if (q === 0) continue;
      if (q > OCC_Q) {
        occCount++;
        const span = this.heightSpan[base + l];
        const zLo = this.hits[base + l] ? Z_MIN + (l + (span & 255) / 255) * Z_RES : zc;
        const zHi = this.hits[base + l] ? Z_MIN + (l + (span >>> 8) / 255) * Z_RES : zc;
        if (zHi >= bandLo) {
          if (zHi > topZ) topZ = zHi;
          if (Math.max(zLo, bandLo) < botZ) botZ = Math.max(zLo, bandLo);
        }
        if (zHi >= bandLo && zLo <= bandHi) {
          known = true;
          if (q > maxBand) maxBand = q;
          if (q < minBand) minBand = q;
        }
      } else if (zc >= bandLo && zc <= bandHi) {
        known = true;
        if (q > maxBand) maxBand = q;
        if (q < minBand) minBand = q;
      }
    }
    let lo2 = 0;
    if (known) lo2 = (maxBand > OCC_Q ? maxBand : minBand) / LO_Q;
    this.logOdds2D[col] = lo2;
    this.maxZ[col] = topZ;
    this.minZ[col] = botZ;
    this.colOcc[col] = occCount;
    this.clearanceRisk[col] = bandLevels ? 1 - freeLevels / bandLevels : 1;
  }

  /** Shifts all layers by whole cells (sliding window). Positive shift moves the window +x/+y. */
  shift(shiftCellsX, shiftCellsY) {
    const dim = this.dim;
    const cleared = new Set();
    for (const cell of this.clearedSurfaces) {
      const col = Math.floor(cell / Z_DIM), z = cell % Z_DIM;
      const x = col % dim - shiftCellsX, y = Math.floor(col / dim) - shiftCellsY;
      if (x >= 0 && y >= 0 && x < dim && y < dim) cleared.add((y * dim + x) * Z_DIM + z);
    }
    this.clearedSurfaces = cleared;
    const shiftArr = (arr, stride, fillVal) => {
      const next = new arr.constructor(arr.length);
      if (fillVal !== 0) next.fill(fillVal);
      const x0 = Math.max(0, -shiftCellsX);
      const x1 = Math.min(dim, dim - shiftCellsX);
      if (x1 <= x0) return next;
      for (let ny = 0; ny < dim; ny++) {
        const oy = ny + shiftCellsY;
        if (oy < 0 || oy >= dim) continue;
        const src = (oy * dim + x0 + shiftCellsX) * stride;
        const dst = (ny * dim + x0) * stride;
        next.set(arr.subarray(src, src + (x1 - x0) * stride), dst);
      }
      return next;
    };
    this.lo = shiftArr(this.lo, Z_DIM, 0);
    this.hits = shiftArr(this.hits, Z_DIM, 0);
    this.frac = shiftArr(this.frac, Z_DIM, 0);
    this.heightSpan = shiftArr(this.heightSpan, Z_DIM, 0);
    this.logOdds2D = shiftArr(this.logOdds2D, 1, 0);
    this.maxZ = shiftArr(this.maxZ, 1, 0);
    this.minZ = shiftArr(this.minZ, 1, 99);
    this.colOcc = shiftArr(this.colOcc, 1, 0);
    this.colFx = shiftArr(this.colFx, 1, 128);
    this.colFy = shiftArr(this.colFy, 1, 128);
    this.colHits = shiftArr(this.colHits, 1, 0);
    this.groundZ = shiftArr(this.groundZ, 1, NaN);
    this.clearanceRisk = shiftArr(this.clearanceRisk, 1, 1);
    this._dirty.fill(0);
    this._dirtyCount = 0;
    this.originX += shiftCellsX * this.res;
    this.originY += shiftCellsY * this.res;
    this.version++;
  }

  /**
   * Iterates occupied voxels inside a world-space XY window.
   * cb(x, y, z, logOdds, isFloor) — z is the refined mean hit height.
   */
  forEachOccupied(minX, minY, maxX, maxY, cb, stride = 1) {
    const dim = this.dim;
    const gx0 = Math.max(0, Math.floor((minX - this.originX + this.half) / this.res));
    const gy0 = Math.max(0, Math.floor((minY - this.originY + this.half) / this.res));
    const gx1 = Math.min(dim - 1, Math.floor((maxX - this.originX + this.half) / this.res));
    const gy1 = Math.min(dim - 1, Math.floor((maxY - this.originY + this.half) / this.res));
    const x0 = this.originX - this.half;
    const y0 = this.originY - this.half;
    for (let gy = gy0; gy <= gy1; gy += stride) {
      for (let gx = gx0; gx <= gx1; gx += stride) {
        const col = gy * dim + gx;
        if (this.colOcc[col] === 0) continue;
        const base = col * Z_DIM;
        const g = this.groundAt(col);
        const wx = x0 + (gx + 0.5) * this.res;
        const wy = y0 + (gy + 0.5) * this.res;
        for (let l = 0; l < Z_DIM; l++) {
          const q = this.lo[base + l];
          if (q <= OCC_Q) continue;
          const z = Z_MIN + (l + this.frac[base + l] / 255) * Z_RES;
          cb(wx, wy, z, q / LO_Q, z < g + BAND_LO, base + l);
        }
      }
    }
  }
}

/* ------------------------------------------------------------------------------------------ */
/* Likelihood field + scan matching                                                            */
/* ------------------------------------------------------------------------------------------ */

const EDT_INF = 1e12;

function edt1d(f, n, d, v, z) {
  // Felzenszwalb & Huttenlocher squared Euclidean distance transform (1D)
  let k = 0;
  v[0] = 0;
  z[0] = -EDT_INF;
  z[1] = EDT_INF;
  for (let q = 1; q < n; q++) {
    let s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    while (s <= z[k]) {
      k--;
      s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    }
    k++;
    v[k] = q;
    z[k] = s;
    z[k + 1] = EDT_INF;
  }
  k = 0;
  for (let q = 0; q < n; q++) {
    while (z[k + 1] < q) k++;
    const dq = q - v[k];
    d[q] = dq * dq + f[v[k]];
  }
}

export class LikelihoodField {
  constructor(size = 128, res = 0.05) {
    this.size = size;
    this.res = res;
    this.field = new Float32Array(size * size);
    this._dist = new Float64Array(size * size);
    this._f = new Float64Array(size);
    this._d = new Float64Array(size);
    this._v = new Int32Array(size);
    this._z = new Float64Array(size + 1);
    this.x0 = 0;
    this.y0 = 0;
    this.occupiedCount = 0;
  }

  _beginGrid(cx, cy) {
    const half = (this.size * this.res) / 2;
    this.x0 = Math.floor((cx - half) / this.res) * this.res;
    this.y0 = Math.floor((cy - half) / this.res) * this.res;
    this._dist.fill(EDT_INF);
    this.occupiedCount = 0;
  }

  _markWorld(wx, wy) {
    const i = Math.floor((wx - this.x0) / this.res);
    const j = Math.floor((wy - this.y0) / this.res);
    if (i < 0 || j < 0 || i >= this.size || j >= this.size) return;
    const idx = j * this.size + i;
    if (this._dist[idx] !== 0) {
      this._dist[idx] = 0;
      this.occupiedCount++;
    }
  }

  _finish(sigmaM) {
    const n = this.size;
    const dist = this._dist;
    const f = this._f;
    const d = this._d;
    // Columns then rows
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) f[j] = dist[j * n + i];
      edt1d(f, n, d, this._v, this._z);
      for (let j = 0; j < n; j++) dist[j * n + i] = d[j];
    }
    for (let j = 0; j < n; j++) {
      const row = j * n;
      for (let i = 0; i < n; i++) f[i] = dist[row + i];
      edt1d(f, n, d, this._v, this._z);
      for (let i = 0; i < n; i++) dist[row + i] = d[i];
    }
    const k = (this.res * this.res) / (2 * sigmaM * sigmaM);
    for (let idx = 0; idx < n * n; idx++) {
      this.field[idx] = Math.exp(-dist[idx] * k);
    }
  }

  /** Builds the field from the derived 2D occupancy grid around (cx, cy). */
  buildFromGrid(logOdds, gridDim, gridX0, gridY0, gridRes, cx, cy, occThresh = 0.6, sigmaM = 0.06) {
    this._beginGrid(cx, cy);
    const n = this.size;
    for (let j = 0; j < n; j++) {
      const wy = this.y0 + (j + 0.5) * this.res;
      const gy = Math.floor((wy - gridY0) / gridRes);
      if (gy < 0 || gy >= gridDim) continue;
      for (let i = 0; i < n; i++) {
        const wx = this.x0 + (i + 0.5) * this.res;
        const gx = Math.floor((wx - gridX0) / gridRes);
        if (gx < 0 || gx >= gridDim) continue;
        if (logOdds[gy * gridDim + gx] > occThresh) {
          this._dist[j * n + i] = 0;
          this.occupiedCount++;
        }
      }
    }
    this._finish(sigmaM);
  }

  /**
   * Builds the field from occupied 2D cells placed at their sub-cell hit centroids, so the field
   * can be finer than the map grid (no half-cell bias in scan matching).
   */
  buildFromGridCentroids(logOdds, fx, fy, gridDim, gridX0, gridY0, gridRes, cx, cy, occThresh = 0.6, sigmaM = 0.05, acceptColumn = null) {
    this._beginGrid(cx, cy);
    const halfW = (this.size * this.res) / 2;
    const gx0 = Math.max(0, Math.floor((cx - halfW - gridX0) / gridRes));
    const gy0 = Math.max(0, Math.floor((cy - halfW - gridY0) / gridRes));
    const gx1 = Math.min(gridDim - 1, Math.floor((cx + halfW - gridX0) / gridRes));
    const gy1 = Math.min(gridDim - 1, Math.floor((cy + halfW - gridY0) / gridRes));
    for (let gy = gy0; gy <= gy1; gy++) {
      for (let gx = gx0; gx <= gx1; gx++) {
        const col = gy * gridDim + gx;
        if (logOdds[col] <= occThresh || acceptColumn && !acceptColumn(col)) continue;
        this._markWorld(gridX0 + (gx + fx[col] / 255) * gridRes, gridY0 + (gy + fy[col] / 255) * gridRes);
      }
    }
    this._finish(sigmaM);
  }

  /** Builds the field from an explicit world point list (Float32Array [x0,y0,x1,y1,...]). */
  buildFromPoints(pts, count, cx, cy, sigmaM = 0.06) {
    this._beginGrid(cx, cy);
    for (let i = 0; i < count; i++) this._markWorld(pts[2 * i], pts[2 * i + 1]);
    this._finish(sigmaM);
  }

  nearest(wx, wy) {
    const i = Math.floor((wx - this.x0) / this.res);
    const j = Math.floor((wy - this.y0) / this.res);
    if (i < 0 || j < 0 || i >= this.size || j >= this.size) return 0;
    return this.field[j * this.size + i];
  }

  /** Bilinear value + gradient; writes into out[0..2] = (value, dF/dx, dF/dy). */
  bilinear(wx, wy, out) {
    const u = (wx - this.x0) / this.res - 0.5;
    const v = (wy - this.y0) / this.res - 0.5;
    const i0 = Math.floor(u);
    const j0 = Math.floor(v);
    const n = this.size;
    if (i0 < 0 || j0 < 0 || i0 + 1 >= n || j0 + 1 >= n) {
      out[0] = 0; out[1] = 0; out[2] = 0;
      return;
    }
    const a = u - i0;
    const b = v - j0;
    const f00 = this.field[j0 * n + i0];
    const f10 = this.field[j0 * n + i0 + 1];
    const f01 = this.field[(j0 + 1) * n + i0];
    const f11 = this.field[(j0 + 1) * n + i0 + 1];
    out[0] = (1 - b) * ((1 - a) * f00 + a * f10) + b * ((1 - a) * f01 + a * f11);
    out[1] = ((1 - b) * (f10 - f00) + b * (f11 - f01)) / this.res;
    out[2] = ((1 - a) * (f01 - f00) + a * (f11 - f10)) / this.res;
  }
}

/**
 * Matches a scan (points in the robot frame, Float32Array [x,y,...]) against a likelihood field.
 * Returns the best robot pose plus quality metrics, or null when there is not enough data.
 */
export function matchScan(field, pts, count, init, {
  xyWindow = 0.08,
  xyStep = 0.02,
  thWindow = 0.044,
  thStep = 0.0087,
  gnIters = 8,
  maxCoarsePts = 70,
  coarseField = null,     // optional blurred low-res field for a wide first pass
  coarseXYStep = 0.05,
  coarseThStep = 0.03,
  weights = null,         // optional per-point weight (0..1) for the refinement
} = {}) {
  if (count < 6) return null;
  const W = (i) => (weights ? weights[i] : 1);
  let wSum = 0;
  for (let i = 0; i < count; i++) wSum += W(i);
  if (!(wSum > 0)) wSum = count;
  const stride = Math.max(1, Math.floor(count / maxCoarsePts));
  const rx = new Float32Array(Math.ceil(count / stride) + 1);
  const ry = new Float32Array(Math.ceil(count / stride) + 1);

  // Correlative grid search (nearest-cell lookups) with a mild prior toward the prediction
  const search = (fld, cx, cy, cth, xyW, xyS, thW, thS, best) => {
    const nTh = Math.round(thW / thS);
    const nXY = Math.round(xyW / xyS);
    for (let it = -nTh; it <= nTh; it++) {
      const th = cth + it * thS;
      const c = Math.cos(th);
      const s = Math.sin(th);
      let m = 0;
      for (let i = 0; i < count; i += stride) {
        const px = pts[2 * i];
        const py = pts[2 * i + 1];
        rx[m] = px * c - py * s;
        ry[m] = px * s + py * c;
        m++;
      }
      const thPen = 0.02 * Math.abs(th - init.theta) / Math.max(1e-6, thWindow);
      for (let ix = -nXY; ix <= nXY; ix++) {
        const tx = cx + ix * xyS;
        for (let iy = -nXY; iy <= nXY; iy++) {
          const ty = cy + iy * xyS;
          let sc = 0;
          for (let k = 0; k < m; k++) sc += fld.nearest(tx + rx[k], ty + ry[k]);
          sc = sc / m - 0.02 * (Math.abs(tx - init.x) + Math.abs(ty - init.y)) / Math.max(1e-6, xyWindow) - thPen;
          if (sc > best.score) {
            best.x = tx; best.y = ty; best.theta = th; best.score = sc;
          }
        }
      }
    }
    return best;
  };

  // 1. Coarse-to-fine correlative search
  let best = { x: init.x, y: init.y, theta: init.theta, score: -1 };
  if (coarseField && xyWindow > coarseXYStep * 1.5) {
    search(coarseField, init.x, init.y, init.theta, xyWindow, coarseXYStep, thWindow, coarseThStep, best);
    const c0 = { ...best };
    best = { x: c0.x, y: c0.y, theta: c0.theta, score: -1 };
    search(field, c0.x, c0.y, c0.theta, coarseXYStep, xyStep, coarseThStep, thStep, best);
  } else {
    search(field, init.x, init.y, init.theta, xyWindow, xyStep, thWindow, thStep, best);
  }

  // 2. Gauss-Newton refinement on the bilinear field (Levenberg damping)
  let x = best.x;
  let y = best.y;
  let th = best.theta;
  const g = new Float64Array(3);
  const out = new Float64Array(3);
  const evalScore = (ex, ey, eth) => {
    const c = Math.cos(eth);
    const s = Math.sin(eth);
    let sc = 0;
    for (let i = 0; i < count; i++) {
      const px = pts[2 * i];
      const py = pts[2 * i + 1];
      field.bilinear(ex + px * c - py * s, ey + px * s + py * c, out);
      sc += out[0] * W(i);
    }
    return sc / wSum;
  };
  let cur = evalScore(x, y, th);
  let lambda = 1e-3;
  let H = null;
  for (let iter = 0; iter < gnIters; iter++) {
    const c = Math.cos(th);
    const s = Math.sin(th);
    let h00 = 0, h01 = 0, h02 = 0, h11 = 0, h12 = 0, h22 = 0;
    g[0] = 0; g[1] = 0; g[2] = 0;
    for (let i = 0; i < count; i++) {
      const px = pts[2 * i];
      const py = pts[2 * i + 1];
      const wx = x + px * c - py * s;
      const wy = y + px * s + py * c;
      field.bilinear(wx, wy, out);
      const r = 1 - out[0];
      const dthx = -px * s - py * c;
      const dthy = px * c - py * s;
      // Jacobian of residual r = 1 - F  ->  -grad F * d(world)/d(pose)
      const j0 = -out[1];
      const j1 = -out[2];
      const j2 = -(out[1] * dthx + out[2] * dthy);
      const wi = W(i);
      h00 += wi * j0 * j0; h01 += wi * j0 * j1; h02 += wi * j0 * j2;
      h11 += wi * j1 * j1; h12 += wi * j1 * j2; h22 += wi * j2 * j2;
      g[0] += wi * j0 * r; g[1] += wi * j1 * r; g[2] += wi * j2 * r;
    }
    H = [h00, h01, h02, h11, h12, h22];
    const d0 = h00 * (1 + lambda) + 1e-6;
    const d1 = h11 * (1 + lambda) + 1e-6;
    const d2 = h22 * (1 + lambda) + 1e-6;
    const delta = solve3(d0, h01, h02, d1, h12, d2, -g[0], -g[1], -g[2]);
    if (!delta) break;
    const stepX = Math.max(-0.04, Math.min(0.04, delta[0]));
    const stepY = Math.max(-0.04, Math.min(0.04, delta[1]));
    const stepT = Math.max(-0.03, Math.min(0.03, delta[2]));
    const cand = evalScore(x + stepX, y + stepY, th + stepT);
    if (cand >= cur) {
      x += stepX; y += stepY; th += stepT;
      cur = cand;
      lambda *= 0.3;
      if (Math.abs(stepX) + Math.abs(stepY) < 1e-4 && Math.abs(stepT) < 1e-4) break;
    } else {
      lambda *= 10;
      if (lambda > 1e4) break;
    }
  }

  // Quality: inlier fraction at the final pose
  const c = Math.cos(th);
  const s = Math.sin(th);
  let inliers = 0;
  for (let i = 0; i < count; i++) {
    const px = pts[2 * i];
    const py = pts[2 * i + 1];
    if (field.nearest(x + px * c - py * s, y + px * s + py * c) > 0.5) inliers++;
  }
  return { x, y, theta: th, score: cur, inlierFrac: inliers / count, hessian: H, coarseScore: best.score };
}

function solve3(a00, a01, a02, a11, a12, a22, b0, b1, b2) {
  // Symmetric 3x3 solve via Cramer's rule
  const c00 = a11 * a22 - a12 * a12;
  const c01 = a02 * a12 - a01 * a22;
  const c02 = a01 * a12 - a02 * a11;
  const det = a00 * c00 + a01 * c01 + a02 * c02;
  if (Math.abs(det) < 1e-18) return null;
  const c11 = a00 * a22 - a02 * a02;
  const c12 = a01 * a02 - a00 * a12;
  const c22 = a00 * a11 - a01 * a01;
  return [
    (c00 * b0 + c01 * b1 + c02 * b2) / det,
    (c01 * b0 + c11 * b1 + c12 * b2) / det,
    (c02 * b0 + c12 * b1 + c22 * b2) / det,
  ];
}

/* ------------------------------------------------------------------------------------------ */
/* SE(2) pose graph                                                                            */
/* ------------------------------------------------------------------------------------------ */

function wrap(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

/** Relative pose of b expressed in a's frame. */
export function relativePose(a, b) {
  const c = Math.cos(a.theta);
  const s = Math.sin(a.theta);
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  return { x: c * dx + s * dy, y: -s * dx + c * dy, theta: wrap(b.theta - a.theta) };
}

/** Composes a ⊕ d. */
export function composePose(a, d) {
  const c = Math.cos(a.theta);
  const s = Math.sin(a.theta);
  return { x: a.x + c * d.x - s * d.y, y: a.y + s * d.x + c * d.y, theta: wrap(a.theta + d.theta) };
}

/**
 * Gauss-Newton over SE(2) poses with a matrix-free Jacobi-preconditioned conjugate-gradient solve.
 * nodes: [{x,y,theta}] (modified in place); node 0 is held fixed.
 * edges: [{i, j, z:{x,y,theta}, info:[ixy, itheta], type?, off?}] where z is pose j in frame i.
 * An edge with `off` set is left out (a loop closure found to be wrong, vslam.js).
 * Returns the final weighted squared error.
 */
export function optimizePoseGraph(nodes, edges, { iterations = 6, cgIters = 400, fixed = 0 } = {}) {
  const n = nodes.length;
  if (n < 2 || edges.length === 0) return 0;
  const N = 3 * n;
  const b = new Float64Array(N);
  const diag = new Float64Array(N);
  const x = new Float64Array(N);
  const r = new Float64Array(N);
  const zv = new Float64Array(N);
  const p = new Float64Array(N);
  const Ap = new Float64Array(N);
  const E = edges.length;
  // Per-edge Jacobians A (3x3) and B (3x3), residual e (3)
  const JA = new Float64Array(E * 9);
  const JB = new Float64Array(E * 9);
  const RES = new Float64Array(E * 3);
  const W = new Float64Array(E * 3);
  let chi2 = 0;

  const linearize = () => {
    b.fill(0);
    diag.fill(0);
    chi2 = 0;
    for (let k = 0; k < E; k++) {
      const ed = edges[k];
      const xi = nodes[ed.i];
      const xj = nodes[ed.j];
      const ci = Math.cos(xi.theta);
      const si = Math.sin(xi.theta);
      const cz = Math.cos(ed.z.theta);
      const sz = Math.sin(ed.z.theta);
      const dx = xj.x - xi.x;
      const dy = xj.y - xi.y;
      // Ri^T (tj - ti)
      const lx = ci * dx + si * dy;
      const ly = -si * dx + ci * dy;
      const ux = lx - ed.z.x;
      const uy = ly - ed.z.y;
      const e0 = cz * ux + sz * uy;
      const e1 = -sz * ux + cz * uy;
      const e2 = wrap(xj.theta - xi.theta - ed.z.theta);
      // M = Rz^T Ri^T
      const m00 = cz * ci - sz * si;   // = cos(θz+θi)
      const m01 = cz * si + sz * ci;   // = sin(θz+θi)
      const m10 = -m01;
      const m11 = m00;
      // d(Ri^T)/dθi (tj - ti) = [-si*dx + ci*dy, -ci*dx - si*dy] = [ly, -lx]
      const dax = cz * ly + sz * (-lx);
      const day = -sz * ly + cz * (-lx);
      const o = k * 9;
      JA[o + 0] = -m00; JA[o + 1] = -m01; JA[o + 2] = dax;
      JA[o + 3] = -m10; JA[o + 4] = -m11; JA[o + 5] = day;
      JA[o + 6] = 0;    JA[o + 7] = 0;    JA[o + 8] = -1;
      JB[o + 0] = m00;  JB[o + 1] = m01;  JB[o + 2] = 0;
      JB[o + 3] = m10;  JB[o + 4] = m11;  JB[o + 5] = 0;
      JB[o + 6] = 0;    JB[o + 7] = 0;    JB[o + 8] = 1;
      RES[k * 3] = e0; RES[k * 3 + 1] = e1; RES[k * 3 + 2] = e2;
      const wxy = ed.off ? 0 : ed.info[0];
      const wt = ed.off ? 0 : ed.info[1];
      W[k * 3] = wxy; W[k * 3 + 1] = wxy; W[k * 3 + 2] = wt;
      chi2 += wxy * (e0 * e0 + e1 * e1) + wt * e2 * e2;
      // b = J^T W e ; diag(H) = sum J^2 W
      for (let col = 0; col < 3; col++) {
        let ga = 0;
        let gb = 0;
        let da = 0;
        let db = 0;
        for (let row = 0; row < 3; row++) {
          const w = W[k * 3 + row];
          const a = JA[o + row * 3 + col];
          const bb = JB[o + row * 3 + col];
          const er = RES[k * 3 + row];
          ga += a * w * er;
          gb += bb * w * er;
          da += a * a * w;
          db += bb * bb * w;
        }
        b[3 * ed.i + col] += ga;
        b[3 * ed.j + col] += gb;
        diag[3 * ed.i + col] += da;
        diag[3 * ed.j + col] += db;
      }
    }
    // Anchor fixed node
    for (let c = 0; c < 3; c++) {
      diag[3 * fixed + c] += 1e9;
    }
  };

  const mulH = (v, outv) => {
    outv.fill(0);
    for (let k = 0; k < E; k++) {
      const ed = edges[k];
      const o = k * 9;
      const vi0 = v[3 * ed.i], vi1 = v[3 * ed.i + 1], vi2 = v[3 * ed.i + 2];
      const vj0 = v[3 * ed.j], vj1 = v[3 * ed.j + 1], vj2 = v[3 * ed.j + 2];
      // t = W (A vi + B vj)
      const t0 = W[k * 3] * (JA[o] * vi0 + JA[o + 1] * vi1 + JA[o + 2] * vi2 + JB[o] * vj0 + JB[o + 1] * vj1 + JB[o + 2] * vj2);
      const t1 = W[k * 3 + 1] * (JA[o + 3] * vi0 + JA[o + 4] * vi1 + JA[o + 5] * vi2 + JB[o + 3] * vj0 + JB[o + 4] * vj1 + JB[o + 5] * vj2);
      const t2 = W[k * 3 + 2] * (JA[o + 6] * vi0 + JA[o + 7] * vi1 + JA[o + 8] * vi2 + JB[o + 6] * vj0 + JB[o + 7] * vj1 + JB[o + 8] * vj2);
      for (let c = 0; c < 3; c++) {
        outv[3 * ed.i + c] += JA[o + c] * t0 + JA[o + 3 + c] * t1 + JA[o + 6 + c] * t2;
        outv[3 * ed.j + c] += JB[o + c] * t0 + JB[o + 3 + c] * t1 + JB[o + 6 + c] * t2;
      }
    }
    for (let c = 0; c < 3; c++) outv[3 * fixed + c] += 1e9 * v[3 * fixed + c];
  };

  for (let it = 0; it < iterations; it++) {
    linearize();
    // Solve H dx = -b with PCG
    x.fill(0);
    for (let i = 0; i < N; i++) r[i] = -b[i];
    let rz = 0;
    for (let i = 0; i < N; i++) {
      zv[i] = r[i] / (diag[i] || 1);
      p[i] = zv[i];
      rz += r[i] * zv[i];
    }
    const r0 = Math.sqrt(rz) || 0;
    if (r0 < 1e-12) break;
    for (let cg = 0; cg < cgIters; cg++) {
      mulH(p, Ap);
      let pAp = 0;
      for (let i = 0; i < N; i++) pAp += p[i] * Ap[i];
      if (Math.abs(pAp) < 1e-20) break;
      const alpha = rz / pAp;
      let rzNew = 0;
      for (let i = 0; i < N; i++) {
        x[i] += alpha * p[i];
        r[i] -= alpha * Ap[i];
        zv[i] = r[i] / (diag[i] || 1);
        rzNew += r[i] * zv[i];
      }
      if (Math.sqrt(Math.abs(rzNew)) < 1e-9 * Math.max(1, r0)) break;
      const beta = rzNew / rz;
      rz = rzNew;
      for (let i = 0; i < N; i++) p[i] = zv[i] + beta * p[i];
    }
    let maxStep = 0;
    for (let k = 0; k < n; k++) {
      nodes[k].x += x[3 * k];
      nodes[k].y += x[3 * k + 1];
      nodes[k].theta = wrap(nodes[k].theta + x[3 * k + 2]);
      maxStep = Math.max(maxStep, Math.abs(x[3 * k]), Math.abs(x[3 * k + 1]), Math.abs(x[3 * k + 2]));
    }
    if (maxStep < 1e-5) break;
  }
  linearize();
  return chi2;
}

/**
 * How far an edge is from holding at the nodes' poses, in its own standard deviations (the larger
 * of position and heading): RTAB-Map's check on an optimised graph (RGBD/OptimizeMaxError).
 */
export function edgeSigmas(nodes, ed) {
  const pred = relativePose(nodes[ed.i], nodes[ed.j]);
  const dxy = Math.hypot(pred.x - ed.z.x, pred.y - ed.z.y), dth = Math.abs(wrap(pred.theta - ed.z.theta));
  return Math.max(dxy * Math.sqrt(ed.info[0]), dth * Math.sqrt(ed.info[1]));
}

/* ------------------------------------------------------------------------------------------ */
/* Turbo colormap                                                                              */
/* ------------------------------------------------------------------------------------------ */

function turboRGB(t) {
  t = Math.max(0, Math.min(1, t));
  const r = 0.13572138 + t * (4.61539260 + t * (-42.66032258 + t * (132.13108234 + t * (-152.94239396 + t * 59.28637943))));
  const g = 0.09140261 + t * (2.19418839 + t * (4.84296658 + t * (-14.18503333 + t * (4.27729857 + t * 2.82956604))));
  const b = 0.10667330 + t * (12.64194608 + t * (-60.58204836 + t * (110.36276771 + t * (-89.90310912 + t * 27.34824973))));
  return [
    Math.round(Math.max(0, Math.min(1, r)) * 255),
    Math.round(Math.max(0, Math.min(1, g)) * 255),
    Math.round(Math.max(0, Math.min(1, b)) * 255),
  ];
}

const LUT_N = 256;
export const HEIGHT_LUT_RGB = new Uint8Array(LUT_N * 3);
export const HEIGHT_LUT_CSS = new Array(LUT_N);
for (let i = 0; i < LUT_N; i++) {
  // Skip the darkest 8% of Turbo so low surfaces stay visible on a dark background
  const [r, g, b] = turboRGB(0.08 + (i / (LUT_N - 1)) * 0.90);
  HEIGHT_LUT_RGB[i * 3] = r;
  HEIGHT_LUT_RGB[i * 3 + 1] = g;
  HEIGHT_LUT_RGB[i * 3 + 2] = b;
  HEIGHT_LUT_CSS[i] = `rgb(${r},${g},${b})`;
}

/** Maps a height to a LUT index given the current colour range. */
export function heightIndex(z, zLo, zHi) {
  const t = (z - zLo) / Math.max(1e-3, zHi - zLo);
  return Math.max(0, Math.min(LUT_N - 1, Math.round(t * (LUT_N - 1))));
}

export function heightColorCss(z, zLo, zHi) {
  return HEIGHT_LUT_CSS[heightIndex(z, zLo, zHi)];
}
