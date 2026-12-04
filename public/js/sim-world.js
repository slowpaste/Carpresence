/**
 * Photorealistic WebGL2 living-room rock-crawler simulator for the Axial SCX30 telepresence truck
 *
 * Features:
 *   - WebGL2 hardware rasterizer with 1024x1024 PCF soft shadow mapping
 *   - Per-pixel Blinn-Phong / PBR-inspired shader with normal mapping,
 *     specular wood-plank reflections, hemisphere GI, and ACES filmic tone mapping
 *   - High-polygon displaced photogrammetry-style rock meshes (~900 tris/rock)
 *     with ridged multifractal strata + 512x512 granite/sandstone/moss textures
 *   - Detailed indoor room architecture: oak hardwood planks, woven area rug,
 *     plastered walls with baseboards, sunlit window, door, sofa, coffee table,
 *     and stacked crawler books
 */

import { SPEC, COMPONENTS, DERIVED, LAYOUT } from './vehicle-spec.js';
import { simCameraCal, forFrame, pixelToNormalised, mountAxes } from './camera-model.js';
import { clamp, PWM_NEUTRAL_US } from './protocol.js';
import { TriangleScene } from './ray-scene.js';
import { advanceMidpoint } from './vehicle-kinematics.js';
import { crawlerTerrain, terrainHeight, prismVertices, PRISM_FACES, TERRAIN_VERSION, traceTerrain } from './sim-terrain.js';
import { roomSolids, groundRoomSolids, roomBoxClearance } from './sim-room.js';
import { TRAILER, TRAILER_BODY, phiRate } from './trailer.js';

export const ARENA_HALF_SIZE = 2.0; // Main 4.0m x 4.0m room
export const ANNEX_NORTH_Y = 4.6;   // Connected North Annex Room extends to y = +4.6m
export const DOORWAY_X_MIN = -1.45; // Open doorway in North partition wall (y = +2.0m)
export const DOORWAY_X_MAX = -0.45;
export const VEHICLE_RADIUS = 0.11;
export const SIM_TRUTH_VERSION = 'native-single-sample-v3-' + TERRAIN_VERSION;
export const WHEELBASE = SPEC.wheelbaseM; // 99 mm (Axial)
export const CAM_HEIGHT = LAYOUT.camera[2]; // the driving camera (vehicle-spec.js)
export const CAM_PITCH_DOWN = -LAYOUT.cameraPitchUpRad; // 45° hood mirror: looking straight ahead [est]
export const CAM_OFFSET_Y = LAYOUT.camera[1];           // driving camera on the centreline
export const TOF8X8_PITCH_DOWN = LAYOUT.tof8x8PitchDownRad;
export const CAM_FOV_H_DEG = SPEC.cameraHfovDeg;
export const TOF400C_MOUNT_Z = 0.040; // 40mm bumper/rock-slider height for the 3x TOF400C VL53L1X
export const TOF8X8_MOUNT_Z = LAYOUT.tof8x8Z; // on the hood in front of the NX1
export const D500_MOUNT_Z = LAYOUT.d500ScanZ; // D500 scan plane, lidar on the cab roof

/**
 * Sprung chassis of a ~1/24 crawler carrying a phone (high centre of mass). Four independent
 * spring-damper corners, ~5 Hz body modes, ζ ≈ 0.35 (crawlers are soft and underdamped),
 * ±12 mm bump travel with stiff bump stops, and wheels that lift off when unloaded.
 */
export const CHASSIS = {
  massKg: DERIVED.totalKg,
  cgHeightM: 0.06,        // CG above the suspension roll/pitch centres
  imuAboveCgM: 0.05,      // phone IMU sits above the CG
  pitchInertia: 0.0014,   // kg·m²
  rollInertia: 0.0008,
  springNPerM: 110,       // per corner
  damperNsPerM: 2.6,      // per corner
  bumpTravelM: 0.012,
  bumpStopNPerM: 3000,
  halfWheelbaseM: WHEELBASE / 2,
  halfTrackM: DERIVED.halfTrackM,
  substepS: 0.001,
};

function seededRandom(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

function gaussianNoise(rng) {
  const u1 = Math.max(1e-7, rng());
  const u2 = rng();
  return Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
}

// Fast deterministic 3D value noise for procedural photogrammetry displacement & textures
function hash3(x, y, z) {
  let h = (x * 374761393 + y * 668265263 + z * 2147483647) | 0;
  h = (h ^ (h >> 13)) * 1274126177;
  return ((h ^ (h >> 16)) >>> 0) / 4294967296;
}

function smoothstep(t) {
  return t * t * (3 - 2 * t);
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

function noise3D(x, y, z) {
  const ix = Math.floor(x);
  const iy = Math.floor(y);
  const iz = Math.floor(z);
  const fx = smoothstep(x - ix);
  const fy = smoothstep(y - iy);
  const fz = smoothstep(z - iz);

  const n000 = hash3(ix, iy, iz);
  const n100 = hash3(ix + 1, iy, iz);
  const n010 = hash3(ix, iy + 1, iz);
  const n110 = hash3(ix + 1, iy + 1, iz);
  const n001 = hash3(ix, iy, iz + 1);
  const n101 = hash3(ix + 1, iy, iz + 1);
  const n011 = hash3(ix, iy + 1, iz + 1);
  const n111 = hash3(ix + 1, iy + 1, iz + 1);

  const nx00 = lerp(n000, n100, fx);
  const nx10 = lerp(n010, n110, fx);
  const nx01 = lerp(n001, n101, fx);
  const nx11 = lerp(n011, n111, fx);
  const nxy0 = lerp(nx00, nx10, fy);
  const nxy1 = lerp(nx01, nx11, fy);
  return lerp(nxy0, nxy1, fz);
}

function fbm3(x, y, z, octaves = 4) {
  let val = 0;
  let amp = 0.5;
  let freq = 1.0;
  for (let i = 0; i < octaves; i++) {
    val += amp * noise3D(x * freq, y * freq, z * freq);
    freq *= 2.03;
    amp *= 0.5;
  }
  return val;
}

// --- Matrix Math (Column-Major Float32Array(16) for WebGL) ---
function mat4Identity() {
  const m = new Float32Array(16);
  m[0] = 1; m[5] = 1; m[10] = 1; m[15] = 1;
  return m;
}

function mat4Multiply(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      out[c * 4 + r] =
        a[0 * 4 + r] * b[c * 4 + 0] +
        a[1 * 4 + r] * b[c * 4 + 1] +
        a[2 * 4 + r] * b[c * 4 + 2] +
        a[3 * 4 + r] * b[c * 4 + 3];
    }
  }
  return out;
}

function mat4Perspective(fovYRad, aspect, near, far) {
  const f = 1.0 / Math.tan(fovYRad * 0.5);
  const nf = 1.0 / (near - far);
  const out = new Float32Array(16);
  out[0] = f / aspect;
  out[5] = f;
  out[10] = (far + near) * nf;
  out[11] = -1;
  out[14] = 2 * far * near * nf;
  return out;
}

function mat4Ortho(left, right, bottom, top, near, far) {
  const lr = 1 / (left - right);
  const bt = 1 / (bottom - top);
  const nf = 1 / (near - far);
  const out = new Float32Array(16);
  out[0] = -2 * lr;
  out[5] = -2 * bt;
  out[10] = 2 * nf;
  out[12] = (left + right) * lr;
  out[13] = (top + bottom) * bt;
  out[14] = (far + near) * nf;
  out[15] = 1;
  return out;
}

function mat4LookAt(eye, center, up) {
  let zx = eye[0] - center[0];
  let zy = eye[1] - center[1];
  let zz = eye[2] - center[2];
  let len = Math.hypot(zx, zy, zz) || 1;
  zx /= len; zy /= len; zz /= len;

  let xx = up[1] * zz - up[2] * zy;
  let xy = up[2] * zx - up[0] * zz;
  let xz = up[0] * zy - up[1] * zx;
  len = Math.hypot(xx, xy, xz) || 1;
  xx /= len; xy /= len; xz /= len;

  const yx = zy * xz - zz * xy;
  const yy = zz * xx - zx * xz;
  const yz = zx * xy - zy * xx;

  const out = new Float32Array(16);
  out[0] = xx; out[1] = yx; out[2] = zx; out[3] = 0;
  out[4] = xy; out[5] = yy; out[6] = zy; out[7] = 0;
  out[8] = xz; out[9] = yz; out[10] = zz; out[11] = 0;
  out[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
  out[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
  out[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
  out[15] = 1;
  return out;
}

function mat4FromTRS(tx, ty, tz, yaw, pitch, roll, sx = 1, sy = 1, sz = 1) {
  // Z-up ENU world: yaw around Z, pitch around local Y, roll around local X
  const cz = Math.cos(yaw), sz_ = Math.sin(yaw);
  const cy = Math.cos(pitch), sy_ = Math.sin(pitch);
  const cx = Math.cos(roll), sx_ = Math.sin(roll);

  const r00 = cz * cy;
  const r10 = sz_ * cy;
  const r20 = -sy_;

  const r01 = cz * sy_ * sx_ - sz_ * cx;
  const r11 = sz_ * sy_ * sx_ + cz * cx;
  const r21 = cy * sx_;

  const r02 = cz * sy_ * cx + sz_ * sx_;
  const r12 = sz_ * sy_ * cx - cz * sx_;
  const r22 = cy * cx;

  const out = new Float32Array(16);
  out[0] = r00 * sx; out[1] = r10 * sx; out[2] = r20 * sx; out[3] = 0;
  out[4] = r01 * sy; out[5] = r11 * sy; out[6] = r21 * sy; out[7] = 0;
  out[8] = r02 * sz; out[9] = r12 * sz; out[10] = r22 * sz; out[11] = 0;
  out[12] = tx;      out[13] = ty;      out[14] = tz;      out[15] = 1;
  return out;
}

/** Model matrix from world-frame column vectors [x(3), y(3), z(3)] and a translation. */
function mat4FromRT(R, tx, ty, tz) {
  const out = new Float32Array(16);
  out[0] = R[0]; out[1] = R[1]; out[2] = R[2];
  out[4] = R[3]; out[5] = R[4]; out[6] = R[5];
  out[8] = R[6]; out[9] = R[7]; out[10] = R[8];
  out[12] = tx; out[13] = ty; out[14] = tz; out[15] = 1;
  return out;
}

// --- Geometry Builders (Interleaved: pos(3), normal(3), uv(2), color(3) = 11 floats/vertex) ---
class MeshBuilder {
  constructor() {
    this.verts = [];
    this.indices = [];
  }

  addVertex(x, y, z, nx, ny, nz, u, v, r = 1, g = 1, b = 1) {
    const idx = this.verts.length / 11;
    this.verts.push(x, y, z, nx, ny, nz, u, v, r, g, b);
    return idx;
  }

  addQuad(p0, p1, p2, p3, uvScaleU = 1, uvScaleV = 1, color = [1, 1, 1]) {
    const ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
    const vx = p3[0] - p0[0], vy = p3[1] - p0[1], vz = p3[2] - p0[2];
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx /= len; ny /= len; nz /= len;

    const [r, g, b] = color;
    const i0 = this.addVertex(p0[0], p0[1], p0[2], nx, ny, nz, 0, 0, r, g, b);
    const i1 = this.addVertex(p1[0], p1[1], p1[2], nx, ny, nz, uvScaleU, 0, r, g, b);
    const i2 = this.addVertex(p2[0], p2[1], p2[2], nx, ny, nz, uvScaleU, uvScaleV, r, g, b);
    const i3 = this.addVertex(p3[0], p3[1], p3[2], nx, ny, nz, 0, uvScaleV, r, g, b);
    this.indices.push(i0, i1, i2, i0, i2, i3);
  }

  /** Cylinder along local Y (a wheel: axle = Y), faceted tread with alternating lugs so spin shows. */
  addCylinderY(radius, halfWidth, segs, color, lugColor = null) {
    const P = (a, y) => [radius * Math.cos(a), y, radius * Math.sin(a)];
    for (let i = 0; i < segs; i++) {
      const a1 = (i / segs) * 2 * Math.PI;
      const a2 = ((i + 1) / segs) * 2 * Math.PI;
      const col = lugColor && i % 2 ? lugColor : color;
      this.addQuad(P(a2, -halfWidth), P(a1, -halfWidth), P(a1, halfWidth), P(a2, halfWidth), 1, 1, col); // tread (outward)
      this.addQuad([0, halfWidth, 0], P(a2, halfWidth), P(a1, halfWidth), P(a1, halfWidth), 1, 1, color);   // +Y face
      this.addQuad([0, -halfWidth, 0], P(a1, -halfWidth), P(a2, -halfWidth), P(a2, -halfWidth), 1, 1, color); // −Y face
    }
  }

  /** Box centred at c with full size s, pitched by `tilt` about +y (positive: top leans toward −x). */
  addBoxTiltY(c, s, tilt, color) {
    const ct = Math.cos(tilt), st = Math.sin(tilt);
    const P = (dx, dy, dz) => [c[0] + dx * ct - dz * st, c[1] + dy, c[2] + dx * st + dz * ct];
    const [hx, hy, hz] = [s[0] / 2, s[1] / 2, s[2] / 2];
    this.addQuad(P(-hx, -hy, hz), P(hx, -hy, hz), P(hx, hy, hz), P(-hx, hy, hz), 1, 1, color);
    this.addQuad(P(-hx, hy, -hz), P(hx, hy, -hz), P(hx, -hy, -hz), P(-hx, -hy, -hz), 1, 1, color);
    this.addQuad(P(hx, -hy, -hz), P(hx, hy, -hz), P(hx, hy, hz), P(hx, -hy, hz), 1, 1, color);
    this.addQuad(P(-hx, hy, -hz), P(-hx, -hy, -hz), P(-hx, -hy, hz), P(-hx, hy, hz), 1, 1, color);
    this.addQuad(P(-hx, -hy, -hz), P(hx, -hy, -hz), P(hx, -hy, hz), P(-hx, -hy, hz), 1, 1, color);
    this.addQuad(P(hx, hy, -hz), P(-hx, hy, -hz), P(-hx, hy, hz), P(hx, hy, hz), 1, 1, color);
  }

  addBox(x0, x1, y0, y1, z0, z1, color = [1, 1, 1], uvTile = 1) {
    // Top (+Z)
    this.addQuad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], uvTile, uvTile, color);
    // Bottom (-Z)
    this.addQuad([x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0], uvTile, uvTile, color);
    // Front (+X)
    this.addQuad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], uvTile, uvTile, color);
    // Back (-X)
    this.addQuad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], uvTile, uvTile, color);
    // Right (-Y)
    this.addQuad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], uvTile, uvTile, color);
    // Left (+Y)
    this.addQuad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], uvTile, uvTile, color);
  }

  /**
   * Builds a high-detail photogrammetry-style sculpted rock boulder mesh (~860 triangles)
   * with sedimentary ledges, fractal crevices, and vertex ambient occlusion.
   */
  addPhotogrammetryRock(cx, cy, radius, height, seed, baseTint = [1, 1, 1]) {
    const rings = 14;
    const sectors = 28;
    const grid = [];

    const sxOff = (seed * 13.37) % 100;
    const syOff = (seed * 29.71) % 100;

    for (let r = 0; r <= rings; r++) {
      const v = r / rings; // 0 (bottom skirt) .. 1 (summit center)
      const elevAngle = v * Math.PI * 0.5;
      const ringRadiusNorm = Math.cos(elevAngle);
      const baseZ = Math.sin(elevAngle) * height;
      const row = [];

      for (let s = 0; s <= sectors; s++) {
        const u = s / sectors;
        const az = u * Math.PI * 2;
        const dirX = Math.cos(az) * ringRadiusNorm;
        const dirY = Math.sin(az) * ringRadiusNorm;

        // Multi-scale ridged noise + terrace stratification for realistic rock scan geometry
        const n1 = fbm3(dirX * 2.2 + sxOff, dirY * 2.2 + syOff, v * 2.5, 4);
        const ridge = 1.0 - Math.abs(2.0 * n1 - 1.0);
        const strata = Math.sin(v * 16.0 + n1 * 4.0) * 0.04;
        const radialScale = 0.74 + 0.36 * n1 + 0.14 * ridge + strata;

        const px = cx + dirX * radius * radialScale;
        const py = cy + dirY * radius * radialScale;
        const pz = v === 0 ? 0 : Math.max(0.0, baseZ * (0.82 + 0.28 * ridge) + strata * height * 0.5);

        // Ambient occlusion darkening near base & deep crevices
        const ao = clamp(0.48 + 0.52 * (v * 0.55 + ridge * 0.45), 0.38, 1.08);
        row.push({
          pos: [px, py, pz],
          uv: [u * 2.5, v * 2.0],
          color: [baseTint[0] * ao, baseTint[1] * ao, baseTint[2] * ao],
          norm: [0, 0, 1],
        });
      }
      grid.push(row);
    }

    // Compute smooth + faceted vertex normals from finite differences
    for (let r = 0; r <= rings; r++) {
      for (let s = 0; s <= sectors; s++) {
        const pL = grid[r][(s - 1 + sectors) % sectors].pos;
        const pR = grid[r][(s + 1) % sectors].pos;
        const pD = grid[Math.max(0, r - 1)][s].pos;
        const pU = grid[Math.min(rings, r + 1)][s].pos;

        const tx = pR[0] - pL[0], ty = pR[1] - pL[1], tz = pR[2] - pL[2];
        const bx = pU[0] - pD[0], by = pU[1] - pD[1], bz = pU[2] - pD[2];
        let nx = ty * bz - tz * by;
        let ny = tz * bx - tx * bz;
        let nz = tx * by - ty * bx;
        const len = Math.hypot(nx, ny, nz) || 1;
        grid[r][s].norm = [nx / len, ny / len, nz / len];
      }
    }

    const idxGrid = [];
    for (let r = 0; r <= rings; r++) {
      const rowIdx = [];
      for (let s = 0; s <= sectors; s++) {
        const g = grid[r][s];
        rowIdx.push(
          this.addVertex(
            g.pos[0], g.pos[1], g.pos[2],
            g.norm[0], g.norm[1], g.norm[2],
            g.uv[0], g.uv[1],
            g.color[0], g.color[1], g.color[2]
          )
        );
      }
      idxGrid.push(rowIdx);
    }

    for (let r = 0; r < rings; r++) {
      for (let s = 0; s < sectors; s++) {
        const i00 = idxGrid[r][s];
        const i10 = idxGrid[r][s + 1];
        const i11 = idxGrid[r + 1][s + 1];
        const i01 = idxGrid[r + 1][s];
        this.indices.push(i00, i10, i11, i00, i11, i01);
      }
    }
  }
}

// --- Procedural High-Resolution PBR Texture Generators ---
function generateHardwoodAndRugTexture(size = 512) {
  const data = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const u = x / size;
      const v = y / size;
      // 8 planks across texture, staggered joints
      const plankIdx = Math.floor(v * 8);
      const plankLocalV = (v * 8) - plankIdx;
      const jointShift = (plankIdx * 0.37) % 1.0;
      const plankU = (u + jointShift) % 1.0;

      // Seam darkening between oak planks
      const seamV = plankLocalV < 0.035 || plankLocalV > 0.965;
      const seamU = plankU < 0.012 || plankU > 0.988;

      // Wood grain fiber noise
      const grain = fbm3(u * 6.0 + plankIdx * 3.1, v * 48.0, plankIdx * 1.7, 4);
      const ring = Math.sin((u * 14.0 + grain * 3.5) * Math.PI);
      const plankTone = 0.86 + 0.14 * hash3(plankIdx, 11, 3);

      let r = (148 + grain * 38 + ring * 11) * plankTone;
      let g = (104 + grain * 28 + ring * 8) * plankTone;
      let b = (68 + grain * 18 + ring * 5) * plankTone;

      if (seamV || seamU) {
        r *= 0.35;
        g *= 0.35;
        b *= 0.35;
      }

      const idx = (y * size + x) * 4;
      data[idx] = clamp(Math.round(r), 0, 255);
      data[idx + 1] = clamp(Math.round(g), 0, 255);
      data[idx + 2] = clamp(Math.round(b), 0, 255);
      data[idx + 3] = 255;
    }
  }
  return { data, size };
}

function generatePhotogrammetryRockTexture(size = 512) {
  const data = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const u = x / size;
      const v = y / size;
      const n1 = fbm3(u * 14, v * 14, 4.2, 5);
      const n2 = fbm3(u * 36, v * 36, 9.1, 3);
      const crack = Math.pow(Math.abs(n1 - 0.5) * 2.0, 0.35);
      const speck = (hash3(x, y, 42) - 0.5) * 22;

      // Subtle lichen / mineral variation
      const mossMask = clamp((n1 - 0.64) * 4.5, 0, 1);

      let r = (128 * crack + 35 * n2 + speck) * (1 - mossMask * 0.25) + mossMask * 88;
      let g = (118 * crack + 32 * n2 + speck) * (1 - mossMask * 0.15) + mossMask * 108;
      let b = (106 * crack + 28 * n2 + speck) * (1 - mossMask * 0.35) + mossMask * 68;

      const idx = (y * size + x) * 4;
      data[idx] = clamp(Math.round(r), 0, 255);
      data[idx + 1] = clamp(Math.round(g), 0, 255);
      data[idx + 2] = clamp(Math.round(b), 0, 255);
      data[idx + 3] = 255;
    }
  }
  return { data, size };
}

function generateWovenRugTexture(size = 512) {
  const data = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const u = x / size;
      const v = y / size;
      const weave = ((x % 3 === 0) ^ (y % 3 === 0)) ? 8 : -6;
      const borderDist = Math.min(u, 1 - u, v, 1 - v);

      // Geometric medallion & border pattern (great natural fiducials for KLT VSLAM!)
      const dx = u - 0.5;
      const dy = v - 0.5;
      const diamond = Math.abs(dx) + Math.abs(dy);
      const gridPattern = ((Math.floor(u * 16) + Math.floor(v * 16)) % 2 === 0);

      let r = 56, g = 74, b = 94; // Deep slate-indigo weave
      if (borderDist < 0.045 || (borderDist > 0.065 && borderDist < 0.085)) {
        r = 178; g = 148; b = 108; // Warm cream-gold border
      } else if (Math.abs(diamond - 0.28) < 0.022 || Math.abs(diamond - 0.14) < 0.018) {
        r = 164; g = 76; b = 62;   // Terracotta geometric diamond
      } else if (gridPattern) {
        r += 14; g += 16; b += 18;
      }

      const idx = (y * size + x) * 4;
      data[idx] = clamp(r + weave, 0, 255);
      data[idx + 1] = clamp(g + weave, 0, 255);
      data[idx + 2] = clamp(b + weave, 0, 255);
      data[idx + 3] = 255;
    }
  }
  return { data, size };
}

function generateWallAndDecorTexture(size = 256) {
  const data = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const u = x / size;
      const v = y / size;
      const stucco = (hash3(x, y, 7) - 0.5) * 10 + fbm3(u * 18, v * 18, 2.0, 3) * 14;
      let r = 212 + stucco;
      let g = 208 + stucco;
      let b = 198 + stucco;

      // Baseboard trim at bottom 12% of wall
      if (v < 0.12) {
        r = 235; g = 232; b = 225;
        if (Math.abs(v - 0.115) < 0.008) {
          r = 160; g = 155; b = 148;
        }
      }
      const idx = (y * size + x) * 4;
      data[idx] = clamp(Math.round(r), 0, 255);
      data[idx + 1] = clamp(Math.round(g), 0, 255);
      data[idx + 2] = clamp(Math.round(b), 0, 255);
      data[idx + 3] = 255;
    }
  }
  return { data, size };
}

// --- WebGL2 Shaders ---
const SHADOW_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
uniform mat4 uLightMVP;
void main() {
  gl_Position = uLightMVP * vec4(aPos, 1.0);
}
`;

const SHADOW_FS = `#version 300 es
precision highp float;
void main() {}
`;

const MAIN_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUV;
layout(location = 3) in vec3 aColor;

uniform mat4 uModel;
uniform mat4 uVP;
uniform mat4 uLightVP;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUV;
out vec3 vColor;
out vec4 vLightSpacePos;

void main() {
  vec4 worldPos = uModel * vec4(aPos, 1.0);
  vWorldPos = worldPos.xyz;
  vNormal = normalize(mat3(uModel) * aNormal);
  vUV = aUV;
  vColor = aColor;
  vLightSpacePos = uLightVP * worldPos;
  gl_Position = uVP * worldPos;
}
`;

const MAIN_FS = `#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;
in vec3 vColor;
in vec4 vLightSpacePos;

uniform sampler2D uAlbedoMap;
uniform sampler2D uShadowMap;
uniform int uUseTexture;
uniform float uRoughness;
uniform vec3 uCameraPos;
uniform vec3 uLightDir;
uniform vec3 uSkyColor;
uniform vec3 uGroundBounce;

out vec4 fragColor;

float computeShadow(vec4 lightSpacePos, vec3 N, vec3 L) {
  vec3 proj = lightSpacePos.xyz / lightSpacePos.w;
  proj = proj * 0.5 + 0.5;
  if (proj.z > 0.999 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
    return 1.0;
  }
  float bias = max(0.0035 * (1.0 - dot(N, L)), 0.0012);
  float shadow = 0.0;
  vec2 texelSize = vec2(1.0 / 1024.0);
  for (int x = -1; x <= 1; x++) {
    for (int y = -1; y <= 1; y++) {
      float pcfDepth = texture(uShadowMap, proj.xy + vec2(x, y) * texelSize).r;
      shadow += (proj.z - bias > pcfDepth) ? 0.32 : 1.0;
    }
  }
  return shadow / 9.0;
}

vec3 acesToneMap(vec3 x) {
  const float a = 2.51;
  const float b = 0.03;
  const float c = 2.43;
  const float d = 0.59;
  const float e = 0.14;
  return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
  vec3 baseAlbedo = vColor;
  if (uUseTexture == 1) {
    vec3 texCol = texture(uAlbedoMap, vUV).rgb;
    // sRGB to linear approx
    baseAlbedo *= pow(texCol, vec3(2.1));
  } else {
    baseAlbedo = pow(baseAlbedo, vec3(2.1));
  }

  // Derive micro-surface normal detail from UV derivatives of texture luminance
  vec3 N = normalize(vNormal);
  if (uUseTexture == 1) {
    float lum = dot(texture(uAlbedoMap, vUV).rgb, vec3(0.333));
    float dlu = dFdx(lum);
    float dlv = dFdy(lum);
    N = normalize(N + vec3(-dlu * 1.6, -dlv * 1.6, 0.0));
  }

  vec3 L = normalize(uLightDir);
  vec3 V = normalize(uCameraPos - vWorldPos);
  vec3 H = normalize(L + V);

  float NdotL = max(dot(N, L), 0.0);
  float shadow = computeShadow(vLightSpacePos, N, L);

  // Hemisphere sky/ground ambient + warm indoor window fill light
  float hemi = N.z * 0.5 + 0.5;
  vec3 ambient = mix(uGroundBounce, uSkyColor, hemi) * 0.52;

  // Secondary warm indoor lamp fill from opposite corner
  vec3 L2 = normalize(vec3(-0.6, -0.5, 0.7));
  float fillDiff = max(dot(N, L2), 0.0) * 0.24;

  // Blinn-Phong / GGX-like specular reflection
  float shininess = mix(96.0, 10.0, uRoughness);
  float specStrength = mix(0.45, 0.04, uRoughness);
  float spec = pow(max(dot(N, H), 0.0), shininess) * specStrength * shadow;

  vec3 sunColor = vec3(1.38, 1.28, 1.14);
  vec3 radiance = baseAlbedo * (ambient + sunColor * NdotL * shadow + vec3(0.95, 0.85, 0.72) * fillDiff) + vec3(spec);

  // Subtle atmospheric room depth cue
  float dist = length(uCameraPos - vWorldPos);
  float fog = clamp(exp(-dist * 0.065), 0.0, 1.0);
  radiance = mix(vec3(0.08, 0.10, 0.14), radiance, fog);

  vec3 mapped = pow(acesToneMap(radiance), vec3(1.0 / 2.2));
  fragColor = vec4(mapped, 1.0);
}
`;

export class SyntheticSCX30World {
  static seededRandomFor(seed) { return seededRandom(seed); }

  constructor({ terrain = true } = {}) {
    this.rng = seededRandom(42069);
    this.time = 0;
    // Driving camera: 'ideal' = the vehicle-spec.js estimates as a plain pinhole (what the benches'
    // ground truth assumes); 'real' = the truck's calibration (CAMERA_CAL: mount angles, focal
    // length, off-centre lens and distortion). simCameraCal(world.cameraModel) describes either.
    this.cameraModel = 'ideal';

    // Ground-truth obstacles (impassable photogrammetry rock boulders + low rocks)
    this.obstacles = [
      { id: 'rock-1', x: -0.42, y: -0.22, radius: 0.22, height: 0.085, color: [0.95, 0.92, 0.88], seed: 101 }, // Low 8.5cm rock (below 14.2cm D500 turret!)
      { id: 'rock-2', x: 0.45, y: 0.18, radius: 0.25, height: 0.28, color: [0.88, 0.86, 0.84], seed: 202 },
      { id: 'rock-3', x: -0.15, y: 0.88, radius: 0.24, height: 0.25, color: [0.96, 0.90, 0.82], seed: 303 },
      { id: 'rock-4', x: 1.05, y: -0.58, radius: 0.23, height: 0.11, color: [0.84, 0.84, 0.86], seed: 404 }, // Mid 11cm rock
      { id: 'rock-5', x: -1.08, y: 0.55, radius: 0.22, height: 0.22, color: [0.92, 0.87, 0.80], seed: 505 },
      { id: 'rock-6', x: 1.12, y: 0.92, radius: 0.24, height: 0.30, color: [0.90, 0.88, 0.84], seed: 606 },
      { id: 'rock-7', x: 0.18, y: -1.12, radius: 0.21, height: 0.075, color: [0.94, 0.89, 0.82], seed: 707 }, // Low 7.5cm rock
      { id: 'rock-8', x: -1.35, y: -0.12, radius: 0.19, height: 0.20, color: [0.86, 0.83, 0.79], seed: 808 },
      // Connected North Annex Room boulders (beyond y = +2.0m doorway)
      { id: 'rock-9', x: -0.25, y: 3.15, radius: 0.23, height: 0.26, color: [0.92, 0.88, 0.82], seed: 909 },
      { id: 'rock-10', x: 0.88, y: 3.55, radius: 0.25, height: 0.28, color: [0.87, 0.85, 0.81], seed: 1010 },
    ];

    this.terrainBumps = [
      { x: -0.65, y: -0.68, radius: 0.28, height: 0.025 },
      { x: 0.12, y: 0.42, radius: 0.30, height: 0.028 },
      { x: 0.72, y: -0.15, radius: 0.26, height: 0.024 },
      { x: -0.55, y: 1.18, radius: 0.30, height: 0.026 },
    ];

    this.terrainFixtures = terrain ? crawlerTerrain() : [];
    if (terrain) this.terrainBumps = [];

    this.dims = { arenaHalf: ARENA_HALF_SIZE, annexNorthY: ANNEX_NORTH_Y, doorXMin: DOORWAY_X_MIN, doorXMax: DOORWAY_X_MAX };
    this.roomSolids = roomSolids(this.dims);
    this.groundRoomSolids = groundRoomSolids(this.roomSolids);
    this.physics = null;
    this._initWebGL2();
    this.reset();
  }

  /**
   * Loads MuJoCo and puts a rigid-body truck into the world (see sim-physics.js). Until this
   * resolves, or if it fails, the built-in kinematic + sprung-body model drives the truck.
   */
  async initPhysics() {
    try {
      const { VehiclePhysics } = await import('./sim-physics.js');
      this.physics = await VehiclePhysics.create(this, { trailer: Boolean(this.trailerOn) });
      this._physicsReset();
      return true;
    } catch (e) {
      this.physicsError = String(e?.stack || e);
      console.warn('MuJoCo physics unavailable, using the kinematic chassis:', e);
      this.physics = null;
      return false;
    }
  }

  /**
   * Body orientation as world-frame column vectors [fwd(3), left(3), up(3)]: MuJoCo's own
   * rotation when the rigid-body truck runs, else built from yaw/pitch/roll. Every sensor, the
   * onboard camera and the drawn body use this, so they tilt together at any angle.
   */
  _bodyFrame() {
    const v = this.vehicle;
    if (this.physics && !this.simpleChassis && v.R) return v.R;
    const m = mat4FromTRS(0, 0, 0, v.theta, -v.pitch, v.roll);
    return [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];
  }

  _toWorldDir(R, f, l, u) {
    return [R[0] * f + R[3] * l + R[6] * u, R[1] * f + R[4] * l + R[7] * u, R[2] * f + R[5] * l + R[8] * u];
  }

  _toWorldPt(R, f, l, u) {
    const d = this._toWorldDir(R, f, l, u);
    const v = this.vehicle;
    return [v.x + d[0], v.y + d[1], v.z + d[2]];
  }

  /**
   * Hitch or unhitch the trailer (trailer.js TRAILER_BODY). With MuJoCo the truck model is rebuilt
   * with it, put down where the truck is, trailer straight behind; else it follows kinematically.
   */
  async setTrailer(on) {
    on = Boolean(on);
    if (on === Boolean(this.trailerOn)) return;
    this.trailerOn = on;
    this._trailerPhi = 0;
    this.trailer = null;
    if (this.physics) {
      const { VehiclePhysics } = await import('./sim-physics.js');
      try { this.physics = await VehiclePhysics.create(this, { trailer: on }); this._physicsReset(); }
      catch (e) { console.warn('trailer physics', e); }
    }
    if (!this.physics) this._kinematicTrailer(0);
  }

  /** Kinematic trailer (no MuJoCo): its angle integrated from the truck's speed and turn. */
  _kinematicTrailer(dt) {
    if (!this.trailerOn) { this.trailer = null; return; }
    const v = this.vehicle;
    let phi = this._trailerPhi || 0;
    if (Math.abs(v.v) > 1e-4 && dt > 0) {
      const n = Math.max(1, Math.ceil(Math.abs(v.v * dt) / 0.005));
      for (let i = 0; i < n; i++) phi += phiRate(phi, v.omega / v.v) * (v.v * dt / n);
      phi = clamp(phi, -1.45, 1.45);
    }
    this._trailerPhi = phi;
    const c = Math.cos(v.theta), s = Math.sin(v.theta), th = v.theta - phi, tc = Math.cos(th), ts = Math.sin(th);
    const x = v.x + TRAILER.hitchX * c, y = v.y + TRAILER.hitchX * s, z = (v.z || 0) + TRAILER_BODY.hitchZ;
    const W = TRAILER_BODY.wheel;
    this.trailer = {
      x, y, z, phi, R: [tc, ts, 0, -ts, tc, 0, 0, 0, 1],
      wheels: [W.y, -W.y].map((wy) => ({ x: x + W.x * tc - wy * ts, y: y + W.x * ts + wy * tc, z: z + W.z, R: [tc, ts, 0, -ts, tc, 0, 0, 0, 1] })),
    };
  }

  /** A sensor ray against the trailer (bed, power bank, pole): {distance, kind:'trailer'} or null. */
  _traceTrailer(o, d, minT, maxT) {
    const T = this.trailer;
    if (!T) return null;
    const R = T.R, px = o[0] - T.x, py = o[1] - T.y, pz = o[2] - T.z;
    const lo = [px * R[0] + py * R[1] + pz * R[2], px * R[3] + py * R[4] + pz * R[5], px * R[6] + py * R[7] + pz * R[8]];
    const ld = [d[0] * R[0] + d[1] * R[1] + d[2] * R[2], d[0] * R[3] + d[1] * R[4] + d[2] * R[5], d[0] * R[6] + d[1] * R[7] + d[2] * R[8]];
    let best = maxT;
    const box = (q) => {
      const lo3 = [q.x0, -q.hw, q.z0], hi3 = [q.x1, q.hw, q.z1];
      let t0 = -Infinity, t1 = Infinity;
      for (let k = 0; k < 3; k++) {
        if (Math.abs(ld[k]) < 1e-9) { if (lo[k] < lo3[k] || lo[k] > hi3[k]) return; continue; }
        let a = (lo3[k] - lo[k]) / ld[k], b = (hi3[k] - lo[k]) / ld[k];
        if (a > b) [a, b] = [b, a];
        t0 = Math.max(t0, a); t1 = Math.min(t1, b);
      }
      if (t0 <= t1 && t0 >= minT && t0 < best) best = t0;
    };
    const B = TRAILER_BODY;
    box(B.bed); box(B.battery);
    const P = B.pole, ox = lo[0] - P.x, oy = lo[1] - P.y, a2 = ld[0] ** 2 + ld[1] ** 2;
    if (a2 > 1e-9) {
      const b = 2 * (ox * ld[0] + oy * ld[1]), c = ox * ox + oy * oy - P.r * P.r, disc = b * b - 4 * a2 * c;
      if (disc >= 0) {
        const t = (-b - Math.sqrt(disc)) / (2 * a2), z = lo[2] + t * ld[2];
        if (t >= minT && t < best && z >= 0 && z <= P.z1) best = t;
      }
    }
    return best < maxT ? { distance: best, kind: 'trailer' } : null;
  }

  _physicsReset() {
    const v = this.vehicle;
    this.physics.reset(v.x, v.y, v.theta, this.getGroundElevation(v.x, v.y));
    const st = this.physics.state();
    this._applyPhysicsState(st);
    this._physLast = { x: v.x, y: v.y, theta: v.theta };
  }

  _applyPhysicsState(st) {
    const v = this.vehicle;
    v.x = st.x; v.y = st.y; v.z = st.z; v.theta = st.theta;
    v.pitch = st.pitch; v.roll = st.roll; v.v = st.v; v.omega = st.omega;
    v.pitchRate = st.pitchRate; v.rollRate = st.rollRate;
    v.wheels = st.wheels;
    v.R = st.R;
    v.wheelSpin = st.wheels[2].spin;
    v.collision = Boolean(st.contact?.wall || st.contact?.rock);
    v.bellyContact = Boolean(st.contact?.belly);
    v.wheelsDown = st.contact?.wheelsDown ?? 4;
    v.trailerHit = Boolean(st.contact?.trailerHit);
    this.trailer = st.trailer || null;
  }

  _initWebGL2() {
    this.glCanvas = document.createElement('canvas');
    this.glCanvas.width = 640;
    this.glCanvas.height = 400;
    const gl = this.glCanvas.getContext('webgl2', { antialias: true, preserveDrawingBuffer: true });
    this.gl = gl;
    if (!gl) return;

    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);

    this.shadowProg = this._createProgram(gl, SHADOW_VS, SHADOW_FS);
    this.mainProg = this._createProgram(gl, MAIN_VS, MAIN_FS);

    // Shadow Map FBO (1024x1024 depth texture)
    this.shadowSize = 1024;
    this.shadowTex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.DEPTH_COMPONENT24, this.shadowSize, this.shadowSize, 0, gl.DEPTH_COMPONENT, gl.UNSIGNED_INT, null);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

    this.shadowFbo = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.shadowFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, this.shadowTex, 0);
    gl.drawBuffers([gl.NONE]);
    gl.readBuffer(gl.NONE);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);

    // Procedural PBR Textures
    this.texWood = this._uploadTexture(gl, generateHardwoodAndRugTexture(512));
    this.texRug = this._uploadTexture(gl, generateWovenRugTexture(512));
    this.texRock = this._uploadTexture(gl, generatePhotogrammetryRockTexture(512));
    this.texWall = this._uploadTexture(gl, generateWallAndDecorTexture(256));

    // Build Static Scene Batches
    this._buildSceneBatches(gl);
  }

  _createProgram(gl, vsSrc, fsSrc) {
    const compile = (type, src) => {
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
        console.error('Shader error:', gl.getShaderInfoLog(s));
      }
      return s;
    };
    const p = gl.createProgram();
    gl.attachShader(p, compile(gl.VERTEX_SHADER, vsSrc));
    gl.attachShader(p, compile(gl.FRAGMENT_SHADER, fsSrc));
    gl.linkProgram(p);
    return p;
  }

  _uploadTexture(gl, { data, size }) {
    const tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, size, size, 0, gl.RGBA, gl.UNSIGNED_BYTE, data);
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.REPEAT);
    return tex;
  }

  _uploadMeshBatch(gl, builder, { texture = null, roughness = 0.6, castShadow = true, cull = true } = {}) {
    const vertices=new Float32Array(builder.verts),indices=new Uint32Array(builder.indices);
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);

    const vbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);

    const stride = 11 * 4;
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 3 * 4);
    gl.enableVertexAttribArray(2);
    gl.vertexAttribPointer(2, 2, gl.FLOAT, false, stride, 6 * 4);
    gl.enableVertexAttribArray(3);
    gl.vertexAttribPointer(3, 3, gl.FLOAT, false, stride, 8 * 4);

    const ibo = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);

    gl.bindVertexArray(null);
    return {
      vao,
      count: builder.indices.length,
      mesh: {vertices,indices},
      texture,
      roughness,
      castShadow,
      cull,
      model: mat4Identity(),
    };
  }

  _buildSceneBatches(gl) {
    const S = ARENA_HALF_SIZE;

    // 1. Hardwood Floor Batch (covers Main Room [-2..+2] AND North Annex Room [+2..+4.6m]!)
    const floorB = new MeshBuilder();
    const divX = 40;
    const divY = 66;
    const yMin = -S;
    const yMax = ANNEX_NORTH_Y;
    for (let ix = 0; ix < divX; ix++) {
      for (let iy = 0; iy < divY; iy++) {
        const x0 = -S + (ix / divX) * (2 * S);
        const x1 = -S + ((ix + 1) / divX) * (2 * S);
        const y0 = yMin + (iy / divY) * (yMax - yMin);
        const y1 = yMin + ((iy + 1) / divY) * (yMax - yMin);

        const z00 = this.getBaseElevation(x0, y0);
        const z10 = this.getBaseElevation(x1, y0);
        const z11 = this.getBaseElevation(x1, y1);
        const z01 = this.getBaseElevation(x0, y1);

        const u0 = (x0 + S) * 1.4, u1 = (x1 + S) * 1.4;
        const v0 = (y0 + S) * 1.4, v1 = (y1 + S) * 1.4;

        const i0 = floorB.addVertex(x0, y0, z00, 0, 0, 1, u0, v0, 1, 1, 1);
        const i1 = floorB.addVertex(x1, y0, z10, 0, 0, 1, u1, v0, 1, 1, 1);
        const i2 = floorB.addVertex(x1, y1, z11, 0, 0, 1, u1, v1, 1, 1, 1);
        const i3 = floorB.addVertex(x0, y1, z01, 0, 0, 1, u0, v1, 1, 1, 1);
        floorB.indices.push(i0, i1, i2, i0, i2, i3);
      }
    }
    this.batchFloor = this._uploadMeshBatch(gl, floorB, {
      texture: this.texWood,
      roughness: 0.32, // Polished oak floor sheen
      castShadow: false,
    });

    // Physical rug and timber prisms: exact same faces as range and contact meshes.
    const rugB = new MeshBuilder(), terrainB = new MeshBuilder();
    for (const p of this.terrainFixtures) {
      const v = prismVertices(p), mesh = p.rug ? rugB : terrainB;
      for (const face of PRISM_FACES) mesh.addQuad(...face.map(i=>v[i]),
        (p.x1-p.x0)*2, (p.y1-p.y0)*2);
    }
    this.batchRug = this._uploadMeshBatch(gl, rugB, {texture:this.texRug,roughness:.88,castShadow:false});
    this.batchTerrain = this._uploadMeshBatch(gl, terrainB, {texture:this.texWood,roughness:.55,castShadow:false});

    if (!this.terrainFixtures.length) {
    // 2. Woven Living-Room Area Rug (center of room, great visual texture for KLT)
    const rugB = new MeshBuilder();
    const rDiv = 24;
    const rx0 = -1.15, rx1 = 1.15, ry0 = -0.95, ry1 = 0.95;
    for (let ix = 0; ix < rDiv; ix++) {
      for (let iy = 0; iy < rDiv; iy++) {
        const u0 = ix / rDiv, u1 = (ix + 1) / rDiv;
        const v0 = iy / rDiv, v1 = (iy + 1) / rDiv;
        const x0 = lerp(rx0, rx1, u0), x1 = lerp(rx0, rx1, u1);
        const y0 = lerp(ry0, ry1, v0), y1 = lerp(ry0, ry1, v1);
        const zOff = 0.004;
        const i0 = rugB.addVertex(x0, y0, this.getGroundElevation(x0, y0) + zOff, 0, 0, 1, u0, v0, 1, 1, 1);
        const i1 = rugB.addVertex(x1, y0, this.getGroundElevation(x1, y0) + zOff, 0, 0, 1, u1, v0, 1, 1, 1);
        const i2 = rugB.addVertex(x1, y1, this.getGroundElevation(x1, y1) + zOff, 0, 0, 1, u1, v1, 1, 1, 1);
        const i3 = rugB.addVertex(x0, y1, this.getGroundElevation(x0, y1) + zOff, 0, 0, 1, u0, v1, 1, 1, 1);
        rugB.indices.push(i0, i1, i2, i0, i2, i3);
      }
    }
    this.batchRug = this._uploadMeshBatch(gl, rugB, {
      texture: this.texRug,
      roughness: 0.88,
      castShadow: false,
    });

    }

    // 3. Room Walls, Open North Doorway into Annex Room, Baseboards, Window, Door & Furniture
    const roomB = new MeshBuilder();
    const wallH = 1.35;
    const NY = ANNEX_NORTH_Y;
    // Partition Wall at y = +2.0m with an Open Doorway at x in [DOORWAY_X_MIN, DOORWAY_X_MAX]
    roomB.addBox(-S, DOORWAY_X_MIN, S - 0.04, S + 0.04, 0, wallH, [0.94, 0.93, 0.89]);
    roomB.addBox(DOORWAY_X_MAX, S, S - 0.04, S + 0.04, 0, wallH, [0.94, 0.93, 0.89]);
    // Doorway header lintel & wooden doorframe jambs
    roomB.addBox(DOORWAY_X_MIN, DOORWAY_X_MAX, S - 0.045, S + 0.045, 0.92, wallH, [0.94, 0.93, 0.89]);
    roomB.addBox(DOORWAY_X_MIN - 0.03, DOORWAY_X_MIN + 0.02, S - 0.055, S + 0.055, 0, 0.94, [0.58, 0.39, 0.24]);
    roomB.addBox(DOORWAY_X_MAX - 0.02, DOORWAY_X_MAX + 0.03, S - 0.055, S + 0.055, 0, 0.94, [0.58, 0.39, 0.24]);

    // Far North Wall of Annex Room (+Y = ANNEX_NORTH_Y)
    roomB.addQuad([-S, NY, 0], [S, NY, 0], [S, NY, wallH], [-S, NY, wallH], 4, 1, [0.95, 0.94, 0.90]);
    // South Wall (-Y = -2.0)
    roomB.addQuad([S, -S, 0], [-S, -S, 0], [-S, -S, wallH], [S, -S, wallH], 4, 1, [0.90, 0.89, 0.86]);
    // East Wall (+X = +2.0, extending to ANNEX_NORTH_Y)
    roomB.addQuad([S, NY, 0], [S, -S, 0], [S, -S, wallH], [S, NY, wallH], 6, 1, [0.92, 0.91, 0.88]);
    // West Wall (-X = -2.0, extending to ANNEX_NORTH_Y)
    roomB.addQuad([-S, -S, 0], [-S, NY, 0], [-S, NY, wallH], [-S, -S, wallH], 6, 1, [0.88, 0.87, 0.84]);

    // The same cuboids also build the physics world and collision-scoring proxy.
    for (const b of this.roomSolids) roomB.addBox(b.x0, b.x1, b.y0, b.y1, b.z0, b.z1, b.colour);

    this.batchRoom = this._uploadMeshBatch(gl, roomB, {
      texture: this.texWall,
      roughness: 0.75,
      castShadow: true,
      cull: false,
    });

    // 4. High-Detail Photogrammetry Rock Boulders Batch (~6,800 triangles total)
    const rocksB = new MeshBuilder();
    for (const obs of this.obstacles) {
      rocksB.addPhotogrammetryRock(obs.x, obs.y, obs.radius, obs.height, obs.seed, obs.color);
    }
    this.batchRocks = this._uploadMeshBatch(gl, rocksB, {
      texture: this.texRock,
      roughness: 0.82,
      castShadow: true,
    });

    // 5. Axial SCX30 Chassis + Mounted Bluefox NX1 + Tires Batches (for Chase View)
    const carBodyB = new MeshBuilder();
    // Drawn from the same parts list as the physics model (vehicle-spec.js)
    const carColors = {
      'frame, links, skid, gearbox': [0.18, 0.22, 0.28],
      'body hood': [0.62, 0.18, 0.12],
      'body cabin': [0.62, 0.18, 0.12],
      'GOUPRC 1621 motor + alu trans': [0.75, 0.78, 0.82],
      'GP-M32 30A ESC': [0.10, 0.10, 0.12],
      '2S LiPo': [0.85, 0.65, 0.15],
      'XIAO ESP32-C6 + wiring': [0.08, 0.58, 0.52],
      'VL53L7CX 8x8 breakout': [0.55, 0.15, 0.55],
      'phone cradle (printed)': [0.25, 0.25, 0.28],
      'lidar standoff (printed)': [0.25, 0.25, 0.28],
      'Bluefox NX1': [0.12, 0.16, 0.24],
      'LDROBOT D500': [0.09, 0.11, 0.15],
    };
    for (const p of COMPONENTS) {
      const col = carColors[p.name];
      if (!col) continue;
      let [cx, cy, cz] = p.c;
      let [sx, sy, sz] = p.s;
      if (p.tiltRad) carBodyB.addBoxTiltY([cx, cy, cz], [sx, sy, sz], p.tiltRad, col);
      else carBodyB.addBox(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, cz - sz / 2, cz + sz / 2, col);
    }
    // Phone screen (top face), main camera lens (underneath, over the hood), hood mirror, D500 head
    const pc = LAYOUT.phoneCentre;
    carBodyB.addBox(pc[0] - 0.048, pc[0] + 0.048, -0.022, 0.022, pc[2] + 0.0062, pc[2] + 0.0072, [0.05, 0.07, 0.10]); // screen
    const [lx, ly, lz] = LAYOUT.lens;
    carBodyB.addBox(lx - 0.003, lx + 0.003, ly - 0.003, ly + 0.003, lz - 0.0015, lz, [0.22, 0.74, 0.98]); // main camera lens
    carBodyB.addBoxTiltY(LAYOUT.mirror, [0.016, 0.014, 0.001], -Math.PI / 4, [0.75, 0.82, 0.88]); // 45° mirror
    const dl = COMPONENTS.find((p) => p.name === 'LDROBOT D500');
    carBodyB.addBox(dl.c[0] - 0.019, dl.c[0] + 0.019, -0.019, 0.019, D500_MOUNT_Z - 0.006, D500_MOUNT_Z + 0.006, [0.16, 0.65, 0.92]);
    this.batchCarBody = this._uploadMeshBatch(gl, carBodyB, {
      texture: null,
      roughness: 0.35,
      castShadow: true,
    });

    // The trailer (trailer.js TRAILER_BODY), in its own frame at the hitch pin
    {
      const B = TRAILER_BODY, tb = new MeshBuilder();
      const bx = (q, col) => tb.addBox(q.x0, q.x1, -q.hw, q.hw, q.z0, q.z1, col);
      bx(B.bed, [0.55, 0.57, 0.6]);
      bx(B.battery, [0.12, 0.13, 0.16]);
      tb.addBox(B.battery.x0 + 0.004, B.battery.x1 - 0.004, -0.012, 0.012, B.battery.z1, B.battery.z1 + 0.0008, [0.3, 0.75, 0.95]); // the power bank's display
      tb.addBox(-0.03, TRAILER_BODY.bed.x1 + 0.03, -0.004, 0.004, -0.004, 0, [0.4, 0.42, 0.45]);   // drawbar to the hitch
      const P = B.pole;
      tb.addBox(P.x - P.r, P.x + P.r, P.y - P.r, P.y + P.r, 0, P.z1, [0.98, 0.8, 0.2]);
      this.batchTrailer = this._uploadMeshBatch(gl, tb, { texture: null, roughness: 0.5, castShadow: true });
      const twb = new MeshBuilder();
      twb.addCylinderY(B.wheel.r, B.wheel.hw, 16, [0.1, 0.11, 0.13], [0.18, 0.19, 0.22]);
      this.batchTrailerWheel = this._uploadMeshBatch(gl, twb, { texture: null, roughness: 0.85, castShadow: true });
    }

    const wheelB = new MeshBuilder();
    wheelB.addCylinderY(DERIVED.wheelRadiusM, SPEC.tyreWidthM / 2, 24, [0.10, 0.12, 0.15], [0.17, 0.19, 0.22]); // tyre, lugs
    wheelB.addCylinderY(DERIVED.wheelRadiusM * 0.6, SPEC.tyreWidthM / 2 + 0.0008, 12, [0.65, 0.68, 0.72], [0.45, 0.48, 0.52]);  // rim hub
    this.batchWheel = this._uploadMeshBatch(gl, wheelB, {
      texture: null,
      roughness: 0.85,
      castShadow: true,
    });
  }

  reset() {
    this.time = 0;
    this.vehicle = {
      x: -1.18,
      y: -1.05,
      z: 0,
      theta: 0.58,
      v: 0,
      omega: 0,
      steerAngle: 0,
      pitch: 0,
      roll: 0,
      wheelSpin: 0,
      collision: false,
    };

    // Sprung-body state: heave z (m, 0 = static ride height over flat floor), pitch p (nose up +),
    // roll r (left side up +), and their rates
    this.chassis = { z: 0, vz: 0, az: 0, p: 0, wp: 0, ap: 0, r: 0, wr: 0, ar: 0, ground: null, wheelsDown: 4 };

    this.vehicle.cmdV = 0;
    if (this.physics) this._physicsReset();

    this._trailAccum = 0;
    this.gyroBiasZ = 0.0025;
    this.gyroBiasX = 0.002;
    this.gyroBiasY = -0.0015;
    this.accelBiasX = 0.02;

    this.lastImu = {
      t: 0,
      gyro: { x: 0, y: 0, z: 0 },
      accel: { x: 0, y: 0, z: 9.81 },
    };
  }

  getGroundElevation(x, y) {
    return Math.max(this.getBaseElevation(x,y), terrainHeight(this.terrainFixtures,x,y));
  }

  getBaseElevation(x, y) {
    let z = 0;
    for (const b of this.terrainBumps) {
      const dx = x - b.x;
      const dy = y - b.y;
      const r2 = dx * dx + dy * dy;
      const sig2 = b.radius * b.radius * 0.35;
      z += b.height * Math.exp(-r2 / sig2);
    }
    return z;
  }

  /**
   * A person walking a loop of waypoints (for follow mode): two legs (5.5 cm radius cylinders)
   * that swing while walking. Only the D500 sees them; they don't collide.
   */
  addWalker(path, { speed = 0.35, legR = 0.055 } = {}) {
    const w = { path, speed, legR, seg: 0, x: path[0][0], y: path[0][1], heading: 0, phase: 0, legs: [], paused: false };
    (this.walkers || (this.walkers = [])).push(w);
    this._placeLegs(w, 0);
    return w;
  }

  _placeLegs(w, moved) {
    w.phase += moved / 0.35 * Math.PI; // one stride per 0.7 m
    const c = Math.cos(w.heading), s = Math.sin(w.heading), sw = 0.13 * Math.sin(w.phase) * Math.min(1, w.speed / 0.2);
    w.legs = [[-1, 1], [1, -1]].map(([side, swing]) => ({
      x: w.x + c * sw * swing - s * 0.09 * side,
      y: w.y + s * sw * swing + c * 0.09 * side,
    }));
  }

  _updateWalkers(dt) {
    for (const w of this.walkers || []) {
      if (w.paused) { this._placeLegs(w, 0); continue; }
      let left = w.speed * dt, moved = 0;
      while (left > 1e-6) {
        const [tx, ty] = w.path[(w.seg + 1) % w.path.length];
        const dx = tx - w.x, dy = ty - w.y, d = Math.hypot(dx, dy);
        if (d < 1e-6) { w.seg = (w.seg + 1) % w.path.length; if (w.path.length < 2) break; continue; }
        w.heading = Math.atan2(dy, dx);
        const stepM = Math.min(left, d);
        w.x += (dx / d) * stepM; w.y += (dy / d) * stepM;
        left -= stepM; moved += stepM;
        if (stepM >= d - 1e-9) w.seg = (w.seg + 1) % w.path.length;
      }
      this._placeLegs(w, moved);
    }
  }

  step(escPwmUs, servoPwmUs, dt, opts = {}) {
    const out = this._stepTruck(escPwmUs, servoPwmUs, dt, opts);
    if (this.trailerOn && (!this.physics || this.simpleChassis)) this._kinematicTrailer(clamp(dt, 0.001, 0.08));
    return out;
  }

  _stepTruck(escPwmUs, servoPwmUs, dt, { crawlMode = true } = {}) {
    const dtClamped = clamp(dt, 0.001, 0.08);
    this.time += dtClamped;
    this._updateWalkers(dtClamped);

    const vPrev = this.vehicle.v;
    const pitchPrev = this.vehicle.pitch;
    const rollPrev = this.vehicle.roll;

    const throtNorm = clamp((escPwmUs - PWM_NEUTRAL_US) / 500, -1, 1);
    const steerNorm = clamp((servoPwmUs - PWM_NEUTRAL_US) / 350, -1, 1);

    // One ESC, one motor: speed ∝ duty (5000KV on 2S through 131.58:1 → ~0.52 m/s no-load).
    // Crawl mode only limits the pulse range (protocol CRAWL_MAX_DELTA_US).
    let targetSpeed = Math.abs(throtNorm) < 0.03 ? 0 : throtNorm * DERIVED.noLoadSpeedMs;
    // Optional real-ESC response (tests of the learned speed curve): a dead band off neutral and
    // a non-linear duty curve, e.g. { deadbandUs: 35, expo: 1.3, gain: 0.92 }
    const em = this.escModel;
    if (em) {
      const a = Math.abs(escPwmUs - PWM_NEUTRAL_US);
      const db = em.deadbandUs || 0;
      const duty = a <= db ? 0 : (em.gain ?? 1) * Math.pow(Math.min(1, (a - db) / (500 - db)), em.expo ?? 1);
      targetSpeed = Math.sign(escPwmUs - PWM_NEUTRAL_US) * duty * DERIVED.noLoadSpeedMs;
    }

    const accelTau = Math.abs(targetSpeed) < 0.01 ? 0.10 : 0.18;
    const alphaV = 1 - Math.exp(-dtClamped / accelTau);
    if (!this.physics || this.simpleChassis) this.vehicle.v += (targetSpeed - this.vehicle.v) * alphaV;

    const targetSteerRad = steerNorm * 0.56;
    const alphaS = 1 - Math.exp(-dtClamped / 0.08);
    this.vehicle.steerAngle += (targetSteerRad - this.vehicle.steerAngle) * alphaS;

    if (this.physics && !this.simpleChassis) return this._stepPhysics(dtClamped, targetSpeed, accelTau, throtNorm);

    const omega = -(this.vehicle.v / WHEELBASE) * Math.tan(this.vehicle.steerAngle);
    this.vehicle.omega = omega;

    let [nextX,nextY,nextTheta]=advanceMidpoint(this.vehicle.x,this.vehicle.y,this.vehicle.theta,
      this.vehicle.v*dtClamped,omega*dtClamped);

    while (nextTheta > Math.PI) nextTheta -= Math.PI * 2;
    while (nextTheta < -Math.PI) nextTheta += Math.PI * 2;

    let collided = false;
    const wallLimit = ARENA_HALF_SIZE - VEHICLE_RADIUS - 0.04;
    const northLimit = ANNEX_NORTH_Y - VEHICLE_RADIUS - 0.04;
    if (nextX < -wallLimit) { nextX = -wallLimit; collided = true; }
    if (nextX > wallLimit)  { nextX = wallLimit;  collided = true; }
    if (nextY < -wallLimit) { nextY = -wallLimit; collided = true; }
    if (nextY > northLimit) { nextY = northLimit; collided = true; }

    // Partition wall at y = +2.0m (open doorway at x in [DOORWAY_X_MIN, DOORWAY_X_MAX])
    const inDoorway =
      nextX > DOORWAY_X_MIN + VEHICLE_RADIUS &&
      nextX < DOORWAY_X_MAX - VEHICLE_RADIUS;
    const partHalfThick = 0.05 + VEHICLE_RADIUS;
    if (!inDoorway && Math.abs(nextY - ARENA_HALF_SIZE) < partHalfThick) {
      collided = true;
      if (this.vehicle.y <= ARENA_HALF_SIZE) {
        nextY = ARENA_HALF_SIZE - partHalfThick;
      } else {
        nextY = ARENA_HALF_SIZE + partHalfThick;
      }
    }

    for (const obs of this.obstacles) {
      const dx = nextX - obs.x;
      const dy = nextY - obs.y;
      const dist = Math.hypot(dx, dy);
      const minDist = obs.radius + VEHICLE_RADIUS;
      if (dist < minDist) {
        collided = true;
        const nx = dist > 1e-5 ? dx / dist : 1;
        const ny = dist > 1e-5 ? dy / dist : 0;
        nextX = obs.x + nx * minDist;
        nextY = obs.y + ny * minDist;
      }
    }

    for (const b of this.groundRoomSolids) {
      if (roomBoxClearance(b, nextX, nextY, VEHICLE_RADIUS) >= 0) continue;
      collided = true;
      const qx = clamp(nextX, b.x0, b.x1), qy = clamp(nextY, b.y0, b.y1);
      const dx = nextX - qx, dy = nextY - qy, distance = Math.hypot(dx, dy);
      if (distance > 1e-9) {
        nextX = qx + dx / distance * VEHICLE_RADIUS;
        nextY = qy + dy / distance * VEHICLE_RADIUS;
      } else {
        const sides = [
          [nextX - b.x0, b.x0 - VEHICLE_RADIUS, nextY],
          [b.x1 - nextX, b.x1 + VEHICLE_RADIUS, nextY],
          [nextY - b.y0, nextX, b.y0 - VEHICLE_RADIUS],
          [b.y1 - nextY, nextX, b.y1 + VEHICLE_RADIUS],
        ].sort((a, b) => a[0] - b[0]);
        nextX = sides[0][1]; nextY = sides[0][2];
      }
    }

    if (collided) {
      this.vehicle.v *= 0.2;
    }

    this.vehicle.x = nextX;
    this.vehicle.y = nextY;
    this.vehicle.theta = nextTheta;
    this.vehicle.collision = collided;
    this.vehicle.wheelSpin += (this.vehicle.v / 0.025) * dtClamped;

    const accelLong = (this.vehicle.v - vPrev) / dtClamped;
    const accelLat = this.vehicle.v * omega;
    if (this.simpleChassis) {
      // Legacy kinematic tilt (bench `chassis=simple`), kept for A/B comparison
      const cosT = Math.cos(nextTheta);
      const sinT = Math.sin(nextTheta);
      const zFront = this.getGroundElevation(nextX + cosT * 0.06, nextY + sinT * 0.06);
      const zRear = this.getGroundElevation(nextX - cosT * 0.06, nextY - sinT * 0.06);
      const zLeft = this.getGroundElevation(nextX - sinT * 0.045, nextY + cosT * 0.045);
      const zRight = this.getGroundElevation(nextX + sinT * 0.045, nextY - cosT * 0.045);
      this.vehicle.z = this.getGroundElevation(nextX, nextY);
      const targetPitch = Math.atan2(zFront - zRear, 0.12) - (this.vehicle.v - vPrev) * 0.04;
      const targetRoll = Math.atan2(zLeft - zRight, 0.09);
      this.vehicle.pitch += (targetPitch - this.vehicle.pitch) * 0.35;
      this.vehicle.roll += (targetRoll - this.vehicle.roll) * 0.35;
      this.vehicle.pitchRate = (this.vehicle.pitch - pitchPrev) / dtClamped;
      this.vehicle.rollRate = (this.vehicle.roll - rollPrev) / dtClamped;
      this._heaveAccel = 0;
      this._pitchAccel = 0;
      this._rollAccel = 0;
    } else {
      this._stepChassis(dtClamped, nextX, nextY, nextTheta, accelLong, accelLat);
    }

    this._trailAccum += Math.abs(this.vehicle.v) * dtClamped;
    if (this._trailAccum > 0.04) {
      this._trailAccum = 0;
    }

    // IMU = specific force at the phone, in the body frame: chassis acceleration (driving,
    // cornering, heave) minus gravity, plus the lever-arm term of pitch/roll angular acceleration
    // (the phone sits above the CG, so pitching forward pushes it forward too).
    const pitch = this.vehicle.pitch;
    const roll = this.vehicle.roll;
    const gUp = 9.81 + (this._heaveAccel || 0);
    const hImu = CHASSIS.imuAboveCgM;
    const axTrue = accelLong * Math.cos(pitch) + gUp * Math.sin(pitch) - hImu * (this._pitchAccel || 0);
    const ayTrue = accelLat * Math.cos(roll) + gUp * Math.sin(roll) - hImu * (this._rollAccel || 0);
    const azTrue = gUp * Math.cos(pitch) * Math.cos(roll);

    this.gyroBiasZ = clamp(this.gyroBiasZ + gaussianNoise(this.rng) * 0.0002, -0.015, 0.015);
    if (this.noTiltGyroBias) { this.gyroBiasX = 0; this.gyroBiasY = 0; }
    this.gyroBiasX = clamp(this.gyroBiasX + (this.noTiltGyroBias ? 0 : gaussianNoise(this.rng) * 0.0001), -0.01, 0.01);
    this.gyroBiasY = clamp(this.gyroBiasY + (this.noTiltGyroBias ? 0 : gaussianNoise(this.rng) * 0.0001), -0.01, 0.01);
    this.accelBiasX = clamp(this.accelBiasX + gaussianNoise(this.rng) * 0.001, -0.08, 0.08);

    const gyroX = this.vehicle.rollRate + this.gyroBiasX + gaussianNoise(this.rng) * 0.012;
    const gyroY = -this.vehicle.pitchRate + this.gyroBiasY + gaussianNoise(this.rng) * 0.012; // right-hand about +y (left)
    const gyroZ = omega + this.gyroBiasZ + gaussianNoise(this.rng) * 0.015;

    // Simulate Bluefox NX1 3-axis Magnetometer / Geomagnetic Compass heading
    // Includes realistic indoor magnetic disturbance (~1.3° RMS) + subtle GOUPRC motor current interference
    const motorMagDisturbance = Math.abs(throtNorm) * 0.018 * Math.sin(this.time * 14.0);
    let compassHeadingRad = nextTheta + motorMagDisturbance + gaussianNoise(this.rng) * 0.022;
    while (compassHeadingRad > Math.PI) compassHeadingRad -= Math.PI * 2;
    while (compassHeadingRad < -Math.PI) compassHeadingRad += Math.PI * 2;

    this.lastImu = {
      t: this.time,
      gyro: { x: gyroX, y: gyroY, z: gyroZ },
      accel: {
        x: axTrue + this.accelBiasX + gaussianNoise(this.rng) * 0.06,
        y: ayTrue + gaussianNoise(this.rng) * 0.06,
        z: azTrue + gaussianNoise(this.rng) * 0.08,
      },
      compassHeadingRad,
      compassAccuracyDeg: 4.5 + Math.abs(throtNorm) * 3.5,
    };

    return {
      vehicle: { ...this.vehicle },
      imu: this.lastImu,
    };
  }

  /**
   * Integrates the sprung body over one frame in 1 ms substeps. The ground under each wheel is
   * interpolated across the frame, so mounds are driven over smoothly at any frame rate.
   * Inertial loads: accelerating squats (nose up), braking dives, cornering rolls outward.
   */
  /** One frame of the MuJoCo truck: ESC ramp → wheel-speed servos, servo → steering hinges. */
  _stepPhysics(dt, targetSpeed, accelTau, throtNorm) {
    const v = this.vehicle;
    // Something outside moved the truck (bench placement, UI reset): teleport the rigid body
    const L = this._physLast;
    if (!L || Math.abs(v.x - L.x) > 1e-9 || Math.abs(v.y - L.y) > 1e-9 || Math.abs(v.theta - L.theta) > 1e-9) {
      this._physicsReset();
    }
    v.cmdV += (targetSpeed - v.cmdV) * (1 - Math.exp(-dt / accelTau));
    const st = this.physics.step(v.cmdV, v.steerAngle, dt);
    this._applyPhysicsState(st);
    this._physLast = { x: v.x, y: v.y, theta: v.theta };

    this._trailAccum += Math.abs(v.v) * dt;
    if (this._trailAccum > 0.04) {
      this._trailAccum = 0;
    }

    this.gyroBiasZ = clamp(this.gyroBiasZ + gaussianNoise(this.rng) * 0.0002, -0.015, 0.015);
    if (this.noTiltGyroBias) { this.gyroBiasX = 0; this.gyroBiasY = 0; }
    this.gyroBiasX = clamp(this.gyroBiasX + (this.noTiltGyroBias ? 0 : gaussianNoise(this.rng) * 0.0001), -0.01, 0.01);
    this.gyroBiasY = clamp(this.gyroBiasY + (this.noTiltGyroBias ? 0 : gaussianNoise(this.rng) * 0.0001), -0.01, 0.01);
    this.accelBiasX = clamp(this.accelBiasX + gaussianNoise(this.rng) * 0.001, -0.08, 0.08);
    const motorMagDisturbance = Math.abs(throtNorm) * 0.018 * Math.sin(this.time * 14.0);
    let compassHeadingRad = v.theta + motorMagDisturbance + gaussianNoise(this.rng) * 0.022;
    while (compassHeadingRad > Math.PI) compassHeadingRad -= Math.PI * 2;
    while (compassHeadingRad < -Math.PI) compassHeadingRad += Math.PI * 2;
    this.lastImu = {
      t: this.time,
      gyro: {
        x: st.gyro.x + this.gyroBiasX + gaussianNoise(this.rng) * 0.012,
        y: st.gyro.y + this.gyroBiasY + gaussianNoise(this.rng) * 0.012,
        z: st.gyro.z + this.gyroBiasZ + gaussianNoise(this.rng) * 0.015,
      },
      accel: {
        x: st.accel.x + this.accelBiasX + gaussianNoise(this.rng) * 0.06,
        y: st.accel.y + gaussianNoise(this.rng) * 0.06,
        z: st.accel.z + gaussianNoise(this.rng) * 0.08,
      },
      compassHeadingRad,
      compassAccuracyDeg: 4.5 + Math.abs(throtNorm) * 3.5,
    };
    return { vehicle: { ...v }, imu: this.lastImu };
  }

  _stepChassis(dt, x, y, theta, accelLong, accelLat) {
    const C = CHASSIS;
    const ch = this.chassis;
    const ct = Math.cos(theta);
    const st = Math.sin(theta);
    const corners = [
      [C.halfWheelbaseM, C.halfTrackM], [C.halfWheelbaseM, -C.halfTrackM],
      [-C.halfWheelbaseM, C.halfTrackM], [-C.halfWheelbaseM, -C.halfTrackM],
    ];
    const gEnd = corners.map(([lx, ly]) => this.getGroundElevation(x + lx * ct - ly * st, y + lx * st + ly * ct));
    const gStart = ch.ground || gEnd;
    const m = C.massKg;
    const k = C.springNPerM;
    const c = C.damperNsPerM;
    const L0 = (m * 9.81) / (4 * k); // static sag
    const nSub = Math.max(1, Math.ceil(dt / C.substepS));
    const h = dt / nSub;
    const pitchMoment = m * accelLong * C.cgHeightM;
    const rollMoment = m * accelLat * C.cgHeightM;
    let az = 0, ap = 0, ar = 0, down = 0;
    for (let sIdx = 0; sIdx < nSub; sIdx++) {
      const f = (sIdx + 1) / nSub;
      let Fz = -m * 9.81;
      let Mp = pitchMoment;
      let Mr = rollMoment;
      down = 0;
      for (let i = 0; i < 4; i++) {
        const [lx, ly] = corners[i];
        const g = gStart[i] + (gEnd[i] - gStart[i]) * f;
        const gRate = (gEnd[i] - gStart[i]) / dt;
        const zc = ch.z + lx * Math.sin(ch.p) + ly * Math.sin(ch.r);
        const vc = ch.vz + lx * Math.cos(ch.p) * ch.wp + ly * Math.cos(ch.r) * ch.wr;
        const comp = g - zc;               // compression relative to static ride height
        let F = k * (comp + L0) + c * (gRate - vc);
        if (comp > C.bumpTravelM) F += C.bumpStopNPerM * (comp - C.bumpTravelM);
        if (comp + L0 <= 0) F = 0;         // wheel hanging in the air
        F = Math.max(0, F);                // springs push, never pull
        if (F > 0) down++;
        Fz += F;
        Mp += F * lx;
        Mr += F * ly;
      }
      az = Fz / m;
      ap = Mp / C.pitchInertia;
      ar = Mr / C.rollInertia;
      // semi-implicit Euler
      ch.vz += az * h; ch.z += ch.vz * h;
      ch.wp += ap * h; ch.p += ch.wp * h;
      ch.wr += ar * h; ch.r += ch.wr * h;
    }
    ch.ground = gEnd;
    ch.wheelsDown = down;
    this.vehicle.z = ch.z;
    this.vehicle.pitch = ch.p;
    this.vehicle.roll = ch.r;
    this.vehicle.pitchRate = ch.wp;
    this.vehicle.rollRate = ch.wr;
    this._heaveAccel = az;
    this._pitchAccel = ap;
    this._rollAccel = ar;
  }

  _getCarBatches() {
    const out = this._getTruckBatches();
    const T = this.trailer;
    if (T && this.batchTrailer) {
      out.push({ ...this.batchTrailer, model: mat4FromRT(T.R, T.x, T.y, T.z) });
      for (const w of T.wheels) out.push({ ...this.batchTrailerWheel, model: mat4FromRT(w.R, w.x, w.y, w.z) });
    }
    return out;
  }

  _getTruckBatches() {
    const v = this.vehicle;
    const rigid = Boolean(v.wheels?.[0]?.R && this.physics && !this.simpleChassis);
    this.batchCarBody.model = rigid ? mat4FromRT(v.R, v.x, v.y, v.z) : mat4FromTRS(v.x, v.y, v.z, v.theta, -v.pitch, v.roll);
    if (rigid) {
      // Rigid-body wheels: MuJoCo's full tyre pose (spin, steer, suspension travel, body tilt)
      return [this.batchCarBody, ...[0, 1, 2, 3].map((i) => {
        const w = v.wheels[i];
        return { ...this.batchWheel, model: mat4FromRT(w.R, w.x, w.y, w.z) };
      })];
    }

    const cosT = Math.cos(v.theta);
    const sinT = Math.sin(v.theta);
    const wheelSpecs = [
      { lx: DERIVED.halfWheelbaseM, ly: DERIVED.halfTrackM, yaw: v.theta - v.steerAngle },
      { lx: DERIVED.halfWheelbaseM, ly: -DERIVED.halfTrackM, yaw: v.theta - v.steerAngle },
      { lx: -DERIVED.halfWheelbaseM, ly: DERIVED.halfTrackM, yaw: v.theta },
      { lx: -DERIVED.halfWheelbaseM, ly: -DERIVED.halfTrackM, yaw: v.theta },
    ];

    const wheelInstances = wheelSpecs.map((w) => {
      let wx = v.x + w.lx * cosT - w.ly * sinT;
      let wy = v.y + w.lx * sinT + w.ly * cosT;
      let wz = v.z + DERIVED.wheelRadiusM;
      if (v.wheels && this.physics && !this.simpleChassis) {
        // Rigid-body wheels: drawn where MuJoCo has them (suspension articulation over rocks)
        const pw = v.wheels[(w.lx > 0 ? 0 : 2) + (w.ly > 0 ? 0 : 1)];
        wx = pw.x; wy = pw.y; wz = pw.z;
      }
      return {
        ...this.batchWheel,
        model: mat4FromTRS(wx, wy, wz, w.yaw, v.wheelSpin, 0),
      };
    });

    return [this.batchCarBody, ...wheelInstances];
  }

  _renderWebGLScene(eye, target, up, fovHDeg, aspect, { drawCar = false, groundTruth = false, referenceFloorOnly = false, truthWidth = 640, truthHeight = 400 } = {}) {
    const gl = this.gl;
    if (!gl) return;

    // Convert horizontal FOV to vertical FOV
    const fovHRad = (fovHDeg * Math.PI) / 180;
    const fovYRad = 2 * Math.atan(Math.tan(fovHRad * 0.5) / aspect);

    const proj = mat4Perspective(fovYRad, aspect, 0.04, 14.0);
    const view = mat4LookAt(eye, target, up);
    const vp = mat4Multiply(proj, view);

    // Sun/Window directional light matrix for shadow map
    const lightDir = [0.38, 0.62, 0.78];
    const lightView = mat4LookAt([1.5, 2.4, 3.1], [0, 0, 0], [0, 0, 1]);
    const lightProj = mat4Ortho(-2.6, 2.6, -2.6, 2.6, 0.5, 7.5);
    const lightVP = mat4Multiply(lightProj, lightView);

    // Assemble active batches
    const batches = [this.batchFloor, this.batchRug, this.batchTerrain, this.batchRoom, this.batchRocks];

    // Evaluation-only render: semantic floor label + camera-space depth, with the exact
    // meshes and depth test of the camera image. Never supplied to a mapping algorithm.
    if (groundTruth) {
      // Encoded semantic/depth bytes must never pass through MSAA resolve or
      // canvas image scaling. Both can blend unrelated depths at object edges.
      let target = this._truthTarget;
      if (!target || target.width !== truthWidth || target.height !== truthHeight) {
        if (target) {
          gl.deleteFramebuffer(target.fbo); gl.deleteTexture(target.colour);
          gl.deleteRenderbuffer(target.depth);
        }
        target = this._truthTarget = { width: truthWidth, height: truthHeight,
          fbo: gl.createFramebuffer(), colour: gl.createTexture(), depth: gl.createRenderbuffer(),
          raw: new Uint8Array(truthWidth*truthHeight*4), pixels: new Uint8ClampedArray(truthWidth*truthHeight*4) };
        gl.bindFramebuffer(gl.FRAMEBUFFER,target.fbo);
        gl.bindTexture(gl.TEXTURE_2D,target.colour);
        gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA8,truthWidth,truthHeight,0,gl.RGBA,gl.UNSIGNED_BYTE,null);
        gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.NEAREST);
        gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_2D,target.colour,0);
        gl.bindRenderbuffer(gl.RENDERBUFFER,target.depth);
        gl.renderbufferStorage(gl.RENDERBUFFER,gl.DEPTH_COMPONENT24,truthWidth,truthHeight);
        gl.framebufferRenderbuffer(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.RENDERBUFFER,target.depth);
        if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE) throw Error('Truth framebuffer incomplete');
      }
      if (!this._truthProg) this._truthProg = this._createProgram(gl, `#version 300 es
        layout(location=0) in vec3 position;
        uniform mat4 mvp;
        void main(){gl_Position=mvp*vec4(position,1);}`, `#version 300 es
        precision highp float; uniform float ground; out vec4 colour;
        void main(){float mm=round(clamp(1.0/gl_FragCoord.w,0.0,65.535)*1000.0);
          colour=vec4(ground,floor(mm/256.0)/255.0,mod(mm,256.0)/255.0,1);}`);
      const dither = gl.isEnabled(gl.DITHER);
      gl.disable(gl.DITHER); gl.disable(gl.BLEND);
      gl.bindFramebuffer(gl.FRAMEBUFFER, target.fbo);
      gl.viewport(0, 0, truthWidth, truthHeight);
      gl.clearColor(0.5, 0, 0, 1);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.useProgram(this._truthProg);
      for (const b of batches) {
        if (b.cull) gl.enable(gl.CULL_FACE); else gl.disable(gl.CULL_FACE);
        gl.uniformMatrix4fv(gl.getUniformLocation(this._truthProg, 'mvp'), false, mat4Multiply(vp, b.model));
        gl.uniform1f(gl.getUniformLocation(this._truthProg, 'ground'), b === this.batchFloor || b === this.batchRug || b === this.batchTerrain ? 1 : 0);
        gl.bindVertexArray(b.vao);
        gl.drawElements(gl.TRIANGLES, b.count, gl.UNSIGNED_INT, 0);
      }
      gl.bindVertexArray(null);
      gl.readPixels(0,0,truthWidth,truthHeight,gl.RGBA,gl.UNSIGNED_BYTE,target.raw);
      const stride = truthWidth*4;
      for (let row=0;row<truthHeight;row++) target.pixels.set(
        target.raw.subarray((truthHeight-1-row)*stride,(truthHeight-row)*stride),row*stride);
      gl.bindFramebuffer(gl.FRAMEBUFFER,null);
      if (dither) gl.enable(gl.DITHER);
      return target;
    }

    if (drawCar) {
      batches.push(...this._getCarBatches());
    }

    // --- PASS 1: 1024x1024 Shadow Map ---
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.shadowFbo);
    gl.viewport(0, 0, this.shadowSize, this.shadowSize);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.useProgram(this.shadowProg);
    const uLightMvpLoc = gl.getUniformLocation(this.shadowProg, 'uLightMVP');

    for (const b of batches) {
      if (!b.castShadow) continue;
      const lightMvp = mat4Multiply(lightVP, b.model);
      gl.uniformMatrix4fv(uLightMvpLoc, false, lightMvp);
      gl.bindVertexArray(b.vao);
      gl.drawElements(gl.TRIANGLES, b.count, gl.UNSIGNED_INT, 0);
    }

    // --- PASS 2: Main Camera Render ---
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, this.glCanvas.width, this.glCanvas.height);
    gl.clearColor(0.10, 0.13, 0.18, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    gl.useProgram(this.mainProg);
    gl.uniformMatrix4fv(gl.getUniformLocation(this.mainProg, 'uVP'), false, vp);
    gl.uniformMatrix4fv(gl.getUniformLocation(this.mainProg, 'uLightVP'), false, lightVP);
    gl.uniform3fv(gl.getUniformLocation(this.mainProg, 'uCameraPos'), eye);
    gl.uniform3fv(gl.getUniformLocation(this.mainProg, 'uLightDir'), lightDir);

    gl.uniform3f(gl.getUniformLocation(this.mainProg, 'uSkyColor'), 0.75, 0.82, 0.92);
    gl.uniform3f(gl.getUniformLocation(this.mainProg, 'uGroundBounce'), 0.42, 0.32, 0.24);

    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
    gl.uniform1i(gl.getUniformLocation(this.mainProg, 'uShadowMap'), 1);

    const uModelLoc = gl.getUniformLocation(this.mainProg, 'uModel');
    const uUseTexLoc = gl.getUniformLocation(this.mainProg, 'uUseTexture');
    const uRoughLoc = gl.getUniformLocation(this.mainProg, 'uRoughness');
    const uAlbedoLoc = gl.getUniformLocation(this.mainProg, 'uAlbedoMap');

    for (const b of batches) {
      // Evaluation-only: reveal the real floor texture behind objects, retaining their shadows.
      // This reference is generated after inference and never supplied to the mapper.
      if (referenceFloorOnly && b !== this.batchFloor && b !== this.batchRug && b !== this.batchTerrain) continue;
      if (b.cull) gl.enable(gl.CULL_FACE);
      else gl.disable(gl.CULL_FACE);

      gl.uniformMatrix4fv(uModelLoc, false, b.model);
      gl.uniform1f(uRoughLoc, b.roughness);
      if (b.texture) {
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, b.texture);
        gl.uniform1i(uAlbedoLoc, 0);
        gl.uniform1i(uUseTexLoc, 1);
      } else {
        gl.uniform1i(uUseTexLoc, 0);
      }

      gl.bindVertexArray(b.vao);
      gl.drawElements(gl.TRIANGLES, b.count, gl.UNSIGNED_INT, 0);
    }
    gl.bindVertexArray(null);
  }

  /**
   * Renders the first-person Bluefox NX1 camera view via WebGL2 PBR + Shadows.
   */
  renderOnboardCamera(ctx, w, h, { groundTruth = false, referenceFloorOnly = false } = {}) {
    if (this.cameraModel === 'real') return this._renderRealCamera(ctx, w, h, { groundTruth, referenceFloorOnly });
    // Lens rigidly mounted on the body: position, view direction and image "up" all follow the
    // body orientation (a left-side-up roll tilts the horizon the same way as on the real phone)
    const Rb = this._bodyFrame();
    const [camX, camY, camZ] = this._toWorldPt(Rb, LAYOUT.camera[0], CAM_OFFSET_Y, CAM_HEIGHT);
    const [fwdX, fwdY, fwdZ] = this._toWorldDir(Rb, Math.cos(CAM_PITCH_DOWN), 0, -Math.sin(CAM_PITCH_DOWN));
    const [upX, upY, upZ] = this._toWorldDir(Rb, Math.sin(CAM_PITCH_DOWN), 0, Math.cos(CAM_PITCH_DOWN));

    const rendered = this._renderWebGLScene(
      [camX, camY, camZ],
      [camX + fwdX, camY + fwdY, camZ + fwdZ],
      [upX, upY, upZ],
      CAM_FOV_H_DEG,
      w / h,
      { drawCar: false, groundTruth, referenceFloorOnly, truthWidth:w, truthHeight:h }
    );

    if (groundTruth && rendered) ctx.putImageData(new ImageData(rendered.pixels,w,h),0,0);
    else ctx.drawImage(this.glCanvas, 0, 0, w, h);
  }

  /**
   * The truck's camera as calibrated: placed and turned by the measured mount (the same
   * mountAxes() the mapping uses), then a wider pinhole render warped through the real lens:
   * focal length, off-centre principal point and distortion. Each output pixel looks up where its
   * ray (undistorted with the calibration) falls in the pinhole render (bilinear).
   */
  _renderRealCamera(ctx, w, h, { groundTruth, referenceFloorOnly }) {
    const cal = simCameraCal('real');
    const warp = this._realCameraWarp(cal, w, h);
    const Rb = this._bodyFrame();
    const m = cal.mount, ax = mountAxes(m);
    const eye = this._toWorldPt(Rb, m.x, m.y, m.z);
    const f = this._toWorldDir(Rb, ...ax.fwd), up = this._toWorldDir(Rb, ...ax.up);
    const rendered = this._renderWebGLScene(eye, [eye[0] + f[0], eye[1] + f[1], eye[2] + f[2]], up, warp.fovHDeg, w / h,
      { drawCar: false, groundTruth, referenceFloorOnly, truthWidth: w, truthHeight: h });
    let src;
    if (groundTruth && rendered) src = rendered.pixels;
    else {
      if (!this._warpCanvas || this._warpCanvas.width !== w || this._warpCanvas.height !== h) {
        this._warpCanvas = document.createElement('canvas'); this._warpCanvas.width = w; this._warpCanvas.height = h;
        this._warpCtx = this._warpCanvas.getContext('2d', { willReadFrequently: true });
      }
      this._warpCtx.drawImage(this.glCanvas, 0, 0, w, h);
      src = this._warpCtx.getImageData(0, 0, w, h).data;
    }
    const out = new ImageData(w, h), dst = out.data, { i0, fx, fy } = warp;
    const row = w * 4;
    for (let p = 0; p < w * h; p++) {
      const i = i0[p], o = p * 4;
      if (i < 0) { dst[o + 3] = 255; continue; }
      const ax_ = fx[p], ay = fy[p];
      const w00 = (1 - ax_) * (1 - ay), w10 = ax_ * (1 - ay), w01 = (1 - ax_) * ay, w11 = ax_ * ay;
      if (groundTruth) {
        // Truth packs millimetres into two bytes. Filtering those bytes as RGB corrupts
        // depth at every 256 mm carry and blends floor labels across object edges.
        const ids = [i, i + 4, i + row, i + row + 4];
        const depths = ids.map(j => src[j + 1] * 256 + src[j + 2]);
        const nearest = ids[(ay >= .5 ? 2 : 0) + (ax_ >= .5 ? 1 : 0)];
        const smooth = ids.every(j => src[j] === src[nearest]) && Math.max(...depths) - Math.min(...depths) < 50;
        const mm = smooth ? Math.round(depths[0]*w00 + depths[1]*w10 + depths[2]*w01 + depths[3]*w11)
          : src[nearest + 1]*256 + src[nearest + 2];
        dst[o] = src[nearest]; dst[o + 1] = mm >> 8; dst[o + 2] = mm & 255; dst[o + 3] = 255;
        continue;
      }
      for (let c = 0; c < 3; c++) {
        dst[o + c] = src[i + c] * w00 + src[i + 4 + c] * w10 + src[i + row + c] * w01 + src[i + row + 4 + c] * w11;
      }
      dst[o + 3] = 255;
    }
    ctx.putImageData(out, 0, 0);
  }

  _realCameraWarp(cal, w, h) {
    const key = `${cal.source}|${w}x${h}`;
    if (this._warp?.key === key) return this._warp;
    const k = forFrame(cal, w, h), aspect = w / h;
    // Widest ray at the image border sets the pinhole render's field of view (3 % margin)
    let mx = 0, my = 0;
    const edge = (u, v) => { const [x, y] = pixelToNormalised(u, v, k); mx = Math.max(mx, Math.abs(x)); my = Math.max(my, Math.abs(y)); };
    for (let u = 0; u < w; u++) { edge(u, 0); edge(u, h - 1); }
    for (let v = 0; v < h; v++) { edge(0, v); edge(w - 1, v); }
    const tx = Math.max(mx, my * aspect) * 1.03, ty = tx / aspect;
    const i0 = new Int32Array(w * h), fx = new Float32Array(w * h), fy = new Float32Array(w * h);
    for (let v = 0; v < h; v++) for (let u = 0; u < w; u++) {
      const [x, y] = pixelToNormalised(u, v, k), p = v * w + u;
      const ur = (x / tx + 1) * 0.5 * w - 0.5, vr = (y / ty + 1) * 0.5 * h - 0.5;
      const iu = Math.floor(ur), iv = Math.floor(vr);
      if (iu < 0 || iv < 0 || iu >= w - 1 || iv >= h - 1) { i0[p] = -1; continue; }
      i0[p] = (iv * w + iu) * 4; fx[p] = ur - iu; fy[p] = vr - iv;
    }
    this._warp = { key, fovHDeg: (2 * Math.atan(tx) * 180) / Math.PI, i0, fx, fy };
    return this._warp;
  }

  /**
   * Renders the 3rd-person Chase Camera showing the SCX30, Bluefox NX1, and room.
   */
  /** Orbit the chase camera around the truck (gamepad right stick / L1-R1 when it is the main view). */
  orbitChaseCamera(dYaw, dElev, zoomFactor = 1) {
    const o = this.chaseOrbit;
    o.yaw = Math.atan2(Math.sin(o.yaw + dYaw), Math.cos(o.yaw + dYaw));
    o.elev = clamp(o.elev + dElev, 0.08, 1.45);
    o.dist = clamp(o.dist * zoomFactor, 0.25, 2.5);
  }

  resetChaseCamera() {
    this.chaseOrbit = { yaw: 0, elev: 0.51, dist: 0.78 }; // behind and above, as before
  }

  renderChaseCamera(ctx, w, h, vslamOverlay = null) {
    const v = this.vehicle;
    if (!this.chaseOrbit) this.resetChaseCamera();
    const o = this.chaseOrbit;
    const yaw = v.theta + o.yaw;
    const camX = v.x - Math.cos(yaw) * Math.cos(o.elev) * o.dist;
    const camY = v.y - Math.sin(yaw) * Math.cos(o.elev) * o.dist;
    const chaseHeight = v.z + Math.sin(o.elev) * o.dist;
    const pitchDown = o.elev - 0.09; // aim a little above the truck

    const fwdX = Math.cos(yaw) * Math.cos(pitchDown);
    const fwdY = Math.sin(yaw) * Math.cos(pitchDown);
    const fwdZ = -Math.sin(pitchDown);

    this._renderWebGLScene(
      [camX, camY, chaseHeight],
      [camX + fwdX, camY + fwdY, chaseHeight + fwdZ],
      [0, 0, 1],
      72,
      w / h,
      { drawCar: true }
    );

    ctx.drawImage(this.glCanvas, 0, 0, w, h);

    // Project A* path & Goal indicator onto 3D Chase View
    if (vslamOverlay && (vslamOverlay.plannedPath?.length > 1 || vslamOverlay.goal)) {
      const cam = this._buildProjectionHelper(camX, camY, chaseHeight, yaw, pitchDown, 0, w, h, 72);
      ctx.save();
      if (vslamOverlay.plannedPath && vslamOverlay.plannedPath.length > 1) {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 3;
        ctx.beginPath();
        let started = false;
        for (const pt of vslamOverlay.plannedPath) {
          const p = this._projectPoint(pt.x, pt.y, 0.015, cam);
          if (!p) continue;
          if (!started) { ctx.moveTo(p.u, p.v); started = true; }
          else ctx.lineTo(p.u, p.v);
        }
        ctx.stroke();
      }
      if (vslamOverlay.goal) {
        const gp = this._projectPoint(vslamOverlay.goal.x, vslamOverlay.goal.y, 0.02, cam);
        const gpTop = this._projectPoint(vslamOverlay.goal.x, vslamOverlay.goal.y, 0.24, cam);
        if (gp && gpTop) {
          ctx.strokeStyle = '#22d3ee';
          ctx.lineWidth = 2.5;
          ctx.beginPath();
          ctx.moveTo(gp.u, gp.v);
          ctx.lineTo(gpTop.u, gpTop.v);
          ctx.stroke();
          ctx.fillStyle = '#22d3ee';
          ctx.beginPath();
          ctx.arc(gpTop.u, gpTop.v, 5, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      ctx.restore();
    }
  }

  _buildProjectionHelper(x, y, z, theta, pitchDown, roll, w, h, fovHDeg) {
    const fovRad = (fovHDeg * Math.PI) / 180;
    const fx = (w * 0.5) / Math.tan(fovRad * 0.5);
    return {
      x, y, z, w, h, fx, fy: fx, cx: w * 0.5, cy: h * 0.5,
      cosT: Math.cos(theta), sinT: Math.sin(theta),
      cosP: Math.cos(pitchDown), sinP: Math.sin(pitchDown),
      cosR: Math.cos(roll), sinR: Math.sin(roll),
    };
  }

  _projectPoint(wx, wy, wz, cam) {
    const dx = wx - cam.x, dy = wy - cam.y, dz = wz - cam.z;
    const fwd = dx * cam.cosT + dy * cam.sinT;
    const left = -dx * cam.sinT + dy * cam.cosT;
    const zc = fwd * cam.cosP - dz * cam.sinP;
    if (zc <= 0.04) return null;
    const xc = -left;
    const yc = -fwd * cam.sinP - dz * cam.cosP;
    return { u: cam.cx + cam.fx * (xc / zc), v: cam.cy + cam.fy * (yc / zc), z: zc };
  }

  /**
   * Simulates an ST VL53L7CX 8x8 (64-zone) Multizone Time-of-Flight LiDAR sensor
   * mounted 15mm below the Bluefox NX1 rear camera lens (60° x 60° square FOV).
   */
  _traceSensorMesh(origin,direction,maximum,minimum=.03) {
    if(!this._sensorScene)this._sensorScene=new TriangleScene([
      {...this.batchFloor,kind:'floor'},{...this.batchRug,kind:'floor'},{...this.batchTerrain,kind:'floor'},
      {...this.batchRoom,kind:'wall'},{...this.batchRocks,kind:'rock'},
    ]);
    let hit = this._sensorScene.trace(origin,direction,maximum,minimum);
    // Preserve range-only walking-person models when mesh geometry is selected.
    for (const w of this.walkers || []) for (const leg of w.legs) {
      const ox = origin[0] - leg.x, oy = origin[1] - leg.y;
      const a = direction[0] ** 2 + direction[1] ** 2;
      if (a < 1e-8) continue;
      const b = 2 * (ox * direction[0] + oy * direction[1]);
      const c = ox * ox + oy * oy - w.legR ** 2, disc = b * b - 4 * a * c;
      if (disc < 0) continue;
      const distance = (-b - Math.sqrt(disc)) / (2 * a), z = origin[2] + distance * direction[2];
      if (distance < minimum || distance >= (hit?.distance ?? maximum) || z < 0 || z > 0.7) continue;
      hit = {distance,kind:'leg',point:origin.map((v,i)=>v+distance*direction[i])};
    }
    const th = this._traceTrailer(origin, direction, minimum, hit?.distance ?? maximum);
    if (th) hit = { ...th, point: origin.map((v, i) => v + th.distance * direction[i]) };
    return hit;
  }

  sampleToFGrid8x8() {
    const v = this.vehicle;
    const Rb = this._bodyFrame();
    const [tofX, tofY, tofZ] = this._toWorldPt(Rb, LAYOUT.tof8x8[0], 0, TOF8X8_MOUNT_Z); // on the hood
    const pitchDown = TOF8X8_PITCH_DOWN; // mount angle; body pitch and roll come from Rb

    const cosT = Math.cos(v.theta);
    const sinT = Math.sin(v.theta);
    const cosP = Math.cos(pitchDown);
    const sinP = Math.sin(pitchDown);

    const fovRad = (SPEC.tof8FovDeg * Math.PI) / 180;
    const maxRange = 2.40;
    const zones = [];

    for (let r = 0; r < 8; r++) {
      const angY = ((r + 0.5) / 8 - 0.5) * fovRad; // +down in sensor frame
      const ty = Math.tan(angY);
      for (let c = 0; c < 8; c++) {
        const angX = ((c + 0.5) / 8 - 0.5) * fovRad; // +right in sensor frame
        const tx = Math.tan(angX);
        const invLen = 1.0 / Math.hypot(tx, ty, 1.0);

        // Sensor optical frame: xc (+right), yc (+down), zc (+forward)
        const xc = tx * invLen;
        const yc = ty * invLen;
        const zc = invLen;

        // Convert to vehicle frame (fwd, left, up) then world ray (dx, dy, dz)
        const fwd = zc * cosP - yc * sinP;
        const up = -zc * sinP - yc * cosP;
        const left = -xc;

        const [rdx, rdy, rdz] = this._toWorldDir(Rb, fwd, left, up);
        if(this.sensorGeometry==='mesh'){
          const hit=this._traceSensorMesh([tofX,tofY,tofZ],[rdx,rdy,rdz],maxRange,.05);
          zones.push({row:r,col:c,distM:hit?.distance??maxRange,hitType:hit?.kind??'max'});continue;
        }

        const terrainHit=traceTerrain(this.terrainFixtures,[tofX,tofY,tofZ],[rdx,rdy,rdz],maxRange,.05);
        let bestT = terrainHit?.distance ?? maxRange;
        let hitType = terrainHit?.kind ?? 'max';

        // 1. Ground plane intersection (z = 0)
        if (rdz < -0.01) {
          const tG = tofZ / -rdz;
          if (tG > 0.05 && tG < bestT) {
            bestT = tG;
            hitType = 'floor';
          }
        }

        // 2. Room perimeter walls & partition wall at y = +2.0m (open doorway at [DOORWAY_X_MIN, DOORWAY_X_MAX])
        const S = ARENA_HALF_SIZE;
        const NY = ANNEX_NORTH_Y;
        if (Math.abs(rdx) > 1e-4) {
          const wallX = rdx > 0 ? S : -S;
          const tW = (wallX - tofX) / rdx;
          if (tW > 0.05 && tW < bestT) {
            const hy = tofY + tW * rdy;
            const hz = tofZ + tW * rdz;
            if (hy >= -S - 0.02 && hy <= NY + 0.02 && hz >= -0.02 && hz <= 1.35) {
              bestT = tW;
              hitType = 'wall';
            }
          }
        }
        if (Math.abs(rdy) > 1e-4) {
          // Outer South (-S) & North (NY) walls
          const wallY = rdy > 0 ? NY : -S;
          const tW = (wallY - tofY) / rdy;
          if (tW > 0.05 && tW < bestT) {
            const hx = tofX + tW * rdx;
            const hz = tofZ + tW * rdz;
            if (Math.abs(hx) <= S + 0.02 && hz >= -0.02 && hz <= 1.35) {
              bestT = tW;
              hitType = 'wall';
            }
          }
          // Partition wall at y = +S (with doorway opening)
          const tPart = (S - tofY) / rdy;
          if (tPart > 0.05 && tPart < bestT) {
            const hx = tofX + tPart * rdx;
            const hz = tofZ + tPart * rdz;
            const throughDoor = hx > DOORWAY_X_MIN && hx < DOORWAY_X_MAX && hz < 0.92;
            if (!throughDoor && Math.abs(hx) <= S + 0.02 && hz >= -0.02 && hz <= 1.35) {
              bestT = tPart;
              hitType = 'wall';
            }
          }
        }

        // 3. 3D Rock Boulder ellipsoid domes
        for (const obs of this.obstacles) {
          const rx = obs.radius * 0.90;
          const rz = obs.height * 0.95;
          const ox = (tofX - obs.x) / rx;
          const oy = (tofY - obs.y) / rx;
          const oz = tofZ / rz;
          const vx = rdx / rx;
          const vy = rdy / rx;
          const vz = rdz / rz;

          const A = vx * vx + vy * vy + vz * vz;
          const B = 2 * (ox * vx + oy * vy + oz * vz);
          const C = ox * ox + oy * oy + oz * oz - 1.0;
          const disc = B * B - 4 * A * C;
          if (disc >= 0) {
            const tHit = (-B - Math.sqrt(disc)) / (2 * A);
            if (tHit > 0.05 && tHit < bestT) {
              const hz = tofZ + tHit * rdz;
              if (hz >= 0.0) {
                bestT = tHit;
                hitType = 'rock';
              }
            }
          }
        }

        zones.push({
          row: r,
          col: c,
          distM: bestT,
          hitType,
        });
      }
    }
    return zones;
  }

  /**
   * Simulates the 3x TOF400C (VL53L1X 4m) perimeter laser sensors wired to the XIAO ESP32-C6
   * at mounting height z = 40mm (TOF400C_MOUNT_Z); the front one was replaced by the 8x8:
   *   - Left      (I2C 0x30, XSHUT D3): angled +60 deg (measured)
   *   - Right     (I2C 0x31, XSHUT D6): angled -60 deg (measured)
   *   - Rear      (I2C 0x32, XSHUT D7): angled 180 deg (rear bumper center)
   */
  samplePerimeterToF3() {
    const v = this.vehicle;
    const sensorSpecs = Object.keys(LAYOUT.tofs).map((id) => {
      const m = LAYOUT.tofs[id]; // measured (vehicle-spec.js)
      return { id, relAngle: m.yawRad, lx: m.x, ly: m.y, z: m.z };
    });

    const cosT = Math.cos(v.theta);
    const sinT = Math.sin(v.theta);
    const maxRange = 2.55;
    const S = ARENA_HALF_SIZE;
    const NY = ANNEX_NORTH_Y;
    const result = {};

    const Rb = this._bodyFrame();
    for (const sp of sensorSpecs) {
      // Mount point and beam both move with the body
      const [sx, sy, sz] = this._toWorldPt(Rb, sp.lx, sp.ly, sp.z);
      const [rdx, rdy, rdz] = this._toWorldDir(Rb, Math.cos(sp.relAngle), Math.sin(sp.relAngle), 0);
      if(this.sensorGeometry==='mesh'){
        const hit=this._traceSensorMesh([sx,sy,sz],[rdx,rdy,rdz],maxRange);
        const distance=hit?.distance??maxRange;
        result[sp.id]={distM:distance,hit:!!hit,hitType:hit?.kind??'max',mountZ:sp.z,
          worldZ:sz+distance*rdz,sx,sy,sz,ex:sx+distance*rdx,ey:sy+distance*rdy,relAngle:sp.relAngle};continue;
      }

      const terrainHit=traceTerrain(this.terrainFixtures,[sx,sy,sz],[rdx,rdy,rdz],maxRange);
      let bestT = terrainHit?.distance ?? maxRange;
      let hitType = terrainHit?.kind ?? 'max';

      // 1. Outer walls & partition wall at y = +2.0m (open doorway [DOORWAY_X_MIN..DOORWAY_X_MAX])
      if (Math.abs(rdx) > 1e-4) {
        const wallX = rdx > 0 ? S : -S;
        const tW = (wallX - sx) / rdx;
        if (tW > 0.03 && tW < bestT) {
          const hy = sy + tW * rdy;
          if (hy >= -S - 0.02 && hy <= NY + 0.02) {
            bestT = tW;
            hitType = 'wall';
          }
        }
      }
      if (Math.abs(rdy) > 1e-4) {
        const wallY = rdy > 0 ? NY : -S;
        const tW = (wallY - sy) / rdy;
        if (tW > 0.03 && tW < bestT) {
          const hx = sx + tW * rdx;
          if (Math.abs(hx) <= S + 0.02) {
            bestT = tW;
            hitType = 'wall';
          }
        }
        const tPart = (S - sy) / rdy;
        if (tPart > 0.03 && tPart < bestT) {
          const hx = sx + tPart * rdx;
          const throughDoor = hx > DOORWAY_X_MIN && hx < DOORWAY_X_MAX;
          if (!throughDoor && Math.abs(hx) <= S + 0.02) {
            bestT = tPart;
            hitType = 'wall';
          }
        }
      }

      // 2. 3D ellipsoid intersection against rock boulders at z = 40mm height tier
      for (const obs of this.obstacles) {
        const hzAtCenter = sz + Math.hypot(obs.x - sx, obs.y - sy) * rdz;
        if (hzAtCenter > obs.height * 0.98) continue;
        const heightRatio = clamp(hzAtCenter / Math.max(0.04, obs.height), 0, 0.96);
        const rSlice = obs.radius * 0.92 * Math.sqrt(Math.max(0.15, 1.0 - heightRatio * heightRatio));
        const ox = sx - obs.x;
        const oy = sy - obs.y;
        const B = 2 * (ox * rdx + oy * rdy);
        const C = ox * ox + oy * oy - rSlice * rSlice;
        const disc = B * B - 4 * C;
        if (disc >= 0) {
          const tHit = (-B - Math.sqrt(disc)) * 0.5;
          if (tHit > 0.03 && tHit < bestT) {
            bestT = tHit;
            hitType = 'rock';
          }
        }
      }

      const th = this._traceTrailer([sx, sy, sz], [rdx, rdy, rdz], 0.0, bestT);
      if (th) { bestT = th.distance; hitType = 'trailer'; }
      const hitZ = clamp(sz + bestT * rdz, 0.01, 1.35);
      result[sp.id] = {
        distM: bestT,
        hit: bestT < maxRange - 0.05,
        hitType,
        mountZ: sp.z,
        worldZ: hitZ,
        sx,
        sy,
        sz,
        ex: sx + bestT * rdx,
        ey: sy + bestT * rdy,
        relAngle: sp.relAngle,
      };
    }

    return result;
  }

  /**
   * Simulates the LDROBOT D500 360° DTOF Laser Scanner (0.03m - 12.0m range, 10 Hz rotation)
   * mounted on the cab roof, scan plane at D500_MOUNT_Z (~10 cm).
   * Accounts for 3D beam elevation tilt when the SCX30 pitches/rolls over terrain bumps,
   * and skips low rocks whose summit height is below the D500 laser plane!
   */
  sampleD500Lidar360(numRays = 90, i0 = 0, i1 = numRays) {
    const v = this.vehicle;
    const Rb = this._bodyFrame();
    const [sx, sy, sz] = this._toWorldPt(Rb, LAYOUT.d500Centre[0], 0, D500_MOUNT_Z);
    const maxRange = 12.0;
    const S = ARENA_HALF_SIZE;
    const NY = ANNEX_NORTH_Y;
    const rays = [];

    for (let i = i0; i < i1; i++) {
      const relAngle = (i / numRays) * Math.PI * 2 - Math.PI;
      // Beam in the scan plane of the body-mounted turret (+ optional uncalibrated mount tilt)
      const mountPitch = this.realism ? this.realism.d500MountPitchRad : 0;
      const ca = Math.cos(relAngle);
      const [rdx, rdy, rdz] = this._toWorldDir(Rb, ca * Math.cos(mountPitch), Math.sin(relAngle), ca * Math.sin(mountPitch));
      if(this.sensorGeometry==='mesh'){
        const hit=this._traceSensorMesh([sx,sy,sz],[rdx,rdy,rdz],maxRange);
        const distance=hit?.distance??maxRange;
        rays.push({relAngle,distM:distance,hit:!!hit,hitType:hit?.kind??'max',mountZ:D500_MOUNT_Z,worldZ:sz+distance*rdz});continue;
      }

      const terrainHit=traceTerrain(this.terrainFixtures,[sx,sy,sz],[rdx,rdy,rdz],maxRange);
      let bestT = terrainHit?.distance ?? maxRange;
      let hitType = terrainHit?.kind ?? 'max';

      // 1. Room walls & partition wall at y = +2.0m (open doorway [DOORWAY_X_MIN..DOORWAY_X_MAX])
      if (Math.abs(rdx) > 1e-4) {
        const wallX = rdx > 0 ? S : -S;
        const tW = (wallX - sx) / rdx;
        if (tW > 0.03 && tW < bestT) {
          const hy = sy + tW * rdy;
          if (hy >= -S - 0.02 && hy <= NY + 0.02) {
            bestT = tW;
            hitType = 'wall';
          }
        }
      }
      if (Math.abs(rdy) > 1e-4) {
        const wallY = rdy > 0 ? NY : -S;
        const tW = (wallY - sy) / rdy;
        if (tW > 0.03 && tW < bestT) {
          const hx = sx + tW * rdx;
          if (Math.abs(hx) <= S + 0.02) {
            bestT = tW;
            hitType = 'wall';
          }
        }
        const tPart = (S - sy) / rdy;
        if (tPart > 0.03 && tPart < bestT) {
          const hx = sx + tPart * rdx;
          const throughDoor = hx > DOORWAY_X_MIN && hx < DOORWAY_X_MAX;
          if (!throughDoor && Math.abs(hx) <= S + 0.02) {
            bestT = tPart;
            hitType = 'wall';
          }
        }
      }

      // 2. Living Room Sofa Overhang along East Wall (x in [1.58, 1.96], y in [-0.85, 0.65], z in [0.06, 0.34])
      if (rdx > 0.05) {
        const tSofa = (1.58 - sx) / rdx;
        if (tSofa > 0.04 && tSofa < bestT) {
          const hy = sy + tSofa * rdy;
          const hz = sz + tSofa * rdz;
          if (hy >= -0.88 && hy <= 0.68 && hz >= 0.06 && hz <= 0.45) {
            bestT = tSofa;
            hitType = 'overhang';
          }
        }
      }

      // 3. Rock boulders at D500 turret height (~14.2cm + tilt):
      // Rocks shorter than the beam's 3D Z height at that distance are NOT hit by the D500 (laser shoots right over them!)
      for (const obs of this.obstacles) {
        const approxDist = Math.hypot(obs.x - sx, obs.y - sy);
        const beamZAtRock = sz + approxDist * rdz;
        if (beamZAtRock > obs.height * 0.96) {
          continue; // Low rock sits underneath the D500 360° laser plane!
        }
        const heightRatio = clamp(beamZAtRock / Math.max(0.05, obs.height), 0, 0.96);
        const rEff = obs.radius * 0.90 * Math.sqrt(Math.max(0.12, 1.0 - heightRatio * heightRatio));
        const ox = sx - obs.x;
        const oy = sy - obs.y;
        const B = 2 * (ox * rdx + oy * rdy);
        const C = ox * ox + oy * oy - rEff * rEff;
        const disc = B * B - 4 * C;
        if (disc >= 0) {
          const tHit = (-B - Math.sqrt(disc)) * 0.5;
          if (tHit > 0.03 && tHit < bestT) {
            bestT = tHit;
            hitType = 'rock';
          }
        }
      }

      // 3b. People's legs (follow mode), tall enough for every beam
      for (const w of this.walkers || []) {
        for (const L of w.legs) {
          const ox = sx - L.x, oy = sy - L.y;
          const a2 = rdx * rdx + rdy * rdy;
          if (a2 < 1e-6) continue;
          const B = 2 * (ox * rdx + oy * rdy), C = ox * ox + oy * oy - w.legR * w.legR;
          const disc = B * B - 4 * a2 * C;
          if (disc < 0) continue;
          const tHit = (-B - Math.sqrt(disc)) / (2 * a2);
          if (tHit > 0.03 && tHit < bestT) { bestT = tHit; hitType = 'leg'; }
        }
      }
      // 3c. The trailer (its pole stands up through the scan plane)
      const thit = this._traceTrailer([sx, sy, sz], [rdx, rdy, rdz], 0.03, bestT);
      if (thit) { bestT = thit.distance; hitType = 'trailer'; }

      // 4. Floor: a beam tilted down (pitch/roll on bumps, braking) reaches the floor like a
      // real 2D lidar does. March the true terrain so mounds are hit too.
      if (rdz < -1e-4 && this.floorReturns !== false) {
        const tFlat = (sz - 0.0) / -rdz;
        let t = Math.max(0.05, tFlat - 1.2);
        const tEnd = Math.min(bestT, tFlat + 0.2);
        for (; t < tEnd; t += 0.02) {
          const g = this.getGroundElevation(sx + t * rdx, sy + t * rdy);
          if (sz + t * rdz <= g) {
            bestT = t;
            hitType = 'floor';
            break;
          }
        }
      }

      const worldZ = clamp(sz + bestT * rdz, 0.0, 1.35);
      rays.push({
        relAngle,
        distM: bestT,
        hit: bestT < maxRange - 0.05,
        hitType,
        mountZ: D500_MOUNT_Z,
        worldZ,
      });
    }
    return rays;
  }
}
