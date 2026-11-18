/**
 * Monocular + IMU VSLAM, Occupancy Grid Mapping, A* Path Planning & Pure Pursuit Autonomy
 *
 * Pipeline:
 *   1. 160x120 grayscale luminance + spatial gradients (Ix, Iy)
 *   2. Shi-Tomasi corner detection in 8x6 spatial buckets (up to 65 keypoints)
 *   3. Iterative Lucas-Kanade (KLT) optical flow tracking with bilinear interpolation
 *   4. 6-state Visual-Inertial EKF [x, y, theta, v, b_omega, scale]
 *   5. Parallax triangulation + ground-homography residual -> 2D Log-Odds Occupancy Grid
 *   6. Inflated 8-connected A* planner + string-pulled path + Pure Pursuit controller
 */

import { clamp } from './protocol.js';
import {
  ARENA_HALF_SIZE,
  ANNEX_NORTH_Y,
  DOORWAY_X_MIN,
  DOORWAY_X_MAX,
  CAM_FOV_H_DEG,
  CAM_HEIGHT,
  CAM_PITCH_DOWN,
  TOF400C_MOUNT_Z,
  TOF8X8_MOUNT_Z,
  D500_MOUNT_Z,
  WHEELBASE,
} from './sim-world.js';

// 3D Vertical Sensor Tier Bitmask Flags (layered over the 2D Occupancy Grid)
export const TIER_LOW_40MM = 1;  // 4x TOF400C VL53L1X at z = 40mm (Front-Low, Left +65°, Right -65°, Rear 180°)
export const TIER_MID_8X8  = 2;  // Front VL53L5CX 8x8 Multizone ToF at z = 110mm (45°x45° 3D rays)
export const TIER_HIGH_D500 = 4; // D500 360° Spinning LiDAR at z = 142mm (+ IMU pitch/roll 3D tilt sweep)

export const VSLAM_IMG_W = 160;
export const VSLAM_IMG_H = 120;
export const MAP_HALF_M = 8.0;                // +/-8.0m window (16m x 16m sliding grid)
export const MAP_SIZE_M = MAP_HALF_M * 2;     // 16.0m
export const GRID_RES_M = 0.05;               // 5 cm/cell
export const GRID_DIM = Math.round(MAP_SIZE_M / GRID_RES_M); // 320x320

function wrapAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

function popcount32(v) {
  v = v - ((v >>> 1) & 0x55555555);
  v = (v & 0x33333333) + ((v >>> 2) & 0x33333333);
  return (((v + (v >>> 4)) & 0x0F0F0F0F) * 0x01010101) >>> 24;
}

function buildBriefPattern(numPairs = 256) {
  let s = 1337420 >>> 0;
  const rng = () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
  const pairs = [];
  for (let i = 0; i < numPairs; i++) {
    const dx1 = Math.round((rng() - 0.5) * 8);
    const dy1 = Math.round((rng() - 0.5) * 8);
    const dx2 = Math.round((rng() - 0.5) * 8);
    const dy2 = Math.round((rng() - 0.5) * 8);
    pairs.push([dx1, dy1, dx2, dy2]);
  }
  return pairs;
}

const BRIEF_PAIRS_256 = buildBriefPattern(256);

class MinHeap {
  constructor() {
    this.items = [];
  }
  get size() {
    return this.items.length;
  }
  push(node) {
    this.items.push(node);
    let idx = this.items.length - 1;
    while (idx > 0) {
      const parent = (idx - 1) >> 1;
      if (this.items[parent].f <= this.items[idx].f) break;
      const tmp = this.items[parent];
      this.items[parent] = this.items[idx];
      this.items[idx] = tmp;
      idx = parent;
    }
  }
  pop() {
    const top = this.items[0];
    const last = this.items.pop();
    if (this.items.length > 0) {
      this.items[0] = last;
      let idx = 0;
      const len = this.items.length;
      while (true) {
        const l = idx * 2 + 1;
        const r = l + 1;
        let smallest = idx;
        if (l < len && this.items[l].f < this.items[smallest].f) smallest = l;
        if (r < len && this.items[r].f < this.items[smallest].f) smallest = r;
        if (smallest === idx) break;
        const tmp = this.items[idx];
        this.items[idx] = this.items[smallest];
        this.items[smallest] = tmp;
        idx = smallest;
      }
    }
    return top;
  }
}

export class MonocularIMUVSLAM {
  constructor() {
    this.w = VSLAM_IMG_W;
    this.h = VSLAM_IMG_H;
    const fovRad = (CAM_FOV_H_DEG * Math.PI) / 180;
    this.fx = (this.w * 0.5) / Math.tan(fovRad * 0.5);
    this.fy = this.fx;
    this.cx = this.w * 0.5;
    this.cy = this.h * 0.5;

    // Offscreen downsampler canvas
    this._scratchCanvas = document.createElement('canvas');
    this._scratchCanvas.width = this.w;
    this._scratchCanvas.height = this.h;
    this._scratchCtx = this._scratchCanvas.getContext('2d', { willReadFrequently: true });

    this.prevGray = null;
    this.currGray = new Float32Array(this.w * this.h);
    this.currR = new Float32Array(this.w * this.h);
    this.currG = new Float32Array(this.w * this.h);
    this.currB = new Float32Array(this.w * this.h);
    this.prevIx = new Float32Array(this.w * this.h);
    this.prevIy = new Float32Array(this.w * this.h);
    this.currIx = new Float32Array(this.w * this.h);
    this.currIy = new Float32Array(this.w * this.h);

    this.reset();
  }

  reset(initialPose = { x: -1.18, y: -1.05, theta: 0.58 }) {
    this.pose = {
      x: initialPose.x,
      y: initialPose.y,
      theta: initialPose.theta,
      v: 0,
      bOmega: 0,
      scale: 1.0,
    };

    // 6x6 diagonal EKF covariance
    this.P = new Float64Array(36);
    this.P[0] = 0.01;
    this.P[7] = 0.01;
    this.P[14] = 0.005;
    this.P[21] = 0.05;
    this.P[28] = 0.001;
    this.P[35] = 0.02;

    this.prevGray = null;
    this.features = [];
    this.nextFeatureId = 1;
    this.trackedCount = 0;
    this.inlierFlowCount = 0;

    // 320x320 sliding-window occupancy log-odds grid + 3D Multi-Tier Voxel Elevation Layers
    this.gridOriginX = 0;
    this.gridOriginY = 0;
    this.logOdds = new Float32Array(GRID_DIM * GRID_DIM);
    this.maxHeightGrid = new Float32Array(GRID_DIM * GRID_DIM); // Max observed 3D obstacle height Z_max (meters)
    this.minHeightGrid = new Float32Array(GRID_DIM * GRID_DIM).fill(99.0); // Min observed solid height Z_min (meters)
    this.tierMaskGrid = new Uint8Array(GRID_DIM * GRID_DIM); // Bitmask of TIER_LOW_40MM | TIER_MID_8X8 | TIER_HIGH_D500
    if (this.show3DOverlay === undefined) {
      this.show3DOverlay = true;
    }
    this.voxel3DCount = 0;
    this.lowHazardCount = 0;
    this.overhangCount = 0;
    this.exploredBounds = {
      minX: Math.min(-1.8, initialPose.x - 0.6),
      maxX: Math.max(1.8, initialPose.x + 0.6),
      minY: Math.min(-1.8, initialPose.y - 0.6),
      maxY: Math.max(1.8, initialPose.y + 0.6),
    };
    if (!this.mapView) {
      this.mapView = {
        mode: 'auto_fit', // 'auto_fit' | 'follow' | 'manual'
        cx: 0,
        cy: 0,
        spanM: 4.3,
        is3D: false,
        orbitYaw: -0.68,
        orbitPitch: 0.62, // radians above ground plane (0.18..1.42)
      };
    } else {
      this.mapView.cx = 0;
      this.mapView.cy = 0;
      this.mapView.spanM = 4.3;
    }
    this.landmarks = [];
    this.vioTrail = [{ x: this.pose.x, y: this.pose.y }];
    this._trailAccum = 0;
    this.cumDist = 0;
    this.keyframes = [];
    this.loopClosures = [];
    this.mapStitchCount = 0;
    this.lastMapStitch = null;
    this.loopClosureBannerTimer = 0;
    this.lastLoopClosure = null;
    this._loopCheckTimer = 0;
    this.activeFrontier = null;

    // Seed initial root keyframe K1 so all sensor observations belong to a keyframe submap
    this._createKeyframe(new Float32Array(64), []);

    // Autonomy, Collision & Reverse Maneuver state
    this.goal = null;
    this.plannedPath = [];
    this.lookaheadPt = null;
    this.autonomyActive = false;
    this.goalReached = false;
    this.autoExplore = false;
    if (!this.sensorConfig) {
      this.sensorConfig = {
        nx1Camera: true,     // Bluefox NX1 Rear Camera (Monocular KLT + BRIEF Place Recognition)
        nx1Imu: true,        // Bluefox NX1 6-DOF IMU (Gyro + Accel EKF + ZUPT)
        nx1Compass: true,    // Bluefox NX1 3-Axis Magnetometer / Compass Heading EKF Fusion
        tof400c3x: true,     // 3x TOF400C (VL53L1X 4m) Side/Rear Perimeter Lasers (+65°, -65°, 180°)
        d500Lidar360: true,  // D500 360° 12m Spinning DTOF LiDAR (Omnidirectional SLAM + 360° ICP)
        frontTof8x8: true,   // Front VL53L5CX 8x8 Multizone ToF Array (45°x45°)
      };
    } else if (this.sensorConfig.nx1Compass === undefined) {
      this.sensorConfig.nx1Compass = true;
    }
    this.compassDeclinationOffset = null; // Calibrated initial geomagnetic declination offset
    this.lastCompassHeadingDeg = null;
    this.lastCompassInnovationDeg = 0;
    this.tofAssistEnabled = this.sensorConfig.frontTof8x8;
    if (!this.tofCalibration) {
      this.tofCalibration = {
        yawDeg: 0.0,
        pitchDeg: 0.0,
        offsetMm: -15.0,
        fovDeg: 45.0,
      };
    }
    this.projectedTofZones = [];
    this.lastPerimeterToF = null;
    this.lastD500Scan = null;
    this._replanTimer = 0;
    this._exploreStep = 0;

    this.maneuverState = 'FORWARD'; // 'FORWARD' | 'COLLISION_REVERSE' | 'REVERSE_K_TURN' | 'REVERSE_TO_GOAL'
    this.maneuverTimer = 0;
    this.reverseCooldownTimer = 0;
    this.maneuverSteer = 0;
    this.collisionDetected = false;
    this.collisionBannerTimer = 0;
    this.collisionCount = 0;
    this.lastCollisionPoint = null;
    this._waypointCollisions = 0;
    this._stallTimer = 0;
    this._stallAnchor = { x: initialPose.x, y: initialPose.y, theta: initialPose.theta };
    this.lastCmdThrottle = 0;
    this.lastCmdSteering = 0;

    // Performance / Accuracy metrics
    this.posRmseM = 0;
    this.headingErrDeg = 0;
    this._rmseAccum = 0;
    this._rmseSamples = 0;
    this.lastControlPrior = { v: 0, omega: 0 };
  }

  /**
   * Captures a frame from any HTMLCanvasElement or HTMLVideoElement and processes
   * the full Monocular + IMU VSLAM update.
   */
  processFrame(sourceEl, imuSample, controlPrior, dt, groundTruth = null) {
    const dtClamped = clamp(dt, 0.005, 0.08);
    this.lastControlPrior = controlPrior || { v: 0, omega: 0 };

    // 1. Downsample source frame & run KLT optical flow if Bluefox NX1 Camera is enabled
    let tracked = [];
    if (this.sensorConfig.nx1Camera) {
      this._scratchCtx.drawImage(sourceEl, 0, 0, this.w, this.h);
      const imgData = this._scratchCtx.getImageData(0, 0, this.w, this.h);
      this._extractGrayAndGradients(imgData.data);
      tracked = this._trackAndDetectFeatures();
    } else {
      this.features = [];
      this.trackedCount = 0;
      this.inlierFlowCount = 0;
      this.prevGray = null;
    }

    // 2. Visual-Inertial EKF Fusion (respects nx1Camera and nx1Imu toggles)
    this._updateVIO(tracked, imuSample, this.lastControlPrior, dtClamped);

    // 3. Multi-Sensor Obstacle & Map Fusion (Camera + Front 8x8 ToF + 3x TOF400C + D500 360° LiDAR)
    this.tofAssistEnabled = Boolean(this.sensorConfig.frontTof8x8);
    this.lastPerimeterToF = this.sensorConfig.tof400c3x ? (groundTruth?.perimeterToF || null) : null;
    this.lastD500Scan = this.sensorConfig.d500Lidar360 ? (groundTruth?.d500Scan || null) : null;
    this._updateOccupancyAndLandmarks(
      tracked,
      dtClamped,
      groundTruth?.tofZones || null,
      groundTruth?.pitch || 0,
      groundTruth?.roll || 0,
      this.lastPerimeterToF,
      this.lastD500Scan
    );

    // 5. Record VIO trajectory & cumulative distance
    const stepDist = Math.abs(this.pose.v) * dtClamped;
    this.cumDist += stepDist;
    this._trailAccum += stepDist;
    if (this._trailAccum > 0.04) {
      this._trailAccum = 0;
      this.vioTrail.push({ x: this.pose.x, y: this.pose.y });
      if (this.vioTrail.length > 600) this.vioTrail.shift();
    }

    // 6. Keyframe Place Recognition & Pose-Graph Loop Closure
    this._checkAndShiftGridOrigin();
    this._updateKeyframesAndLoopClosure(dtClamped);

    // 6. Compute Ground-Truth comparison metrics & Collision/Stall recognition
    if (groundTruth) {
      const dx = this.pose.x - groundTruth.x;
      const dy = this.pose.y - groundTruth.y;
      const err2 = dx * dx + dy * dy;
      this._rmseAccum += err2;
      this._rmseSamples++;
      this.posRmseM = Math.sqrt(this._rmseAccum / this._rmseSamples);
      this.headingErrDeg = (Math.abs(wrapAngle(this.pose.theta - groundTruth.theta)) * 180) / Math.PI;
    }

    this._checkCollisionAndStall(dtClamped, imuSample, groundTruth);

    // Swap frame buffers for next KLT step
    if (!this.prevGray) {
      this.prevGray = new Float32Array(this.w * this.h);
    }
    this.prevGray.set(this.currGray);
    this.prevIx.set(this.currIx);
    this.prevIy.set(this.currIy);

    return {
      pose: { ...this.pose },
      trackedCount: this.trackedCount,
      inlierFlowCount: this.inlierFlowCount,
      landmarkCount: this.landmarks.length,
      keyframeCount: this.keyframes.length,
      loopClosureCount: this.loopClosures.length,
      mapStitchCount: this.mapStitchCount,
      voxel3DCount: this.voxel3DCount,
      lowHazardCount: this.lowHazardCount,
      overhangCount: this.overhangCount,
      lastLoopClosure: this.lastLoopClosure,
      lastMapStitch: this.lastMapStitch,
      loopClosureActive: this.loopClosureBannerTimer > 0,
      compassHeadingDeg: this.lastCompassHeadingDeg,
      compassInnovationDeg: this.lastCompassInnovationDeg,
      posRmseM: this.posRmseM,
      headingErrDeg: this.headingErrDeg,
    };
  }

  _extractGrayAndGradients(rgba) {
    const n = this.w * this.h;
    for (let i = 0; i < n; i++) {
      const p = i * 4;
      const r = rgba[p];
      const g = rgba[p + 1];
      const b = rgba[p + 2];
      this.currR[i] = r;
      this.currG[i] = g;
      this.currB[i] = b;
      this.currGray[i] = 0.299 * r + 0.587 * g + 0.114 * b;
    }

    for (let y = 1; y < this.h - 1; y++) {
      const row = y * this.w;
      for (let x = 1; x < this.w - 1; x++) {
        const idx = row + x;
        this.currIx[idx] = 0.5 * (this.currGray[idx + 1] - this.currGray[idx - 1]);
        this.currIy[idx] = 0.5 * (this.currGray[idx + this.w] - this.currGray[idx - this.w]);
      }
    }
  }

  _sampleBilinear(arr, x, y) {
    const x0 = Math.floor(x);
    const y0 = Math.floor(y);
    const fx = x - x0;
    const fy = y - y0;
    const idx00 = y0 * this.w + x0;
    const v00 = arr[idx00];
    const v10 = arr[idx00 + 1];
    const v01 = arr[idx00 + this.w];
    const v11 = arr[idx00 + this.w + 1];
    return (v00 * (1 - fx) + v10 * fx) * (1 - fy) + (v01 * (1 - fx) + v11 * fx) * fy;
  }

  /**
   * 5x5 Iterative Lucas-Kanade KLT tracker + 8x6 bucketed Shi-Tomasi detector.
   */
  _trackAndDetectFeatures() {
    const trackedPairs = [];
    const surviving = [];

    if (this.prevGray) {
      const winR = 2; // 5x5 patch
      for (const feat of this.features) {
        const px = feat.x;
        const py = feat.y;
        if (px < 5 || px > this.w - 6 || py < 5 || py > this.h - 6) continue;

        const ix0 = Math.round(px);
        const iy0 = Math.round(py);

        // Compute 2x2 structure tensor G over 5x5 window in prev frame
        let sxx = 0, sxy = 0, syy = 0;
        for (let wy = -winR; wy <= winR; wy++) {
          const row = (iy0 + wy) * this.w;
          for (let wx = -winR; wx <= winR; wx++) {
            const idx = row + ix0 + wx;
            const gx = this.prevIx[idx];
            const gy = this.prevIy[idx];
            sxx += gx * gx;
            sxy += gx * gy;
            syy += gy * gy;
          }
        }

        const det = sxx * syy - sxy * sxy;
        const trace = sxx + syy;
        if (det < 1500 || trace < 100) continue;

        // 3 Gauss-Newton KLT iterations
        let dx = 0;
        let dy = 0;
        let valid = true;
        let residual = 0;

        for (let iter = 0; iter < 3; iter++) {
          const nx = px + dx;
          const ny = py + dy;
          if (nx < 4 || nx > this.w - 5 || ny < 4 || ny > this.h - 5) {
            valid = false;
            break;
          }

          let bx = 0, by = 0;
          residual = 0;
          for (let wy = -winR; wy <= winR; wy++) {
            const pyIdx = (iy0 + wy) * this.w + ix0;
            for (let wx = -winR; wx <= winR; wx++) {
              const pIdx = pyIdx + wx;
              const diff = this.prevGray[pIdx] - this._sampleBilinear(this.currGray, nx + wx, ny + wy);
              const gx = this.prevIx[pIdx];
              const gy = this.prevIy[pIdx];
              bx += diff * gx;
              by += diff * gy;
              residual += Math.abs(diff);
            }
          }

          const stepX = (syy * bx - sxy * by) / det;
          const stepY = (-sxy * bx + sxx * by) / det;
          dx += stepX;
          dy += stepY;

          if (stepX * stepX + stepY * stepY < 0.01) break;
        }

        const flowMag = Math.hypot(dx, dy);
        const meanErr = residual / 25;
        const currX = px + dx;
        const currY = py + dy;

        if (
          valid &&
          Number.isFinite(currX) &&
          Number.isFinite(currY) &&
          flowMag < 24 &&
          meanErr < 32 &&
          currX >= 4 &&
          currX <= this.w - 5 &&
          currY >= 4 &&
          currY <= this.h - 5
        ) {
          const updated = {
            id: feat.id,
            x: currX,
            y: currY,
            prevX: px,
            prevY: py,
            dx,
            dy,
            age: feat.age + 1,
            score: feat.score,
            birthWx: feat.birthWx,
            birthWy: feat.birthWy,
            birthCamX: feat.birthCamX,
            birthCamY: feat.birthCamY,
          };
          surviving.push(updated);
          trackedPairs.push(updated);
        }
      }
    }

    this.trackedCount = trackedPairs.length;

    // Replenish with Shi-Tomasi corners across 8x6 spatial buckets
    const cols = 8;
    const rows = 6;
    const bucketW = this.w / cols;
    const bucketH = this.h / rows;
    const bucketCounts = new Uint8Array(cols * rows);

    for (const f of surviving) {
      const bx = clamp(Math.floor(f.x / bucketW), 0, cols - 1);
      const by = clamp(Math.floor(f.y / bucketH), 0, rows - 1);
      bucketCounts[by * cols + bx]++;
    }

    const maxFeatures = 65;
    if (surviving.length < maxFeatures) {
      const candidates = [];
      // Scan interior skipping top horizon sky band (y < 24)
      for (let by = 1; by < rows; by++) {
        for (let bx = 0; bx < cols; bx++) {
          if (bucketCounts[by * cols + bx] >= 2) continue;

          const xStart = Math.max(5, Math.floor(bx * bucketW));
          const xEnd = Math.min(this.w - 6, Math.floor((bx + 1) * bucketW));
          const yStart = Math.max(24, Math.floor(by * bucketH));
          const yEnd = Math.min(this.h - 6, Math.floor((by + 1) * bucketH));

          let bestScore = 180; // Minimum Shi-Tomasi eigenvalue threshold
          let bestX = -1;
          let bestY = -1;

          for (let y = yStart; y < yEnd; y += 2) {
            for (let x = xStart; x < xEnd; x += 2) {
              // 3x3 structure tensor
              let sxx = 0, sxy = 0, syy = 0;
              for (let wy = -1; wy <= 1; wy++) {
                const row = (y + wy) * this.w;
                for (let wx = -1; wx <= 1; wx++) {
                  const idx = row + x + wx;
                  const gx = this.currIx[idx];
                  const gy = this.currIy[idx];
                  sxx += gx * gx;
                  sxy += gx * gy;
                  syy += gy * gy;
                }
              }
              const trace = sxx + syy;
              const disc = Math.sqrt(Math.max(0, (sxx - syy) * (sxx - syy) + 4 * sxy * sxy));
              const lambdaMin = 0.5 * (trace - disc);
              if (lambdaMin > bestScore) {
                // Ensure distance from existing features
                let tooClose = false;
                for (const f of surviving) {
                  if (Math.abs(f.x - x) < 7 && Math.abs(f.y - y) < 7) {
                    tooClose = true;
                    break;
                  }
                }
                if (!tooClose) {
                  bestScore = lambdaMin;
                  bestX = x;
                  bestY = y;
                }
              }
            }
          }

          if (bestX >= 0) {
            candidates.push({ x: bestX, y: bestY, score: bestScore });
          }
        }
      }

      candidates.sort((a, b) => b.score - a.score);
      const cosT = Math.cos(this.pose.theta);
      const sinT = Math.sin(this.pose.theta);
      for (const c of candidates) {
        if (surviving.length >= maxFeatures) break;
        const gBirth = this._projectPixelToGround(c.x, c.y);
        const bWx = gBirth ? this.pose.x + gBirth.fwd * cosT - gBirth.left * sinT : null;
        const bWy = gBirth ? this.pose.y + gBirth.fwd * sinT + gBirth.left * cosT : null;
        surviving.push({
          id: this.nextFeatureId++,
          x: c.x,
          y: c.y,
          prevX: c.x,
          prevY: c.y,
          dx: 0,
          dy: 0,
          age: 1,
          score: c.score,
          birthWx: bWx,
          birthWy: bWy,
          birthCamX: this.pose.x,
          birthCamY: this.pose.y,
        });
      }
    }

    this.features = surviving;
    return trackedPairs;
  }

  /**
   * Projects image pixel (u, v) to ground-plane camera-relative metric coords (fwd, left).
   * Returns null if ray points above horizon or too far (> 2.8m).
   */
  _projectPixelToGround(u, v) {
    const xc = (u - this.cx) / this.fx;
    const yc = (v - this.cy) / this.fy;
    const cosP = Math.cos(CAM_PITCH_DOWN);
    const sinP = Math.sin(CAM_PITCH_DOWN);

    const rayFwd = cosP - yc * sinP;
    const rayUp = -sinP - yc * cosP;
    const rayLeft = -xc;

    if (rayUp >= -0.045) return null; // Above or too close to horizon
    const t = CAM_HEIGHT / -rayUp;
    const fwd = t * rayFwd;
    const left = t * rayLeft;
    if (fwd < 0.08 || fwd > 2.6) return null;
    return { fwd, left };
  }

  /**
   * Predicts pixel (u, v) from camera-relative 3D point (fwd, left, upRelativeGround).
   */
  _projectLocal3DToPixel(fwd, left, worldZ) {
    const dz = worldZ - CAM_HEIGHT;
    const cosP = Math.cos(CAM_PITCH_DOWN);
    const sinP = Math.sin(CAM_PITCH_DOWN);
    const zc = fwd * cosP - dz * sinP;
    if (zc <= 0.05) return null;
    const xc = -left;
    const yc = -fwd * sinP - dz * cosP;
    return {
      u: this.cx + this.fx * (xc / zc),
      v: this.cy + this.fy * (yc / zc),
      zc,
    };
  }

  /**
   * 6-State Visual-Inertial Extended Kalman Filter update.
   */
  _updateVIO(trackedPairs, imuSample, controlPrior, dt) {
    const useImu = Boolean(this.sensorConfig?.nx1Imu);
    const useCam = Boolean(this.sensorConfig?.nx1Camera);

    // When IMU is disabled, estimate yaw rate from visual horizontal optical flow or fallback prior
    let omegaVisualOnly = 0;
    if (!useImu && useCam && trackedPairs.length >= 4) {
      const omegas = [];
      for (const f of trackedPairs) {
        if (Math.abs(f.dx) < 16) {
          omegas.push(((f.x - f.prevX) / this.fx) / dt);
        }
      }
      if (omegas.length >= 3) {
        omegas.sort((a, b) => a - b);
        omegaVisualOnly = omegas[omegas.length >> 1];
      }
    }

    // 1. Stationary Zero-Velocity Update (ZUPT) & Online IMU Gyro Bias Calibration
    // Check BEFORE integrating noisy IMU/accel/compass samples so the map & pose stay rock-solid when parked!
    const vPrior = controlPrior ? controlPrior.v : this.pose.v;
    const omegaPrior = controlPrior ? (controlPrior.omega || 0) : 0;
    let medFlowMag = 0;
    if (trackedPairs.length >= 4) {
      const mags = trackedPairs.map((f) => Math.hypot(f.dx, f.dy)).sort((a, b) => a - b);
      medFlowMag = mags[mags.length >> 1];
    }
    const isStationary =
      Math.abs(vPrior) < 0.012 &&
      Math.abs(omegaPrior) < 0.02 &&
      Math.abs(this.pose.v) < 0.025 &&
      (trackedPairs.length < 4 || medFlowMag < 0.16);

    if (isStationary) {
      this.pose.v = 0;
      this.inlierFlowCount = 0;
      this.lastCompassInnovationDeg = 0;
      if (imuSample?.gyro?.z !== undefined) {
        this.pose.bOmega = 0.96 * this.pose.bOmega + 0.04 * imuSample.gyro.z;
      }
      return;
    }

    const omegaImu = useImu
      ? (imuSample?.gyro?.z || 0) - this.pose.bOmega
      : (useCam ? omegaVisualOnly : omegaPrior * 0.85);
    const accelX = useImu ? (imuSample?.accel?.x || 0) : 0;

    // EKF Prediction using IMU (if enabled) + wheel/ESC speed prior
    const vPred = useImu
      ? 0.72 * (this.pose.v + accelX * dt * 0.35) + 0.28 * vPrior
      : 0.82 * this.pose.v + 0.18 * vPrior;
    const dTheta = omegaImu * dt;
    const midTheta = this.pose.theta + 0.5 * dTheta;

    this.pose.x += vPred * Math.cos(midTheta) * dt;
    this.pose.y += vPred * Math.sin(midTheta) * dt;
    this.pose.theta = wrapAngle(this.pose.theta + dTheta);
    this.pose.v = vPred;

    // Grow pose covariance (grows faster when IMU is disabled)
    const imuMult = useImu ? 1.0 : 2.8;
    this.P[0] += 0.002 * dt * imuMult;
    this.P[7] += 0.002 * dt * imuMult;
    this.P[14] += 0.001 * dt * imuMult;
    this.P[21] += 0.02 * dt * imuMult;

    // 1B. Bluefox NX1 3-Axis Magnetometer / Geomagnetic Compass Heading EKF Fusion
    // Bounds long-term yaw drift and helps disambiguate room orientation even under wheel slip
    const useCompass = Boolean(this.sensorConfig?.nx1Compass);
    if (
      useCompass &&
      imuSample &&
      typeof imuSample.compassHeadingRad === 'number' &&
      Number.isFinite(imuSample.compassHeadingRad)
    ) {
      if (this.compassDeclinationOffset === null) {
        this.compassDeclinationOffset = wrapAngle(this.pose.theta - imuSample.compassHeadingRad);
      }
      const measTheta = wrapAngle(imuSample.compassHeadingRad + this.compassDeclinationOffset);
      this.lastCompassHeadingDeg = (((measTheta * 180) / Math.PI) % 360 + 360) % 360;

      const innovTheta = wrapAngle(measTheta - this.pose.theta);
      this.lastCompassInnovationDeg = (innovTheta * 180) / Math.PI;

      // Reject sudden indoor ferromagnetic spikes (> 38 deg transient), otherwise apply Kalman yaw update
      if (Math.abs(innovTheta) < 0.66) {
        const accRad = ((imuSample.compassAccuracyDeg || 6.0) * Math.PI) / 180;
        const R_mag = Math.max(0.004, accRad * accRad);
        const P_theta = this.P[14];
        const K_mag = clamp(P_theta / (P_theta + R_mag), 0.015, 0.14);
        this.pose.theta = wrapAngle(this.pose.theta + K_mag * innovTheta);
        this.P[14] = (1 - K_mag) * P_theta;
      }
    } else {
      this.lastCompassHeadingDeg = null;
      this.lastCompassInnovationDeg = 0;
    }

    // 2. Compute Visual Odometry velocity estimate from ground-plane KLT pairs
    const vEstimates = [];
    const omegaEstimates = [];

    for (const f of trackedPairs) {
      const g0 = this._projectPixelToGround(f.prevX, f.prevY);
      const g1 = this._projectPixelToGround(f.x, f.y);
      if (!g0 || !g1) continue;

      // Ground point relative motion after compensating for IMU yaw rotation
      const cosD = Math.cos(dTheta);
      const sinD = Math.sin(dTheta);
      // Point in prev frame rotated into curr frame if stationary:
      // g1_rot = R(-dTheta) * g0 - [v*dt, 0]
      const g0RotFwd = g0.fwd * cosD + g0.left * sinD;
      const g0RotLeft = -g0.fwd * sinD + g0.left * cosD;

      const vSample = (g0RotFwd - g1.fwd) / dt;
      // Lateral residual should be near 0 for true ground points
      const latErr = Math.abs(g0RotLeft - g1.left);

      if (latErr < 0.045 && Math.abs(vSample) < 1.8) {
        vEstimates.push(vSample);
      }

      // Also estimate yaw rate independently from optical flow horizontal shift
      if (Math.abs(f.dx) < 14 && g0.fwd > 0.25) {
        const omegaSample = ((f.x - f.prevX) / this.fx) / dt;
        if (Math.abs(omegaSample) < 5.0) {
          omegaEstimates.push(omegaSample);
        }
      }
    }

    this.inlierFlowCount = vEstimates.length;

    // Median filter for robustness against rock/obstacle parallax outliers
    if (vEstimates.length >= 4) {
      vEstimates.sort((a, b) => a - b);
      const vVis = vEstimates[vEstimates.length >> 1];

      // Kalman velocity gain update
      const R_v = 0.035;
      const P_v = this.P[21];
      const K_v = P_v / (P_v + R_v);
      const innovV = vVis - this.pose.v;
      this.pose.v += K_v * innovV;
      this.P[21] = (1 - K_v) * P_v;

      // Gently nudge position along heading based on visual velocity correction
      const dxCorr = K_v * innovV * Math.cos(this.pose.theta) * dt;
      const dyCorr = K_v * innovV * Math.sin(this.pose.theta) * dt;
      this.pose.x += dxCorr;
      this.pose.y += dyCorr;

      // Update monocular scale factor against control prior when moving steadily
      if (Math.abs(vPrior) > 0.12 && Math.abs(vVis) > 0.06) {
        const ratio = clamp(vPrior / vVis, 0.75, 1.35);
        this.pose.scale = 0.96 * this.pose.scale + 0.04 * ratio;
      }
    }
  }

  _worldToGrid(wx, wy) {
    const gx = Math.floor((wx - this.gridOriginX + MAP_HALF_M) / GRID_RES_M);
    const gy = Math.floor((wy - this.gridOriginY + MAP_HALF_M) / GRID_RES_M);
    return {
      gx: clamp(gx, 0, GRID_DIM - 1),
      gy: clamp(gy, 0, GRID_DIM - 1),
      inBounds: gx >= 0 && gx < GRID_DIM && gy >= 0 && gy < GRID_DIM,
    };
  }

  _gridToWorld(gx, gy) {
    return {
      x: this.gridOriginX - MAP_HALF_M + (gx + 0.5) * GRID_RES_M,
      y: this.gridOriginY - MAP_HALF_M + (gy + 0.5) * GRID_RES_M,
    };
  }

  _expandExploredBounds(wx, wy) {
    if (wx < this.exploredBounds.minX) this.exploredBounds.minX = wx;
    if (wx > this.exploredBounds.maxX) this.exploredBounds.maxX = wx;
    if (wy < this.exploredBounds.minY) this.exploredBounds.minY = wy;
    if (wy > this.exploredBounds.maxY) this.exploredBounds.maxY = wy;
  }

  _addLogOdds(wx, wy, delta, worldZ = null, tierMask = 0) {
    const { gx, gy, inBounds } = this._worldToGrid(wx, wy);
    if (!inBounds) return;
    const idx = gy * GRID_DIM + gx;
    this.logOdds[idx] = clamp(this.logOdds[idx] + delta, -3.5, 4.5);
    if (delta > 0 && worldZ !== null && worldZ > 0.015) {
      if (worldZ > this.maxHeightGrid[idx]) {
        this.maxHeightGrid[idx] = worldZ;
      }
      if (worldZ < this.minHeightGrid[idx]) {
        this.minHeightGrid[idx] = worldZ;
      }
      if (tierMask > 0) {
        this.tierMaskGrid[idx] |= tierMask;
      }
    }
    this._expandExploredBounds(wx, wy);
  }

  /**
   * Automatically shifts the 16m x 16m occupancy & 3D elevation grids if the truck drives
   * within 2.0m of the window edge, allowing unbounded multi-room/outdoor mapping.
   */
  _checkAndShiftGridOrigin() {
    const margin = MAP_HALF_M - 2.0;
    const dx = this.pose.x - this.gridOriginX;
    const dy = this.pose.y - this.gridOriginY;
    const shiftX = Math.abs(dx) > margin ? Math.sign(dx) * 4.0 : 0;
    const shiftY = Math.abs(dy) > margin ? Math.sign(dy) * 4.0 : 0;
    if (shiftX === 0 && shiftY === 0) return;

    const shiftCellsX = Math.round(shiftX / GRID_RES_M);
    const shiftCellsY = Math.round(shiftY / GRID_RES_M);
    const nextGrid = new Float32Array(GRID_DIM * GRID_DIM);
    const nextMaxZ = new Float32Array(GRID_DIM * GRID_DIM);
    const nextMinZ = new Float32Array(GRID_DIM * GRID_DIM).fill(99.0);
    const nextTier = new Uint8Array(GRID_DIM * GRID_DIM);

    for (let ny = 0; ny < GRID_DIM; ny++) {
      const oy = ny + shiftCellsY;
      if (oy < 0 || oy >= GRID_DIM) continue;
      for (let nx = 0; nx < GRID_DIM; nx++) {
        const ox = nx + shiftCellsX;
        if (ox < 0 || ox >= GRID_DIM) continue;
        const nIdx = ny * GRID_DIM + nx;
        const oIdx = oy * GRID_DIM + ox;
        nextGrid[nIdx] = this.logOdds[oIdx];
        nextMaxZ[nIdx] = this.maxHeightGrid[oIdx];
        nextMinZ[nIdx] = this.minHeightGrid[oIdx];
        nextTier[nIdx] = this.tierMaskGrid[oIdx];
      }
    }
    this.logOdds = nextGrid;
    this.maxHeightGrid = nextMaxZ;
    this.minHeightGrid = nextMinZ;
    this.tierMaskGrid = nextTier;
    this.gridOriginX += shiftCellsX * GRID_RES_M;
    this.gridOriginY += shiftCellsY * GRID_RES_M;
  }

  setMapViewMode(mode) {
    this.mapView.mode = mode;
  }

  setMap3DMode(enabled) {
    this.mapView.is3D = Boolean(enabled);
  }

  orbit3DMapByPixels(dPx, dPy) {
    this.mapView.orbitYaw = wrapAngle(this.mapView.orbitYaw - dPx * 0.0085);
    this.mapView.orbitPitch = clamp(this.mapView.orbitPitch + dPy * 0.0075, 0.16, 1.42);
  }

  zoomMap(factor, anchorCanvasX = null, anchorCanvasY = null, width = 520, height = 520) {
    const oldSpan = this.mapView.spanM;
    const newSpan = clamp(oldSpan * factor, 1.8, 16.0);
    if (!this.mapView.is3D && anchorCanvasX !== null && anchorCanvasY !== null) {
      const worldBefore = this.canvasToWorld(anchorCanvasX, anchorCanvasY, width, height);
      this.mapView.spanM = newSpan;
      const worldAfter = this.canvasToWorld(anchorCanvasX, anchorCanvasY, width, height);
      this.mapView.cx += worldBefore.x - worldAfter.x;
      this.mapView.cy += worldBefore.y - worldAfter.y;
    } else {
      this.mapView.spanM = newSpan;
    }
  }

  panMapByPixels(dPx, dPy, width = 520, height = 520) {
    this.mapView.mode = 'manual';
    const size = Math.min(width, height);
    const scale = size / this.mapView.spanM;
    if (this.mapView.is3D) {
      // Pan along the 3D camera's ground-plane right and forward axes
      const cosY = Math.cos(this.mapView.orbitYaw);
      const sinY = Math.sin(this.mapView.orbitYaw);
      const dxScreen = -dPx / scale;
      const dyScreen = dPy / scale;
      this.mapView.cx += dxScreen * cosY - dyScreen * sinY;
      this.mapView.cy += dxScreen * sinY + dyScreen * cosY;
    } else {
      this.mapView.cx -= dPx / scale;
      this.mapView.cy += dPy / scale;
    }
  }

  _updateMapCamera() {
    this._expandExploredBounds(this.pose.x, this.pose.y);
    if (this.mapView.mode === 'follow') {
      const dx = this.pose.x - this.mapView.cx;
      const dy = this.pose.y - this.mapView.cy;
      if (Math.hypot(dx, dy) > 0.003) {
        this.mapView.cx += dx * 0.16;
        this.mapView.cy += dy * 0.16;
      }
    } else if (this.mapView.mode === 'auto_fit') {
      const minX = Math.min(this.exploredBounds.minX, this.pose.x - 0.5);
      const maxX = Math.max(this.exploredBounds.maxX, this.pose.x + 0.5);
      const minY = Math.min(this.exploredBounds.minY, this.pose.y - 0.5);
      const maxY = Math.max(this.exploredBounds.maxY, this.pose.y + 0.5);
      const targetCx = (minX + maxX) * 0.5;
      const targetCy = (minY + maxY) * 0.5;
      const targetSpan = clamp(Math.max(maxX - minX, maxY - minY) + 0.70, 4.3, 15.5);

      if (Math.hypot(targetCx - this.mapView.cx, targetCy - this.mapView.cy) > 0.004) {
        this.mapView.cx += (targetCx - this.mapView.cx) * 0.12;
        this.mapView.cy += (targetCy - this.mapView.cy) * 0.12;
      }
      if (Math.abs(targetSpan - this.mapView.spanM) > 0.005) {
        this.mapView.spanM += (targetSpan - this.mapView.spanM) * 0.12;
      }
    }
  }

  /**
   * Projects the 8x8 VL53L5CX ToF zones into the Bluefox NX1 camera frame using the
   * user's extrinsic calibration parameters (yawDeg, pitchDeg, offsetMm, fovDeg).
   */
  projectToFZones(tofZones, vehiclePitch = 0, vehicleRoll = 0) {
    if (!tofZones || tofZones.length === 0) {
      this.projectedTofZones = [];
      return [];
    }

    const cal = this.tofCalibration;
    const fovRad = (cal.fovDeg * Math.PI) / 180;
    const yawRad = (cal.yawDeg * Math.PI) / 180;
    const pitchTrimRad = (cal.pitchDeg * Math.PI) / 180;
    // Camera optical frame has +Y pointing down; sensor at -15mm (below lens) is at +0.015m in camera +Y
    const offsetCamY = -(cal.offsetMm / 1000.0);

    const cosYaw = Math.cos(yawRad);
    const sinYaw = Math.sin(yawRad);
    const cosPitchTrim = Math.cos(pitchTrimRad);
    const sinPitchTrim = Math.sin(pitchTrimRad);

    const camPitchDown = CAM_PITCH_DOWN - vehiclePitch;
    const cosCP = Math.cos(camPitchDown);
    const sinCP = Math.sin(camPitchDown);
    const cosT = Math.cos(this.pose.theta);
    const sinT = Math.sin(this.pose.theta);

    const cellAngularRad = fovRad / 8;
    const projected = [];

    for (const z of tofZones) {
      const angX = ((z.col + 0.5) / 8 - 0.5) * fovRad;
      const angY = ((z.row + 0.5) / 8 - 0.5) * fovRad;
      const tx = Math.tan(angX);
      const ty = Math.tan(angY);
      const invLen = 1.0 / Math.hypot(tx, ty, 1.0);

      // 3D point in ToF sensor frame (X right, Y down, Z forward)
      const lx = z.distM * tx * invLen;
      const ly = z.distM * ty * invLen;
      const lz = z.distM * invLen;

      // Rotate by calibration Yaw (around Y) and Pitch Trim (around X)
      const rx1 = lx * cosYaw + lz * sinYaw;
      const rz1 = -lx * sinYaw + lz * cosYaw;
      const ry2 = ly * cosPitchTrim - rz1 * sinPitchTrim;
      const rz2 = ly * sinPitchTrim + rz1 * cosPitchTrim;

      // Translate by baseline offset into NX1 Camera optical frame
      const cxCam = rx1;
      const cyCam = ry2 + offsetCamY;
      const czCam = Math.max(0.05, rz2);

      // Project onto normalized camera image [0..1]
      const uPx = this.cx + this.fx * (cxCam / czCam);
      const vPx = this.cy + this.fy * (cyCam / czCam);
      const cellWPx = (this.fx * cellAngularRad) / this.w;
      const cellHPx = (this.fy * cellAngularRad) / this.h;

      // Convert calibrated camera-frame 3D point to vehicle & world frame for VSLAM mapping
      const fwd = czCam * cosCP - cyCam * sinCP;
      const upFromLens = -czCam * sinCP - cyCam * cosCP;
      const left = -cxCam;
      const worldZ = CAM_HEIGHT + upFromLens;
      const wx = this.pose.x + fwd * cosT - left * sinT;
      const wy = this.pose.y + fwd * sinT + left * cosT;

      const isObstacle = worldZ > 0.042 && z.distM < 1.65 && fwd > 0.14;

      projected.push({
        row: z.row,
        col: z.col,
        distM: z.distM,
        hitType: z.hitType,
        uNorm: uPx / this.w,
        vNorm: vPx / this.h,
        wNorm: cellWPx,
        hNorm: cellHPx,
        fwd,
        left,
        wx,
        wy,
        worldZ,
        isObstacle,
      });
    }

    this.projectedTofZones = projected;
    return projected;
  }

  /**
   * Updates 2D Occupancy Grid & Landmarks from:
   *   1. Calibrated 8x8 VL53L5CX ToF LiDAR zones (when enabled)
   *   2. Strict Horizon-Crossing Monocular Rangefinder (only neutral mineral boulders > 0.30m ahead)
   */
  _updateOccupancyAndLandmarks(
    trackedPairs,
    dt,
    tofZones = null,
    vehiclePitch = 0,
    vehicleRoll = 0,
    perimeterToF = null,
    d500Scan = null
  ) {
    const cosT = Math.cos(this.pose.theta);
    const sinT = Math.sin(this.pose.theta);

    // Always clear the 15cm footprint directly around the truck
    for (let dx = -0.14; dx <= 0.14; dx += GRID_RES_M) {
      for (let dy = -0.14; dy <= 0.14; dy += GRID_RES_M) {
        const { gx, gy, inBounds } = this._worldToGrid(this.pose.x + dx, this.pose.y + dy);
        if (inBounds) {
          this.logOdds[gy * GRID_DIM + gx] = Math.min(this.logOdds[gy * GRID_DIM + gx], -1.8);
        }
      }
    }

    const obstacleHits = [];
    const freeRayEndpoints = [];

    // 0A. Fuse LDROBOT D500 360° 12m Spinning DTOF LiDAR (Tier 3: z = 142mm + IMU pitch/roll 3D tilt sweep)
    if (this.sensorConfig?.d500Lidar360 && d500Scan && d500Scan.length > 0) {
      for (let i = 0; i < d500Scan.length; i++) {
        const ray = d500Scan[i];
        const worldAng = this.pose.theta + ray.relAngle;
        const rc = Math.cos(worldAng);
        const rs = Math.sin(worldAng);
        // Raycast free space along every 2nd ray up to 2.6m (or hit distance) for fast 60fps updates
        if (i % 2 === 0) {
          const clearDist = Math.min(2.6, ray.distM - 0.05);
          if (clearDist > 0.16) {
            freeRayEndpoints.push({
              wx: this.pose.x + clearDist * rc,
              wy: this.pose.y + clearDist * rs,
            });
          }
          for (let d = 0.14; d <= clearDist; d += GRID_RES_M * 1.5) {
            this._addLogOdds(this.pose.x + d * rc, this.pose.y + d * rs, -0.07);
          }
        }
        if (ray.hit && ray.distM < 5.5) {
          const hitX = this.pose.x + ray.distM * rc;
          const hitY = this.pose.y + ray.distM * rs;
          const rayTilt = -vehiclePitch * Math.cos(ray.relAngle) + vehicleRoll * Math.sin(ray.relAngle);
          const hitZ = ray.worldZ !== undefined
            ? ray.worldZ
            : clamp(D500_MOUNT_Z + ray.distM * Math.sin(rayTilt), 0.02, 1.35);
          obstacleHits.push({
            wx: hitX,
            wy: hitY,
            worldZ: hitZ,
            tierMask: TIER_HIGH_D500,
            strength: 0.46,
          });
        }
      }
    }

    // 0B. Fuse 4x TOF400C (VL53L1X) Low Perimeter Laser Sensors (Tier 1: z = 40mm: Front-Low 0°, Left +65°, Right -65°, Rear 180°)
    if (this.sensorConfig?.tof400c3x && perimeterToF) {
      for (const key of ['front', 'left', 'right', 'rear']) {
        const beam = perimeterToF[key];
        if (!beam) continue;
        const beamAng = this.pose.theta + beam.relAngle;
        const rc = Math.cos(beamAng);
        const rs = Math.sin(beamAng);
        const clearDist = Math.min(1.45, beam.distM - 0.05);
        if (clearDist > 0.16) {
          freeRayEndpoints.push({
            wx: this.pose.x + clearDist * rc,
            wy: this.pose.y + clearDist * rs,
          });
        }
        for (let d = 0.12; d <= clearDist; d += GRID_RES_M) {
          this._addLogOdds(this.pose.x + d * rc, this.pose.y + d * rs, -0.10);
        }
        if (beam.hit && beam.distM < 1.85) {
          const hitX = this.pose.x + beam.distM * rc;
          const hitY = this.pose.y + beam.distM * rs;
          const rayTilt = -vehiclePitch * Math.cos(beam.relAngle) + vehicleRoll * Math.sin(beam.relAngle);
          const hitZ = beam.worldZ !== undefined
            ? beam.worldZ
            : clamp(TOF400C_MOUNT_Z + beam.distM * Math.sin(rayTilt), 0.015, 1.35);
          obstacleHits.push({
            wx: hitX,
            wy: hitY,
            worldZ: hitZ,
            tierMask: TIER_LOW_40MM,
            strength: 0.55,
          });
        }
      }
    }

    // 1. Project & Fuse 8x8 VL53L5CX Multizone ToF LiDAR (Tier 2: z = 110mm, 45°x45° 3D elevation matrix)
    const projZones = this.projectToFZones(tofZones, vehiclePitch, vehicleRoll);
    if (this.tofAssistEnabled && projZones.length > 0) {
      for (const pz of projZones) {
        if (pz.fwd < 0.14 || pz.fwd > 1.65) continue;
        if (pz.isObstacle) {
          // Clear free ray up to obstacle face
          const dist = Math.hypot(pz.fwd, pz.left);
          const dirX = (pz.wx - this.pose.x) / dist;
          const dirY = (pz.wy - this.pose.y) / dist;
          const clearDist = Math.max(0.15, dist - 0.06);
          freeRayEndpoints.push({
            wx: this.pose.x + clearDist * dirX,
            wy: this.pose.y + clearDist * dirY,
          });
          for (let d = 0.15; d < clearDist; d += GRID_RES_M) {
            this._addLogOdds(this.pose.x + d * dirX, this.pose.y + d * dirY, -0.10);
          }
          if (
            Math.abs(pz.wx - this.gridOriginX) < MAP_HALF_M - 0.15 &&
            Math.abs(pz.wy - this.gridOriginY) < MAP_HALF_M - 0.15
          ) {
            // Also tag low/high tier bits if the 8x8 3D ray hits at low (< 7cm) or high (> 13cm) elevation
            let tMask = TIER_MID_8X8;
            if (pz.worldZ < 0.075) tMask |= TIER_LOW_40MM;
            if (pz.worldZ > 0.130) tMask |= TIER_HIGH_D500;
            obstacleHits.push({
              wx: pz.wx,
              wy: pz.wy,
              worldZ: clamp(pz.worldZ, 0.02, 1.35),
              tierMask: tMask,
              strength: 0.45,
            });
          }
        } else if (pz.worldZ <= 0.042 && pz.fwd < 1.35) {
          // Confirmed flat ground zone -> carve out free floor
          this._addLogOdds(pz.wx, pz.wy, -0.12);
          freeRayEndpoints.push({ wx: pz.wx, wy: pz.wy });
        }
      }
    }

    // 2. Monocular Horizon-Contact Scan (only when Bluefox NX1 Camera is enabled)
    const numCols = this.sensorConfig?.nx1Camera ? 18 : 0;
    const halfFovRad = ((CAM_FOV_H_DEG * 0.46) * Math.PI) / 180;

    const isStrictBoulderPixel = (idx) => {
      const lum = this.currGray[idx];
      const r = this.currR[idx];
      const g = this.currG[idx];
      const b = this.currB[idx];
      // Oak planks & seams have r > b * 1.35; blue rug has b > r + 4; granite boulders have r/b ~ 1.05..1.25
      const isNeutralStone = r >= b && r < b * 1.28 && Math.abs(r - g) < 18;
      return lum > 26 && lum < 112 && isNeutralStone;
    };

    for (let c = 0; c < numCols; c++) {
      const u = Math.round(12 + (c / (numCols - 1)) * (this.w - 24));
      let horizonHits = 0;
      for (let y = 24; y <= 36; y += 2) {
        if (isStrictBoulderPixel(y * this.w + u)) horizonHits++;
      }

      let maxFreeDist = 1.10;
      if (horizonHits >= 4 && !this.tofAssistEnabled) {
        let yBase = 36;
        let missCount = 0;
        for (let y = 38; y <= 88; y += 2) {
          if (isStrictBoulderPixel(y * this.w + u)) {
            yBase = y;
            missCount = 0;
          } else {
            missCount++;
            if (missCount >= 2) break;
          }
        }
        if (yBase >= 44 && yBase <= 86) {
          const gContact = this._projectPixelToGround(u, yBase);
          if (gContact && gContact.fwd > 0.30 && gContact.fwd < 1.30) {
            maxFreeDist = gContact.fwd - 0.05;
            const scaleRatio = (gContact.fwd + 0.10) / gContact.fwd;
            const wx = this.pose.x + gContact.fwd * scaleRatio * cosT - gContact.left * scaleRatio * sinT;
            const wy = this.pose.y + gContact.fwd * scaleRatio * sinT + gContact.left * scaleRatio * cosT;
            if (
              Math.abs(wx - this.gridOriginX) < MAP_HALF_M - 0.15 &&
              Math.abs(wy - this.gridOriginY) < MAP_HALF_M - 0.15
            ) {
              obstacleHits.push({
                wx,
                wy,
                worldZ: 0.12,
                tierMask: TIER_MID_8X8,
                strength: 0.38,
              });
            }
          }
        }
      }

      const gCol = this._projectPixelToGround(u, 78);
      const colAngle = gCol
        ? this.pose.theta + Math.atan2(gCol.left, gCol.fwd)
        : this.pose.theta + (-halfFovRad + (c / (numCols - 1)) * 2 * halfFovRad);
      const rc = Math.cos(colAngle);
      const rs = Math.sin(colAngle);

      let reachedDist = 0.14;
      for (let dist = 0.14; dist <= maxFreeDist; dist += GRID_RES_M) {
        const wx = this.pose.x + dist * rc;
        const wy = this.pose.y + dist * rs;
        const { gx, gy, inBounds } = this._worldToGrid(wx, wy);
        if (!inBounds) break;
        const cellIdx = gy * GRID_DIM + gx;
        if (this.logOdds[cellIdx] > 1.4) break;
        this.logOdds[cellIdx] = clamp(this.logOdds[cellIdx] - 0.08, -3.5, 4.5);
        this._expandExploredBounds(wx, wy);
        reachedDist = dist;
      }
      if (reachedDist > 0.22) {
        freeRayEndpoints.push({
          wx: this.pose.x + reachedDist * rc,
          wy: this.pose.y + reachedDist * rs,
        });
      }
    }

    // 3. Scan-to-Map ICP Pose Correction (only when vehicle is actively moving so stationary pose never slides!)
    const isVehicleMoving =
      Math.abs(this.pose.v) > 0.02 ||
      Math.abs(this.lastControlPrior?.v || 0) > 0.02 ||
      Math.abs(this.lastControlPrior?.omega || 0) > 0.03;
    if (isVehicleMoving && obstacleHits.length >= 2 && this.landmarks.length >= 4) {
      let sumDx = 0;
      let sumDy = 0;
      let matches = 0;
      for (const hit of obstacleHits) {
        let bestDist = 0.22;
        let bestLm = null;
        for (const lm of this.landmarks) {
          if (lm.obs < 3) continue;
          const d = Math.hypot(lm.x - hit.wx, lm.y - hit.wy);
          if (d < bestDist) {
            bestDist = d;
            bestLm = lm;
          }
        }
        if (bestLm) {
          sumDx += bestLm.x - hit.wx;
          sumDy += bestLm.y - hit.wy;
          matches++;
        }
      }
      if (matches >= 2) {
        // Stronger omnidirectional ICP lock when D500 360° LiDAR is active
        const icpGain = this.sensorConfig?.d500Lidar360 ? 0.18 : 0.08;
        const shiftX = (sumDx / matches) * icpGain;
        const shiftY = (sumDy / matches) * icpGain;
        this.pose.x += shiftX;
        this.pose.y += shiftY;
        for (const hit of obstacleHits) {
          hit.wx += shiftX;
          hit.wy += shiftY;
        }
        for (const ep of freeRayEndpoints) {
          ep.wx += shiftX;
          ep.wy += shiftY;
        }
      }
    }

    // 4. Integrate confirmed obstacle hits into 2D Occupancy Grid, 3D Multi-Tier Voxel Layers, Landmarks & Active Keyframe Ego-Submap
    for (const hit of obstacleHits) {
      this._addLogOdds(hit.wx, hit.wy, hit.strength, hit.worldZ ?? 0.10, hit.tierMask ?? 0);

      let merged = false;
      for (let i = this.landmarks.length - 1; i >= Math.max(0, this.landmarks.length - 60); i--) {
        const lm = this.landmarks[i];
        if (Math.hypot(lm.x - hit.wx, lm.y - hit.wy) < 0.14) {
          lm.x = 0.85 * lm.x + 0.15 * hit.wx;
          lm.y = 0.85 * lm.y + 0.15 * hit.wy;
          lm.maxZ = Math.max(lm.maxZ || 0.08, hit.worldZ || 0.08);
          lm.minZ = Math.min(lm.minZ || 0.99, hit.worldZ || 0.08);
          lm.tierMask = (lm.tierMask || 0) | (hit.tierMask || 0);
          lm.obs++;
          merged = true;
          break;
        }
      }
      if (!merged) {
        this.landmarks.push({
          x: hit.wx,
          y: hit.wy,
          maxZ: hit.worldZ || 0.10,
          minZ: hit.worldZ || 0.10,
          tierMask: hit.tierMask || 0,
          obs: 1,
        });
        if (this.landmarks.length > 260) {
          this.landmarks.shift();
        }
      }
    }

    // Attach ego-frame observations to the active keyframe submap so pose-graph optimization
    // can re-stitch and rebuild historical 2D + 3D map sections whenever a loop or scan-match closes
    this._recordEgoSubmapToActiveKeyframe(obstacleHits, freeRayEndpoints);
  }

  /**
   * Computes a 256-bit BRIEF binary descriptor (Uint32Array(8)) around pixel (u, v).
   */
  _computeBriefDescriptor(u, v) {
    const ix = clamp(Math.round(u), 5, this.w - 6);
    const iy = clamp(Math.round(v), 5, this.h - 6);
    const desc = new Uint32Array(8);

    for (let i = 0; i < 256; i++) {
      const [dx1, dy1, dx2, dy2] = BRIEF_PAIRS_256[i];
      const p1 = (iy + dy1) * this.w + (ix + dx1);
      const p2 = (iy + dy2) * this.w + (ix + dx2);
      if (this.currGray[p1] > this.currGray[p2]) {
        desc[i >>> 5] |= 1 << (i & 31);
      }
    }
    return desc;
  }

  /**
   * Extracts a 64-float illumination-normalized spatial appearance + gradient descriptor
   * over an 8x4 grid covering rows 16..104 of the 160x120 camera frame.
   */
  _extractGlobalAppearanceDescriptor() {
    const desc = new Float32Array(64);
    const cols = 8;
    const rows = 4;
    const cellW = Math.floor(this.w / cols);
    const cellH = Math.floor(88 / rows);

    for (let r = 0; r < rows; r++) {
      const y0 = 16 + r * cellH;
      for (let c = 0; c < cols; c++) {
        const x0 = c * cellW;
        let sumLum = 0;
        let sumGrad = 0;
        let count = 0;
        for (let y = y0; y < y0 + cellH; y += 2) {
          const rowOff = y * this.w;
          for (let x = x0; x < x0 + cellW; x += 2) {
            const idx = rowOff + x;
            sumLum += this.currGray[idx];
            sumGrad += Math.abs(this.currIx[idx]) + Math.abs(this.currIy[idx]);
            count++;
          }
        }
        const cellIdx = (r * cols + c) * 2;
        desc[cellIdx] = sumLum / Math.max(1, count);
        desc[cellIdx + 1] = sumGrad / Math.max(1, count);
      }
    }

    // Zero-mean and L2-normalize for lighting invariance
    let mean = 0;
    for (let i = 0; i < 64; i++) mean += desc[i];
    mean /= 64;
    let norm = 0;
    for (let i = 0; i < 64; i++) {
      desc[i] -= mean;
      norm += desc[i] * desc[i];
    }
    norm = Math.sqrt(norm) || 1;
    for (let i = 0; i < 64; i++) desc[i] /= norm;
    return desc;
  }

  _buildCurrentBriefFeatures() {
    const sorted = [...this.features].sort((a, b) => b.score - a.score).slice(0, 24);
    const list = [];
    for (const f of sorted) {
      const g = this._projectPixelToGround(f.x, f.y);
      if (!g || g.fwd > 1.8) continue;
      list.push({
        u: f.x,
        v: f.y,
        fwd: g.fwd,
        left: g.left,
        desc: this._computeBriefDescriptor(f.x, f.y),
      });
    }
    return list;
  }

  _matchBriefFeatures(currList, kfList) {
    const matches = [];
    for (const a of currList) {
      let bestDist = 256;
      let secondDist = 256;
      let bestB = null;
      for (const b of kfList) {
        let hd = 0;
        for (let w = 0; w < 8; w++) {
          hd += popcount32(a.desc[w] ^ b.desc[w]);
        }
        if (hd < bestDist) {
          secondDist = bestDist;
          bestDist = hd;
          bestB = b;
        } else if (hd < secondDist) {
          secondDist = hd;
        }
      }
      if (bestB && bestDist <= 62 && bestDist < secondDist * 0.85) {
        matches.push({ a, b: bestB, hd: bestDist });
      }
    }
    return matches;
  }

  /**
   * Creates a Keyframe Submap node with ego-frame obstacle points and 36-sector free-space rays.
   * Storing observations in the keyframe's local ego frame (lx, ly) allows historical map
   * sections that aren't currently being watched to be deformed, rotated, and re-stitched
   * into a globally consistent occupancy grid whenever pose-graph optimization runs.
   */
  _createKeyframe(globalDesc = new Float32Array(64), briefList = []) {
    const kf = {
      id: (this.keyframes.length > 0 ? this.keyframes[this.keyframes.length - 1].id : 0) + 1,
      pose: { x: this.pose.x, y: this.pose.y, theta: this.pose.theta },
      cumDist: this.cumDist,
      trailIndex: Math.max(0, this.vioTrail.length - 1),
      globalDesc,
      briefList,
      egoObstacles: [], // [{ lx, ly, strength, hits }] in keyframe local frame
      egoFreeRays: new Float32Array(36), // max cleared range (m) in 36 x 10° angular sectors around keyframe
    };
    this.keyframes.push(kf);
    if (this.keyframes.length > 160) {
      this.keyframes.shift();
    }
    return kf;
  }

  /**
   * Projects world-frame obstacle hits and free-space ray endpoints into the active keyframe's
   * local coordinate frame (lx, ly) and merges them into its submap.
   */
  _recordEgoSubmapToActiveKeyframe(obstacleHits, freeRayEndpoints) {
    if (this.keyframes.length === 0) {
      this._createKeyframe(new Float32Array(64), []);
    }
    const kf = this.keyframes[this.keyframes.length - 1];
    const cosK = Math.cos(kf.pose.theta);
    const sinK = Math.sin(kf.pose.theta);

    // 1. Update 36-sector ego free-space ray fans around keyframe
    if (freeRayEndpoints && freeRayEndpoints.length > 0) {
      for (const ep of freeRayEndpoints) {
        const dx = ep.wx - kf.pose.x;
        const dy = ep.wy - kf.pose.y;
        const lx = dx * cosK + dy * sinK;
        const ly = -dx * sinK + dy * cosK;
        const dist = Math.hypot(lx, ly);
        if (dist < 0.14 || dist > 3.2) continue;
        const ang = Math.atan2(ly, lx); // [-pi, pi]
        const sector = clamp(Math.floor(((ang + Math.PI) / (Math.PI * 2)) * 36), 0, 35);
        if (dist > kf.egoFreeRays[sector]) {
          kf.egoFreeRays[sector] = dist;
        }
      }
    }

    // 2. Merge obstacle hits into keyframe local coordinates (deduplicated within 6cm, preserving 3D height & tier bitmask)
    if (obstacleHits && obstacleHits.length > 0) {
      for (const hit of obstacleHits) {
        const dx = hit.wx - kf.pose.x;
        const dy = hit.wy - kf.pose.y;
        const lx = dx * cosK + dy * sinK;
        const ly = -dx * sinK + dy * cosK;
        if (Math.hypot(lx, ly) > 4.8) continue;
        const hitZ = hit.worldZ ?? 0.10;
        const tMask = hit.tierMask ?? 0;

        let merged = false;
        for (let i = 0; i < kf.egoObstacles.length; i++) {
          const eo = kf.egoObstacles[i];
          if (Math.hypot(eo.lx - lx, eo.ly - ly) < 0.065) {
            eo.lx = 0.80 * eo.lx + 0.20 * lx;
            eo.ly = 0.80 * eo.ly + 0.20 * ly;
            eo.maxZ = Math.max(eo.maxZ || 0.04, hitZ);
            eo.minZ = Math.min(eo.minZ || 0.99, hitZ);
            eo.tierMask = (eo.tierMask || 0) | tMask;
            eo.strength = clamp(eo.strength + hit.strength * 0.45, 0.35, 2.6);
            eo.hits = (eo.hits || 1) + 1;
            merged = true;
            break;
          }
        }
        if (!merged) {
          if (kf.egoObstacles.length < 96) {
            kf.egoObstacles.push({
              lx,
              ly,
              maxZ: hitZ,
              minZ: hitZ,
              tierMask: tMask,
              strength: clamp(hit.strength * 1.35, 0.40, 2.4),
              hits: 1,
            });
          }
        }
      }
    }
  }

  /**
   * Builds a fast 5cm-cell spatial hash index (`Map<intKey, {wx, wy}>`) of reference world
   * obstacle points so nearest-neighbor lookups in 2D ICP run in O(1) time instead of O(N_ref).
   * Also downsamples redundant points falling into the same 5cm grid cell.
   */
  _buildSpatialRefIndex(refWorldPts) {
    const cellMap = new Map();
    const dedupPts = [];
    const invCell = 1.0 / GRID_RES_M; // 20 cells/meter (5cm)
    for (let i = 0; i < refWorldPts.length; i++) {
      const p = refWorldPts[i];
      const cx = Math.floor(p.wx * invCell);
      const cy = Math.floor(p.wy * invCell);
      const key = ((cx + 4096) << 13) | ((cy + 4096) & 0x1FFF);
      if (!cellMap.has(key)) {
        cellMap.set(key, p);
        dedupPts.push(p);
      }
    }
    return { cellMap, dedupPts, invCell };
  }

  /**
   * O(1) spatial hash nearest-neighbor lookup within `maxDist` (checks up to 5x5 = 25 local 5cm cells).
   */
  _findNearestInSpatialIndex(wx, wy, spatialIndex, maxDist) {
    const { cellMap, invCell } = spatialIndex;
    const cx0 = Math.floor(wx * invCell);
    const cy0 = Math.floor(wy * invCell);
    const rCells = Math.min(4, Math.ceil(maxDist * invCell));
    let bestD2 = maxDist * maxDist;
    let bestPt = null;

    for (let dy = -rCells; dy <= rCells; dy++) {
      const cy = (cy0 + dy + 4096) & 0x1FFF;
      for (let dx = -rCells; dx <= rCells; dx++) {
        const key = ((cx0 + dx + 4096) << 13) | cy;
        const rp = cellMap.get(key);
        if (rp) {
          const ddx = rp.wx - wx;
          const ddy = rp.wy - wy;
          const d2 = ddx * ddx + ddy * ddy;
          if (d2 < bestD2) {
            bestD2 = d2;
            bestPt = rp;
          }
        }
      }
    }
    return bestPt ? { pt: bestPt, dist: Math.sqrt(bestD2) } : null;
  }

  /**
   * 2D Correlative + Point-to-Point ICP Submap Scan Matcher (Spatial-Hash Accelerated):
   * Aligns a source keyframe's ego-obstacles (around candidate pose) against a reference
   * historical submap's world-frame obstacle points in < 0.4ms using O(1) spatial grid lookups.
   */
  _matchSubmapToHistory(srcKf, refWorldPts, maxCorrespDist = 0.36, prebuiltIndex = null) {
    if (!srcKf || srcKf.egoObstacles.length < 4 || refWorldPts.length < 6) {
      return null;
    }

    const spatialIndex = prebuiltIndex || this._buildSpatialRefIndex(refWorldPts);
    if (spatialIndex.dedupPts.length < 5) return null;

    // Subsample source obstacles if > 32 points for ultra-fast real-time execution
    const srcObs = srcKf.egoObstacles.length > 32
      ? srcKf.egoObstacles.filter((_, idx) => idx % 2 === 0)
      : srcKf.egoObstacles;

    // Coarse angular search over [-16°, +16°] in 4° steps to handle heading drift
    let bestInitDTheta = 0;
    let bestInitDx = 0;
    let bestInitDy = 0;
    let bestInitInliers = 0;
    let bestInitErr = Infinity;

    for (let degStep = -16; degStep <= 16; degStep += 4) {
      const testTheta = wrapAngle(srcKf.pose.theta + (degStep * Math.PI) / 180);
      const cosT = Math.cos(testTheta);
      const sinT = Math.sin(testTheta);
      let sumDx = 0;
      let sumDy = 0;
      let sumErr = 0;
      let inliers = 0;

      for (let i = 0; i < srcObs.length; i++) {
        const eo = srcObs[i];
        const wx = srcKf.pose.x + eo.lx * cosT - eo.ly * sinT;
        const wy = srcKf.pose.y + eo.lx * sinT + eo.ly * cosT;
        const hit = this._findNearestInSpatialIndex(wx, wy, spatialIndex, maxCorrespDist);
        if (hit) {
          sumDx += hit.pt.wx - wx;
          sumDy += hit.pt.wy - wy;
          sumErr += hit.dist;
          inliers++;
        }
      }

      if (
        inliers > bestInitInliers ||
        (inliers === bestInitInliers && inliers > 0 && sumErr / inliers < bestInitErr)
      ) {
        bestInitInliers = inliers;
        bestInitErr = sumErr / Math.max(1, inliers);
        bestInitDTheta = (degStep * Math.PI) / 180;
        bestInitDx = sumDx / Math.max(1, inliers);
        bestInitDy = sumDy / Math.max(1, inliers);
      }
    }

    if (bestInitInliers < 4) return null;

    // 3-iteration 2D Rigid SVD/Closed-Form ICP Refinement (x, y, theta)
    let curX = srcKf.pose.x + bestInitDx;
    let curY = srcKf.pose.y + bestInitDy;
    let curTheta = wrapAngle(srcKf.pose.theta + bestInitDTheta);
    let finalInliers = bestInitInliers;
    let meanResidual = bestInitErr;

    for (let iter = 0; iter < 3; iter++) {
      const cosT = Math.cos(curTheta);
      const sinT = Math.sin(curTheta);
      const pairs = [];
      let sumPx = 0, sumPy = 0, sumQx = 0, sumQy = 0;
      const iterMaxD = maxCorrespDist * (iter === 0 ? 1.0 : 0.82);

      for (let i = 0; i < srcObs.length; i++) {
        const eo = srcObs[i];
        const px = curX + eo.lx * cosT - eo.ly * sinT;
        const py = curY + eo.lx * sinT + eo.ly * cosT;
        const hit = this._findNearestInSpatialIndex(px, py, spatialIndex, iterMaxD);
        if (hit) {
          pairs.push({ px, py, qx: hit.pt.wx, qy: hit.pt.wy, d: hit.dist });
          sumPx += px;
          sumPy += py;
          sumQx += hit.pt.wx;
          sumQy += hit.pt.wy;
        }
      }

      if (pairs.length < 4) break;
      const n = pairs.length;
      const cPx = sumPx / n;
      const cPy = sumPy / n;
      const cQx = sumQx / n;
      const cQy = sumQy / n;

      let sxxPlusSyy = 0;
      let sxyMinusSyx = 0;
      let errAccum = 0;
      for (let i = 0; i < n; i++) {
        const p = pairs[i];
        const dpx = p.px - cPx;
        const dpy = p.py - cPy;
        const dqx = p.qx - cQx;
        const dqy = p.qy - cQy;
        sxxPlusSyy += dpx * dqx + dpy * dqy;
        sxyMinusSyx += dpx * dqy - dpy * dqx;
        errAccum += p.d;
      }

      const dAng = clamp(Math.atan2(sxyMinusSyx, sxxPlusSyy), -0.14, 0.14);
      const cd = Math.cos(dAng);
      const sd = Math.sin(dAng);

      // Rotate keyframe center around centroid cP and translate by (cQ - cP)
      const relCx = curX - cPx;
      const relCy = curY - cPy;
      curX = cQx + (relCx * cd - relCy * sd);
      curY = cQy + (relCx * sd + relCy * cd);
      curTheta = wrapAngle(curTheta + dAng);
      finalInliers = n;
      meanResidual = errAccum / n;
    }

    const overlapRatio = finalInliers / Math.max(1, srcObs.length);
    if (finalInliers < 4 || overlapRatio < 0.35 || meanResidual > 0.22) {
      return null;
    }

    return {
      targetX: curX,
      targetY: curY,
      targetTheta: curTheta,
      errX: curX - srcKf.pose.x,
      errY: curY - srcKf.pose.y,
      errTheta: wrapAngle(curTheta - srcKf.pose.theta),
      inliers: finalInliers,
      overlapRatio,
      meanResidual,
    };
  }

  /**
   * Rebuilds the entire global 2D Occupancy Grid (`this.logOdds`) and `this.landmarks`
   * from scratch using every keyframe's stored ego-frame observations (`egoFreeRays` and
   * `egoObstacles`) transformed by each keyframe's optimized pose-graph coordinates.
   *
   * Optimized to execute in < 2ms even with 160+ keyframes so the UI never stutters.
   */
  _rebuildGlobalMapFromKeyframes() {
    if (this.keyframes.length === 0) return;

    this.logOdds.fill(0);
    this.maxHeightGrid.fill(0);
    this.minHeightGrid.fill(99.0);
    this.tierMaskGrid.fill(0);
    this.landmarks = [];
    this.exploredBounds = {
      minX: this.pose.x - 0.6,
      maxX: this.pose.x + 0.6,
      minY: this.pose.y - 0.6,
      maxY: this.pose.y + 0.6,
    };

    // When many keyframes exist, step by 1.5x cell size along free rays so total ray steps stay bounded
    const rayStep = this.keyframes.length > 45 ? GRID_RES_M * 1.5 : GRID_RES_M;
    const freeDelta = this.keyframes.length > 45 ? -0.52 : -0.42;

    // Pass 1: Carve free-space ray sectors and robot footprints for all keyframes
    for (let k = 0; k < this.keyframes.length; k++) {
      const kf = this.keyframes[k];
      // Clear 14cm footprint at keyframe pose
      for (let dx = -0.10; dx <= 0.10; dx += GRID_RES_M) {
        for (let dy = -0.10; dy <= 0.10; dy += GRID_RES_M) {
          const { gx, gy, inBounds } = this._worldToGrid(kf.pose.x + dx, kf.pose.y + dy);
          if (inBounds) {
            this.logOdds[gy * GRID_DIM + gx] = Math.min(this.logOdds[gy * GRID_DIM + gx], -1.6);
          }
        }
      }

      // Raycast the 36 angular free-space sectors stored in this keyframe's ego frame
      for (let s = 0; s < 36; s++) {
        const maxDist = kf.egoFreeRays[s];
        if (maxDist < 0.16) continue;
        const localAng = -Math.PI + ((s + 0.5) / 36) * (Math.PI * 2);
        const worldAng = kf.pose.theta + localAng;
        const rc = Math.cos(worldAng);
        const rs = Math.sin(worldAng);
        for (let d = 0.14; d <= maxDist; d += rayStep) {
          this._addLogOdds(kf.pose.x + d * rc, kf.pose.y + d * rs, freeDelta);
        }
      }
    }

    // Clear free footprint along the optimized VIO trajectory trail
    for (let i = 0; i < this.vioTrail.length; i += 2) {
      const pt = this.vioTrail[i];
      const { gx, gy, inBounds } = this._worldToGrid(pt.x, pt.y);
      if (inBounds) {
        this.logOdds[gy * GRID_DIM + gx] = Math.min(this.logOdds[gy * GRID_DIM + gx], -1.5);
      }
    }

    // Pass 2: Stamp all keyframes' ego-frame obstacles & 3D Elevation Tiers at their optimized world poses
    // using an O(1) spatial grid hash to reconstruct the deduplicated global landmark list
    const lmCellMap = new Map();
    const invLmCell = 1.0 / 0.12; // 12cm landmark clustering grid

    for (let k = 0; k < this.keyframes.length; k++) {
      const kf = this.keyframes[k];
      const cosK = Math.cos(kf.pose.theta);
      const sinK = Math.sin(kf.pose.theta);

      for (let e = 0; e < kf.egoObstacles.length; e++) {
        const eo = kf.egoObstacles[e];
        const wx = kf.pose.x + eo.lx * cosK - eo.ly * sinK;
        const wy = kf.pose.y + eo.lx * sinK + eo.ly * cosK;
        const weight = clamp((eo.strength || 0.9) * Math.min(2.2, 0.85 + 0.25 * (eo.hits || 1)), 0.75, 3.2);
        this._addLogOdds(wx, wy, weight, eo.maxZ ?? 0.10, eo.tierMask ?? 0);
        if (eo.minZ !== undefined && eo.minZ < 90) {
          const { gx, gy, inBounds } = this._worldToGrid(wx, wy);
          if (inBounds) {
            const idx = gy * GRID_DIM + gx;
            if (eo.minZ < this.minHeightGrid[idx]) this.minHeightGrid[idx] = eo.minZ;
          }
        }

        const lcx = Math.floor(wx * invLmCell);
        const lcy = Math.floor(wy * invLmCell);
        const lKey = ((lcx + 4096) << 13) | ((lcy + 4096) & 0x1FFF);
        const existingLm = lmCellMap.get(lKey);
        if (existingLm) {
          existingLm.x = 0.80 * existingLm.x + 0.20 * wx;
          existingLm.y = 0.80 * existingLm.y + 0.20 * wy;
          existingLm.maxZ = Math.max(existingLm.maxZ || 0.08, eo.maxZ || 0.08);
          existingLm.minZ = Math.min(existingLm.minZ || 0.99, eo.minZ || 0.08);
          existingLm.tierMask = (existingLm.tierMask || 0) | (eo.tierMask || 0);
          existingLm.obs += eo.hits || 1;
        } else if (this.landmarks.length < 280) {
          const newLm = {
            x: wx,
            y: wy,
            maxZ: eo.maxZ || 0.10,
            minZ: eo.minZ || 0.10,
            tierMask: eo.tierMask || 0,
            obs: Math.max(2, eo.hits || 1),
          };
          lmCellMap.set(lKey, newLm);
          this.landmarks.push(newLm);
        }
      }
    }

    this.mapStitchCount++;
  }

  /**
   * Runs a non-blocking, spatial-hash-accelerated multi-keyframe submap scan-matching pass
   * across the pose graph, relaxes all historical keyframes where overlapping sections were
   * offset, and rebuilds the global occupancy map in < 4 milliseconds (zero frame freeze!).
   */
  stitchMapNow() {
    const t0 = performance.now();
    if (this.keyframes.length < 2) {
      this._rebuildGlobalMapFromKeyframes();
      return { stitched: 0, mapStitchCount: this.mapStitchCount, elapsedMs: performance.now() - t0 };
    }

    let stitchEdges = 0;
    let maxShiftCm = 0;

    // Sample up to 16 evenly-spaced query keyframes across the trajectory so runtime is O(1)
    // regardless of whether there are 8 keyframes or 160 keyframes!
    const numKfs = this.keyframes.length;
    const step = Math.max(1, Math.floor((numKfs - 2) / 14));

    for (let i = 2; i < numKfs; i += step) {
      // Always include the latest keyframe on the final iteration
      const kfIdx = (i + step >= numKfs) ? (numKfs - 1) : i;
      const srcKf = this.keyframes[kfIdx];
      if (srcKf.egoObstacles.length < 4) continue;

      // Gather reference world obstacle points from older keyframes within 2.2m
      const refPts = [];
      let anchorKf = null;
      let bestDist = Infinity;
      for (let j = 0; j < kfIdx - 1; j++) {
        const oldKf = this.keyframes[j];
        // Require path separation >= 0.65m or non-adjacent index so we align distinct passes
        if (srcKf.cumDist - oldKf.cumDist < 0.45 && kfIdx - j < 3) continue;
        const dKf = Math.hypot(srcKf.pose.x - oldKf.pose.x, srcKf.pose.y - oldKf.pose.y);
        if (dKf > 2.2) continue;
        if (dKf < bestDist && oldKf.egoObstacles.length >= 4) {
          bestDist = dKf;
          anchorKf = oldKf;
        }
        const cosO = Math.cos(oldKf.pose.theta);
        const sinO = Math.sin(oldKf.pose.theta);
        for (let e = 0; e < oldKf.egoObstacles.length; e++) {
          const eo = oldKf.egoObstacles[e];
          refPts.push({
            wx: oldKf.pose.x + eo.lx * cosO - eo.ly * sinO,
            wy: oldKf.pose.y + eo.lx * sinO + eo.ly * cosO,
          });
        }
      }

      if (refPts.length < 6 || !anchorKf) continue;
      const spatialIndex = this._buildSpatialRefIndex(refPts);
      const match = this._matchSubmapToHistory(srcKf, refPts, 0.38, spatialIndex);
      if (!match) continue;

      const corrM = Math.hypot(match.errX, match.errY);
      const corrDeg = (Math.abs(match.errTheta) * 180) / Math.PI;
      if (corrM < 0.015 && corrDeg < 0.8) continue;

      const errX = clamp(match.errX * 0.85, -0.35, 0.35);
      const errY = clamp(match.errY * 0.85, -0.35, 0.35);
      const errTheta = clamp(match.errTheta * 0.85, -0.25, 0.25);

      // Propagate rigid correction across pose graph from anchorKf through srcKf and downstream nodes
      const spanDist = Math.max(0.15, srcKf.cumDist - anchorKf.cumDist);
      for (let k = 0; k < this.keyframes.length; k++) {
        const kf = this.keyframes[k];
        if (kf.cumDist <= anchorKf.cumDist) continue;
        const w = kf.cumDist >= srcKf.cumDist
          ? 1.0
          : clamp((kf.cumDist - anchorKf.cumDist) / spanDist, 0, 1);
        const dxP = kf.pose.x - srcKf.pose.x;
        const dyP = kf.pose.y - srcKf.pose.y;
        const dAng = errTheta * w;
        const cd = Math.cos(dAng);
        const sd = Math.sin(dAng);
        kf.pose.x = srcKf.pose.x + (dxP * cd - dyP * sd) + errX * w;
        kf.pose.y = srcKf.pose.y + (dxP * sd + dyP * cd) + errY * w;
        kf.pose.theta = wrapAngle(kf.pose.theta + dAng);
      }

      // Relax VIO trajectory trail
      const startTrailIdx = clamp(anchorKf.trailIndex, 0, this.vioTrail.length - 1);
      const trailSpan = Math.max(1, srcKf.trailIndex - startTrailIdx);
      for (let tIdx = startTrailIdx; tIdx < this.vioTrail.length; tIdx++) {
        const w = tIdx >= srcKf.trailIndex ? 1.0 : clamp((tIdx - startTrailIdx) / trailSpan, 0, 1);
        this.vioTrail[tIdx].x += errX * w;
        this.vioTrail[tIdx].y += errY * w;
      }

      this.pose.x += errX;
      this.pose.y += errY;
      this.pose.theta = wrapAngle(this.pose.theta + errTheta);

      stitchEdges++;
      maxShiftCm = Math.max(maxShiftCm, corrM * 100);
    }

    this._rebuildGlobalMapFromKeyframes();
    const elapsedMs = performance.now() - t0;

    if (stitchEdges > 0) {
      const lastKf = this.keyframes[this.keyframes.length - 1];
      const firstKf = this.keyframes[0];
      const closureRecord = {
        id: this.loopClosures.length + 1,
        fromId: firstKf.id,
        toId: lastKf.id,
        x0: firstKf.pose.x,
        y0: firstKf.pose.y,
        x1: this.pose.x,
        y1: this.pose.y,
        corrCm: maxShiftCm,
        cumDist: this.cumDist,
        mode: 'SUBMAP_ICP',
        elapsedMs,
      };
      this.loopClosures.push(closureRecord);
      this.lastLoopClosure = closureRecord;
      this.lastMapStitch = closureRecord;
      this.loopClosureBannerTimer = 2.6;
    }
    return { stitched: stitchEdges, maxShiftCm, mapStitchCount: this.mapStitchCount, elapsedMs };
  }

  /**
   * Keyframe Place Recognition, 2D Submap Scan-Matching & Pose-Graph Loop Closure Backend:
   *   1. Inserts keyframes every ~0.26m or ~25 deg, storing local ego-frame obstacle & free-ray submaps
   *   2. Searches older keyframes separated by >= 0.85m path length
   *   3. Dual-mode verification:
   *      - Visual Place Recognition (Global Appearance Cosine + BRIEF-256 Hamming matches)
   *      - 2D Geometric Submap ICP Scan Matching (aligns overlapping offset walls/boulders even from opposite viewing angles)
   *   4. Performs Pose-Graph trajectory relaxation AND calls `_rebuildGlobalMapFromKeyframes()`
   *      so unwatched, previously mapped areas visibly shift, rotate, and stitch together.
   */
  _updateKeyframesAndLoopClosure(dt) {
    if (this.loopClosureBannerTimer > 0) {
      this.loopClosureBannerTimer = Math.max(0, this.loopClosureBannerTimer - dt);
    }

    const lastKf = this.keyframes[this.keyframes.length - 1];
    const distFromLast = lastKf
      ? Math.hypot(this.pose.x - lastKf.pose.x, this.pose.y - lastKf.pose.y)
      : Infinity;
    const angFromLast = lastKf
      ? Math.abs(wrapAngle(this.pose.theta - lastKf.pose.theta))
      : Infinity;

    const hasSensorForKf =
      this.trackedCount >= 10 ||
      (this.sensorConfig?.d500Lidar360 && this.lastD500Scan?.length > 0) ||
      this.sensorConfig?.frontTof8x8 ||
      this.sensorConfig?.tof400c3x;
    const shouldInsertKf =
      hasSensorForKf && (distFromLast >= 0.26 || angFromLast >= 0.44);

    this._loopCheckTimer += dt;
    if (!shouldInsertKf && this._loopCheckTimer < 0.40) return;
    this._loopCheckTimer = 0;

    const globalDesc = this.sensorConfig?.nx1Camera
      ? this._extractGlobalAppearanceDescriptor()
      : new Float32Array(64);
    const briefList = this.sensorConfig?.nx1Camera
      ? this._buildCurrentBriefFeatures()
      : [];

    const prevKf = lastKf;
    let currentKf = lastKf;
    if (shouldInsertKf) {
      currentKf = this._createKeyframe(globalDesc, briefList);
    }

    // Evaluate Submap Scan-Matching & Visual Loop Closure on the completed keyframe (or active keyframe)
    const queryKf = (shouldInsertKf && prevKf && prevKf.egoObstacles.length >= 4) ? prevKf : currentKf;
    if (!queryKf || this.keyframes.length < 3) return;

    // Avoid re-closing the exact same loop within 0.45m of last closure
    if (this.lastLoopClosure && this.cumDist - this.lastLoopClosure.cumDist < 0.45) {
      return;
    }

    let bestCandidate = null;
    let bestScore = 0;
    let bestMatches = [];
    let bestSubmapMatch = null;

    // Collect historical reference obstacles from older keyframes separated by >= 0.85m of travel
    const refWorldPts = [];
    for (let i = 0; i < this.keyframes.length - 2; i++) {
      const kf = this.keyframes[i];
      const pathSep = queryKf.cumDist - kf.cumDist;
      if (pathSep < 0.85) continue;

      const spatialDist = Math.hypot(queryKf.pose.x - kf.pose.x, queryKf.pose.y - kf.pose.y);
      if (spatialDist > 2.2) continue;

      // Accumulate older keyframe obstacles for 2D Geometric Submap ICP
      const cosK = Math.cos(kf.pose.theta);
      const sinK = Math.sin(kf.pose.theta);
      for (const eo of kf.egoObstacles) {
        refWorldPts.push({
          wx: kf.pose.x + eo.lx * cosK - eo.ly * sinK,
          wy: kf.pose.y + eo.lx * sinK + eo.ly * cosK,
          kf,
        });
      }

      // Visual Place Recognition check (when camera is enabled and viewing direction is comparable)
      const headingDiff = Math.abs(wrapAngle(queryKf.pose.theta - kf.pose.theta));
      if (this.sensorConfig?.nx1Camera && spatialDist <= 0.85 && headingDiff <= 0.95) {
        let dot = 0;
        for (let k = 0; k < 64; k++) {
          dot += globalDesc[k] * kf.globalDesc[k];
        }
        const matches = this._matchBriefFeatures(briefList, kf.briefList);
        const combinedScore = dot + matches.length * 0.035;

        if ((dot >= 0.72 && matches.length >= 3) || dot >= 0.84) {
          if (combinedScore > bestScore) {
            bestScore = combinedScore;
            bestCandidate = kf;
            bestMatches = matches;
          }
        }
      }
    }

    // Run 2D Geometric Submap-to-Submap Scan Matching (works regardless of camera heading!)
    if (queryKf.egoObstacles.length >= 5 && refWorldPts.length >= 8) {
      const submapMatch = this._matchSubmapToHistory(queryKf, refWorldPts, 0.36);
      if (
        submapMatch &&
        submapMatch.inliers >= 5 &&
        submapMatch.overlapRatio >= 0.42 &&
        (Math.hypot(submapMatch.errX, submapMatch.errY) >= 0.025 ||
          Math.abs(submapMatch.errTheta) >= 0.02)
      ) {
        bestSubmapMatch = submapMatch;
        if (!bestCandidate) {
          // Pick the closest historical keyframe that contributed to refWorldPts
          let minD = Infinity;
          for (let i = 0; i < this.keyframes.length - 2; i++) {
            const kf = this.keyframes[i];
            if (queryKf.cumDist - kf.cumDist < 0.85) continue;
            const d = Math.hypot(queryKf.pose.x - kf.pose.x, queryKf.pose.y - kf.pose.y);
            if (d < minD) {
              minD = d;
              bestCandidate = kf;
            }
          }
        }
      }
    }

    if (!bestCandidate) return;

    let errX = 0;
    let errY = 0;
    let errTheta = 0;
    let closureMode = 'VISUAL_BRIEF';

    if (bestSubmapMatch) {
      // Geometric Submap ICP gives exact 2D translation + rotation alignment of walls & boulders
      errX = clamp(bestSubmapMatch.errX * 0.80, -0.28, 0.28);
      errY = clamp(bestSubmapMatch.errY * 0.80, -0.28, 0.28);
      errTheta = clamp(bestSubmapMatch.errTheta * 0.75, -0.22, 0.22);
      closureMode = 'SUBMAP_ICP';
    } else {
      // Visual BRIEF + Keyframe Anchor alignment
      let estTargetX = bestCandidate.pose.x;
      let estTargetY = bestCandidate.pose.y;
      const estTargetTheta = bestCandidate.pose.theta;

      if (bestMatches.length >= 3) {
        const cosKf = Math.cos(bestCandidate.pose.theta);
        const sinKf = Math.sin(bestCandidate.pose.theta);
        const cosCurr = Math.cos(queryKf.pose.theta);
        const sinCurr = Math.sin(queryKf.pose.theta);
        let sumShiftX = 0;
        let sumShiftY = 0;
        for (const m of bestMatches) {
          const wxKf = bestCandidate.pose.x + m.b.fwd * cosKf - m.b.left * sinKf;
          const wyKf = bestCandidate.pose.y + m.b.fwd * sinKf + m.b.left * cosKf;
          const relCurrX = m.a.fwd * cosCurr - m.a.left * sinCurr;
          const relCurrY = m.a.fwd * sinCurr + m.a.left * cosCurr;
          sumShiftX += wxKf - relCurrX;
          sumShiftY += wyKf - relCurrY;
        }
        estTargetX = 0.65 * (sumShiftX / bestMatches.length) + 0.35 * queryKf.pose.x;
        estTargetY = 0.65 * (sumShiftY / bestMatches.length) + 0.35 * queryKf.pose.y;
      } else {
        estTargetX = 0.35 * bestCandidate.pose.x + 0.65 * queryKf.pose.x;
        estTargetY = 0.35 * bestCandidate.pose.y + 0.65 * queryKf.pose.y;
      }

      errX = clamp(estTargetX - queryKf.pose.x, -0.22, 0.22);
      errY = clamp(estTargetY - queryKf.pose.y, -0.22, 0.22);
      errTheta = clamp(wrapAngle(estTargetTheta - queryKf.pose.theta) * 0.30, -0.18, 0.18);
    }

    // 1. Pose-Graph Trajectory Relaxation across vioTrail & all intermediate keyframes
    const startTrailIdx = clamp(bestCandidate.trailIndex, 0, this.vioTrail.length - 1);
    const trailSpan = Math.max(1, this.vioTrail.length - 1 - startTrailIdx);
    for (let tIdx = startTrailIdx; tIdx < this.vioTrail.length; tIdx++) {
      const w = (tIdx - startTrailIdx) / trailSpan;
      this.vioTrail[tIdx].x += errX * w;
      this.vioTrail[tIdx].y += errY * w;
    }

    const distSpan = Math.max(0.1, queryKf.cumDist - bestCandidate.cumDist);
    for (const kf of this.keyframes) {
      if (kf.cumDist > bestCandidate.cumDist) {
        const w = clamp((kf.cumDist - bestCandidate.cumDist) / distSpan, 0, 1);
        const dxP = kf.pose.x - queryKf.pose.x;
        const dyP = kf.pose.y - queryKf.pose.y;
        const dAng = errTheta * w;
        const cd = Math.cos(dAng);
        const sd = Math.sin(dAng);
        kf.pose.x = queryKf.pose.x + (dxP * cd - dyP * sd) + errX * w;
        kf.pose.y = queryKf.pose.y + (dxP * sd + dyP * cd) + errY * w;
        kf.pose.theta = wrapAngle(kf.pose.theta + dAng);
      }
    }

    // 2. Apply correction to current EKF pose & shrink uncertainty covariance P
    this.pose.x += errX;
    this.pose.y += errY;
    this.pose.theta = wrapAngle(this.pose.theta + errTheta);
    this.P[0] *= 0.45;
    this.P[7] *= 0.45;
    this.P[14] *= 0.50;

    // 3. Rebuild the Global Occupancy Map & Landmarks from all optimized Keyframe Submaps!
    // Unwatched historical map regions now deform, rotate, and stitch cleanly into alignment.
    this._rebuildGlobalMapFromKeyframes();

    const closureRecord = {
      id: this.loopClosures.length + 1,
      fromId: bestCandidate.id,
      toId: queryKf.id,
      x0: bestCandidate.pose.x,
      y0: bestCandidate.pose.y,
      x1: queryKf.pose.x,
      y1: queryKf.pose.y,
      corrCm: Math.hypot(errX, errY) * 100,
      cumDist: this.cumDist,
      mode: closureMode,
    };
    this.loopClosures.push(closureRecord);
    this.lastLoopClosure = closureRecord;
    this.lastMapStitch = closureRecord;
    this.loopClosureBannerTimer = 2.4;
  }

  /**
   * Builds an inflated traversal costmap (0 = free, 1 = clearance margin, 2 = blocked)
   */
  _buildInflatedCostmap(inflateCells = 3) {
    const cost = new Uint8Array(GRID_DIM * GRID_DIM);
    const wallMargin = 2;

    for (let y = 0; y < GRID_DIM; y++) {
      for (let x = 0; x < GRID_DIM; x++) {
        if (x < wallMargin || x >= GRID_DIM - wallMargin || y < wallMargin || y >= GRID_DIM - wallMargin) {
          cost[y * GRID_DIM + x] = 2;
          continue;
        }
        if (this.logOdds[y * GRID_DIM + x] > 0.75) {
          for (let dy = -inflateCells; dy <= inflateCells; dy++) {
            for (let dx = -inflateCells; dx <= inflateCells; dx++) {
              const nx = x + dx;
              const ny = y + dy;
              if (nx < 0 || nx >= GRID_DIM || ny < 0 || ny >= GRID_DIM) continue;
              const d = Math.hypot(dx, dy);
              if (d <= inflateCells) {
                cost[ny * GRID_DIM + nx] = 2;
              } else if (d <= inflateCells + 1.5 && cost[ny * GRID_DIM + nx] < 1) {
                cost[ny * GRID_DIM + nx] = 1;
              }
            }
          }
        }
      }
    }
    return cost;
  }

  _findNearestFreeCell(gx, gy, cost) {
    if (cost[gy * GRID_DIM + gx] < 2) return { gx, gy };
    for (let r = 1; r <= 10; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          const nx = clamp(gx + dx, 1, GRID_DIM - 2);
          const ny = clamp(gy + dy, 1, GRID_DIM - 2);
          if (cost[ny * GRID_DIM + nx] < 2) {
            return { gx: nx, gy: ny };
          }
        }
      }
    }
    return { gx, gy };
  }

  _hasLineOfSight(a, b, cost) {
    const steps = Math.max(2, Math.ceil(Math.hypot(b.x - a.x, b.y - a.y) / (GRID_RES_M * 0.5)));
    for (let i = 1; i < steps; i++) {
      const t = i / steps;
      const { gx, gy } = this._worldToGrid(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
      if (cost[gy * GRID_DIM + gx] >= 2) return false;
    }
    return true;
  }

  /**
   * Plans an obstacle-aware A* path from the current VIO pose to (goalX, goalY).
   */
  planPathTo(goalX, goalY) {
    const minX = this.gridOriginX - MAP_HALF_M + 0.20;
    const maxX = this.gridOriginX + MAP_HALF_M - 0.20;
    const minY = this.gridOriginY - MAP_HALF_M + 0.20;
    const maxY = this.gridOriginY + MAP_HALF_M - 0.20;
    const clampedX = clamp(goalX, minX, maxX);
    const clampedY = clamp(goalY, minY, maxY);
    this.goal = { x: clampedX, y: clampedY };
    this.goalReached = false;
    this.autonomyActive = true;

    const cost = this._buildInflatedCostmap(3);
    const startRaw = this._worldToGrid(this.pose.x, this.pose.y);
    const goalRaw = this._worldToGrid(clampedX, clampedY);

    // Ensure robot start cell is always traversable so A* never gets trapped on own footprint
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        const sx = clamp(startRaw.gx + dx, 0, GRID_DIM - 1);
        const sy = clamp(startRaw.gy + dy, 0, GRID_DIM - 1);
        cost[sy * GRID_DIM + sx] = 0;
      }
    }

    const goalCell = this._findNearestFreeCell(goalRaw.gx, goalRaw.gy, cost);
    const goalWorld = this._gridToWorld(goalCell.gx, goalCell.gy);
    // Keep this.goal at the exact clicked (clampedX, clampedY) so the target reticle
    // stays pinned to the exact pixel the user clicked.

    const total = GRID_DIM * GRID_DIM;
    const gScore = new Float32Array(total).fill(Infinity);
    const cameFrom = new Int32Array(total).fill(-1);
    const closed = new Uint8Array(total);

    const startIdx = startRaw.gy * GRID_DIM + startRaw.gx;
    const goalIdx = goalCell.gy * GRID_DIM + goalCell.gx;
    gScore[startIdx] = 0;

    const open = new MinHeap();
    open.push({
      idx: startIdx,
      gx: startRaw.gx,
      gy: startRaw.gy,
      f: Math.hypot(goalCell.gx - startRaw.gx, goalCell.gy - startRaw.gy),
    });

    const dirs = [
      [1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
      [1, 1, 1.4142], [1, -1, 1.4142], [-1, 1, 1.4142], [-1, -1, 1.4142],
    ];

    let found = false;
    while (open.size > 0) {
      const curr = open.pop();
      if (curr.idx === goalIdx) {
        found = true;
        break;
      }
      if (closed[curr.idx]) continue;
      closed[curr.idx] = 1;

      for (const [dx, dy, stepCost] of dirs) {
        const nx = curr.gx + dx;
        const ny = curr.gy + dy;
        if (nx < 0 || nx >= GRID_DIM || ny < 0 || ny >= GRID_DIM) continue;
        const nIdx = ny * GRID_DIM + nx;
        if (closed[nIdx] || cost[nIdx] >= 2) continue;

        const clearancePenalty = cost[nIdx] === 1 ? 0.65 : 0;
        const tentativeG = gScore[curr.idx] + stepCost + clearancePenalty;
        if (tentativeG < gScore[nIdx]) {
          gScore[nIdx] = tentativeG;
          cameFrom[nIdx] = curr.idx;
          const h = Math.hypot(goalCell.gx - nx, goalCell.gy - ny);
          open.push({ idx: nIdx, gx: nx, gy: ny, f: tentativeG + h });
        }
      }
    }

    if (!found) {
      this.plannedPath = [{ x: this.pose.x, y: this.pose.y }, { x: clampedX, y: clampedY }];
      return this.plannedPath;
    }

    // Reconstruct and string-pull smooth path
    const rawPts = [];
    let trace = goalIdx;
    while (trace !== -1) {
      const gx = trace % GRID_DIM;
      const gy = Math.floor(trace / GRID_DIM);
      rawPts.push(this._gridToWorld(gx, gy));
      if (trace === startIdx) break;
      trace = cameFrom[trace];
    }
    rawPts.reverse();
    rawPts[0] = { x: this.pose.x, y: this.pose.y };
    if (goalCell.gx === goalRaw.gx && goalCell.gy === goalRaw.gy) {
      rawPts[rawPts.length - 1] = { x: clampedX, y: clampedY };
    }

    const smoothed = [rawPts[0]];
    let anchor = 0;
    while (anchor < rawPts.length - 1) {
      let furthest = anchor + 1;
      for (let j = rawPts.length - 1; j > anchor + 1; j--) {
        if (this._hasLineOfSight(rawPts[anchor], rawPts[j], cost)) {
          furthest = j;
          break;
        }
      }
      smoothed.push(rawPts[furthest]);
      anchor = furthest;
    }

    this.plannedPath = smoothed;
    return this.plannedPath;
  }

  clearGoal() {
    this.goal = null;
    this.plannedPath = [];
    this.lookaheadPt = null;
    this.autonomyActive = false;
    this.goalReached = false;
    this.autoExplore = false;
    this.maneuverState = 'FORWARD';
    this.maneuverTimer = 0;
    this.lastCmdThrottle = 0;
    this.lastCmdSteering = 0;
  }

  startAutoExplore() {
    this.autoExplore = true;
    this._waypointCollisions = 0;
    this._pickNextExploreWaypoint();
  }

  /**
   * Autonomous Indoor Frontier Explorer + Loop-Closing Patrol:
   *   1. Scans the occupancy grid for Frontier Cells (cleared free space bordering unknown space)
   *   2. Clusters frontiers and selects the highest-utility reachable frontier
   *   3. Periodically revisits an earlier Keyframe to close a VSLAM loop
   */
  _pickNextExploreWaypoint() {
    this._waypointCollisions = 0;

    // Every 4th exploration goal (once we have >= 5 keyframes), revisit an older keyframe to close a loop!
    if (this.keyframes.length >= 5 && this._exploreStep > 0 && this._exploreStep % 3 === 0) {
      const targetKf = this.keyframes[Math.max(0, this.keyframes.length - 5)];
      if (Math.hypot(targetKf.pose.x - this.pose.x, targetKf.pose.y - this.pose.y) > 0.45) {
        this._exploreStep++;
        this.activeFrontier = { x: targetKf.pose.x, y: targetKf.pose.y, isLoopTarget: true };
        this.planPathTo(targetKf.pose.x, targetKf.pose.y);
        return;
      }
    }

    const cost = this._buildInflatedCostmap(3);
    const frontierCells = [];

    for (let gy = 4; gy < GRID_DIM - 4; gy++) {
      for (let gx = 4; gx < GRID_DIM - 4; gx++) {
        const idx = gy * GRID_DIM + gx;
        if (this.logOdds[idx] > -0.18 || cost[idx] > 0) continue; // Must be safe cleared free floor

        // Check 8-neighborhood for unknown cells (|logOdds| < 0.06)
        let unknownNeighbors = 0;
        for (let dy = -1; dy <= 1; dy++) {
          for (let dx = -1; dx <= 1; dx++) {
            if (dx === 0 && dy === 0) continue;
            if (Math.abs(this.logOdds[(gy + dy) * GRID_DIM + (gx + dx)]) < 0.06) {
              unknownNeighbors++;
            }
          }
        }
        if (unknownNeighbors >= 2) {
          frontierCells.push(this._gridToWorld(gx, gy));
        }
      }
    }

    // Cluster nearby frontier cells within 0.30m
    const clusters = [];
    const used = new Uint8Array(frontierCells.length);
    for (let i = 0; i < frontierCells.length; i++) {
      if (used[i]) continue;
      used[i] = 1;
      let sumX = frontierCells[i].x;
      let sumY = frontierCells[i].y;
      let count = 1;
      for (let j = i + 1; j < frontierCells.length; j++) {
        if (!used[j] && Math.hypot(frontierCells[j].x - frontierCells[i].x, frontierCells[j].y - frontierCells[i].y) < 0.32) {
          used[j] = 1;
          sumX += frontierCells[j].x;
          sumY += frontierCells[j].y;
          count++;
        }
      }
      if (count >= 3) {
        clusters.push({ x: sumX / count, y: sumY / count, count });
      }
    }

    let bestGoal = null;
    let bestUtility = -Infinity;
    for (const cl of clusters) {
      const dist = Math.hypot(cl.x - this.pose.x, cl.y - this.pose.y);
      if (dist < 0.35 || dist > 2.8) continue;
      const ang = Math.atan2(cl.y - this.pose.y, cl.x - this.pose.x);
      const headingErr = Math.abs(wrapAngle(ang - this.pose.theta));
      const utility = (cl.count * 1.2) / (0.4 + dist + 0.35 * headingErr);
      if (utility > bestUtility) {
        bestUtility = utility;
        bestGoal = cl;
      }
    }

    this._exploreStep++;
    if (bestGoal) {
      this.activeFrontier = { x: bestGoal.x, y: bestGoal.y, isLoopTarget: false };
      this.planPathTo(bestGoal.x, bestGoal.y);
      return;
    }

    // Fallback patrol loop around room corridors
    const waypoints = [
      { x: -0.25, y: -0.75 },
      { x: 0.72, y: -0.95 },
      { x: 1.35, y: 0.05 },
      { x: 0.55, y: 1.28 },
      { x: -0.82, y: 1.15 },
      { x: -1.18, y: -1.05 },
    ];
    const wp = waypoints[this._exploreStep % waypoints.length];
    this.activeFrontier = { x: wp.x, y: wp.y, isLoopTarget: false };
    this.planPathTo(wp.x, wp.y);
  }

  /**
   * Checks if there is an occupied obstacle or wall within `maxDist` ahead (dir = +1) or behind (dir = -1).
   */
  _isDirectionBlocked(dir = 1, maxDist = 0.21) {
    const baseAngle = dir >= 0 ? this.pose.theta : wrapAngle(this.pose.theta + Math.PI);
    const angles = [baseAngle, baseAngle - 0.16, baseAngle + 0.16];
    for (const ang of angles) {
      const c = Math.cos(ang);
      const s = Math.sin(ang);
      for (let d = 0.12; d <= maxDist; d += 0.04) {
        const wx = this.pose.x + d * c;
        const wy = this.pose.y + d * s;
        const { gx, gy, inBounds } = this._worldToGrid(wx, wy);
        if (!inBounds || this.logOdds[gy * GRID_DIM + gx] > 0.95) {
          return true;
        }
      }
    }
    return false;
  }

  /**
   * Measures clearance distance (meters) in key directions around the SCX30 chassis
   * by fusing the occupancy grid with live 3x TOF400C perimeter lasers, Front 8x8 ToF, and D500 360° LiDAR.
   */
  _getDirectionalClearances() {
    const probeGridRay = (relAng, maxD = 1.6) => {
      const ang = this.pose.theta + relAng;
      const c = Math.cos(ang);
      const s = Math.sin(ang);
      for (let d = 0.12; d <= maxD; d += GRID_RES_M) {
        const { gx, gy, inBounds } = this._worldToGrid(this.pose.x + d * c, this.pose.y + d * s);
        if (!inBounds || this.logOdds[gy * GRID_DIM + gx] > 0.85) {
          return d;
        }
      }
      return maxD;
    };

    let front = Math.min(probeGridRay(0), probeGridRay(0.22), probeGridRay(-0.22));
    let rear = Math.min(probeGridRay(Math.PI), probeGridRay(Math.PI - 0.22), probeGridRay(Math.PI + 0.22));
    let left = Math.min(probeGridRay(Math.PI * 0.42), probeGridRay(Math.PI * 0.55));
    let right = Math.min(probeGridRay(-Math.PI * 0.42), probeGridRay(-Math.PI * 0.55));

    // Fuse live 3x TOF400C (VL53L1X) perimeter sensors if enabled
    if (this.sensorConfig?.tof400c3x && this.lastPerimeterToF) {
      if (this.lastPerimeterToF.rear) rear = Math.min(rear, this.lastPerimeterToF.rear.distM);
      if (this.lastPerimeterToF.left) left = Math.min(left, this.lastPerimeterToF.left.distM);
      if (this.lastPerimeterToF.right) right = Math.min(right, this.lastPerimeterToF.right.distM);
    }

    // Fuse live D500 360° LiDAR sectors if enabled
    if (this.sensorConfig?.d500Lidar360 && this.lastD500Scan && this.lastD500Scan.length > 0) {
      for (let i = 0; i < this.lastD500Scan.length; i += 2) {
        const ray = this.lastD500Scan[i];
        const a = wrapAngle(ray.relAngle);
        if (Math.abs(a) < 0.32) front = Math.min(front, ray.distM);
        else if (Math.abs(a) > 2.82) rear = Math.min(rear, ray.distM);
        else if (a > 0.7 && a < 2.2) left = Math.min(left, ray.distM);
        else if (a < -0.7 && a > -2.2) right = Math.min(right, ray.distM);
      }
    }

    const turnSweepCorridorWidth = left + right;
    const isConfinedToTurn =
      turnSweepCorridorWidth < 0.48 || (front < 0.34 && Math.min(left, right) < 0.24);

    return { front, rear, left, right, turnSweepCorridorWidth, isConfinedToTurn };
  }

  /**
   * Simulates a forward turning arc of length `arcLen` at steering command `steerNorm` (-1..+1)
   * and returns true if the arc collides with any obstacle in the occupancy grid.
   */
  _isForwardArcBlocked(steerNorm, arcLen = 0.34) {
    const steerAngle = clamp(steerNorm, -1, 1) * 0.56;
    const curvature = -Math.tan(steerAngle) / WHEELBASE;
    let simX = this.pose.x;
    let simY = this.pose.y;
    let simTheta = this.pose.theta;
    const stepM = 0.045;
    const steps = Math.ceil(arcLen / stepM);

    for (let i = 1; i <= steps; i++) {
      simTheta = wrapAngle(simTheta + curvature * stepM);
      simX += stepM * Math.cos(simTheta);
      simY += stepM * Math.sin(simTheta);
      const { gx, gy, inBounds } = this._worldToGrid(simX, simY);
      if (!inBounds || this.logOdds[gy * GRID_DIM + gx] > 0.80) {
        return true;
      }
    }
    return false;
  }

  /**
   * Recognizes genuine physical collisions & forward stalls without false oscillation loops,
   * and plans intelligent clearance-based or long-distance reverse recovery maneuvers.
   */
  _checkCollisionAndStall(dt, imuSample, groundTruth) {
    if (this.collisionBannerTimer > 0) {
      this.collisionBannerTimer = Math.max(0, this.collisionBannerTimer - dt);
      if (this.collisionBannerTimer === 0) {
        this.collisionDetected = false;
      }
    }
    if (this.reverseCooldownTimer > 0) {
      this.reverseCooldownTimer = Math.max(0, this.reverseCooldownTimer - dt);
    }

    // Only recognize physical collision when driving forward into an obstacle
    const simHit = Boolean(groundTruth?.collision) && this.lastCmdThrottle > 0.05;

    // Stall detector: only active in FORWARD mode after cooldown has expired
    let stalled = false;
    if (
      this.autonomyActive &&
      this.maneuverState === 'FORWARD' &&
      this.reverseCooldownTimer <= 0 &&
      this.lastCmdThrottle > 0.28
    ) {
      const movedDist = Math.hypot(
        this.pose.x - this._stallAnchor.x,
        this.pose.y - this._stallAnchor.y
      );
      const turnedAng = Math.abs(wrapAngle(this.pose.theta - this._stallAnchor.theta));
      if (movedDist > 0.030 || turnedAng > 0.15) {
        this._stallAnchor = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
        this._stallTimer = 0;
      } else {
        this._stallTimer += dt;
        if (this._stallTimer >= 1.25) {
          stalled = true;
          this._stallTimer = 0;
          this._stallAnchor = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
        }
      }
    } else {
      this._stallAnchor = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
      this._stallTimer = 0;
    }

    if ((simHit || stalled) && this.maneuverState !== 'COLLISION_REVERSE') {
      this.collisionDetected = true;
      this.collisionBannerTimer = 1.6;
      this.collisionCount++;

      // Stamp the obstacle 22cm ahead of nose into the occupancy grid so A* routes around it
      const obsDist = 0.22;
      const obsX = this.pose.x + obsDist * Math.cos(this.pose.theta);
      const obsY = this.pose.y + obsDist * Math.sin(this.pose.theta);
      this.lastCollisionPoint = { x: obsX, y: obsY, t: performance.now() };

      this._addLogOdds(obsX, obsY, 2.2);
      this._addLogOdds(obsX + GRID_RES_M, obsY, 1.1);
      this._addLogOdds(obsX - GRID_RES_M, obsY, 1.1);
      this._addLogOdds(obsX, obsY + GRID_RES_M, 1.1);
      this._addLogOdds(obsX, obsY - GRID_RES_M, 1.1);

      if (this.autonomyActive && this.goal) {
        this._waypointCollisions++;
        if (this.autoExplore && this._waypointCollisions >= 3) {
          this._pickNextExploreWaypoint();
        }
        // Smart Clearance-Based Reverse:
        // Replan A* immediately so we know which side the new path bends toward,
        // and back up further (up to 1.45s / ~0.55m if confined or repeated hit) to create turning room.
        this.planPathTo(this.goal.x, this.goal.y);
        const clearances = this._getDirectionalClearances();
        this.maneuverState = 'COLLISION_REVERSE';
        this.maneuverTimer = (clearances.isConfinedToTurn || this._waypointCollisions >= 2) ? 1.45 : 0.95;

        const nextPt = this.plannedPath?.[1] || this.goal;
        const goalAng = Math.atan2(nextPt.y - this.pose.y, nextPt.x - this.pose.x);
        const alpha = wrapAngle(goalAng - this.pose.theta);
        // If side clearance is very tight on one side, steer gently while backing out so the rear doesn't clip a side boulder
        const maxReverseSteer = clearances.isConfinedToTurn ? 0.45 : 0.92;
        this.maneuverSteer = alpha >= 0 ? maxReverseSteer : -maxReverseSteer;
      }
    }
  }

  /**
   * Computes collision-aware & smart reverse-capable Pure Pursuit steering and throttle commands:
   *   1. COLLISION_REVERSE: Adaptive distance back-out until front turning arc clears (up to 1.45s)
   *   2. REVERSE_CLEARANCE: Backs up further when a sharp forward turn lacks nose turning radius
   *   3. REVERSE_LONG_PATH: Follows the A* path in reverse using rear-axle Pure Pursuit over long distances
   *      when in a narrow corridor/dead-end where turning around is impossible or when the path leads behind
   *   4. REVERSE_K_TURN: 3-point K-turn when open turning space exists
   *   5. FORWARD: Standard Forward Pure Pursuit
   */
  computeAutonomyCommand(dt) {
    if (!this.autonomyActive || !this.goal) {
      this.lastCmdThrottle = 0;
      this.lastCmdSteering = 0;
      return { active: false, steering: 0, throttle: 0, maneuverState: 'IDLE' };
    }

    const distToGoal = Math.hypot(this.goal.x - this.pose.x, this.goal.y - this.pose.y);
    if (distToGoal < 0.12) {
      if (this.autoExplore) {
        this._pickNextExploreWaypoint();
      } else {
        this.autonomyActive = false;
        this.goalReached = true;
        this.lookaheadPt = null;
        this.maneuverState = 'FORWARD';
        this.lastCmdThrottle = 0;
        this.lastCmdSteering = 0;
        return { active: false, steering: 0, throttle: 0, goalReached: true, maneuverState: 'ARRIVED' };
      }
    }

    const clearances = this._getDirectionalClearances();
    const rearWallTooClose = clearances.rear < 0.14 || this._isDirectionBlocked(-1, 0.16);

    // 1. Active Collision or Turning-Clearance Reverse Maneuver
    if (this.maneuverState === 'COLLISION_REVERSE' || this.maneuverState === 'REVERSE_CLEARANCE') {
      this.maneuverTimer -= dt;
      // Keep backing up if front clearance is still < 0.34m and there is open space behind us (up to extra 0.6s)
      const needsMoreFrontRoom = clearances.front < 0.34 && clearances.rear > 0.28;
      if ((this.maneuverTimer <= 0 && !needsMoreFrontRoom) || this.maneuverTimer <= -0.65 || rearWallTooClose) {
        this.maneuverState = 'FORWARD';
        this.maneuverTimer = 0;
        this.reverseCooldownTimer = 2.2; // Commit after reversing
        this._stallTimer = 0;
        this.planPathTo(this.goal.x, this.goal.y);
      } else {
        // Modulate reverse steering so we don't swing a fender into a nearby side obstacle
        let steering = this.maneuverSteer;
        if (clearances.left < 0.18 && steering > 0.2) steering = 0.15;
        if (clearances.right < 0.18 && steering < -0.2) steering = -0.15;
        const throttle = -0.65;
        this.lastCmdSteering = steering;
        this.lastCmdThrottle = throttle;
        return {
          active: true,
          steering,
          throttle,
          distToGoal,
          maneuverState: this.maneuverState,
          collisionDetected: this.maneuverState === 'COLLISION_REVERSE',
        };
      }
    }

    // Periodically replan around newly discovered VSLAM obstacles
    this._replanTimer += dt;
    if (this._replanTimer >= 0.45) {
      this._replanTimer = 0;
      this.planPathTo(this.goal.x, this.goal.y);
    }

    if (!this.plannedPath || this.plannedPath.length === 0) {
      return { active: false, steering: 0, throttle: 0, maneuverState: 'IDLE' };
    }

    // Find lookahead target at L_d = 0.28m along plannedPath
    const lookaheadDist = 0.28;
    let target = this.plannedPath[this.plannedPath.length - 1];
    for (let i = 0; i < this.plannedPath.length - 1; i++) {
      const p0 = this.plannedPath[i];
      const p1 = this.plannedPath[i + 1];
      const segDx = p1.x - p0.x;
      const segDy = p1.y - p0.y;
      const segLen = Math.hypot(segDx, segDy);
      if (segLen < 1e-5) continue;

      const steps = Math.max(1, Math.ceil(segLen / 0.04));
      let foundTarget = false;
      for (let s = 0; s <= steps; s++) {
        const t = s / steps;
        const cx = p0.x + t * segDx;
        const cy = p0.y + t * segDy;
        if (Math.hypot(cx - this.pose.x, cy - this.pose.y) >= lookaheadDist) {
          target = { x: cx, y: cy };
          foundTarget = true;
          break;
        }
      }
      if (foundTarget) break;
    }

    this.lookaheadPt = target;
    const angleToTarget = Math.atan2(target.y - this.pose.y, target.x - this.pose.x);
    const alpha = wrapAngle(angleToTarget - this.pose.theta);
    const angleToGoal = Math.atan2(this.goal.y - this.pose.y, this.goal.x - this.pose.x);
    const alphaGoal = wrapAngle(angleToGoal - this.pose.theta);

    // 2. Smart Long-Distance Reverse Navigation (`REVERSE_LONG_PATH` / `REVERSE_TO_GOAL`)
    // Engages when:
    //   (a) The A* path leads behind the truck (|alpha| > 110°) AND the space is too confined to turn around, OR
    //   (b) A user-clicked goal up to 1.45m away is directly behind the truck (|alphaGoal| > 118°) with clear rear line-of-sight, OR
    //   (c) We are already in `REVERSE_LONG_PATH` and haven't reached an open turning area yet.
    const pathLeadsBehind = Math.abs(alpha) > 1.92;
    const rearGoalDirect = !this.autoExplore && distToGoal < 1.45 && Math.abs(alphaGoal) > 2.05 && clearances.rear > 0.35;
    const shouldStartLongReverse =
      !rearWallTooClose &&
      (rearGoalDirect || (pathLeadsBehind && clearances.isConfinedToTurn && clearances.rear > 0.32));

    if (this.maneuverState === 'REVERSE_LONG_PATH' || shouldStartLongReverse) {
      // Continue long-distance reverse path tracking until:
      //   - We arrive at the goal, OR
      //   - Rear obstacle gets closer than 16cm, OR
      //   - The corridor opens up wide enough to turn around (turnSweepCorridorWidth > 0.68m and front > 0.42m)
      //     AND the goal isn't close behind us
      const corridorOpenedForTurn =
        !rearGoalDirect &&
        clearances.turnSweepCorridorWidth > 0.68 &&
        clearances.front > 0.42 &&
        distToGoal > 0.50;

      if (!rearWallTooClose && !corridorOpenedForTurn && Math.abs(alpha) > 1.15) {
        this.maneuverState = distToGoal < 0.50 ? 'REVERSE_TO_GOAL' : 'REVERSE_LONG_PATH';
        const thetaRear = wrapAngle(this.pose.theta + Math.PI);
        const alphaRear = wrapAngle(angleToTarget - thetaRear);
        const steerGain = (2 * WHEELBASE) / (Math.max(0.22, Math.min(lookaheadDist, distToGoal)) * 0.58);
        let steering = clamp(steerGain * Math.sin(alphaRear), -1, 1);

        // Side-wall fender protection from 3x TOF400C / D500 while reversing down narrow chutes
        if (clearances.left < 0.19) steering = Math.min(steering, 0.25);
        if (clearances.right < 0.19) steering = Math.max(steering, -0.25);

        const throttle = distToGoal < 0.28 ? -0.46 : -0.58;
        this.lastCmdSteering = steering;
        this.lastCmdThrottle = throttle;
        return {
          active: true,
          steering,
          throttle,
          distToGoal,
          maneuverState: this.maneuverState,
        };
      }
      // Transition out of long reverse into a K-turn or forward drive once in open space
      this.maneuverState = 'FORWARD';
    }

    // 3. Proactive Turning-Clearance Reverse (`REVERSE_CLEARANCE`)
    // If the forward path demands a moderate/sharp turn (|alpha| > 42°) AND the forward turning arc
    // is blocked by an obstacle within 32cm ahead while rear space is open, back up first to make swing room!
    const desiredFwdSteerGain = (2 * WHEELBASE) / (lookaheadDist * 0.56);
    const desiredFwdSteer = clamp(-desiredFwdSteerGain * Math.sin(alpha), -1, 1);
    if (
      this.maneuverState === 'FORWARD' &&
      this.reverseCooldownTimer <= 0 &&
      !rearWallTooClose &&
      clearances.rear > 0.28 &&
      Math.abs(alpha) > 0.74 &&
      Math.abs(alpha) <= 1.88 &&
      (clearances.front < 0.28 || this._isForwardArcBlocked(desiredFwdSteer, 0.30))
    ) {
      this.maneuverState = 'REVERSE_CLEARANCE';
      this.maneuverTimer = 0.72; // Back up ~28cm while counter-steering to swing nose toward target
      this.maneuverSteer = alpha >= 0 ? 0.85 : -0.85;
      this.lastCmdSteering = this.maneuverSteer;
      this.lastCmdThrottle = -0.58;
      return {
        active: true,
        steering: this.maneuverSteer,
        throttle: -0.58,
        distToGoal,
        maneuverState: 'REVERSE_CLEARANCE',
      };
    }

    // 4. Proactive Reverse K-Turn when target is behind the truck (> 108 deg) and turning room is available
    const needsKTurn = !rearWallTooClose && this.reverseCooldownTimer <= 0 && Math.abs(alpha) > 1.88;

    if (this.maneuverState === 'REVERSE_K_TURN') {
      this.maneuverTimer -= dt;
      if (Math.abs(alpha) < 0.65 || this.maneuverTimer <= 0 || rearWallTooClose) {
        this.maneuverState = 'FORWARD';
        this.maneuverTimer = 0;
        this.reverseCooldownTimer = 2.2; // Commit to forward drive after K-turn
        this._stallTimer = 0;
      } else {
        const steering = alpha >= 0 ? 0.95 : -0.95;
        const throttle = -0.62;
        this.lastCmdSteering = steering;
        this.lastCmdThrottle = throttle;
        return {
          active: true,
          steering,
          throttle,
          distToGoal,
          maneuverState: 'REVERSE_K_TURN',
        };
      }
    } else if (needsKTurn) {
      this.maneuverState = 'REVERSE_K_TURN';
      this.maneuverTimer = clearances.front < 0.35 ? 1.15 : 0.85;
      const steering = alpha >= 0 ? 0.95 : -0.95;
      const throttle = -0.62;
      this.lastCmdSteering = steering;
      this.lastCmdThrottle = throttle;
      return {
        active: true,
        steering,
        throttle,
        distToGoal,
        maneuverState: 'REVERSE_K_TURN',
      };
    }

    // 5. Standard Forward Pure Pursuit
    this.maneuverState = 'FORWARD';
    const steering = desiredFwdSteer;

    let throttle = 0.65;
    if (Math.abs(alpha) > 0.85) {
      throttle = 0.48;
    } else if (distToGoal < 0.30) {
      throttle = clamp((distToGoal / 0.30) * 0.65, 0.30, 0.65);
    }

    this.lastCmdSteering = steering;
    this.lastCmdThrottle = throttle;
    return {
      active: true,
      steering,
      throttle,
      distToGoal,
      maneuverState: 'FORWARD',
    };
  }

  /**
   * Renders the interactive Top-Down Monocular + IMU VSLAM Occupancy Map
   * with Automatic (Auto-Fit / Follow Truck) and User Pan & Zoom viewport support.
   */
  renderTopDownMap(ctx, width, height, {
    groundTruth = null,
    gtObstacles = null,
    gtTrail = null,
    showGroundTruth = true,
    showLandmarks = true,
  } = {}) {
    this._updateMapCamera();

    if (this.mapView.is3D) {
      this._render3DOrbitMap(ctx, width, height, {
        groundTruth,
        gtObstacles,
        gtTrail,
        showGroundTruth,
        showLandmarks,
      });
      return;
    }

    const size = Math.min(width, height);
    const spanM = this.mapView.spanM;
    const scale = size / spanM;
    const camCx = this.mapView.cx;
    const camCy = this.mapView.cy;

    const toPx = (wx, wy) => ({
      px: width * 0.5 + (wx - camCx) * scale,
      py: height * 0.5 - (wy - camCy) * scale, // +Y is UP on map
    });

    ctx.save();
    ctx.fillStyle = '#070b14';
    ctx.fillRect(0, 0, width, height);

    // 1. Occupancy grid cells + 3D Multi-Tier Voxel Elevation & Extruded Pillar Overlay (culled to visible viewport window)
    const viewMinX = camCx - (width / scale) * 0.55;
    const viewMaxX = camCx + (width / scale) * 0.55;
    const viewMinY = camCy - (height / scale) * 0.55;
    const viewMaxY = camCy + (height / scale) * 0.55;

    const gMin = this._worldToGrid(viewMinX, viewMinY);
    const gMax = this._worldToGrid(viewMaxX, viewMaxY);
    const cellPx = GRID_RES_M * scale;

    let voxel3DCount = 0;
    let lowHazardCount = 0;
    let overhangCount = 0;
    const pillars3D = [];

    for (let gy = gMin.gy; gy <= gMax.gy; gy++) {
      for (let gx = gMin.gx; gx <= gMax.gx; gx++) {
        const cellIdx = gy * GRID_DIM + gx;
        const lo = this.logOdds[cellIdx];
        if (Math.abs(lo) < 0.08) continue;

        const wx = this.gridOriginX - MAP_HALF_M + gx * GRID_RES_M;
        const wy = this.gridOriginY - MAP_HALF_M + (gy + 1) * GRID_RES_M;
        const p = toPx(wx, wy);

        if (lo > 0.65) {
          const alpha = clamp(lo / 2.2, 0.32, 0.95);
          const maxZ = this.maxHeightGrid[cellIdx] || 0.10;
          const minZ = this.minHeightGrid[cellIdx] < 90 ? this.minHeightGrid[cellIdx] : maxZ;
          const tMask = this.tierMaskGrid[cellIdx] || 0;
          voxel3DCount++;

          const isOverhang = (tMask === TIER_HIGH_D500) && minZ >= 0.125;
          const isLowHazard = (maxZ <= 0.115) && ((tMask & TIER_HIGH_D500) === 0);
          if (isOverhang) overhangCount++;
          else if (isLowHazard) lowHazardCount++;

          if (this.show3DOverlay) {
            let fillRgb = '249, 115, 22'; // Mid Rock (11-22cm): orange
            let topHex = '#fb923c';
            if (isOverhang) {
              fillRgb = '168, 85, 247'; // Overhang (>13cm, clear below): violet
              topHex = '#c084fc';
            } else if (maxZ <= 0.115) {
              fillRgb = '234, 179, 8';  // Low Rock (<11.5cm, below D500 turret!): amber/gold
              topHex = '#facc15';
            } else if (maxZ >= 0.22) {
              fillRgb = '244, 63, 94';  // Tall Wall/Boulder (>22cm): coral/crimson
              topHex = '#fb7185';
            }
            ctx.fillStyle = `rgba(${fillRgb}, ${alpha.toFixed(2)})`;
            ctx.fillRect(p.px, p.py, Math.ceil(cellPx), Math.ceil(cellPx));
            pillars3D.push({
              px: p.px,
              py: p.py,
              maxZ,
              minZ,
              tMask,
              isOverhang,
              isLowHazard,
              topHex,
              fillRgb,
            });
          } else {
            ctx.fillStyle = `rgba(249, 115, 22, ${alpha.toFixed(2)})`;
            ctx.fillRect(p.px, p.py, Math.ceil(cellPx), Math.ceil(cellPx));
          }
        } else if (lo < -0.1) {
          const alpha = clamp(-lo / 2.5, 0.12, 0.45);
          ctx.fillStyle = `rgba(20, 184, 166, ${alpha.toFixed(2)})`;
          ctx.fillRect(p.px, p.py, Math.ceil(cellPx), Math.ceil(cellPx));
        }
      }
    }

    this.voxel3DCount = voxel3DCount;
    this.lowHazardCount = lowHazardCount;
    this.overhangCount = overhangCount;

    // 1B. Render 2.5D Isometric Extruded Voxel Columns & Multi-Tier Elevation Caps over the 2D Map
    if (this.show3DOverlay && pillars3D.length > 0 && cellPx >= 2.2) {
      const cSz = Math.ceil(cellPx);
      for (let i = 0; i < pillars3D.length; i++) {
        const v = pillars3D[i];
        const liftPx = clamp(v.maxZ * scale * 0.24, 1.5, 14.0);
        const topX = v.px + liftPx * 0.42;
        const topY = v.py - liftPx;

        // Vertical 3D extrusion side pillar connecting 2D base footprint (v.px, v.py) to 3D roof (topX, topY)
        if (!v.isOverhang) {
          ctx.fillStyle = `rgba(${v.fillRgb}, 0.28)`;
          ctx.beginPath();
          ctx.moveTo(v.px, v.py);
          ctx.lineTo(topX, topY);
          ctx.lineTo(topX + cSz, topY);
          ctx.lineTo(v.px + cSz, v.py);
          ctx.closePath();
          ctx.fill();
        }

        // Elevated 3D voxel roof cap
        ctx.fillStyle = v.topHex;
        ctx.fillRect(topX, topY, Math.max(2, cSz - 0.5), Math.max(2, cSz - 0.5));
      }
    }

    // 2. Metric grid lines (0.5m / 1.0m intervals across visible viewport)
    const gridStep = spanM > 9.0 ? 1.0 : 0.5;
    const startGridX = Math.floor(viewMinX / gridStep) * gridStep;
    const startGridY = Math.floor(viewMinY / gridStep) * gridStep;

    ctx.lineWidth = 1;
    for (let mx = startGridX; mx <= viewMaxX; mx += gridStep) {
      const isMajor = Math.abs(mx - Math.round(mx)) < 0.01;
      ctx.strokeStyle = isMajor ? 'rgba(148, 163, 184, 0.18)' : 'rgba(148, 163, 184, 0.08)';
      const a = toPx(mx, viewMinY);
      const b = toPx(mx, viewMaxY);
      ctx.beginPath();
      ctx.moveTo(a.px, 0);
      ctx.lineTo(b.px, height);
      ctx.stroke();
    }
    for (let my = startGridY; my <= viewMaxY; my += gridStep) {
      const isMajor = Math.abs(my - Math.round(my)) < 0.01;
      ctx.strokeStyle = isMajor ? 'rgba(148, 163, 184, 0.18)' : 'rgba(148, 163, 184, 0.08)';
      const c = toPx(viewMinX, my);
      const d = toPx(viewMaxX, my);
      ctx.beginPath();
      ctx.moveTo(0, c.py);
      ctx.lineTo(width, d.py);
      ctx.stroke();
    }

    // 3. Ground Truth Multi-Room House Walls & Open North Doorway Outline
    if (showGroundTruth) {
      const S = ARENA_HALF_SIZE;
      const NY = ANNEX_NORTH_Y;
      ctx.strokeStyle = '#475569';
      ctx.lineWidth = 2;

      // Outer perimeter: South (-S) -> East (+S, up to NY) -> North (NY) -> West (-S)
      const sw = toPx(-S, -S);
      const se = toPx(S, -S);
      const ne = toPx(S, NY);
      const nw = toPx(-S, NY);
      ctx.beginPath();
      ctx.moveTo(sw.px, sw.py);
      ctx.lineTo(se.px, se.py);
      ctx.lineTo(ne.px, ne.py);
      ctx.lineTo(nw.px, nw.py);
      ctx.closePath();
      ctx.stroke();

      // Partition wall at y = +2.0m with open doorway gap [DOORWAY_X_MIN .. DOORWAY_X_MAX]
      const pwL0 = toPx(-S, S);
      const pwL1 = toPx(DOORWAY_X_MIN, S);
      const pwR0 = toPx(DOORWAY_X_MAX, S);
      const pwR1 = toPx(S, S);
      ctx.beginPath();
      ctx.moveTo(pwL0.px, pwL0.py);
      ctx.lineTo(pwL1.px, pwL1.py);
      ctx.moveTo(pwR0.px, pwR0.py);
      ctx.lineTo(pwR1.px, pwR1.py);
      ctx.stroke();
    }

    // 4. Optional Ground Truth overlay (obstacles + trail + car silhouette)
    if (showGroundTruth && gtObstacles) {
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.38)';
      ctx.setLineDash([4, 3]);
      ctx.lineWidth = 1.2;
      for (const o of gtObstacles) {
        const c = toPx(o.x, o.y);
        ctx.beginPath();
        ctx.arc(c.px, c.py, o.radius * scale, 0, Math.PI * 2);
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    if (showGroundTruth && gtTrail && gtTrail.length > 1) {
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.45)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      gtTrail.forEach((pt, idx) => {
        const p = toPx(pt.x, pt.y);
        if (idx === 0) ctx.moveTo(p.px, p.py);
        else ctx.lineTo(p.px, p.py);
      });
      ctx.stroke();
    }

    // 5. Triangulated VSLAM landmarks
    if (showLandmarks && this.landmarks.length > 0) {
      ctx.fillStyle = '#fbbf24';
      for (const lm of this.landmarks) {
        const p = toPx(lm.x, lm.y);
        ctx.fillRect(p.px - 1.5, p.py - 1.5, 3, 3);
      }
    }

    // 6. VIO estimated trajectory, Keyframe Graph Nodes & Loop Closure Constraints
    if (this.vioTrail.length > 1) {
      ctx.strokeStyle = '#2dd4bf';
      ctx.lineWidth = 2;
      ctx.beginPath();
      this.vioTrail.forEach((pt, idx) => {
        const p = toPx(pt.x, pt.y);
        if (idx === 0) ctx.moveTo(p.px, p.py);
        else ctx.lineTo(p.px, p.py);
      });
      ctx.stroke();
    }

    // Keyframe pose-graph nodes (violet diamonds)
    if (this.keyframes.length > 0) {
      ctx.fillStyle = '#a855f7';
      ctx.strokeStyle = '#0f172a';
      ctx.lineWidth = 1;
      for (const kf of this.keyframes) {
        const p = toPx(kf.pose.x, kf.pose.y);
        ctx.beginPath();
        ctx.moveTo(p.px, p.py - 3.5);
        ctx.lineTo(p.px + 3.5, p.py);
        ctx.lineTo(p.px, p.py + 3.5);
        ctx.lineTo(p.px - 3.5, p.py);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }
    }

    // Loop Closure Constraint Edges (magenta/emerald links between matched keyframes)
    if (this.loopClosures.length > 0) {
      ctx.save();
      ctx.strokeStyle = '#ec4899';
      ctx.lineWidth = 2.2;
      ctx.setLineDash([3, 3]);
      for (const lc of this.loopClosures) {
        const p0 = toPx(lc.x0, lc.y0);
        const p1 = toPx(lc.x1, lc.y1);
        ctx.beginPath();
        ctx.moveTo(p0.px, p0.py);
        ctx.lineTo(p1.px, p1.py);
        ctx.stroke();
      }
      ctx.restore();
    }

    if (this.lastLoopClosure && this.loopClosureBannerTimer > 0) {
      const lp = toPx(this.lastLoopClosure.x1, this.lastLoopClosure.y1);
      ctx.save();
      ctx.strokeStyle = '#10b981';
      ctx.fillStyle = 'rgba(16, 185, 129, 0.25)';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(lp.px, lp.py, 13, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 7. A* Planned Path & Click-to-Drive Target
    if (this.plannedPath && this.plannedPath.length > 1) {
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2.5;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      this.plannedPath.forEach((pt, idx) => {
        const p = toPx(pt.x, pt.y);
        if (idx === 0) ctx.moveTo(p.px, p.py);
        else ctx.lineTo(p.px, p.py);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    if (this.goal) {
      const gp = toPx(this.goal.x, this.goal.y);
      ctx.strokeStyle = this.goalReached ? '#22c55e' : '#38bdf8';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(gp.px, gp.py, 8, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(gp.px - 12, gp.py);
      ctx.lineTo(gp.px + 12, gp.py);
      ctx.moveTo(gp.px, gp.py - 12);
      ctx.lineTo(gp.px, gp.py + 12);
      ctx.stroke();
    }

    if (this.lookaheadPt && this.autonomyActive) {
      const lp = toPx(this.lookaheadPt.x, this.lookaheadPt.y);
      ctx.fillStyle = '#f43f5e';
      ctx.beginPath();
      ctx.arc(lp.px, lp.py, 4, 0, Math.PI * 2);
      ctx.fill();
    }

    // 8. Ground Truth Ghost Vehicle (if enabled)
    if (showGroundTruth && groundTruth) {
      const gp = toPx(groundTruth.x, groundTruth.y);
      ctx.save();
      ctx.translate(gp.px, gp.py);
      ctx.rotate(-groundTruth.theta);
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.55)';
      ctx.lineWidth = 1.5;
      ctx.strokeRect(-0.08 * scale, -0.05 * scale, 0.16 * scale, 0.10 * scale);
      ctx.restore();
    }

    // 9. Collision Point Marker (if recent collision occurred)
    if (this.lastCollisionPoint && this.collisionBannerTimer > 0) {
      const cp = toPx(this.lastCollisionPoint.x, this.lastCollisionPoint.y);
      ctx.save();
      ctx.strokeStyle = '#f43f5e';
      ctx.fillStyle = 'rgba(244, 63, 94, 0.32)';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(cp.px, cp.py, 10, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 10. VIO Estimated SCX30 + Camera Frustum Cone
    const rp = toPx(this.pose.x, this.pose.y);
    ctx.save();
    ctx.translate(rp.px, rp.py);
    ctx.rotate(-this.pose.theta); // Canvas Y is flipped relative to world +Y

    // Camera FOV cone (when Bluefox NX1 Camera is active)
    if (this.sensorConfig?.nx1Camera) {
      const fovHalf = ((CAM_FOV_H_DEG * 0.5) * Math.PI) / 180;
      const coneLen = 0.85 * scale;
      const coneGrad = ctx.createRadialGradient(0, 0, 2, 0, 0, coneLen);
      coneGrad.addColorStop(0, 'rgba(56, 189, 248, 0.34)');
      coneGrad.addColorStop(1, 'rgba(56, 189, 248, 0.02)');
      ctx.fillStyle = coneGrad;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.arc(0, 0, coneLen, -fovHalf, fovHalf);
      ctx.closePath();
      ctx.fill();
    }

    // Draw D500 360° Spinning DTOF LiDAR Scan Ring & Radial Beams (when enabled)
    if (this.sensorConfig?.d500Lidar360 && this.lastD500Scan) {
      ctx.strokeStyle = 'rgba(163, 230, 53, 0.14)';
      ctx.lineWidth = 1;
      for (let i = 0; i < this.lastD500Scan.length; i += 2) {
        const ray = this.lastD500Scan[i];
        const rLen = Math.min(3.5, ray.distM) * scale;
        const rx = Math.cos(ray.relAngle) * rLen;
        const ry = -Math.sin(ray.relAngle) * rLen;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(rx, ry);
        ctx.stroke();
      }
      ctx.fillStyle = '#a3e635';
      for (const ray of this.lastD500Scan) {
        if (!ray.hit || ray.distM > 4.5) continue;
        const rLen = ray.distM * scale;
        const rx = Math.cos(ray.relAngle) * rLen;
        const ry = -Math.sin(ray.relAngle) * rLen;
        ctx.fillRect(rx - 1.4, ry - 1.4, 2.8, 2.8);
      }
    }

    // Draw 4x TOF400C (VL53L1X) Low Perimeter Laser Beams (z=40mm: 0° Front-Low, +65° Left, -65° Right, 180° Rear)
    if (this.sensorConfig?.tof400c3x && this.lastPerimeterToF) {
      for (const key of ['front', 'left', 'right', 'rear']) {
        const beam = this.lastPerimeterToF[key];
        if (!beam) continue;
        const beamLen = Math.min(1.4, beam.distM) * scale;
        const bx = Math.cos(beam.relAngle) * beamLen;
        const by = -Math.sin(beam.relAngle) * beamLen; // Canvas Y is flipped
        ctx.strokeStyle = beam.distM < 0.25 ? 'rgba(244, 63, 94, 0.85)' : 'rgba(16, 185, 129, 0.55)';
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(bx, by);
        ctx.stroke();
        if (beam.hit && beam.distM < 1.4) {
          ctx.fillStyle = beam.distM < 0.25 ? '#f43f5e' : '#10b981';
          ctx.beginPath();
          ctx.arc(bx, by, 2.5, 0, Math.PI * 2);
          ctx.fill();
        }
      }
    }

    // SCX30 truck footprint (amber/red when reversing or recovering from collision)
    const carL = Math.max(10, 0.16 * scale);
    const carW = Math.max(6, 0.10 * scale);
    const isReversing = this.lastCmdThrottle < -0.05 || this.maneuverState.includes('REVERSE');
    ctx.fillStyle = this.collisionDetected ? '#f43f5e' : (isReversing ? '#f59e0b' : '#0ea5e9');
    ctx.strokeStyle = '#f8fafc';
    ctx.lineWidth = 1.5;
    ctx.fillRect(-carL * 0.5, -carW * 0.5, carL, carW);
    ctx.strokeRect(-carL * 0.5, -carW * 0.5, carL, carW);

    if (isReversing) {
      ctx.fillStyle = '#fbbf24';
      ctx.beginPath();
      ctx.moveTo(-carL * 0.5 - 6, 0);
      ctx.lineTo(-carL * 0.22, -4);
      ctx.lineTo(-carL * 0.22, 4);
      ctx.closePath();
      ctx.fill();
    } else {
      ctx.fillStyle = '#f8fafc';
      ctx.beginPath();
      ctx.moveTo(carL * 0.5 + 4, 0);
      ctx.lineTo(carL * 0.25, -4);
      ctx.lineTo(carL * 0.25, 4);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();

    // 11. 3D Multi-Tier Elevation Legend & Scale Bar
    if (this.show3DOverlay && width >= 300) {
      ctx.save();
      ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.32)';
      ctx.lineWidth = 1;
      ctx.fillRect(10, 10, 178, 66);
      ctx.strokeRect(10, 10, 178, 66);

      ctx.font = '700 9.5px "JetBrains Mono", monospace';
      ctx.textAlign = 'left';
      ctx.fillStyle = '#38bdf8';
      ctx.fillText('3D HEIGHT TIERS (40/110/142mm)', 16, 23);

      const tiers = [
        { color: '#facc15', label: `Low <11cm (${this.lowHazardCount} under D500)` },
        { color: '#fb923c', label: 'Mid 11–22cm (8×8 + 4×ToF)' },
        { color: '#fb7185', label: 'Tall >22cm  (Wall / Boulder)' },
        { color: '#c084fc', label: `Overhang >13cm (${this.overhangCount} clear low)` },
      ];
      ctx.font = '600 9px "JetBrains Mono", monospace';
      for (let i = 0; i < tiers.length; i++) {
        const y = 34 + i * 11;
        ctx.fillStyle = tiers[i].color;
        ctx.fillRect(16, y - 6, 7, 7);
        ctx.fillStyle = '#cbd5e1';
        ctx.fillText(tiers[i].label, 27, y);
      }
      ctx.restore();
    }

    // Scale Bar & Viewport Span Readout (bottom-right of map)
    ctx.fillStyle = 'rgba(15, 23, 42, 0.82)';
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.35)';
    ctx.lineWidth = 1;
    ctx.fillRect(width - 124, height - 26, 116, 18);
    ctx.strokeRect(width - 124, height - 26, 116, 18);
    ctx.fillStyle = '#cbd5e1';
    ctx.font = '600 10px "JetBrains Mono", monospace';
    ctx.textAlign = 'right';
    const modeTag = { auto_fit: 'AUTO', follow: 'FOLLOW', manual: 'PAN' }[this.mapView.mode] || 'AUTO';
    ctx.fillText(`${modeTag} · ${spanM.toFixed(1)}m view`, width - 14, height - 13);

    ctx.restore();
  }

  /**
   * Builds a 3D perspective camera transform around look-at target (cx, cy, 0)
   * using orbitYaw, orbitPitch, and spanM.
   */
  _get3DCameraParams(width, height) {
    const yaw = this.mapView.orbitYaw;
    const pitch = this.mapView.orbitPitch;
    const spanM = this.mapView.spanM;
    const dist = Math.max(2.2, spanM * 1.18);
    const focalPx = Math.min(width, height) * 1.08;
    const cx = this.mapView.cx;
    const cy = this.mapView.cy;

    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);
    const cosP = Math.cos(pitch);
    const sinP = Math.sin(pitch);

    return { width, height, cx, cy, dist, focalPx, cosY, sinY, cosP, sinP, spanM };
  }

  _project3D(wx, wy, wz, cam) {
    // Translate relative to orbit target (cx, cy, 0)
    const dx = wx - cam.cx;
    const dy = wy - cam.cy;
    const dz = wz;

    // Rotate around Z by -yaw so camera looks along +Y_view
    const rx = dx * cam.cosY + dy * cam.sinY;
    const ry = -dx * cam.sinY + dy * cam.cosY;

    // Rotate around X by pitch: camera sits at (0, -dist * cosP, +dist * sinP) looking at origin
    // Forward depth along camera optical axis:
    const zCam = cam.dist - ry * cam.cosP - dz * cam.sinP;
    if (zCam <= 0.25) return null;
    const xCam = rx;
    const yCam = -ry * cam.sinP + dz * cam.cosP; // +up in camera plane

    const s = cam.focalPx / zCam;
    return {
      px: cam.width * 0.5 + xCam * s,
      py: cam.height * 0.5 - yCam * s,
      depth: zCam,
      scale: s,
    };
  }

  /**
   * Renders an actual interactive 3D Perspective Point-Cloud & Voxel Map on #map-canvas
   * with orbit yaw/pitch, 3D room walls, 3D multi-tier obstacle columns, live 3D LiDAR/ToF
   * hit points, 3D trajectory, and 3D SCX30 chassis.
   */
  _render3DOrbitMap(ctx, width, height, {
    groundTruth = null,
    gtObstacles = null,
    gtTrail = null,
    showGroundTruth = true,
    showLandmarks = true,
  } = {}) {
    const cam = this._get3DCameraParams(width, height);

    ctx.save();
    const bgGrad = ctx.createLinearGradient(0, 0, 0, height);
    bgGrad.addColorStop(0, '#040812');
    bgGrad.addColorStop(1, '#0b1324');
    ctx.fillStyle = bgGrad;
    ctx.fillRect(0, 0, width, height);

    // 1. 3D Ground Plane Metric Grid (z = 0)
    const halfSpan = cam.spanM * 0.65;
    const gridMinX = Math.floor((cam.cx - halfSpan) * 2) * 0.5;
    const gridMaxX = Math.ceil((cam.cx + halfSpan) * 2) * 0.5;
    const gridMinY = Math.floor((cam.cy - halfSpan) * 2) * 0.5;
    const gridMaxY = Math.ceil((cam.cy + halfSpan) * 2) * 0.5;

    ctx.lineWidth = 1;
    for (let mx = gridMinX; mx <= gridMaxX; mx += 0.5) {
      const p0 = this._project3D(mx, gridMinY, 0, cam);
      const p1 = this._project3D(mx, gridMaxY, 0, cam);
      if (!p0 || !p1) continue;
      const isMajor = Math.abs(mx - Math.round(mx)) < 0.01;
      ctx.strokeStyle = isMajor ? 'rgba(148, 163, 184, 0.22)' : 'rgba(148, 163, 184, 0.09)';
      ctx.beginPath();
      ctx.moveTo(p0.px, p0.py);
      ctx.lineTo(p1.px, p1.py);
      ctx.stroke();
    }
    for (let my = gridMinY; my <= gridMaxY; my += 0.5) {
      const p0 = this._project3D(gridMinX, my, 0, cam);
      const p1 = this._project3D(gridMaxX, my, 0, cam);
      if (!p0 || !p1) continue;
      const isMajor = Math.abs(my - Math.round(my)) < 0.01;
      ctx.strokeStyle = isMajor ? 'rgba(148, 163, 184, 0.22)' : 'rgba(148, 163, 184, 0.09)';
      ctx.beginPath();
      ctx.moveTo(p0.px, p0.py);
      ctx.lineTo(p1.px, p1.py);
      ctx.stroke();
    }

    // 2. Ground Truth 3D Room Walls Wireframe (if enabled)
    if (showGroundTruth) {
      const S = ARENA_HALF_SIZE;
      const NY = ANNEX_NORTH_Y;
      const wallH = 0.55; // Visual 3D wall reference height
      const drawSeg3D = (x0, y0, z0, x1, y1, z1) => {
        const a = this._project3D(x0, y0, z0, cam);
        const b = this._project3D(x1, y1, z1, cam);
        if (!a || !b) return;
        ctx.beginPath();
        ctx.moveTo(a.px, a.py);
        ctx.lineTo(b.px, b.py);
        ctx.stroke();
      };
      ctx.strokeStyle = 'rgba(100, 116, 139, 0.45)';
      ctx.lineWidth = 1.3;
      // Floor & upper wall outlines
      for (const z of [0, wallH]) {
        drawSeg3D(-S, -S, z, S, -S, z);
        drawSeg3D(S, -S, z, S, NY, z);
        drawSeg3D(S, NY, z, -S, NY, z);
        drawSeg3D(-S, NY, z, -S, -S, z);
        drawSeg3D(-S, S, z, DOORWAY_X_MIN, S, z);
        drawSeg3D(DOORWAY_X_MAX, S, z, S, S, z);
      }
      // Vertical corners & doorway jambs
      for (const [cx, cy] of [[-S, -S], [S, -S], [S, NY], [-S, NY], [DOORWAY_X_MIN, S], [DOORWAY_X_MAX, S]]) {
        drawSeg3D(cx, cy, 0, cx, cy, wallH);
      }
    }

    // 3. Gather Free Floor Tiles (drawn first) & 3D Occupied Voxel Pillars (depth-sorted back-to-front)
    const gMin = this._worldToGrid(cam.cx - halfSpan * 1.4, cam.cy - halfSpan * 1.4);
    const gMax = this._worldToGrid(cam.cx + halfSpan * 1.4, cam.cy + halfSpan * 1.4);

    const drawables = [];
    let voxel3DCount = 0;
    let lowHazardCount = 0;
    let overhangCount = 0;

    // Free floor dots at z = 0
    ctx.fillStyle = 'rgba(20, 184, 166, 0.24)';
    for (let gy = gMin.gy; gy <= gMax.gy; gy += 2) {
      for (let gx = gMin.gx; gx <= gMax.gx; gx += 2) {
        const cellIdx = gy * GRID_DIM + gx;
        if (this.logOdds[cellIdx] >= -0.15) continue;
        const wx = this.gridOriginX - MAP_HALF_M + (gx + 0.5) * GRID_RES_M;
        const wy = this.gridOriginY - MAP_HALF_M + (gy + 0.5) * GRID_RES_M;
        const p = this._project3D(wx, wy, 0, cam);
        if (!p) continue;
        const sz = Math.max(2, GRID_RES_M * 1.8 * p.scale);
        ctx.fillRect(p.px - sz * 0.5, p.py - sz * 0.5, sz, sz);
      }
    }

    // Occupied 3D voxel columns
    for (let gy = gMin.gy; gy <= gMax.gy; gy++) {
      for (let gx = gMin.gx; gx <= gMax.gx; gx++) {
        const cellIdx = gy * GRID_DIM + gx;
        const lo = this.logOdds[cellIdx];
        if (lo <= 0.65) continue;

        const wx = this.gridOriginX - MAP_HALF_M + (gx + 0.5) * GRID_RES_M;
        const wy = this.gridOriginY - MAP_HALF_M + (gy + 0.5) * GRID_RES_M;
        const maxZ = this.maxHeightGrid[cellIdx] || 0.10;
        const minZ = this.minHeightGrid[cellIdx] < 90 ? this.minHeightGrid[cellIdx] : maxZ;
        const tMask = this.tierMaskGrid[cellIdx] || 0;

        voxel3DCount++;
        const isOverhang = (tMask === TIER_HIGH_D500) && minZ >= 0.125;
        const isLowHazard = (maxZ <= 0.115) && ((tMask & TIER_HIGH_D500) === 0);
        if (isOverhang) overhangCount++;
        else if (isLowHazard) lowHazardCount++;

        const baseZ = isOverhang ? Math.max(0.11, minZ - 0.02) : 0;
        const pBot = this._project3D(wx, wy, baseZ, cam);
        const pTop = this._project3D(wx, wy, maxZ, cam);
        if (!pBot || !pTop) continue;

        let colorTop = '#fb923c';
        let colorSide = 'rgba(249, 115, 22, 0.45)';
        if (isOverhang) {
          colorTop = '#c084fc';
          colorSide = 'rgba(168, 85, 247, 0.42)';
        } else if (maxZ <= 0.115) {
          colorTop = '#facc15';
          colorSide = 'rgba(234, 179, 8, 0.45)';
        } else if (maxZ >= 0.22) {
          colorTop = '#fb7185';
          colorSide = 'rgba(244, 63, 94, 0.48)';
        }

        drawables.push({
          depth: (pBot.depth + pTop.depth) * 0.5,
          pBot,
          pTop,
          colorTop,
          colorSide,
          isOverhang,
        });
      }
    }

    this.voxel3DCount = voxel3DCount;
    this.lowHazardCount = lowHazardCount;
    this.overhangCount = overhangCount;

    // Sort back-to-front (largest depth first)
    drawables.sort((a, b) => b.depth - a.depth);
    for (let i = 0; i < drawables.length; i++) {
      const d = drawables[i];
      const w = clamp(GRID_RES_M * 0.92 * d.pTop.scale, 2.2, 14);
      if (!d.isOverhang) {
        ctx.strokeStyle = d.colorSide;
        ctx.lineWidth = Math.max(1.5, w * 0.72);
        ctx.beginPath();
        ctx.moveTo(d.pBot.px, d.pBot.py);
        ctx.lineTo(d.pTop.px, d.pTop.py);
        ctx.stroke();
      }
      ctx.fillStyle = d.colorTop;
      ctx.fillRect(d.pTop.px - w * 0.5, d.pTop.py - w * 0.35, w, Math.max(2, w * 0.7));
    }

    // 4. Live 3D Sensor Point Clouds (8x8 ToF @ 110mm, 4x TOF400C @ 40mm, D500 360° @ 142mm)
    // 4A. 8x8 VL53L5CX 3D Point Cloud
    if (this.tofAssistEnabled && this.projectedTofZones?.length > 0) {
      for (const pz of this.projectedTofZones) {
        if (pz.fwd < 0.14 || pz.fwd > 1.8) continue;
        const p3 = this._project3D(pz.wx, pz.wy, Math.max(0, pz.worldZ), cam);
        if (!p3) continue;
        ctx.fillStyle = pz.isObstacle ? '#22d3ee' : 'rgba(45, 212, 191, 0.45)';
        const r = pz.isObstacle ? 3.0 : 1.8;
        ctx.fillRect(p3.px - r * 0.5, p3.py - r * 0.5, r, r);
      }
    }

    // 4B. D500 360° LiDAR 3D Ring at z = worldZ (~142mm + pitch/roll)
    if (this.sensorConfig?.d500Lidar360 && this.lastD500Scan) {
      const pTurret = this._project3D(this.pose.x, this.pose.y, D500_MOUNT_Z, cam);
      ctx.fillStyle = '#a3e635';
      for (let i = 0; i < this.lastD500Scan.length; i++) {
        const ray = this.lastD500Scan[i];
        if (!ray.hit || ray.distM > 5.0) continue;
        const ang = this.pose.theta + ray.relAngle;
        const hx = this.pose.x + ray.distM * Math.cos(ang);
        const hy = this.pose.y + ray.distM * Math.sin(ang);
        const hz = ray.worldZ ?? D500_MOUNT_Z;
        const p3 = this._project3D(hx, hy, hz, cam);
        if (!p3) continue;
        if (pTurret && i % 4 === 0) {
          ctx.strokeStyle = 'rgba(163, 230, 53, 0.16)';
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(pTurret.px, pTurret.py);
          ctx.lineTo(p3.px, p3.py);
          ctx.stroke();
        }
        ctx.fillRect(p3.px - 1.8, p3.py - 1.8, 3.6, 3.6);
      }
    }

    // 4C. 4x TOF400C Low-Tier Beams at z = 40mm
    if (this.sensorConfig?.tof400c3x && this.lastPerimeterToF) {
      const pOrig = this._project3D(this.pose.x, this.pose.y, TOF400C_MOUNT_Z, cam);
      for (const key of ['front', 'left', 'right', 'rear']) {
        const beam = this.lastPerimeterToF[key];
        if (!beam) continue;
        const ang = this.pose.theta + beam.relAngle;
        const len = Math.min(1.6, beam.distM);
        const hx = this.pose.x + len * Math.cos(ang);
        const hy = this.pose.y + len * Math.sin(ang);
        const pEnd = this._project3D(hx, hy, beam.worldZ ?? TOF400C_MOUNT_Z, cam);
        if (pOrig && pEnd) {
          ctx.strokeStyle = beam.distM < 0.25 ? '#f43f5e' : '#10b981';
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.moveTo(pOrig.px, pOrig.py);
          ctx.lineTo(pEnd.px, pEnd.py);
          ctx.stroke();
          if (beam.hit) {
            ctx.fillStyle = beam.distM < 0.25 ? '#f43f5e' : '#10b981';
            ctx.beginPath();
            ctx.arc(pEnd.px, pEnd.py, 2.8, 0, Math.PI * 2);
            ctx.fill();
          }
        }
      }
    }

    // 5. 3D VIO Trail, Keyframes, A* Path & Goal Beacon
    if (this.vioTrail.length > 1) {
      ctx.strokeStyle = '#2dd4bf';
      ctx.lineWidth = 2;
      ctx.beginPath();
      let started = false;
      for (const pt of this.vioTrail) {
        const p = this._project3D(pt.x, pt.y, 0.02, cam);
        if (!p) continue;
        if (!started) { ctx.moveTo(p.px, p.py); started = true; }
        else ctx.lineTo(p.px, p.py);
      }
      ctx.stroke();
    }

    for (const kf of this.keyframes) {
      const p = this._project3D(kf.pose.x, kf.pose.y, 0.08, cam);
      if (!p) continue;
      ctx.fillStyle = '#a855f7';
      ctx.fillRect(p.px - 2.5, p.py - 2.5, 5, 5);
    }

    if (this.plannedPath && this.plannedPath.length > 1) {
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2.4;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      let started = false;
      for (const pt of this.plannedPath) {
        const p = this._project3D(pt.x, pt.y, 0.03, cam);
        if (!p) continue;
        if (!started) { ctx.moveTo(p.px, p.py); started = true; }
        else ctx.lineTo(p.px, p.py);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    if (this.goal) {
      const gBot = this._project3D(this.goal.x, this.goal.y, 0, cam);
      const gTop = this._project3D(this.goal.x, this.goal.y, 0.28, cam);
      if (gBot && gTop) {
        ctx.strokeStyle = this.goalReached ? '#22c55e' : '#38bdf8';
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.moveTo(gBot.px, gBot.py);
        ctx.lineTo(gTop.px, gTop.py);
        ctx.stroke();
        ctx.fillStyle = this.goalReached ? '#22c55e' : '#38bdf8';
        ctx.beginPath();
        ctx.arc(gTop.px, gTop.py, 5, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // 6. 3D SCX30 Wireframe Chassis Box (0.16m x 0.10m x 0.14m)
    const cosT = Math.cos(this.pose.theta);
    const sinT = Math.sin(this.pose.theta);
    const hl = 0.08, hw = 0.05, hh = 0.14;
    const cornersLocal = [
      [-hl, -hw, 0.01], [hl, -hw, 0.01], [hl, hw, 0.01], [-hl, hw, 0.01],
      [-hl, -hw, hh],   [hl, -hw, hh],   [hl, hw, hh],   [-hl, hw, hh],
    ];
    const cProj = cornersLocal.map(([lx, ly, lz]) => {
      const wx = this.pose.x + lx * cosT - ly * sinT;
      const wy = this.pose.y + lx * sinT + ly * cosT;
      return this._project3D(wx, wy, lz, cam);
    });
    if (cProj.every(Boolean)) {
      ctx.strokeStyle = this.collisionDetected ? '#f43f5e' : '#38bdf8';
      ctx.lineWidth = 1.8;
      const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
      ctx.beginPath();
      for (const [a, b] of edges) {
        ctx.moveTo(cProj[a].px, cProj[a].py);
        ctx.lineTo(cProj[b].px, cProj[b].py);
      }
      ctx.stroke();
      // Front nose indicator
      const pNose = this._project3D(this.pose.x + 0.13 * cosT, this.pose.y + 0.13 * sinT, 0.06, cam);
      if (pNose) {
        ctx.fillStyle = '#f8fafc';
        ctx.beginPath();
        ctx.arc(pNose.px, pNose.py, 3.2, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // 7. 3D Legend & Orbit Telemetry Badge
    ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.35)';
    ctx.lineWidth = 1;
    ctx.fillRect(10, 10, 186, 66);
    ctx.strokeRect(10, 10, 186, 66);
    ctx.font = '700 9.5px "JetBrains Mono", monospace';
    ctx.textAlign = 'left';
    ctx.fillStyle = '#38bdf8';
    ctx.fillText('3D POINT CLOUD & VOXEL ORBIT', 16, 23);
    const tiers = [
      { color: '#facc15', label: `Low <11cm (${lowHazardCount} under D500)` },
      { color: '#fb923c', label: 'Mid 11–22cm (8×8 + 4×ToF)' },
      { color: '#fb7185', label: 'Tall >22cm  (Wall / Boulder)' },
      { color: '#c084fc', label: `Overhang >13cm (${overhangCount} clear low)` },
    ];
    ctx.font = '600 9px "JetBrains Mono", monospace';
    for (let i = 0; i < tiers.length; i++) {
      const y = 34 + i * 11;
      ctx.fillStyle = tiers[i].color;
      ctx.fillRect(16, y - 6, 7, 7);
      ctx.fillStyle = '#cbd5e1';
      ctx.fillText(tiers[i].label, 27, y);
    }

    const yawDeg = Math.round(((cam.cosY >= 0 ? Math.acos(cam.cosY) : -Math.acos(cam.cosY)) * 180) / Math.PI);
    const pitchDeg = Math.round((this.mapView.orbitPitch * 180) / Math.PI);
    ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.35)';
    ctx.fillRect(width - 156, height - 26, 148, 18);
    ctx.strokeRect(width - 156, height - 26, 148, 18);
    ctx.fillStyle = '#cbd5e1';
    ctx.font = '600 10px "JetBrains Mono", monospace';
    ctx.textAlign = 'right';
    ctx.fillText(`3D ${pitchDeg}° tilt · ${cam.spanM.toFixed(1)}m`, width - 14, height - 13);

    ctx.restore();
  }

  /**
   * Converts canvas click (client/canvas local px) to world (x, y) meters
   * respecting current pan/zoom viewport camera (and 3D ground-plane raycast in 3D Orbit mode).
   */
  canvasToWorld(canvasX, canvasY, width, height) {
    let wx;
    let wy;
    if (this.mapView.is3D) {
      const cam = this._get3DCameraParams(width, height);
      const xCam = (canvasX - width * 0.5) / cam.focalPx;
      const yCam = -(canvasY - height * 0.5) / cam.focalPx;
      // Ray in rotated camera frame: dir = (xCam, 1, yCam) before pitch rotation
      // Intersect with ground plane z = 0:
      // z_world = dist*sinP - zCam_pt*sinP + yCam_pt*cosP = 0
      const denom = cam.sinP - yCam * cam.cosP;
      if (Math.abs(denom) > 0.05) {
        const zCamHit = (cam.dist * cam.sinP) / denom;
        const rx = xCam * zCamHit;
        const ry = (cam.dist - zCamHit * cam.cosP) / Math.max(0.15, cam.cosP) - yCam * zCamHit * cam.sinP;
        wx = cam.cx + rx * cam.cosY - ry * cam.sinY;
        wy = cam.cy + rx * cam.sinY + ry * cam.cosY;
      } else {
        wx = cam.cx;
        wy = cam.cy;
      }
    } else {
      const size = Math.min(width, height);
      const scale = size / this.mapView.spanM;
      wx = this.mapView.cx + (canvasX - width * 0.5) / scale;
      wy = this.mapView.cy - (canvasY - height * 0.5) / scale;
    }
    const minX = this.gridOriginX - MAP_HALF_M + 0.20;
    const maxX = this.gridOriginX + MAP_HALF_M - 0.20;
    const minY = this.gridOriginY - MAP_HALF_M + 0.20;
    const maxY = this.gridOriginY + MAP_HALF_M - 0.20;
    return {
      x: clamp(wx, minX, maxX),
      y: clamp(wy, minY, maxY),
    };
  }

  /**
   * Projects world (x, y) meters to canvas pixel (px, py) (exact inverse of canvasToWorld).
   */
  worldToCanvas(wx, wy, width, height) {
    const size = Math.min(width, height);
    const scale = size / this.mapView.spanM;
    return {
      px: width * 0.5 + (wx - this.mapView.cx) * scale,
      py: height * 0.5 - (wy - this.mapView.cy) * scale,
    };
  }
}
