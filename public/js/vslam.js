/**
 * Monocular + IMU + multi-range-sensor SLAM, 3D voxel mapping, A* planning & Pure Pursuit autonomy
 *
 * Pipeline per frame:
 *   1. 160x120 grayscale + KLT optical flow (Bluefox NX1 camera, optional)
 *   2. Visual-inertial EKF prediction [x, y, theta, v, b_omega] + compass yaw + attitude (pitch/roll, z)
 *   3. Range tick (20 Hz): every sensor return becomes a 3D ray (D500, 3x TOF400C, 8x8 ToF, camera fallback)
 *        -> scan-to-map matching against a likelihood field of the current map (pose correction)
 *        -> 3D DDA ray casting into a log-odds voxel map; the 2D navigation grid is derived from it
 *   4. Keyframes (~0.3 m) keep their deduplicated rays; geometric loop closures feed an SE(2) pose graph,
 *      after which the whole map is rebuilt from the keyframes at their optimized poses
 *   5. Inflated A* + string pulling + Pure Pursuit with reverse manoeuvres
 */

import { CrawlerTraversability } from './crawler-traversability.js';
import { clamp } from './protocol.js';
import { SPEC, IMU_POS, LAYOUT } from './vehicle-spec.js';
import { VisualFrames } from './visual-frames.js';
import { visualVelocity } from './visual-velocity.js';
import { advanceMidpoint } from './vehicle-kinematics.js';
import { TRAILER, ReverseHold, propagatePhi } from './trailer.js';
import { cameraCal, forFrame, cameraPose, pixelToNormalised, distortToPixel } from './camera-model.js';
import {
  ClearanceField,
  planHybridAStar,
  planHybridAStarSteps,
  nearestFeasible,
  reachableFrom,
  nearestReachable,
  steeringForCurvature,
  curvatureForSteering,
  throttleForSpeed,
  maxSpeed,
  DEFAULT_VEHICLE,
  footprintClearanceRisk,
} from './navigation.js';
import { LIVE, toBody, surprises, pathBlocked, avoid, escapeArc } from './live-avoid.js';
import { boxDistance, freeDistance } from './proximity.js';
import {
  TOF8X8_PITCH_DOWN,
  TOF8X8_MOUNT_Z,
  TOF400C_MOUNT_Z,
  D500_MOUNT_Z,
  WHEELBASE,
} from './sim-world.js';
import {
  VoxelMap,
  LikelihoodField,
  matchScan,
  optimizePoseGraph,
  edgeSigmas,
  relativePose,
  composePose,
  BAND_LO,
  BAND_HI,
  HEIGHT_LUT_RGB,
  HEIGHT_LUT_CSS,
  heightIndex,
  surfaceCell,
  Z_MIN,
  Z_RES,
  Z_DIM,
} from './mapping.js';
import { TRUCK_BOXES, WHEELS, TYRE_R, TYRE_W, WheelMotion, frontWheelAngles, TOF_SENSORS, proximityWarning, yawOffset } from './truck-shape.js';
import { TruckModelView, mat3 } from './truck-model.js';
import { DioramaWorker, voxelWalls, isGhost, compositeGhosts } from './map-cutaway.js';
import { obb } from './truck-occlusion.js';

export const VSLAM_IMG_W = 160;
export const VSLAM_IMG_H = 120;
export const MAP_HALF_M = 8.0;                // +/-8.0m window (16m x 16m sliding grid)
export const MAP_SIZE_M = MAP_HALF_M * 2;     // 16.0m
export const GRID_RES_M = 0.05;               // 5 cm/cell
export const GRID_DIM = Math.round(MAP_SIZE_M / GRID_RES_M); // 320x320

// Range pipeline
const RANGE_PERIOD_S = 0.05;      // 20 Hz scan matching + insertion (D500 spins at 10 Hz)
const MAX_RAYS = 1024;
const RAY_STRIDE = 8;             // ox, oy, oz, ex, ey, ez, hit, src (levelled vehicle frame)
// Map confidence (log-odds of the cell's obstacle band) for planning: above NAV_HARD_LO a cell is a
// wall; between NAV_SOFT_LO and it a cost scaled by how sure the map is (a single hit adds 0.875,
// a real wall passes NAV_HARD_LO within a few scans, a stray dot stays near the bottom)
const TRAILER_ARRIVE_M = 0.10;  // arrival tolerance with the trailer hitched (5 cm without)
const BLOCK_CONFIRM_S = 0.4;   // a path block must last this long before the plan is dropped
const LIVE_CONFIRM_SCANS = 2;     // a live-scan surprise on the path re-plans after this many scans in a row
const NAV_SOFT_LO = 0.75;
const NAV_HARD_LO = 2.2;
const NAV_SOFT_COMFORT_M = 0.10;   // soft cost reaches this far past the footprint, at 40%
/** Display opacity for a map cell or voxel by confidence: just-occupied 0.2, a wall the planner
 * won't cross (NAV_HARD_LO) and up 1, so stray readings show faint and walls solid. */
const confidenceAlpha = (l) => 0.2 + 0.8 * Math.max(0, Math.min(1, (l - 0.44) / (NAV_HARD_LO - 0.44)));
const PEOPLE_KEEP_S = 1.5;         // people stay obstacles for planning this long after last seen
const PERSON_R_M = 0.12;           // ... as a disc this big around each leg
const KF_RAY_STRIDE = 8;          // ox, oy, oz, ex, ey, ez, flags, count (keyframe frame)
const RAY_EVIDENCE_CAP = 3;       // identical rays stop adding evidence after this many repeats
const CARVE_STOP_M = 0.06;        // free space stops this short of a hit (keeps thin walls)
const D500_MAX_HIT_M = 6.0;
const D500_MAX_FREE_M = 5.0;
// The 360 lidar is mounted around 15 cm above the ground. Front-ToF points well
// below that plane are useful for painting and calibration, but small floor
// irregularities at that height should not veto a crawler route.
const NAV_MIN_OBSTACLE_HEIGHT_M = 0.10;
// Live-adjustable navigator stop limits (cockpit "Navigator stops"; driveConfig.navMinObstacleM /
// driveConfig.stopTiltDeg). Bounds keep a bad value from disabling the stops altogether.
export const NAV_LIMITS = {
  minObstacleM: { def: NAV_MIN_OBSTACLE_HEIGHT_M, min: 0, max: 0.20 },
  stopTiltDeg: { def: 62, min: 15, max: 65 },
};
const clampLimit = (v, b) => Number.isFinite(v) ? Math.min(b.max, Math.max(b.min, v)) : b.def;
// A D500 hit whose height above the mapped floor is within the attitude uncertainty times its
// range cannot be told apart from the tilted scan plane striking the floor (the narrow, top-heavy
// truck rolls ~2° in turns, enough to reach the floor across the room). Such hits are inserted as
// free space ending short of the floor instead of as obstacles.
const D500_FLOOR_TOL_PER_M = 0.014; // tan(0.8°)
const D500_FLOOR_BACKOFF_M = 0.3;
const KF_SPACING_M = 0.30;
const KF_SPACING_RAD = 0.35;
const MAX_KEYFRAMES = 3000;        // pose-graph nodes; rays are bounded separately by pruning
// Lifelong mapping: at most this many keyframes per place (0.35 m cell x 45° heading bin) keep
// their rays. Older duplicates stay in the pose graph but stop contributing to the map, so
// repeated laps refine instead of stacking slightly-offset copies of every wall.
const KF_KEEP_PER_PLACE = 2;
const KF_PRUNE_PROTECT = 15;        // the newest keyframes are never pruned
// Driving on without the lidar (blindDrive): slows as the distance budget is used up, then stops
const BLIND_AFTER_S = 0.35;
const BLIND_MAX_M = 0.5;
const LOST_SPEED = 0.12;           // m/s while the scan doesn't match the map (avoidance still live)
const LOST_MAX_M = 1.5;            // ...for at most this far, then it waits (still looking for itself)
const LOST_GIVE_UP_S = 20;         // lost this long (no scan has matched since): the goal ends
const NO_ROUTE_GIVE_UP_S = 15;
const KF_REBUILD_EVERY = 40;        // background prune + rebuild every N keyframes
// After a solve, no link may be off by more than this many of its standard deviations; if one is,
// a loop closure (or relocalisation link) is wrong: the newest unproven one is switched off and the
// graph solved again without it (RTAB-Map's RGBD/OptimizeMaxError rule). Proven ones can be
// switched off later too, if they are what strains the graph.
const MAX_STRAIN_SIGMAS = 4;
// Lasting map (lasting-map.js): finding the truck on it, and how much older sessions count
const LASTING_SEARCH_MS = 3000;      // a new search this often while looking (or after 0.5 m)
const LASTING_CONFIRM_MS = 1000;     // a found place is confirmed by the next search, this soon
const LASTING_SLICE_MS = 3;          // search work per frame
const LASTING_OLD_WEIGHT = 0.5;      // earlier sessions' scans count half: today's view of a moved sofa wins
const IMU_AHEAD_OF_REAR_AXLE_M = SPEC.wheelbaseM / 2 + IMU_POS[0]; // phone IMU, ahead of the rear axle
const ATT_GATE_MS2 = 0.6;           // accel innovation at which gravity weight halves
const TRAIL_SHOW_M = 30;            // only the most recent 30 m of path is drawn
const MAX_LC_PTS = 4000;
const Z_LEAK_TAU_S = 6.0;
const SCAN_PRIOR_INFO = 0.4;     // per-point prior information (xy) when fusing a scan match
const SCAN_PRIOR_INFO_TH = 0.004; // per-point prior information (theta)

// Ray sources (3 bits) and endpoint classes (3 bits)
const SRC_D500 = 0;
const SRC_TOF4 = 1;
const SRC_TOF8 = 2;
const SRC_CAM = 3;
const CLS_NONE = 0;
const CLS_FLOOR = 1;
const CLS_BAND = 2;
const CLS_OVER = 3;
const CLS_REJECT = 4; // outside the calibrated local support-plane model; not free space

// TOF400C mount points in the vehicle frame (m, x forward / y left)
const TOF400C_MOUNTS = LAYOUT.tofs; // measured (vehicle-spec.js)
const TOF_MAP_MAX_M = 0.2;          // perimeter ToFs map returns (and free space) only this close

function wrapAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

// Map zoom limits (metres of floor across the shorter canvas side)
const MAP_MIN_SPAN_M = 0.35;
// Car view's starting framing (3D, landscape, with CAR_VIEW_PITCH): the truck and trailer in the
// lower part of the screen (its front at ~65% of the height), the 1.5 m projected camera picture
// across the top (~6%-36%), and floor between the two (checked in camnavtest.html's car view picture).
const CAR_VIEW_SPAN_M = 1.9;   // (1.6 at the old 28° tilt)
// The truck's box in its own frame (truck-shape.js: body, phone, D500 and the wheels), for depth
// order against the camera picture and the splat (truck-occlusion.js)
const TRUCK_BOX_LOCAL = (() => {
  const lo = [Infinity, Infinity, 0], hi = [-Infinity, -Infinity, -Infinity];
  for (const b of TRUCK_BOXES) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], b.c[k] - b.s[k] / 2); hi[k] = Math.max(hi[k], b.c[k] + b.s[k] / 2); }
  for (const w of WHEELS) { lo[0] = Math.min(lo[0], w.x - TYRE_R); hi[0] = Math.max(hi[0], w.x + TYRE_R); lo[1] = Math.min(lo[1], w.y - TYRE_W / 2); hi[1] = Math.max(hi[1], w.y + TYRE_W / 2); }
  lo[2] = 0;
  return { c: lo.map((v, k) => (v + hi[k]) / 2), h: lo.map((v, k) => (hi[k] - v) / 2) };
})();
// Car view's tilt: well above the truck, looking down ahead of it (the splat reads best from above;
// it was 28°)
const CAR_VIEW_PITCH = 45 * Math.PI / 180;
const MAP_MAX_SPAN_M = 16.0;

export class MonocularIMUVSLAM {
  constructor() {
    this.w = VSLAM_IMG_W;
    this.h = VSLAM_IMG_H;
    this._syncCameraModel();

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
    this._paintColourCache = null;
    this.mapLost = false;
    this._people = null;
    this.followPerson = null;
    this._live = { lidar: [], lidarT: -1e9, tof: [], tofT: -1e9, fresh: false }; // live-avoid.js
    this._liveBlockedT = 0;
    this._liveReplanned = false;
    this.liveState = { free: null, swerved: false, limited: false };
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
    this.visualFrames = new VisualFrames();
    this._cameraFresh = false;
    this._imageCamera = null;
    this._lastImageCameraCal = null;
    this.nextFeatureId = 1;
    this.trackedCount = 0;
    this.inlierFlowCount = 0;
    this.lastVisualMotion = null;
    this.visualMotionCounts = {};

    // 3D voxel map (5 x 5 x 4 cm) with the 2D navigation layers derived from it
    if (!this.voxelMap) {
      this.voxelMap = new VoxelMap(GRID_DIM, GRID_RES_M);
      this.likelihood = new LikelihoodField(224, 0.025);
      this._lcField = new LikelihoodField(224, 0.025);
      this._lcFieldCoarse = new LikelihoodField(112, 0.05);
      this._rays = new Float32Array(MAX_RAYS * RAY_STRIDE);
      this._rayClass = new Uint8Array(MAX_RAYS);
      this._matchPts = new Float32Array(MAX_RAYS * 2);
      this._lcRef = new Float32Array(MAX_LC_PTS * 4);
      this._lcSrc = new Float32Array(MAX_LC_PTS * 2);
      this._lcTmp = new Float32Array(MAX_LC_PTS * 2);
      this._heightHist = new Uint32Array(160);
    }
    this.voxelMap.originX = 0;
    this.voxelMap.originY = 0;
    this.voxelMap.clear();
    this.gridOriginX = 0;
    this.gridOriginY = 0;
    this._aliasMapLayers();
    this.heightRange = { lo: -0.02, hi: 0.30, init: false };
    this._heightRangeT = 0;
    this._mapImageKey = null;
    this.voxel3DCount = 0;
    this.lastScanWorld = [];
    this.scanMatch = { attempted: false, ok: false, score: 0, inlierFrac: 0, corrCm: 0 };
    this._lastMatchPose = null;
    this._lastGoodMatchS = null;
    this._scanCoastSince = null;
    this._rangeTimer = RANGE_PERIOD_S;
    this.odomScale = 1.0;
    this._odomAcc = { pred: 0, true: 0 };
    this._rangeRateWin = null;
    this.rangeRateStats = { windows: 0, rejected: 0 };
    this.attitude = { pitch: 0, roll: 0, prevV: 0, aLin: 0 };
    this.pose.z = 0;
    this._heightOnRaisedSurface = false;
    this.exploredBounds = {
      minX: initialPose.x - 1.0,
      maxX: initialPose.x + 1.0,
      minY: initialPose.y - 1.0,
      maxY: initialPose.y + 1.0,
    };
    if (!this.mapView) {
      this.mapView = {
        mode: 'follow', // 'follow' | 'manual' (Free)
        cx: initialPose.x,
        cy: initialPose.y,
        spanM: 4.3,
        is3D: false,
        orbitYaw: -0.68,
        orbitPitch: 1.0, // radians above ground plane (57°: rather from above, where the splat reads best; it was 40°)
        // Orientation lock: 'map' = north-up 2D / fixed 3D camera; 'car' = view turns with the
        // car's heading. Both position and rotation are driven by critically damped springs.
        orient: 'map',
        rot2D: 0,        // 2D view rotation (rad); world heading `rot2D + π/2` points screen-up
        rotVel: 0,
        userRot2D: 0,    // north-up 2D: rotation set by a two-finger twist (held by the spring)
        carYawOffset: 0, // user orbit offset while car-locked (3D)
        velX: 0,
        velY: 0,
        lastT: 0,
        spanTarget: null, // animated zoom target (car view zooms fully in)
        mapSpanM: null,   // zoom to restore when leaving car view
      };
    } else {
      this.mapView.cx = initialPose.x;
      this.mapView.cy = initialPose.y;
      this.mapView.spanM = this.mapView.orient === 'car' ? MAP_MIN_SPAN_M : 4.3;
      this.mapView.spanTarget = null;
    }
    this.cumDist = 0;
    // The lasting map (setLastingBase) survives a reset: a new session, looking for its place on it
    this.sessionNo = this._lastingBase ? (this._lastingBase.meta?.sessions || 1) + 1 : 1;
    this.lasting = { state: this._lastingBase ? 'searching' : 'none', searches: 0, lastSearchT: -1e9, lastSearchCum: -1e9, hyp: null, job: null, lastScore: null, lastMargin: null, mergedAt: null };
    this.keyframes = [];
    this.poseEdges = [];
    this.loopStats = { tried: 0, noAnchor: 0, fewRef: 0, fewSrc: 0, lowScore: 0, degenerate: 0, ok: 0 };
    this.loopClosures = [];
    this.mapStitchCount = 0;
    this.lastMapStitch = null;
    this.loopClosureBannerTimer = 0;
    this.lastLoopClosure = null;
    this.activeFrontier = null;

    // Root keyframe so every observation belongs to a keyframe
    this._createKeyframe();
    this.vioTrail = [this._trailPoint()];
    this._trailAccum = 0;

    // Autonomy, Collision & Reverse Maneuver state
    this._frontRangeHits = new Map();
    this._crawlerSupport = new CrawlerTraversability();
    this._terrainHazards = [];
    this._terrainEvidenceS = 0;
    this._terrainLevelS = 0;
    this._terrainArmed = true;
    this._terrainLastImuT = -Infinity;
    this.terrainRecoveries = 0;
    this._navRangeChanged = false;
    this.goal = null;
    this.navTarget = null;
    this.navigationResult = null;
    this.plannedPath = [];
    this.lookaheadPt = null;
    this.autonomyActive = false;
    this.goalReached = false;
    this.autoExplore = false;
    this._exploreFailures = [];
    this._explorePending = false;
    if (!this.sensorConfig) {
      this.sensorConfig = {
        nx1Camera: true,     // Bluefox NX1 Rear Camera (Monocular KLT + BRIEF Place Recognition)
        nx1Imu: true,        // Bluefox NX1 6-DOF IMU (Gyro + Accel EKF + ZUPT)
        nx1Compass: true,    // Bluefox NX1 3-Axis Magnetometer / Compass Heading EKF Fusion
        tof400c3x: true,     // 3x TOF400C (VL53L1X 4m) Side/Rear Perimeter Lasers (+60°, -60°, 180°)
        d500Lidar360: true,  // D500 360° 12m Spinning DTOF LiDAR (Omnidirectional SLAM + 360° ICP)
        frontTof8x8: false,  // Replacement VL53L7CX: enabled when fresh depth frames arrive
      };
    } else if (this.sensorConfig.nx1Compass === undefined) {
      this.sensorConfig.nx1Compass = true;
    }
    this.compassDeclinationOffset = null; // Map-frame offset of the magnetometer heading
    this._compassCal = { s: 0, c: 0, n: 0 }; // circular mean of (pose − compass) during calibration
    this.lastCompassHeadingDeg = null;
    this.lastCompassInnovationDeg = 0;
    this.tofAssistEnabled = this.sensorConfig.frontTof8x8;
    if (!this.tofCalibration) {
      this.tofCalibration = {
        yawDeg: 0.0,
        pitchDeg: 0.0,
        offsetMm: 0.0, // height trim of the 8x8 mount (mm)
        fovDeg: SPEC.tof8FovDeg,
        rollDeg: 0.0,  // the mount's lean about forward, + = left (floor calibration measures it)
      };
    }
    this.projectedTofZones = [];
    this._tofOverlayAt = -Infinity;
    this.lastPerimeterToF = null;
    this.lastD500Scan = null;
    this.rangeFrameId = 0;
    this.mapRevision = 0;
    this.rangeStats = { frames: 0, lidar: 0, depth: 0, perimeter: 0 };
    this._replanTimer = 0;
    this._exploreStep = 0;

    // 'FORWARD' | 'REVERSE' (planned) | 'CUSP' (stopped, re-steering) | 'SETTLE' (stopping at goal)
    // | 'COLLISION_REVERSE' (bump recovery) | 'BLOCKED' (no feasible path yet)
    this.maneuverState = 'FORWARD';
    this.maneuverTimer = 0;
    this.maneuverDir = -1;
    this.navPlan = null;
    this.navSeg = 0;
    this.navIdx = 0;
    this._navTimer = 0;
    this._navCheckT = 0;
    this._navLastPlanT = -1;
    this._navFails = 0;
    this._navArriveTries = 0;
    this._navLastStopPose = null;
    this._navNoMotionTries = 0;
    this._steerEst = 0;
    this._spdI = 0;
    this.navStats = { plans: 0, failures: 0, fallbacks: 0, lastPlanMs: 0, maxPlanMs: 0, expansions: 0, replanReasons: {} };
    this._lastBump = null;
    this.mapStats = { prunedKeyframes: 0, maintenanceMs: 0, unreliableKeyframes: 0, rebuilds: 0, lostFrames: 0 };
    this._rebuildJob = null;
    this._matchFailStreak = 0;
    this._lostSince = null;
    this.mapLost = false;
    if (!this.mapConfig) this.mapConfig = {};
    this._navRetryBig = false;
    this._navSearch = null;
    if (!this.vehicle) this.vehicle = { ...DEFAULT_VEHICLE };
    // Trailer hitched (set each tick by the brain): { phi (rad), fresh, jackknife } or null
    if (this.trailer === undefined) this.trailer = null;
    // Cockpit, reversing with the trailer: 'assisted' | 'manual' | null (the outline's colour)
    if (this.trailerReverse === undefined) this.trailerReverse = null;
    // Autonomy switches (cockpit: Driving menu, Autonomy); false = the behaviour before each
    if (!this.driveConfig) this.driveConfig = { crawl: true, liveAvoid: true, partialPaths: true, blindDrive: true, shortPlan: true };
    this._scanAgeS = Infinity;      // since the last lidar turn (Infinity: none since the reset)
    this._blindDist = 0;            // driven since the last one
    this._relocCand = null;         // wide-match candidate waiting for a second scan to agree
    this._navLost = false;
    this._noRouteSince = null;
    this._exploreIdleSince = null;
    this._exploreTryT = 0;
    this._partials = 0;
    this._escape = null;
    this._escapeT = -9;
    this.navMessage = '';
    this._exploreSkip = new Map();  // frontiers given up on: key -> nav time until which
    this._visited = new Map();      // 0.5 m cell -> nav time last driven through (patrol)
    if (!this._navField) this._navField = new ClearanceField(GRID_DIM, GRID_RES_M);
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

  /** Trajectory sample anchored to the active keyframe so pose-graph updates move it too. */
  _trailPoint() {
    const kf = this.keyframes[this.keyframes.length - 1];
    const c = Math.cos(kf.pose.theta);
    const sn = Math.sin(kf.pose.theta);
    const dx = this.pose.x - kf.pose.x;
    const dy = this.pose.y - kf.pose.y;
    return {
      x: this.pose.x,
      y: this.pose.y,
      z: this.pose.z,
      theta: this.pose.theta,
      trusted: this._trustedFootprint(),
      kf,
      lx: dx * c + dy * sn,
      ly: -dx * sn + dy * c,
    };
  }

  /**
   * Captures a frame from any HTMLCanvasElement or HTMLVideoElement and processes
   * the full Monocular + IMU VSLAM update.
   */
  _pushScanFix(f) {
    const a = this._scanFixes || (this._scanFixes = []);
    a.push(f);
    if (a.length > 60) a.shift();
  }

  /**
   * Starting over after a fall (map cleared, set down): pitch / roll straight from gravity (the filter
   * is slow, and one left mid-tip tilts every scan, so far walls land short), and visual tracking
   * restarted (the last camera frame is from before the fall: pairing it with the next one reads
   * as a big motion and turns the heading).
   */
  levelFromImu(imu) {
    this._frontRangeHits.clear();
    this._crawlerSupport.clear();
    this._terrainHazards = [];
    this._terrainEvidenceS = 0;
    this._terrainLevelS = 0;
    this._terrainArmed = true;
    this._terrainLastImuT = -Infinity;
    this._navRangeChanged = false;
    this.lastVisualMotion = null;
    this.prevGray = null;
    this.visualFrames.previous = null;
    this._cameraFresh = false;
    this._imageCamera = null;
    this.features = [];
    this.trackedCount = 0;
    this.inlierFlowCount = 0;
    const a = imu?.accel;
    const att = this.attitude;
    Object.assign(att, { prevV: 0, aLin: 0, dOmega: 0, prevOmega: undefined });
    if (!a) { att.pitch = 0; att.roll = 0; return; }
    const g = Math.hypot(a.x || 0, a.y || 0, a.z || 0) || 9.81;
    att.pitch = Math.asin(clamp((a.x || 0) / g, -0.6, 0.6));
    att.roll = Math.asin(clamp((a.y || 0) / g, -0.6, 0.6));
  }

  /** Scan-match fixes since the last call: [{t (s, processed time), x, y, theta, good}]. */
  drainScanFixes() {
    const a = this._scanFixes || [];
    this._scanFixes = [];
    return a;
  }

  processFrame(sourceEl, imuSample, controlPrior, dt, groundTruth = null, cameraFrame = null) {
    const dtClamped = clamp(dt, 0.005, 0.08);
    this._clockS = (this._clockS || 0) + dtClamped; // processed time (sim or real)
    this.lastControlPrior = controlPrior || { v: 0, omega: 0 };

    // 1. Downsample source frame & run KLT optical flow if Bluefox NX1 Camera is enabled
    let tracked = [];
    // Predict this tick's tilt without changing the attitude/range filter's update order.
    // The sampler retains/interpolates these estimates at camera exposure time.
    const pitch = this.attitude.pitch, roll = this.attitude.roll;
    const gx = this.sensorConfig.nx1Imu ? (imuSample?.gyro?.x || 0) : 0;
    const gy = this.sensorConfig.nx1Imu ? (imuSample?.gyro?.y || 0) : 0;
    const gz = this.sensorConfig.nx1Imu ? (imuSample?.gyro?.z || 0)-this.pose.bOmega : 0;
    const predictedAttitude = {
      pitch: pitch+(-gy*Math.cos(roll)+gz*Math.sin(roll))*dtClamped,
      roll: roll+(gx-(gy*Math.sin(roll)+gz*Math.cos(roll))*Math.tan(pitch))*dtClamped,
    };
    const visual = this.visualFrames.take(Boolean(sourceEl), this.sensorConfig.nx1Camera,
      this.sensorConfig.nx1Imu ? imuSample : { t: imuSample?.t, gyro: { z: 0 } }, dtClamped,
      this.sensorConfig.nx1Imu ? this.pose.bOmega : 0, cameraFrame, predictedAttitude);
    this._cameraFresh = visual.fresh;
    if (visual.fresh) {
      this._syncCameraModel();
      if (this._lastImageCameraCal !== this._cameraCal && !visual.reset) {
        visual.reset = true; this.visualFrames.stats.reseeded++;
      }
      this._lastImageCameraCal = this._cameraCal;
      this._imageCamera = this._cameraAt(visual.attitude);
    }
    if (visual.reset) { this.prevGray = null; this.features = []; }
    if (visual.fresh) {
      this._scratchCtx.drawImage(sourceEl, 0, 0, this.w, this.h);
      const imgData = this._scratchCtx.getImageData(0, 0, this.w, this.h);
      this._extractGrayAndGradients(imgData.data);
      tracked = this._trackAndDetectFeatures();
    } else {
      this.trackedCount = 0;
      this.inlierFlowCount = 0;
    }

    // 2. Visual-Inertial EKF Fusion (respects nx1Camera and nx1Imu toggles)
    this._updateVIO(tracked, imuSample, this.lastControlPrior, dtClamped, visual);
    if (visual.fresh) {
      this.lastVisualMotion = { ...this.visualMotion, atS: this._clockS };
      const reason = this.visualMotion.reason;
      this.visualMotionCounts[reason] = (this.visualMotionCounts[reason] || 0) + 1;
    }

    // 3. Attitude + range-sensor mapping (scan matching, 3D voxel insertion)
    this._updateAttitude(imuSample, dtClamped);
    this.tofAssistEnabled = Boolean(this.sensorConfig.frontTof8x8);
    this.lastPerimeterToF = this.sensorConfig.tof400c3x ? (groundTruth?.perimeterToF || null) : null;
    // A new scan is mapped once. The simulator samples one every frame; the real D500 gives one
    // per revolution (10 Hz), so between them the last scan stays current (obstacle checks, loop
    // closure) for up to half a second without being inserted again at a newer pose.
    const freshScan = this.sensorConfig.d500Lidar360 ? (groundTruth?.d500Scan || null) : null;
    // A revolution cut short (lost batches, lidar-prep.js) is mapped but doesn't correct the pose
    if (freshScan && groundTruth?.d500Partial) freshScan.partial = true;
    this._scanAgeS += dtClamped;
    if (freshScan) { this._scanAgeS = 0; this._blindDist = 0; }
    else if (this._scanAgeS > BLIND_AFTER_S) this._blindDist += Math.abs(this.pose.v) * dtClamped;
    if (freshScan) { this.lastD500Scan = freshScan; this._d500AgeS = 0; }
    else {
      this._d500AgeS = (this._d500AgeS ?? Infinity) + dtClamped;
      if (!this.sensorConfig.d500Lidar360 || this._d500AgeS > 0.5) this.lastD500Scan = null;
    }
    this._updateRangeMapping(
      dtClamped,
      this.tofAssistEnabled ? (groundTruth?.tofZones || null) : null,
      this.lastPerimeterToF,
      freshScan,
      this.attitude.pitch,
      this.attitude.roll
    );

    if (!this._hasSurroundScanner()) this._learnScaleFromRangeRate(this.lastPerimeterToF);
    this._serviceRebuild();

    // 5. Record VIO trajectory & cumulative distance
    const stepDist = Math.abs(this.pose.v) * dtClamped;
    this.cumDist += stepDist;
    this._trailAccum += stepDist;
    if (this._trailAccum > 0.04) {
      this._trailAccum = 0;
      this.vioTrail.push(this._trailPoint());
      if (this.vioTrail.length > 8000) this.vioTrail.shift();
    }

    // 6. Keyframe Place Recognition & Pose-Graph Loop Closure
    this._checkAndShiftGridOrigin();
    this._updateKeyframesAndLoopClosure(dtClamped);
    this._serviceLasting();

    // 6. Compute Ground-Truth comparison metrics & Collision/Stall recognition
    if (groundTruth && Number.isFinite(groundTruth.x)) { // live sensor data comes in the same slot, without a true pose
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
    if (visual.fresh) {
      if (!this.prevGray) this.prevGray = new Float32Array(this.w * this.h);
      this.prevGray.set(this.currGray);
      this.prevIx.set(this.currIx);
      this.prevIy.set(this.currIy);
    }

    return {
      pose: { ...this.pose },
      trackedCount: this.trackedCount,
      inlierFlowCount: this.inlierFlowCount,
      visualMotion: { ...this.visualMotion },
      cameraFresh: visual.fresh,
      cameraIntervalMs: this.visualFrames.stats.intervalMs,
      keyframeCount: this.keyframes.length,
      loopClosureCount: this.loopClosures.length,
      mapStitchCount: this.mapStitchCount,
      voxel3DCount: this.voxel3DCount,
      scanMatch: { ...this.scanMatch },
      odomScale: this.odomScale,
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
      const template = this._kltTemplate ||= new Float32Array(25);
      const templateX = this._kltTemplateX ||= new Float32Array(25);
      const templateY = this._kltTemplateY ||= new Float32Array(25);
      for (const feat of this.features) {
        const px = feat.x;
        const py = feat.y;
        if (px < 5 || px > this.w - 6 || py < 5 || py > this.h - 6) continue;

        // Compute 2x2 structure tensor G over 5x5 window in prev frame
        // Use the same fractional centre for template and target. Rounding only
        // the old template pins slow tracks to pixel centres and accumulates drift.
        let sxx = 0, sxy = 0, syy = 0, patch = 0;
        for (let wy = -winR; wy <= winR; wy++) {
          for (let wx = -winR; wx <= winR; wx++) {
            const gx = this._sampleBilinear(this.prevIx, px + wx, py + wy);
            const gy = this._sampleBilinear(this.prevIy, px + wx, py + wy);
            template[patch] = this._sampleBilinear(this.prevGray, px + wx, py + wy);
            templateX[patch] = gx; templateY[patch] = gy; patch++;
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
          patch = 0;
          for (let wy = -winR; wy <= winR; wy++) {
            for (let wx = -winR; wx <= winR; wx++) {
              const diff = template[patch] - this._sampleBilinear(this.currGray, nx + wx, ny + wy);
              const gx = templateX[patch];
              const gy = templateY[patch];
              patch++;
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

  _syncCameraModel() {
    const cal = cameraCal();
    if (cal === this._cameraCal) return false;
    this._cameraCal = cal;
    this._imageCamera = null;
    this._cameraK = forFrame(cal, this.w, this.h);
    const { fx, fy, cx, cy } = this._cameraK;
    Object.assign(this, { fx, fy, cx, cy });
    return true;
  }

  _cameraAt(attitude) {
    return cameraPose({ x: 0, y: 0, z: 0, theta: 0 }, attitude, this._cameraCal.mount);
  }

  /** Pixel to a proposed local ground plane, in the levelled vehicle frame (yaw excluded). */
  _projectPixelToGround(u, v, camera = this._imageCamera || this._cameraAt(this.attitude)) {
    const [x, y] = pixelToNormalised(u, v, this._cameraK);
    const ray = camera.fwd.map((a, i) => a + x * camera.right[i] + y * camera.down[i]);
    if (ray[2] >= -0.045) return null;
    const t = -camera.C[2] / ray[2];
    if (t <= 0) return null;
    const fwd = camera.C[0] + t * ray[0], left = camera.C[1] + t * ray[1];
    if (fwd < 0.08 || Math.hypot(fwd-camera.C[0], left-camera.C[1]) > 2.6) return null;
    return { fwd, left };
  }

  /** A levelled vehicle-frame point to the calibrated image, including lens distortion. */
  _projectLocal3DToPixel(fwd, left, z, camera = this._imageCamera || this._cameraAt(this.attitude)) {
    const d = [fwd-camera.C[0], left-camera.C[1], z-camera.C[2]];
    const dot = a => a.reduce((sum, v, i) => sum+v*d[i], 0);
    const zc = dot(camera.fwd);
    if (zc <= 0.05) return null;
    const [u,v] = distortToPixel(dot(camera.right)/zc, dot(camera.down)/zc, this._cameraK);
    return { u, v, zc };
  }

  _estimateVisualVelocity(samples) {
    return visualVelocity(samples, this.w, this.pose.v, this.P[21]);
  }

  _hasRecentVisualMotion() {
    // A fresh, scene-supported observation can contradict a near-zero ESC prior.
    // Keep it between image ticks; uncertain flow cannot wake mapping or block ZUPT.
    const m = this.lastVisualMotion, age = this._clockS - (m?.atS ?? -Infinity);
    return Boolean(this.sensorConfig?.nx1Camera && m?.accepted && age >= 0 && age <= 0.25 &&
      Number.isFinite(m.velocity) && Number.isFinite(m.sigma) &&
      Math.abs(m.velocity) > Math.max(0.012, 2 * m.sigma));
  }

  /** 6-State Visual-Inertial Extended Kalman Filter update. */
  _updateVIO(trackedPairs, imuSample, controlPrior, dt, visual = null) {
    this.visualMotion = { accepted: false, reason: 'no-observation', candidates: 0, inliers: 0 };
    const useImu = Boolean(this.sensorConfig?.nx1Imu);
    const useCam = Boolean(this.sensorConfig?.nx1Camera);
    const visualDt = visual?.dt > 0 ? visual.dt : dt;

    // When IMU is disabled, estimate yaw rate from visual horizontal optical flow or fallback prior
    let omegaVisualOnly = 0;
    if (!useImu && useCam && trackedPairs.length >= 4) {
      const omegas = [];
      for (const f of trackedPairs) {
        if (Math.abs(f.dx) < 16) {
          omegas.push(((f.x - f.prevX) / this.fx) / visualDt);
        }
      }
      if (omegas.length >= 3) {
        omegas.sort((a, b) => a - b);
        omegaVisualOnly = omegas[omegas.length >> 1];
      }
    }

    // 1. Stationary Zero-Velocity Update (ZUPT) & Online IMU Gyro Bias Calibration
    // Check BEFORE integrating noisy IMU/accel/compass samples so the map & pose stay rock-solid when parked!
    const vPrior = controlPrior ? controlPrior.v * (this.odomScale || 1) : this.pose.v;
    const omegaPrior = controlPrior ? (controlPrior.omega || 0) : 0;
    let medFlowMag = 0;
    if (trackedPairs.length >= 4) {
      const mags = trackedPairs.map((f) => Math.hypot(f.dx, f.dy)).sort((a, b) => a - b);
      medFlowMag = mags[mags.length >> 1];
    }
    const isStationary =
      !this._hasRecentVisualMotion() &&
      Math.abs(vPrior) < 0.012 &&
      Math.abs(omegaPrior) < 0.02 &&
      Math.abs(this.pose.v) < 0.025 &&
      (trackedPairs.length < 4 || medFlowMag < 0.16);

    if (isStationary) {
      this.visualMotion.reason = 'stationary';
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
      : (useCam && trackedPairs.length >= 4 ? omegaVisualOnly : omegaPrior * 0.85);
    const accelX = useImu ? (imuSample?.accel?.x || 0) - 9.81 * Math.sin(this.attitude?.pitch || 0) : 0;

    // EKF Prediction using IMU (if enabled) + wheel/ESC speed prior
    const vPred = useImu
      ? 0.72 * (this.pose.v + accelX * dt * 0.35) + 0.28 * vPrior
      : 0.82 * this.pose.v + 0.18 * vPrior;
    const dTheta = omegaImu * dt;

    const predicted=advanceMidpoint(this.pose.x,this.pose.y,this.pose.theta,vPred*dt,dTheta,this.vehicle.referenceOffsetM);
    this.pose.x=predicted[0];this.pose.y=predicted[1];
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
      // Offset calibration: circular mean over the first ~2 s (a single noisy sample left a
      // permanent ~1° yaw bias that bent the whole map). Not refined afterwards: online
      // refinement against the lidar heading let the two drift together (tested worse).
      const offNow = wrapAngle(this.pose.theta - imuSample.compassHeadingRad);
      const cal = this._compassCal;
      let calibrating = false;
      if (cal.n < 120) {
        cal.s += Math.sin(offNow);
        cal.c += Math.cos(offNow);
        cal.n++;
        this.compassDeclinationOffset = Math.atan2(cal.s, cal.c);
        this.lastCompassInnovationDeg = 0;
        calibrating = cal.n < 120; // don't fuse until the offset has averaged down
      }
      const measTheta = wrapAngle(imuSample.compassHeadingRad + this.compassDeclinationOffset);
      this.lastCompassHeadingDeg = (((measTheta * 180) / Math.PI) % 360 + 360) % 360;

      const innovTheta = wrapAngle(measTheta - this.pose.theta);
      this.lastCompassInnovationDeg = (innovTheta * 180) / Math.PI;

      // Reject sudden indoor ferromagnetic spikes (> 38 deg transient), otherwise apply Kalman yaw update
      if (!calibrating && Math.abs(innovTheta) < 0.66) {
        const accRad = ((imuSample.compassAccuracyDeg || 6.0) * Math.PI) / 180;
        const R_mag = Math.max(0.004, accRad * accRad);
        const P_theta = this.P[14];
        // True Kalman gain (no floor): with lidar heading available P_theta is small and the
        // compass barely contributes; without it the compass bounds long-term yaw drift.
        const K_mag = Math.min(0.14, P_theta / (P_theta + R_mag));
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
    const previousCamera = this._cameraAt(visual?.previousAttitude || this.attitude);
    const currentCamera = this._cameraAt(visual?.attitude || this.attitude);

    for (const f of trackedPairs) {
      const g0 = this._projectPixelToGround(f.prevX, f.prevY, previousCamera);
      const g1 = this._projectPixelToGround(f.x, f.y, currentCamera);
      if (!g0 || !g1) continue;

      // Ground point relative motion after compensating for IMU yaw rotation
      const imageYaw = useImu ? (visual?.yaw ?? dTheta) : omegaVisualOnly * visualDt;
      const cosD = Math.cos(imageYaw);
      const sinD = Math.sin(imageYaw);
      // Rotate into the current frame, then remove the midpoint's yaw lever-arm
      // displacement before solving longitudinal travel along the curved motion.
      const g0RotFwd = g0.fwd * cosD + g0.left * sinD;
      const g0RotLeft = -g0.fwd * sinD + g0.left * cosD;

      const offset=this.vehicle.referenceOffsetM;
      const sinc=Math.abs(imageYaw)<1e-8?1:sinD/imageYaw;
      if(Math.abs(sinc)<.1)continue; // Longitudinal motion is unobservable near a half-turn.
      const vSample = (g0RotFwd - g1.fwd-offset*(1-cosD)) / (visualDt*sinc);
      const expectedLeft=offset*sinD+(Math.abs(imageYaw)<1e-8?0:vSample*visualDt*(cosD-1)/imageYaw);
      const latErr = Math.abs(g0RotLeft - g1.left-expectedLeft);

      // Near floor only: with the phone tilted up, most floor features are far away, where a few
      // degrees of body pitch (bumps) move the projected point by many centimetres
      const near = g1.fwd - currentCamera.C[0] < (this.mapConfig.voMaxRangeM ?? 1.0);
      if (near && latErr < 0.045 && Math.abs(vSample) < 1.8) {
        vEstimates.push({ velocity: vSample, x: f.x, range: g1.fwd-currentCamera.C[0] });
      }

      // Also estimate yaw rate independently from optical flow horizontal shift
      if (Math.abs(f.dx) < 14 && g0.fwd > 0.25) {
        const omegaSample = ((f.x - f.prevX) / this.fx) / visualDt;
        if (Math.abs(omegaSample) < 5.0) {
          omegaEstimates.push(omegaSample);
        }
      }
    }

    const motion = this._estimateVisualVelocity(vEstimates);
    this.visualMotion = motion;
    this.inlierFlowCount = motion.accepted ? motion.inliers : 0;

    if (motion.accepted) {
      const vVis = motion.velocity;

      // Kalman velocity gain update
      const R_v = motion.measurementVariance;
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

  /** An obstacle (occupied 2D cell) at world (x, y)? */
  isOccupiedAt(wx, wy, thresh = 0.6) {
    const gx = Math.floor((wx - this.gridOriginX + MAP_HALF_M) / GRID_RES_M);
    const gy = Math.floor((wy - this.gridOriginY + MAP_HALF_M) / GRID_RES_M);
    if (gx < 0 || gy < 0 || gx >= GRID_DIM || gy >= GRID_DIM) return false;
    return this.logOdds[gy * GRID_DIM + gx] > thresh;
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

  /**
   * Slides the 16m x 16m window (2D layers + voxel map) by 4 m when the truck nears an edge,
   * allowing unbounded multi-room mapping. Keyframes are stored in their own frames, so nothing
   * is lost; anything outside the new window simply drops out of the grid.
   */
  _checkAndShiftGridOrigin() {
    const margin = MAP_HALF_M - 2.0;
    const dx = this.pose.x - this.gridOriginX;
    const dy = this.pose.y - this.gridOriginY;
    const shiftX = Math.abs(dx) > margin ? Math.sign(dx) * 4.0 : 0;
    const shiftY = Math.abs(dy) > margin ? Math.sign(dy) * 4.0 : 0;
    if (shiftX === 0 && shiftY === 0) return;
    const cellsX = Math.round(shiftX / GRID_RES_M);
    const cellsY = Math.round(shiftY / GRID_RES_M);
    this.voxelMap.shift(cellsX, cellsY);
    this.gridOriginX = this.voxelMap.originX;
    this.gridOriginY = this.voxelMap.originY;
    this._aliasMapLayers();
    this._mapImageKey = null;
  }

  _aliasMapLayers() {
    this.logOdds = this.voxelMap.logOdds2D;
    this.maxHeightGrid = this.voxelMap.maxZ;
    this.minHeightGrid = this.voxelMap.minZ;
  }

  setMapViewMode(mode) {
    const mv = this.mapView;
    mv.mode = mode === 'follow' ? 'follow' : 'manual';
    mv.velX = mv.velY = mv.rotVel = 0;
    mv.fitTarget = null;
    if (mode === 'follow') {
      mv.followRight = mv.followAhead = 0;
      mv.carYawOffset = 0;
    }
  }

  setMap3DMode(enabled) {
    this.mapView.is3D = Boolean(enabled);
  }

  /** 'map' (north-up / world-fixed) or 'car' (heading-up, sprung follow). */
  setMapOrientation(orient, { keepMode = false } = {}) {
    const mv = this.mapView;
    const next = orient === 'car' ? 'car' : 'map';
    const changed = next !== mv.orient;
    if (changed) mv.rotVel = 0;
    mv.userRot2D = 0;
    mv.orient = next;
    if (mv.orient === 'car') {
      mv.carYawOffset = 0;
      // Car view starts on its driving framing
      if (!keepMode) mv.mode = 'follow';
      mv.fitTarget = null;
      if (changed) {
        mv.mapSpanM = mv.spanM;
        mv.spanTarget = CAR_VIEW_SPAN_M;
        mv.orbitPitch = CAR_VIEW_PITCH;
        mv.followAhead = 0; mv.followRight = 0;
      }
    } else if (changed) {
      if (mv.mapSpanM !== null) mv.spanTarget = mv.mapSpanM;
      mv.mapSpanM = null;
    }
  }

  toggleMapOrientation() {
    this.setMapOrientation(this.mapView.orient === 'car' ? 'map' : 'car');
    return this.mapView.orient;
  }

  /** Current view yaw for the compass: north is drawn rotated clockwise by this angle. */
  getMapViewYaw() {
    return this.mapView.is3D ? this.mapView.orbitYaw : (this.mapView.rot2D || 0);
  }

  /** Turns the view by dRad (two-finger twist): the 3D orbit, or the 2D map's rotation. */
  rotateMap(dRad) {
    const mv = this.mapView;
    if (mv.is3D) { this.orbitMapBy(dRad, 0); return; }
    if (mv.orient === 'car') mv.carYawOffset = wrapAngle((mv.carYawOffset || 0) + dRad);
    mv.userRot2D = wrapAngle((mv.userRot2D || 0) + dRad);
    mv.rot2D = wrapAngle((mv.rot2D || 0) + dRad);
    mv.rotVel = 0;
  }

  orbit3DMapByPixels(dPx, dPy) {
    this.orbitMapBy(-dPx * 0.0085, dPy * 0.0075);
  }

  /** Orbit the 3D camera (radians). While car-locked this sets an offset from behind the car. */
  orbitMapBy(dYaw, dPitch) {
    const mv = this.mapView;
    mv.orbitYaw = wrapAngle(mv.orbitYaw + dYaw);
    if (mv.orient === 'car') mv.carYawOffset = wrapAngle(mv.carYawOffset + dYaw);
    mv.orbitPitch = clamp(mv.orbitPitch + dPitch, 0.16, 1.42);
    mv.lastOrbitT = typeof performance !== 'undefined' ? performance.now() : Date.now();
  }

  zoomMap(factor, anchorCanvasX = null, anchorCanvasY = null, width = 520, height = 520) {
    const oldSpan = this.mapView.spanM;
    const newSpan = clamp(oldSpan * factor, MAP_MIN_SPAN_M, MAP_MAX_SPAN_M);
    this.mapView.spanTarget = null; // manual zoom overrides any zoom animation
    this.mapView.fitTarget = null;
    // Follow zooms around the chosen truck framing; cursor anchoring would fight tracking.
    if (this.mapView.mode !== 'follow' && anchorCanvasX !== null && anchorCanvasY !== null) {
      const worldBefore = this.canvasToWorld(anchorCanvasX, anchorCanvasY, width, height);
      this.mapView.spanM = newSpan;
      const worldAfter = this.canvasToWorld(anchorCanvasX, anchorCanvasY, width, height);
      this.mapView.cx += worldBefore.x - worldAfter.x;
      this.mapView.cy += worldBefore.y - worldAfter.y;
    } else {
      this.mapView.spanM = newSpan;
    }
  }

  panMapByPixels(dPx, dPy, width = 520, height = 520, anchorX=width/2, anchorY=height/2) {
    this.mapView.fitTarget = null;
    const oldX = this.mapView.cx, oldY = this.mapView.cy;
    const size = Math.min(width, height);
    const scale = size / this.mapView.spanM;
    if (this.mapView.is3D) {
      // Grab the ground under the pointer, including perspective foreshortening.
      // Sky drags use the centre instead of an unstable intersection at the horizon.
      const cam=this._get3DCameraParams(width,height);
      const ground=y=>cam.sinP+(y-height*.5)/cam.focalPx*cam.cosP>.08;
      if(!ground(anchorY)||!ground(anchorY-dPy)){anchorX=width/2;anchorY=height/2;}
      if(!ground(anchorY-dPy))return;
      const before=this.canvasToWorld(anchorX-dPx,anchorY-dPy,width,height);
      const after=this.canvasToWorld(anchorX,anchorY,width,height);
      this.mapView.cx+=before.x-after.x;
      this.mapView.cy+=before.y-after.y;
    } else {
      // Screen delta (y-up) rotated into the world by the view rotation
      const r = this.mapView.rot2D || 0;
      const sx = -dPx / scale;
      const sy = dPy / scale;
      this.mapView.cx += sx * Math.cos(r) - sy * Math.sin(r);
      this.mapView.cy += sx * Math.sin(r) + sy * Math.cos(r);
    }
    const mv = this.mapView;
    if (mv.mode === 'follow') {
      // Store framing in view axes so heading-up framing turns with the truck.
      const yaw = this.getMapViewYaw(), dx = mv.cx - oldX, dy = mv.cy - oldY;
      mv.followRight = (mv.followRight || 0) + dx * Math.cos(yaw) + dy * Math.sin(yaw);
      mv.followAhead = (mv.followAhead || 0) - dx * Math.sin(yaw) + dy * Math.cos(yaw);
      mv.velX = mv.velY = 0;
      // Dragged the truck off the screen: that's looking somewhere else, not framing the truck.
      // Follow would swing this far-off view around the truck as it turns, so it becomes Free.
      if (!this.mapPointOnScreen(this.pose.x, this.pose.y, this.pose.z || 0, width, height)) this.setMapViewMode('manual');
    }
  }

  /** Whether a map point is drawn inside the canvas (by `marginPx` at least), in the current view. */
  mapPointOnScreen(x, y, z, width, height, marginPx = 0) {
    const mv = this.mapView;
    let px, py;
    if (mv.is3D) {
      const p = this._project3D(x, y, z, this._get3DCameraParams(width, height));
      if (!p) return false;
      ({ px, py } = p);
    } else {
      const scale = Math.min(width, height) / mv.spanM, r = mv.rot2D || 0;
      const dx = x - mv.cx, dy = y - mv.cy;
      px = width / 2 + (dx * Math.cos(r) + dy * Math.sin(r)) * scale;
      py = height / 2 - (-dx * Math.sin(r) + dy * Math.cos(r)) * scale;
    }
    return px >= marginPx && px <= width - marginPx && py >= marginPx && py <= height - marginPx;
  }

  /**
   * Free, tapped again: frame the room, the floor inside the walls, as large as the view allows
   * at its current angle (2D rotation, or 3D orbit and tilt). Eases there; any pan or zoom stops it.
   */
  fitMapToWalls(width, height) {
    const mv = this.mapView;
    const pts = this._roomPoints();
    if (!pts.length) return false;
    const yaw = mv.is3D ? mv.orbitYaw : (mv.rot2D || 0);
    const c = Math.cos(yaw), s = Math.sin(yaw);
    // Extent along the view's right / up axes (trimmed a little so a stray hit can't shrink the room)
    const R = pts.map((p) => p[0] * c + p[1] * s).sort((a, b) => a - b);
    const U = pts.map((p) => -p[0] * s + p[1] * c).sort((a, b) => a - b);
    const q = (A, f) => A[Math.min(A.length - 1, Math.max(0, Math.round(f * (A.length - 1))))];
    const r0 = q(R, .003), r1 = q(R, .997), u0 = q(U, .003), u1 = q(U, .997);
    const mid = (r, u) => [r * c - u * s, r * s + u * c];
    let [cx, cy] = mid((r0 + r1) / 2, (u0 + u1) / 2);
    const size = Math.min(width, height), PAD = 1.08;
    let span = Math.max((r1 - r0) * size / width, (u1 - u0) * size / height) * PAD;
    if (mv.is3D) {
      // Perspective: find the largest zoom that keeps the room's corners (floor and wall tops)
      // on screen, re-centring between the near and far edges as it changes
      const z0 = this.pose.z || 0, corners = [];
      for (const [r, u] of [[r0, u0], [r1, u0], [r0, u1], [r1, u1]]) {
        const [x, y] = mid(r, u);
        corners.push([x, y, z0], [x, y, z0 + 0.25]);
      }
      const saved = { cx: mv.cx, cy: mv.cy, spanM: mv.spanM };
      const fits = (sp) => {
        mv.spanM = sp;
        const cam = this._get3DCameraParams(width, height), m = size * 0.03;
        let top = Infinity, bottom = -Infinity, ok = true;
        for (const [x, y, z] of corners) {
          const p = this._project3D(x, y, z, cam);
          if (!p) { ok = false; break; }
          top = Math.min(top, p.py); bottom = Math.max(bottom, p.py);
          if (p.px < m || p.px > width - m) ok = false;
        }
        return { ok: ok && top >= m && bottom <= height - m, top, bottom, cam };
      };
      for (let pass = 0; pass < 4; pass++) {
        mv.cx = cx; mv.cy = cy;
        let lo = MAP_MIN_SPAN_M, hi = MAP_MAX_SPAN_M;
        for (let i = 0; i < 30; i++) { const m = (lo + hi) / 2; if (fits(m).ok) hi = m; else lo = m; }
        span = hi;
        // Balance the top and bottom margins: slide the target along the view's up axis
        const f = fits(span);
        if (!Number.isFinite(f.top) || !Number.isFinite(f.bottom)) break;
        const shiftPx = ((f.top + f.bottom) / 2) - height / 2;
        if (Math.abs(shiftPx) < 1) break;
        const g = this.canvasToWorld(width / 2, height / 2 + shiftPx, width, height);
        if (!g || !Number.isFinite(g.x)) break;
        cx = g.x; cy = g.y;
      }
      Object.assign(mv, saved);
    }
    this.setMapViewMode('manual');
    mv.spanTarget = null;
    mv.fitTarget = { cx, cy, spanM: clamp(span, MAP_MIN_SPAN_M, MAP_MAX_SPAN_M) };
    return true;
  }

  /** Map points (x, y) of the room: wall cells and the floor seen between them, subsampled. */
  _roomPoints() {
    const w = voxelWalls(this.voxelMap, this.pose?.z || 0), pts = [];
    if (w) {
      const step = Math.max(1, Math.round(Math.sqrt(w.w * w.h / 40000)));
      for (let gy = 0; gy < w.h; gy += step) for (let gx = 0; gx < w.w; gx += step) {
        if (w.data[gy * w.w + gx]) pts.push([w.x0 + (gx + .5) * w.res, w.y0 + (gy + .5) * w.res]);
      }
    }
    if (pts.length < 4) {
      const b = this.exploredBounds;
      return b ? [[b.minX, b.minY], [b.maxX, b.minY], [b.minX, b.maxY], [b.maxX, b.maxY]] : [];
    }
    pts.push([this.pose.x, this.pose.y]);
    return pts;
  }

  _updateMapCamera(width = 1, height = 1) {
    this._recomputeExploredBounds();
    const mv = this.mapView;
    const now = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const dt = mv.lastT ? clamp((now - mv.lastT) / 1000, 0.001, 0.05) : 1 / 60;
    mv.lastT = now;
    const carLocked = mv.orient === 'car';
    // Rotation spring (critically damped, ω = 3.2 rad/s → ~1 s to settle, no overshoot)
    const W_ROT = 3.2;
    let rotTarget = null;
    if (carLocked && mv.mode !== 'manual') rotTarget = this.pose.theta - Math.PI / 2 + (mv.carYawOffset || 0);
    else if (!carLocked && !mv.is3D) rotTarget = mv.userRot2D || 0;
    const rotKey = mv.is3D ? 'orbitYaw' : 'rot2D';
    if (!mv.is3D && !carLocked && Math.abs(mv.rot2D - (mv.userRot2D || 0)) < 1e-4 && Math.abs(mv.rotVel) < 1e-4) {
      mv.rot2D = mv.userRot2D || 0;
      mv.rotVel = 0;
    } else if (rotTarget !== null) {
      const err = wrapAngle(rotTarget - mv[rotKey]);
      mv.rotVel += (W_ROT * W_ROT * err - 2 * W_ROT * mv.rotVel) * dt;
      mv[rotKey] = wrapAngle(mv[rotKey] + mv.rotVel * dt);
    } else {
      mv.rotVel = 0;
    }
    // Animated zoom (entering / leaving car view)
    if (mv.spanTarget !== null) {
      mv.spanM += (mv.spanTarget - mv.spanM) * (1 - Math.exp(-5 * dt));
      if (Math.abs(mv.spanTarget - mv.spanM) < 0.005) {
        mv.spanM = mv.spanTarget;
        mv.spanTarget = null;
      }
    }

    // 2D keeps easing back to north when switching to 3D and back
    if (mv.is3D && !carLocked && mv.rot2D !== 0) mv.rot2D = 0;

    if (mv.mode === 'follow') {
      // Aim ahead in car view so the body sits below center. Moving the actual
      // camera target keeps rendering and click-to-world projection in agreement.
      const W_POS = 4.5;
      let ahead = 0;
      const yaw = mv.is3D ? mv.orbitYaw : mv.rot2D;
      if (carLocked) {
        if (mv.is3D) {
          const cam = this._get3DCameraParams(width, height);
          // Put the body's center (6 cm high) at 70% of screen height when
          // perspective allows it. At close zoom / shallow pitch, keep the
          // rear upper corners of the 16.2 cm truck beyond the near plane.
          const q = 0.20 * height / cam.focalPx;
          const desired = (q * (cam.dist - .06 * cam.sinP) + .06 * cam.cosP)
            / (cam.sinP + q * cam.cosP);
          const safe = (cam.dist - .16 - .12 * cam.sinP) / cam.cosP - .09;
          ahead = Math.max(0, Math.min(desired, safe));
        } else {
          ahead = mv.spanM * .20 * height / Math.min(width, height);
        }
      }
      ahead += mv.followAhead || 0;
      const right = mv.followRight || 0;
      const tx = this.pose.x - Math.sin(yaw) * ahead + Math.cos(yaw) * right;
      const ty = this.pose.y + Math.cos(yaw) * ahead + Math.sin(yaw) * right;
      mv.velX += (W_POS * W_POS * (tx - mv.cx) - 2 * W_POS * mv.velX) * dt;
      mv.velY += (W_POS * W_POS * (ty - mv.cy) - 2 * W_POS * mv.velY) * dt;
      mv.cx += mv.velX * dt;
      mv.cy += mv.velY * dt;
      return;
    }
    mv.velX = 0;
    mv.velY = 0;
    // Free, fitting the room (fitMapToWalls): ease there
    const fit = mv.fitTarget;
    if (fit) {
      const a = 1 - Math.exp(-6 * dt);
      mv.cx += (fit.cx - mv.cx) * a;
      mv.cy += (fit.cy - mv.cy) * a;
      mv.spanM += (fit.spanM - mv.spanM) * a;
      if (Math.hypot(fit.cx - mv.cx, fit.cy - mv.cy) < 0.002 && Math.abs(fit.spanM - mv.spanM) < 0.003) {
        mv.cx = fit.cx; mv.cy = fit.cy; mv.spanM = fit.spanM;
        mv.fitTarget = null;
      }
    }
  }

  /**
   * Projects the 8x8 VL53L7CX ToF zones into the Bluefox NX1 camera frame using the
   * user's extrinsic calibration parameters (yawDeg, pitchDeg, offsetMm, fovDeg).
   */
  projectToFZones(tofZones, vehiclePitch = 0, vehicleRoll = 0) {
    this._syncCameraModel();
    if (!tofZones || tofZones.length === 0) {
      // An explicit empty measurement invalidates old zones; a missing tick may hold
      // the last frame briefly between 5 Hz measurements. Replicas do not advance this clock.
      if (tofZones || this._clockS - this._tofOverlayAt > 0.3) this.projectedTofZones = [];
      return [];
    }
    this._tofOverlayAt = this._clockS;

    const cal = this.tofCalibration;
    const fovRad = (cal.fovDeg * Math.PI) / 180;
    const yawRad = (cal.yawDeg * Math.PI) / 180;
    const pitchTrimRad = (cal.pitchDeg * Math.PI) / 180;
    const cosYaw = Math.cos(yawRad);
    const sinYaw = Math.sin(yawRad);
    const cosPitchTrim = Math.cos(pitchTrimRad);
    const sinPitchTrim = Math.sin(pitchTrimRad);
    const rollRad = ((cal.rollDeg || 0) * Math.PI) / 180; // mount lean, + = left (tof8-floor-cal.js)
    const cosRoll = Math.cos(rollRad), sinRoll = Math.sin(rollRad);
    // 8x8 mount (hood, angled down) and camera (front lens at one end of the sideways phone)
    const c8 = Math.cos(TOF8X8_PITCH_DOWN), s8 = Math.sin(TOF8X8_PITCH_DOWN);
    const o8 = [LAYOUT.tof8x8[0], 0, TOF8X8_MOUNT_Z + cal.offsetMm / 1000];
    const bodyCamera = this._cameraAt({ pitch: 0, roll: 0 });
    const sinVP = Math.sin(vehiclePitch);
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

      // 3D point in ToF sensor frame (X right, Y down, Z forward), with yaw / pitch trims
      const lx = z.distM * tx * invLen;
      const ly = z.distM * ty * invLen;
      const lz = z.distM * invLen;
      const rx1 = lx * cosYaw + lz * sinYaw;
      const rz1 = -lx * sinYaw + lz * cosYaw;
      const ry2 = ly * cosPitchTrim - rz1 * sinPitchTrim;
      const rz2 = ly * sinPitchTrim + rz1 * cosPitchTrim;

      // Sensor frame → vehicle frame (fwd, left, up above the floor); the mount's lean undone last
      const fwd = o8[0] + rz2 * c8 - ry2 * s8;
      const l0 = -rx1, u0 = -rz2 * s8 - ry2 * c8;
      const left = l0 * cosRoll + u0 * sinRoll;
      const up = o8[2] + u0 * cosRoll - l0 * sinRoll;

      // Vehicle frame → camera optical frame (x right, y down, z forward)
      const imagePoint = this._projectLocal3DToPixel(fwd, left, up, bodyCamera);
      // Keep off-camera zones for geometry/diagnostics without clamping them into the image.
      const uPx = imagePoint?.u ?? -2*this.w;
      const vPx = imagePoint?.v ?? -2*this.h;
      const cellWPx = (this.fx * cellAngularRad) / this.w;
      const cellHPx = (this.fy * cellAngularRad) / this.h;

      const worldZ = up + fwd * sinVP;
      const wx = this.pose.x + fwd * cosT - left * sinT;
      const wy = this.pose.y + fwd * sinT + left * cosT;

      const isObstacle = worldZ > 0.042 && z.distM < 1.65 && fwd > 0.14;

      projected.push({
        row: z.row,
        col: z.col,
        distM: z.distM,
        hitType: z.hitType,
        uNorm: (uPx+.5) / this.w,
        vNorm: (vPx+.5) / this.h,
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

  /* ======================================================================================== */
  /* Range-sensor mapping: attitude, 3D rays, scan-to-map matching, voxel insertion            */
  /* ======================================================================================== */

  /**
   * Pitch / roll from IMU (complementary filter: gyro integration + gravity direction) and
   * vehicle height from integrating speed along the pitched heading.
   * Convention: pitch > 0 = nose up, roll > 0 = left side up.
   */
  _updateAttitude(imuSample, dt) {
    const att = this.attitude;
    if (!this.sensorConfig?.nx1Imu || !imuSample?.accel) {
      att.pitch *= 0.95;
      att.roll *= 0.95;
      return;
    }
    const g = 9.81;
    const aLin = (this.pose.v - att.prevV) / Math.max(1e-3, dt);
    att.prevV = this.pose.v;
    att.aLin = 0.8 * att.aLin + 0.2 * aLin;
    const omega = (imuSample.gyro?.z || 0) - this.pose.bOmega;
    // Yaw acceleration (smoothed) for the lever-arm term below
    const dOm = (omega - (att.prevOmega ?? omega)) / Math.max(1e-3, dt);
    att.prevOmega = omega;
    att.dOmega = 0.7 * (att.dOmega || 0) + 0.3 * dOm;
    // IMU convention: vehicle body frame (x fwd, y left, z up), accel = specific force (a left-up
    // roll reads +g·sin(roll) on y), gyro = right-hand body rates (nose-up pitch rate = −gyro.y).
    // Expected motion part of the reading: forward accel on x; on y the centripetal v·ω plus the
    // IMU's lever arm ahead of the rear axle (the turn pivot) times yaw acceleration.
    const innovX = (imuSample.accel.x || 0) - att.aLin;
    const innovY = (imuSample.accel.y || 0) - this.pose.v * omega - IMU_AHEAD_OF_REAR_AXLE_M * att.dOmega;
    const pitchAcc = Math.asin(clamp(innovX / g, -0.6, 0.6));
    const rollAcc = Math.asin(clamp(innovY / g, -0.6, 0.6));
    // Trust gravity less while the reading disagrees strongly with level (bumps, contact jolts,
    // unmodelled slip): a real tilt also shows on the gyro, which carries it meanwhile.
    const k = this.mapConfig?.attitudeGain ?? 0.04;
    const kp = k / (1 + (innovX / ATT_GATE_MS2) ** 2);
    const kr = k / (1 + (innovY / ATT_GATE_MS2) ** 2);
    // Euler-angle rates from body rates (ZYX; pitch nose-up, roll left-up). The yaw-rate terms
    // matter: rolled 2° while turning at 1.2 rad/s, r·sin(roll) alone tilts pitch by 2°/s.
    const gx = imuSample.gyro?.x || 0;
    const gy = imuSample.gyro?.y || 0;
    const sR = Math.sin(att.roll), cR = Math.cos(att.roll);
    const pitchRate = -gy * cR + omega * sR;
    const rollRate = gx - (gy * sR + omega * cR) * Math.tan(att.pitch);
    att.pitch = (1 - kp) * (att.pitch + pitchRate * dt) + kp * pitchAcc;
    att.roll = (1 - kr) * (att.roll + rollRate * dt) + kr * rollAcc;
    // Integrate height along the pitched heading. Anchor slow drift to measured
    // ground now under the truck, rather than pulling an elevated rug/platform
    // back down to world zero. Unknown ground supplies no height correction.
    const ground=[];
    const col=this.voxelMap.worldToCol(this.pose.x,this.pose.y);
    if(col>=0) {
      const gx=col%GRID_DIM,gy=Math.floor(col/GRID_DIM);
      for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++) {
        if(gx+dx<0||gx+dx>=GRID_DIM||gy+dy<0||gy+dy>=GRID_DIM)continue;
        const z=this.voxelMap.groundZ[(gy+dy)*GRID_DIM+gx+dx];
        if(Number.isFinite(z))ground.push(z);
      }
    }
    ground.sort((a,b)=>a-b);
    // Retain the established origin-level bias correction for the low-floor
    // envelope. Switch to measured support only after climbing above it, with
    // hysteresis so small bumps/noise cannot create a self-reinforcing Z drift.
    this._heightOnRaisedSurface=Math.abs(this.pose.z)>.035||this._heightOnRaisedSurface&&Math.abs(this.pose.z)>.02;
    const anchor=this._heightOnRaisedSurface
      ? ground.length>=3&&ground.at(-1)-ground[0]<.025 ? ground[Math.floor(ground.length/2)] : this.pose.z
      : 0;
    const correction=this._heightOnRaisedSurface?clamp(anchor-this.pose.z,-.025,.025):anchor-this.pose.z;
    this.pose.z += this.pose.v * Math.sin(att.pitch) * dt + correction*dt/Z_LEAK_TAU_S;
  }

  /**
   * Collects every range return of this frame as a 3D ray in the *levelled* vehicle frame
   * (attitude applied, yaw not applied; origin at the ground contact point under the vehicle).
   * Each sensor only has to describe its mount point and beam direction, so new or better
   * sensors plug in by adding another block here.
   *
   * Writes into this._rays (stride RAY_STRIDE) and returns the ray count.
   */
  _collectRays(tofZones, perimeterToF, d500Scan) {
    const cr = Math.cos(this.attitude.roll);
    const sr = Math.sin(this.attitude.roll);
    const cp = Math.cos(this.attitude.pitch);
    const sp = Math.sin(this.attitude.pitch);
    const buf = this._rays;
    let n = 0;
    const push = (bx0, by0, bz0, bx1, by1, bz1, hit, src) => {
      if (n >= MAX_RAYS) return;
      // roll about +x, then pitch about +y (nose-up positive)
      let y = by0 * cr - bz0 * sr;
      let z = by0 * sr + bz0 * cr;
      const o = n * RAY_STRIDE;
      buf[o] = bx0 * cp - z * sp;
      buf[o + 1] = y;
      buf[o + 2] = bx0 * sp + z * cp;
      y = by1 * cr - bz1 * sr;
      z = by1 * sr + bz1 * cr;
      buf[o + 3] = bx1 * cp - z * sp;
      buf[o + 4] = y;
      buf[o + 5] = bx1 * sp + z * cp;
      buf[o + 6] = hit ? 1 : 0;
      buf[o + 7] = src;
      n++;
    };

    // D500 360° LiDAR (top turret)
    if (this.sensorConfig?.d500Lidar360 && d500Scan?.length) {
      for (const ray of d500Scan) {
        const c = Math.cos(ray.relAngle);
        const s = Math.sin(ray.relAngle);
        // A person's leg (people.js): clears the floor up to them, but isn't written as a wall
        const person = ray.dynamic === true;
        const isHit = !person && ray.hit && ray.distM <= D500_MAX_HIT_M && ray.distM > 0.05;
        const len = person ? ray.distM - 0.08 : isHit ? ray.distM : Math.min(ray.distM, D500_MAX_FREE_M);
        if (len < 0.05) continue;
        const dx = LAYOUT.d500Centre[0]; // lidar sits behind the vehicle origin
        push(dx, 0, D500_MOUNT_Z, dx + c * len, s * len, D500_MOUNT_Z, isHit, SRC_D500);
      }
    }

    // TOF400C perimeter beams (40 mm): whichever are fitted (vehicle-spec.js LAYOUT.tofs)
    if (this.sensorConfig?.tof400c3x && perimeterToF) {
      for (const key of Object.keys(TOF400C_MOUNTS)) {
        const beam = perimeterToF[key];
        if (!beam) continue;
        const m = TOF400C_MOUNTS[key];
        const c = Math.cos(beam.relAngle);
        const s = Math.sin(beam.relAngle);
        // Close range only: they're for low obstacles the lidar passes over; far returns from
        // slightly-off mounts would smear walls the lidar already has
        const isHit = beam.hit && beam.distM <= TOF_MAP_MAX_M;
        const len = isHit ? beam.distM : Math.min(beam.distM, TOF_MAP_MAX_M);
        const mz = Number.isFinite(m.z) ? m.z : TOF400C_MOUNT_Z; // measured lens height
        push(m.x, m.y, mz, m.x + c * len, m.y + s * len, mz, isHit, SRC_TOF4);
      }
    }

    // VL53L7CX 8x8 multizone (calibrated extrinsics, 3D fan)
    this._tofRayIndex = -1;
    if (this.tofAssistEnabled && tofZones?.length) {
      this._tofRayIndex = n;
      const cal = this.tofCalibration;
      const fovRad = (cal.fovDeg * Math.PI) / 180;
      const yawRad = (cal.yawDeg * Math.PI) / 180;
      const ptRad = (cal.pitchDeg * Math.PI) / 180;
      const cy = Math.cos(yawRad), sy = Math.sin(yawRad);
      const cpt = Math.cos(ptRad), spt = Math.sin(ptRad);
      const rlRad = ((cal.rollDeg || 0) * Math.PI) / 180; // mount lean, + = left
      const crl = Math.cos(rlRad), srl = Math.sin(rlRad);
      const cc = Math.cos(TOF8X8_PITCH_DOWN), sc = Math.sin(TOF8X8_PITCH_DOWN);
      const offZ = cal.offsetMm / 1000; // height trim of the 8x8 mount
      for (const zn of tofZones) {
        const tx = Math.tan(((zn.col + 0.5) / 8 - 0.5) * fovRad);
        const ty = Math.tan(((zn.row + 0.5) / 8 - 0.5) * fovRad);
        const inv = 1 / Math.hypot(tx, ty, 1);
        const isHit = zn.distM < 2.0;
        const d = isHit ? zn.distM : Math.min(zn.distM, 1.8);
        // sensor optical frame: x right, y down, z forward
        const lx = d * tx * inv;
        const ly = d * ty * inv;
        const lz = d * inv;
        const rx = lx * cy + lz * sy;
        const rz1 = -lx * sy + lz * cy;
        const ry = ly * cpt - rz1 * spt;
        const rz = ly * spt + rz1 * cpt;
        const fwd = rz * cc - ry * sc;
        const l0 = -rx, u0 = -rz * sc - ry * cc;
        const up = u0 * crl - l0 * srl;
        const rxr = -(l0 * crl + u0 * srl);    // right, after the lean is undone
        const ox = LAYOUT.tof8x8[0];
        const oz = TOF8X8_MOUNT_Z + offZ;
        const motion = tofZones.motion;
        if (motion) {
          const c = Math.cos(motion.theta), s = Math.sin(motion.theta);
          push(ox * c + motion.x, ox * s + motion.y, oz,
            (ox + fwd) * c + rxr * s + motion.x, (ox + fwd) * s - rxr * c + motion.y, oz + up, isHit, SRC_TOF8);
        } else push(ox, 0, oz, ox + fwd, -rxr, oz + up, isHit, SRC_TOF8);
      }
    }

    // Monocular camera fallback when no forward depth sensor is fitted
    if (this._cameraFresh && !this.sensorConfig?.d500Lidar360 && !this.tofAssistEnabled) {
      this._collectCameraRays(push);
    }
    return n;
  }

  /** Horizon-contact monocular detector converted to rays (hit at contact, free floor otherwise). */
  _collectCameraRays(push) {
    const numCols = 14;
    const isStrictBoulderPixel = (idx) => {
      const lum = this.currGray[idx];
      const r = this.currR[idx];
      const g = this.currG[idx];
      const b = this.currB[idx];
      const isNeutralStone = r >= b && r < b * 1.28 && Math.abs(r - g) < 18;
      return lum > 26 && lum < 112 && isNeutralStone;
    };
    const [camX, camY, camZ] = (this._imageCamera || this._cameraAt(this.attitude)).C;
    for (let c = 0; c < numCols; c++) {
      const u = Math.round(12 + (c / (numCols - 1)) * (this.w - 24));
      let horizonHits = 0;
      for (let y = 24; y <= 36; y += 2) {
        if (isStrictBoulderPixel(y * this.w + u)) horizonHits++;
      }
      let contact = null;
      if (horizonHits >= 4) {
        let yBase = 36;
        let miss = 0;
        for (let y = 38; y <= 88; y += 2) {
          if (isStrictBoulderPixel(y * this.w + u)) { yBase = y; miss = 0; } else if (++miss >= 2) break;
        }
        if (yBase >= 44 && yBase <= 86) {
          const g = this._projectPixelToGround(u, yBase);
          if (g && g.fwd > 0.30 && g.fwd < 1.30) contact = g;
        }
      }
      if (contact) {
        push(camX, camY, camZ, contact.fwd + 0.05, contact.left, 0.06, true, SRC_CAM);
      } else {
        const g = this._projectPixelToGround(u, 78);
        if (g) {
          const s = 1.0 / Math.max(0.2, Math.hypot(g.fwd - camX, g.left - camY));
          push(camX, camY, camZ, camX + (g.fwd - camX) * s * 0.9, camY + (g.left - camY) * s * 0.9, 0.0, false, SRC_CAM);
        }
      }
    }
  }

  /**
   * Full range pipeline for one sensor tick:
   *   rays -> classify -> scan-to-map match (pose correction) -> voxel insertion -> keyframe record
   */
  /**
   * Scan-matching points, evened out: one per MATCH_CELL_M cell (near walls give far more points
   * than far ones and would dominate), each weighted by how squarely its beam meets the surface
   * (glancing returns are the least accurate). Compacts `mp` in place, fills this._matchW.
   */
  _evenMatchPoints(mp, nm) {
    const cell = this.mapConfig.matchCellM ?? 0.04;
    const seen = new Set();
    let k = 0;
    for (let i = 0; i < nm; i++) {
      const x = mp[2 * i], y = mp[2 * i + 1];
      const key = Math.round(x / cell) * 100003 + Math.round(y / cell);
      if (seen.has(key)) continue;
      seen.add(key);
      mp[2 * k] = x; mp[2 * k + 1] = y; k++;
    }
    const w = this._matchW && this._matchW.length >= k ? this._matchW : (this._matchW = new Float32Array(Math.max(k, MAX_RAYS)));
    const ox = LAYOUT.d500Centre[0];
    for (let i = 0; i < k; i++) {
      w[i] = 1;
      if (i === 0 || i === k - 1) continue;
      const ax = mp[2 * i - 2], ay = mp[2 * i - 1], bx = mp[2 * i + 2], by = mp[2 * i + 3];
      const px = mp[2 * i], py = mp[2 * i + 1];
      const tx = bx - ax, ty = by - ay, tl = Math.hypot(tx, ty);
      // Neighbours on the same surface only (consecutive along the scan, close together)
      if (tl < 1e-4 || tl > 0.2 || Math.hypot(px - ax, py - ay) > 0.12 || Math.hypot(bx - px, by - py) > 0.12) continue;
      const rx = px - ox, ry = py, rl = Math.hypot(rx, ry);
      if (rl < 1e-3) continue;
      // |sin| of the angle between the beam and the surface: 1 = square on, 0 = grazing
      const sq = Math.abs(tx * ry - ty * rx) / (tl * rl);
      w[i] = Math.max(0.3, Math.min(1, sq * 1.6));
    }
    return k;
  }

  _updateRangeMapping(dt, tofZones, perimeterToF, d500Scan, vehiclePitch, vehicleRoll) {
    // Overlay projection for the 8x8 grid on the camera feed (pure visualisation)
    const projZones = this.projectToFZones(tofZones, vehiclePitch, vehicleRoll);

    this._rangeTimer += dt;
    const freshRange = Boolean(d500Scan?.length || perimeterToF || tofZones?.length);
    // Producers supply only fresh range frames. Consume each at this tick's pose, even
    // between camera-mapping steps; delaying or dropping it loses depth or changes its pose.
    // Only speculative camera rays retain the mapping-rate limit.
    if (!freshRange && (!this._cameraFresh || this._rangeTimer < RANGE_PERIOD_S)) return;
    this._d500Partial = Boolean(d500Scan?.partial);
    this._rangeTimer = 0;

    const n = this._collectRays(tofZones, perimeterToF, d500Scan);
    if (n === 0) return;
    this.rangeStats.frames++;
    this.rangeStats.lidar += Number(Boolean(d500Scan?.length));
    this.rangeStats.depth += Number(Boolean(tofZones?.length));
    this.rangeStats.perimeter += Number(Boolean(perimeterToF));
    const vm = this.voxelMap;
    // Columns with no ground evidence are assumed level with the vehicle (local planarity)
    const previousGround = vm.defaultGround;
    vm.defaultGround = this.pose.z;
    const buf = this._rays;

    // 1. Classify ray endpoints with the predicted pose (floor / obstacle band / overhang)
    let c = Math.cos(this.pose.theta);
    let s = Math.sin(this.pose.theta);
    const cls = this._rayClass;
    // Normal of the vehicle's local support plane in the levelled ray frame.
    // This follows a ramp with body pitch/roll rather than assuming a horizontal world.
    const supportNx = -Math.sin(vehiclePitch) * Math.cos(vehicleRoll);
    const supportNy = -Math.sin(vehicleRoll);
    const supportNz = Math.cos(vehiclePitch) * Math.cos(vehicleRoll);
    // Tilt alone can mean the truck is climbing a rock. Use that tangent as new
    // ground only when a spatially broad set of measured zones agrees with it.
    let supportCount = 0, supportMinX = Infinity, supportMaxX = -Infinity;
    let supportMinY = Infinity, supportMaxY = -Infinity;
    const supportRows = new Set(), supportCols = new Set();
    if (this._tofRayIndex >= 0) for (let k = 0; k < tofZones.length; k++) {
      const o = (this._tofRayIndex + k) * RAY_STRIDE;
      if (o >= n * RAY_STRIDE || !buf[o + 6]) continue;
      const residual = supportNx * buf[o + 3] + supportNy * buf[o + 4] + supportNz * buf[o + 5];
      if (Math.abs(residual) > .008) continue;
      supportCount++; supportRows.add(tofZones[k].row); supportCols.add(tofZones[k].col);
      supportMinX = Math.min(supportMinX, buf[o + 3]); supportMaxX = Math.max(supportMaxX, buf[o + 3]);
      supportMinY = Math.min(supportMinY, buf[o + 4]); supportMaxY = Math.max(supportMaxY, buf[o + 4]);
    }
    const supportGround = supportCount >= 12 && supportRows.size >= 2 && supportCols.size >= 4 &&
      supportMaxX - supportMinX >= .04 && supportMaxY - supportMinY >= .08;
    let nm = 0;
    const mp = this._matchPts;
    for (let i = 0; i < n; i++) {
      const o = i * RAY_STRIDE;
      cls[i] = CLS_NONE;
      if (!buf[o + 6]) continue;
      if (buf[o + 7] === SRC_TOF8 &&
          supportNx * buf[o + 3] + supportNy * buf[o + 4] + supportNz * buf[o + 5] < -BAND_LO) {
        // A wide zone can return a distant surface despite its centre ray pointing
        // into nearby floor. It is not evidence for lowering ground under that ray.
        cls[i] = CLS_REJECT;
        this.mapStats.tofBelowSupport = (this.mapStats.tofBelowSupport || 0) + 1;
        continue;
      }
      const wx = this.pose.x + buf[o + 3] * c - buf[o + 4] * s;
      const wy = this.pose.y + buf[o + 3] * s + buf[o + 4] * c;
      const wz = this.pose.z + buf[o + 5];
      const col = vm.worldToCol(wx, wy);
      const knownGround = col >= 0 && Number.isFinite(vm.groundZ[col]);
      // Unobserved front-depth ground follows the body's local tangent, not a
      // horizontal world plane. Measured local ground takes precedence.
      const supportZ = this.pose.z - (supportNx * buf[o + 3] + supportNy * buf[o + 4]) / Math.max(.25, supportNz);
      const g = knownGround ? vm.groundAt(col) : buf[o + 7] === SRC_TOF8 && supportGround ? supportZ : this.pose.z;
      const zRel = wz - g;
      if (buf[o + 7] === SRC_D500 && buf[o + 5] < buf[o + 2]) {
        const len = Math.hypot(buf[o + 3] - buf[o], buf[o + 4] - buf[o + 1], buf[o + 5] - buf[o + 2]);
        if (zRel < BAND_LO + D500_FLOOR_TOL_PER_M * len) {
          const k = Math.max(0, len - D500_FLOOR_BACKOFF_M) / len;
          buf[o + 3] = buf[o] + (buf[o + 3] - buf[o]) * k;
          buf[o + 4] = buf[o + 1] + (buf[o + 4] - buf[o + 1]) * k;
          buf[o + 5] = buf[o + 2] + (buf[o + 5] - buf[o + 2]) * k;
          buf[o + 6] = 0;
          this.mapStats.d500FloorRays = (this.mapStats.d500FloorRays || 0) + 1;
          continue;
        }
      }
      if (zRel < BAND_LO) cls[i] = CLS_FLOOR;
      else if (zRel <= BAND_HI) cls[i] = CLS_BAND;
      else cls[i] = CLS_OVER;
      // Scan matching only uses D500 points near the scan plane's nominal height: when bumps tilt
      // the plane, far points land on other surfaces (sofa skirt, table legs vs. top) than the
      // ones the map was built from at level, and pull the match.
      const offPlane = buf[o + 7] === SRC_D500 && Math.abs(zRel - D500_MOUNT_Z) > (this.mapConfig.matchPlaneTolM ?? 0.04);
      // The planar matcher needs one consistent scan height. Front depth returns see low
      // surfaces outside that plane; keep them in the 3D/navigation map, not the pose fit.
      if (cls[i] === CLS_BAND && buf[o + 7] === SRC_D500 && !offPlane && nm < MAX_RAYS) {
        mp[2 * nm] = buf[o + 3];
        mp[2 * nm + 1] = buf[o + 4];
        nm++;
      }
    }

    // Colour 8x8 overlay by the 3D classification
    if (this._tofRayIndex >= 0 && projZones.length) {
      for (let k = 0; k < projZones.length; k++) {
        const ci = cls[this._tofRayIndex + k];
        projZones[k].isObstacle = ci === CLS_BAND || ci === CLS_OVER;
        projZones[k].rejected = ci === CLS_REJECT;
      }
    }

    // 2. Scan-to-map matching against the likelihood field of the current map
    const moving =
      this.mapLost || // Continue trying to reacquire while a tracking-loss stop holds still.
      this._hasRecentVisualMotion() ||
      Math.abs(this.pose.v) > 0.015 ||
      Math.abs(this.lastControlPrior?.v || 0) > 0.015 ||
      Math.abs(this.lastControlPrior?.omega || 0) > 0.03;
    this.scanMatch.attempted = false;
    const blindOn = this.driveConfig?.blindDrive !== false;
    let contradicts = false; // a failed match whose points fall on floor already seen open
    // A tilted scan cuts a different slice of ramps/furniture. A 2D match can
    // look confident while pulling the pose along that new slice. Keep mapping
    // the 3D rays, but coast on camera/IMU/control motion until level again.
    const measuredCrossing=this.sensorConfig.frontTof8x8&&this.driveConfig.crawlerAssist!==false&&
      this._crawlerSupport.expectedContact(this.pose,this._clockS);
    const crossingCoast=measuredCrossing||this._scanCoastSince!=null&&this._clockS-this._scanCoastSince<3;
    const stableScanPlane=!crossingCoast||Math.abs(vehiclePitch)<.087&&Math.abs(vehicleRoll)<.087;
    if(stableScanPlane)this._scanCoastSince=null;
    else if(this._scanCoastSince==null)this._scanCoastSince=this._clockS;
    const scanCoasting=!stableScanPlane&&this._clockS-this._scanCoastSince<3;
    this.scanMatch.coasting=scanCoasting;
    if(scanCoasting) {this.scanMatch.ok=false;this.scanMatch.score=0;this.scanMatch.inlierFrac=0;}
    if(!stableScanPlane) {
      this._lastMatchPose=null;
      this._odomAcc.pred=0;this._odomAcc.true=0;
    }
    // Lost: keep matching (wider) while stopped too, to find its place again
    if (stableScanPlane && (moving || (blindOn && this._lostSince !== null) || this._clockS - (this._idleScanProbeS ?? -Infinity) >= .5) && nm >= 10 && this._hasSurroundScanner() && !this._d500Partial) {
      this._idleScanProbeS = this._clockS;
      const even = this.mapConfig.matchEven !== false;
      if (even) nm = this._evenMatchPoints(mp, nm);
      const vm0 = this.voxelMap;
      this.likelihood.buildFromGridCentroids(
        this.logOdds, vm0.colFx, vm0.colFy, GRID_DIM,
        this.gridOriginX - MAP_HALF_M, this.gridOriginY - MAP_HALF_M, GRID_RES_M,
        this.pose.x, this.pose.y, 0.6, 0.045,
        // Match the flat scanner to surfaces at its own height. A retained
        // 3 cm threshold/ramp endpoint is not a lidar-height landmark.
        col => vm0.hasOccupiedHeight(col,this.pose.z+D500_MOUNT_Z-.025,this.pose.z+D500_MOUNT_Z+.025)
      );
      if (this.likelihood.occupiedCount >= 25) {
        this.scanMatch.attempted = true;
        const pred = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
        const m = matchScan(this.likelihood, mp, nm, pred, {
          xyWindow: 0.075, xyStep: 0.015, thWindow: 0.044, thStep: 0.0087, weights: even ? this._matchW : null,
        });
        let ok = m && m.score > 0.30 && m.inlierFrac > 0.45;
        // Not matching for a while: look wider (still rolling). Two scans have to agree on the same
        // correction, from well-constrained geometry, before the pose is moved
        let reloc = false;
        if (!ok && blindOn && this._matchFailStreak >= 2) {
          const wide = this._wideMatch(mp, nm);
          if (wide) {
            const ds = { x: wide.x - this.pose.x, y: wide.y - this.pose.y, th: wrapAngle(wide.theta - this.pose.theta) };
            const p = this._relocCand;
            if (p && this._clockS - p.t < 2.5 && Math.hypot(ds.x - p.x, ds.y - p.y) < 0.06 && Math.abs(wrapAngle(ds.th - p.th)) < 0.04) {
              this.pose.x = wide.x;
              this.pose.y = wide.y;
              this.pose.theta = wide.theta;
              this._relocCand = null;
              this._lastMatchPose = null;
              this.mapStats.relocalised = (this.mapStats.relocalised || 0) + 1;
              reloc = ok = true;
            } else this._relocCand = { ...ds, t: this._clockS };
          }
        }
        if (!ok && blindOn) contradicts = this._contradiction(mp, nm) > 0.2;
        this.scanMatch.ok = Boolean(ok);
        this._matchFailStreak = ok ? 0 : this._matchFailStreak + 1;
        if (ok) this._lastGoodMatchS = this._clockS;
        const kfm = this.keyframes[this.keyframes.length - 1];
        kfm.matchTries++;
        if (ok) kfm.matchOk++;
        this.scanMatch.score = m ? m.score : 0;
        this.scanMatch.inlierFrac = m ? m.inlierFrac : 0;
        if (reloc) {
          this.P[0] = this.P[7] = 0.002;
          this.P[14] = 0.001;
          this._odomAcc.pred = this._odomAcc.true = 0;
          this._pushScanFix({ t: this._clockS, good: false });
          this._lastMatchPose = { x: this.pose.x, y: this.pose.y };
        } else if (ok && (moving || Math.hypot(m.x-pred.x,m.y-pred.y) > .03 || Math.abs(wrapAngle(m.theta-pred.theta)) > .0261)) {
          // Information-weighted fusion: correct fully along well-constrained directions, barely
          // along degenerate ones (e.g. a forward-only 8x8 view of a flat wall).
          const H = m.hessian;
          const prior = nm * SCAN_PRIOR_INFO;
          const tr = H[0] + H[3];
          const disc = Math.sqrt(Math.max(0, ((H[0] - H[3]) * (H[0] - H[3])) / 4 + H[1] * H[1]));
          const l1 = tr / 2 + disc;
          const l2 = tr / 2 - disc;
          // Eigenvector of l1
          let e1x = H[1];
          let e1y = l1 - H[0];
          if (Math.abs(e1x) + Math.abs(e1y) < 1e-12) { e1x = H[0] >= H[3] ? 1 : 0; e1y = H[0] >= H[3] ? 0 : 1; }
          const en = Math.hypot(e1x, e1y);
          e1x /= en; e1y /= en;
          const w1 = l1 / (l1 + prior);
          const w2 = Math.max(0, l2) / (Math.max(0, l2) + prior);
          const dx = m.x - pred.x;
          const dy = m.y - pred.y;
          const a1 = dx * e1x + dy * e1y;
          const a2 = -dx * e1y + dy * e1x;
          const cx = w1 * a1 * e1x - w2 * a2 * e1y;
          const cy = w1 * a1 * e1y + w2 * a2 * e1x;
          const wTh = H[5] / (H[5] + nm * SCAN_PRIOR_INFO_TH);
          // Heading is now known to lidar accuracy: shrink its variance so the compass defers
          this.P[14] *= 1 - wTh;
          const fused = { x: pred.x + cx, y: pred.y + cy, theta: wrapAngle(pred.theta + wTh * wrapAngle(m.theta - pred.theta)) };
          this.scanMatch.weakAxis = +(w2).toFixed(2);

          // Learn the ESC-speed -> true-speed scale (no wheel encoder on the SCX30) over >= 30 cm
          // windows, only while the driving direction itself is well constrained.
          const hx = Math.cos(pred.theta);
          const hy = Math.sin(pred.theta);
          const fwdInfo = H[0] * hx * hx + 2 * H[1] * hx * hy + H[3] * hy * hy;
          const ref = this._lastMatchPose;
          if (ref && fwdInfo / (fwdInfo + prior) > 0.85) {
            const dPred = Math.abs((pred.x - ref.x) * hx + (pred.y - ref.y) * hy);
            const dTrue = Math.abs((fused.x - ref.x) * hx + (fused.y - ref.y) * hy);
            if (dPred < 0.2) {
              this._odomAcc.pred += dPred;
              this._odomAcc.true += dTrue;
            }
            if (this._odomAcc.pred > 0.30) {
              const ratio = clamp(this._odomAcc.true / this._odomAcc.pred, 0.7, 1.4);
              this.odomScale = clamp(this.odomScale * (1 + 0.5 * (ratio - 1)), 0.6, 1.6);
              this._odomAcc.pred = 0;
              this._odomAcc.true = 0;
            }
          } else {
            this._odomAcc.pred = 0;
            this._odomAcc.true = 0;
          }
          this.scanMatch.corrCm = Math.hypot(fused.x - pred.x, fused.y - pred.y) * 100;
          this.pose.x = fused.x;
          this.pose.y = fused.y;
          this.pose.theta = fused.theta;
          this.P[0] = Math.min(this.P[0], 0.0004);
          this.P[7] = Math.min(this.P[7], 0.0004);
          this.P[14] = Math.min(this.P[14], 0.0002);
          this._lastMatchPose = { x: fused.x, y: fused.y };
          // Scan-match fixes for the ESC speed-curve learner (only where the driving direction is pinned down)
          this._pushScanFix({ t: this._clockS, x: fused.x, y: fused.y, theta: fused.theta, good: fwdInfo / (fwdInfo + prior) > 0.85 });
        }
      }
    }
    // A full lidar frame with too little usable geometry is not a successful
    // localization update. Count it once, after matching was established, rather
    // than leaving an old `ok` flag active while dead reckoning keeps moving.
    // ToF-only ticks and intentionally partial revolutions are not failed matches.
    if (moving && d500Scan?.length && !this._d500Partial && !this.scanMatch.attempted && !scanCoasting) {
      this.scanMatch.ok = false;
      this.scanMatch.score = 0;
      this.scanMatch.inlierFrac = 0;
      if (this._lastGoodMatchS !== null) {
        this._matchFailStreak++;
        const kfm = this.keyframes[this.keyframes.length - 1];
        kfm.matchTries++;
      }
    }
    if (!this._lastMatchPose || !this.scanMatch.ok) {
      this._lastMatchPose = { x: this.pose.x, y: this.pose.y };
      if (this._scanFixes?.length && this._scanFixes[this._scanFixes.length - 1].good) this._pushScanFix({ t: this._clockS, good: false });
    }

    // 3. Insert rays at the (corrected) pose into the voxel map + active keyframe
    c = Math.cos(this.pose.theta);
    s = Math.sin(this.pose.theta);
    const kf = this.keyframes[this.keyframes.length - 1];
    const kc = Math.cos(kf.pose.theta);
    const ks = Math.sin(kf.pose.theta);
    this.lastScanWorld.length = 0;
    this.rangeFrameId++;
    // Lost: the scan matcher has failed ten times in a row against a map it normally
    // matches. Writing now would paint an offset copy of the room, so pause live insertion
    // including keyframe insertion. Elapsed time is not evidence
    // that the pose recovered: resume only after matching succeeds or the map is reset.
    let lost = false;
    const misplaced = blindOn && this._matchFailStreak >= 3 && (contradicts || this._lostSince !== null);
    if (this._hasSurroundScanner() && (this._matchFailStreak >= 10 || misplaced)) {
      if (this._lostSince === null) this._lostSince = this._clockS;
      lost = true;
    } else {
      this._lostSince = null;
    }
    // From the first contradicting turn on, nothing is written or recorded at the wrong place
    const hold = blindOn && (contradicts || (lost && misplaced));
    if (lost || hold) this.mapStats.lostFrames++;
    this.mapLost = lost;
    if (lost) vm.defaultGround = previousGround;
    if (!lost && this.driveConfig.crawlerAssist !== false && this.sensorConfig.frontTof8x8 && tofZones?.length) {
      const points=[];
      for(let i=0;i<n;i++) {
        const o=i*RAY_STRIDE,k=i-this._tofRayIndex;
        if(buf[o+7]!==SRC_TOF8||buf[o+6]<=0||cls[i]===CLS_REJECT||!tofZones[k])continue;
        points.push({x:this.pose.x+buf[o+3]*c-buf[o+4]*s,y:this.pose.y+buf[o+3]*s+buf[o+4]*c,
          z:this.pose.z+buf[o+5],row:tofZones[k].row,col:tofZones[k].col});
      }
      this._crawlerSupport.observe(points,this.pose,vehiclePitch,vehicleRoll,this._clockS,GRID_RES_M);
    }
    for (let i = 0; i < n; i++) {
      const o = i * RAY_STRIDE;
      if (cls[i] === CLS_REJECT) continue;
      const ox = this.pose.x + buf[o] * c - buf[o + 1] * s;
      const oy = this.pose.y + buf[o] * s + buf[o + 1] * c;
      const oz = this.pose.z + buf[o + 2];
      const ex = this.pose.x + buf[o + 3] * c - buf[o + 4] * s;
      const ey = this.pose.y + buf[o + 3] * s + buf[o + 4] * c;
      const ez = this.pose.z + buf[o + 5];
      const hit = buf[o + 6] > 0;
      const src = buf[o + 7];
      const supportHeight=supportNx*buf[o+3]+supportNy*buf[o+4]+supportNz*buf[o+5];
      if (!lost && hit && src === SRC_TOF8 && this.driveConfig.frontRangeGuard !== false &&
          (supportHeight >= this.navMinObstacleM() && supportHeight <= BAND_HI ||
           this.driveConfig.crawlerAssist !== false && this._crawlerSupport.blocks(ex,ey,GRID_RES_M))) {
        const key = `${Math.floor(ex / GRID_RES_M)},${Math.floor(ey / GRID_RES_M)}`;
        const previous = this._frontRangeHits.get(key);
        if (!previous || this._clockS - previous.t > .8) this._navRangeChanged = true;
        this._frontRangeHits.set(key, { x: ex, y: ey, z: ez, t: this._clockS });
        while (this._frontRangeHits.size > 512) this._frontRangeHits.delete(this._frontRangeHits.keys().next().value);
      }
      if (hit) this.lastScanWorld.push(ex, ey, ez, cls[i], src);
      if (!lost && hit && cls[i] === CLS_FLOOR && src === SRC_TOF8) vm.setGround(ex, ey, ez, 0.2);
      // Record into the keyframe (local frame) and only apply to the grid while under the evidence cap
      const lox = (ox - kf.pose.x) * kc + (oy - kf.pose.y) * ks;
      const loy = -(ox - kf.pose.x) * ks + (oy - kf.pose.y) * kc;
      const lex = (ex - kf.pose.x) * kc + (ey - kf.pose.y) * ks;
      const ley = -(ex - kf.pose.x) * ks + (ey - kf.pose.y) * kc;
      const flags = (hit ? 1 : 0) | (cls[i] << 1) | (src << 4);
      if (!hold && !lost && this._kfRecordRay(kf, lox, loy, oz - kf.z, lex, ley, ez - kf.z, flags)) {
        vm.insertRay(ox, oy, oz, ex, ey, ez, hit, hit ? CARVE_STOP_M : 0, 1);
      }
    }

    this._updateLive(d500Scan, perimeterToF);

    // 4. Robot body occupies its footprint: ground height + clear obstacle band
    const trustedFootprint = this._trustedFootprint();
    if (trustedFootprint) this._applyFootprint(this.pose.x, this.pose.y, this.pose.z, this.pose.theta);
    vm.updateDerived();
    this._recomputeExploredBounds();
    this._mapDirtyForRender = true;
  }

  /**
   * Fraction of scan points landing (at the current pose) where the map has seen open floor with
   * nothing mapped beside it. High: the pose is wrong. New territory is unseen, so it doesn't count.
   */
  _contradiction(mp, nm) {
    const c = Math.cos(this.pose.theta), s = Math.sin(this.pose.theta);
    const lo = this.logOdds;
    const x0 = this.gridOriginX - MAP_HALF_M, y0 = this.gridOriginY - MAP_HALF_M;
    let n = 0;
    for (let i = 0; i < nm; i++) {
      const gx = Math.floor((this.pose.x + mp[2 * i] * c - mp[2 * i + 1] * s - x0) / GRID_RES_M);
      const gy = Math.floor((this.pose.y + mp[2 * i] * s + mp[2 * i + 1] * c - y0) / GRID_RES_M);
      if (gx < 1 || gy < 1 || gx >= GRID_DIM - 1 || gy >= GRID_DIM - 1 || lo[gy * GRID_DIM + gx] > -0.3) continue;
      let wall = false;
      for (let dy = -1; dy <= 1 && !wall; dy++) for (let dx = -1; dx <= 1; dx++) if (lo[(gy + dy) * GRID_DIM + gx + dx] > 0.6) { wall = true; break; }
      if (!wall) n++;
    }
    return nm ? n / nm : 0;
  }

  /** Scan match over a wide window (±30 cm, ±17°; wider when still lost) for a truck that lost its place; null unless clear. */
  _wideMatch(mp, nm) {
    const far = this._matchFailStreak >= 8;
    if (far && this._matchFailStreak % 4) return null; // the wide one is costly
    const x0 = this.gridOriginX - MAP_HALF_M, y0 = this.gridOriginY - MAP_HALF_M;
    this._lcFieldCoarse.buildFromGrid(this.logOdds, GRID_DIM, x0, y0, GRID_RES_M, this.pose.x, this.pose.y, 0.6, 0.09);
    const m = matchScan(this.likelihood, mp, nm, { x: this.pose.x, y: this.pose.y, theta: this.pose.theta }, {
      xyWindow: far ? 0.6 : 0.30, xyStep: 0.015, thWindow: far ? 0.5 : 0.30, thStep: 0.01, maxCoarsePts: far ? 60 : 90, gnIters: 10,
      coarseField: this._lcFieldCoarse, coarseXYStep: 0.05, coarseThStep: 0.03,
    });
    if (!m || m.score < 0.5 || m.inlierFrac < 0.6 || !m.hessian) return null;
    const H = m.hessian;
    const disc = Math.sqrt(Math.max(0, ((H[0] - H[3]) ** 2) / 4 + H[1] * H[1]));
    const l1 = (H[0] + H[3]) / 2 + disc, l2 = (H[0] + H[3]) / 2 - disc;
    return l2 / nm > 1.5 && l2 / Math.max(1e-9, l1) > 0.12 ? m : null; // not a corridor
  }

  /**
   * Scan matching and loop closure need returns all around the vehicle. With forward-only depth
   * (8x8) and four single beams the map is built from the same drifting pose it would correct,
   * which measurably does more harm than dead reckoning. Any future 360° scanner qualifies here.
   */
  /**
   * Speed-scale learning without a 360° scanner (no wheel encoder on the SCX30). Driving straight
   * along a ToF beam toward/away from a static surface, the beam's range changes by exactly the
   * distance travelled, whatever the wall angle (r = (c − n·p)/(n·u), so Δr = −d). Compares that
   * with the dead-reckoned distance over ≥ 30 cm windows and corrects odomScale. Without this the
   * ESC-throttle speed estimate (typically 10-15 % off) stretched the whole ToF-only map.
   */
  _learnScaleFromRangeRate(perim) {
    const v = this.pose.v || 0;
    const key = v > 0.05 ? 'front' : v < -0.05 ? 'rear' : null;
    const beam = key && perim ? perim[key] : null;
    const ok = beam && beam.hit && beam.distM > 0.15 && beam.distM < 2.2;
    const st = this.rangeRateStats;
    let w = this._rangeRateWin;
    if (!ok || !w || w.key !== key || Math.abs(wrapAngle(this.pose.theta - w.th0)) > 0.08) {
      if (w && ok && w.key === key) st.turn = (st.turn || 0) + 1;
      this._rangeRateWin = ok
        ? { key, x0: this.pose.x, y0: this.pose.y, th0: this.pose.theta, n: 0, S: 0, R: 0, SS: 0, SR: 0, RR: 0 }
        : null;
      if (!ok) return;
      w = this._rangeRateWin;
    }
    // Distance driven along the window's start heading vs. measured range: fit r = a + b·s
    const sAlong = Math.abs((this.pose.x - w.x0) * Math.cos(w.th0) + (this.pose.y - w.y0) * Math.sin(w.th0));
    const r = beam.distM;
    w.n++; w.S += sAlong; w.R += r; w.SS += sAlong * sAlong; w.SR += sAlong * r; w.RR += r * r;
    if (sAlong < 0.35) return;
    const n = w.n;
    const varS = w.SS - (w.S * w.S) / n;
    const covSR = w.SR - (w.S * w.R) / n;
    const varR = w.RR - (w.R * w.R) / n;
    this._rangeRateWin = null;
    if (n < 20 || varS < 1e-6) return;
    const slope = covSR / varS;
    const rms = Math.sqrt(Math.max(0, (varR - slope * covSR) / n));
    const ratio = Math.abs(slope); // true metres per dead-reckoned metre
    // A beam that switched surfaces mid-window leaves a step: large residual → reject
    if (rms > 0.025 || ratio < 0.7 || ratio > 1.4) { st.rejected++; return; }
    // Once converged, a window far from 1 is more likely a curved/oblique surface than a real change
    if (st.windows >= 4 && Math.abs(ratio - 1) > 0.15) { st.rejected++; return; }
    this.odomScale = clamp(this.odomScale * (1 + (st.windows < 4 ? 0.5 : 0.25) * (ratio - 1)), 0.6, 1.6);
    st.windows++;
  }

  _hasSurroundScanner() {
    return Boolean(this.sensorConfig?.d500Lidar360 && this.lastD500Scan?.length);
  }

  _trustedFootprint() {
    return !this.mapLost && (this._lastGoodMatchS === null || (this._hasSurroundScanner() && this.scanMatch.ok));
  }

  _applyFootprint(x, y, z, theta) {
    const vm = this.voxelMap;
    const c = Math.cos(theta);
    const s = Math.sin(theta);
    for (let fx = -0.06; fx <= 0.0601; fx += 0.05 * 0.6) {
      for (let fy = -0.035; fy <= 0.0351; fy += 0.035) {
        const wx = x + fx * c - fy * s;
        const wy = y + fx * s + fy * c;
        vm.setGround(wx, wy, z, 0.5);
        vm.clearFootprint(wx, wy);
      }
    }
  }

  /**
   * Adds a ray (keyframe-local coordinates) to the keyframe's deduplicated ray set.
   * Returns true while the ray's evidence count is under the cap (i.e. it should update the grid).
   */
  _kfRecordRay(kf, ox, oy, oz, ex, ey, ez, flags) {
    const qx = Math.round(ex / 0.05);
    const qy = Math.round(ey / 0.05);
    const qz = Math.round(ez / 0.04);
    const qox = Math.round(ox / 0.10);
    const qoy = Math.round(oy / 0.10);
    const src = (flags >> 4) & 7;
    const key = (((((qx + 512) * 1024 + (qy + 512)) * 128 + (qz + 64)) * 64 + (qox + 32)) * 64 + (qoy + 32)) * 8 + src
      + (flags & 1 ? 0.5 : 0);
    const idx = kf.rayKeys.get(key);
    if (idx !== undefined) {
      const o = idx * KF_RAY_STRIDE;
      if (kf.rays[o + 7] >= RAY_EVIDENCE_CAP) return false;
      kf.rays[o + 7] += 1;
      return true;
    }
    if (kf.rayCount * KF_RAY_STRIDE >= kf.rays.length) {
      const grown = new Float32Array(kf.rays.length * 2);
      grown.set(kf.rays);
      kf.rays = grown;
    }
    const o = kf.rayCount * KF_RAY_STRIDE;
    kf.rays[o] = ox; kf.rays[o + 1] = oy; kf.rays[o + 2] = oz;
    kf.rays[o + 3] = ex; kf.rays[o + 4] = ey; kf.rays[o + 5] = ez;
    kf.rays[o + 6] = flags;
    kf.rays[o + 7] = 1;
    kf.rayKeys.set(key, kf.rayCount);
    kf.rayCount++;
    return true;
  }

  /** Collision bumper stamp: marks the obstacle band at (wx, wy) and records it in the keyframe. */
  _addLogOdds(wx, wy, strength = 1) {
    this.voxelMap.stampObstacle(wx, wy, clamp(strength, 0.3, 2.5));
    const kf = this.keyframes[this.keyframes.length - 1];
    if (kf) {
      const kc = Math.cos(kf.pose.theta);
      const ks = Math.sin(kf.pose.theta);
      const lx = (wx - kf.pose.x) * kc + (wy - kf.pose.y) * ks;
      const ly = -(wx - kf.pose.x) * ks + (wy - kf.pose.y) * kc;
      kf.stamps.push({ lx, ly, strength: clamp(strength, 0.3, 2.5) });
    }
    this.voxelMap.updateDerived();
    this._expandExploredBounds(wx, wy);
  }

  /* ======================================================================================== */
  /* Keyframes, loop closure & pose graph                                                     */
  /* ======================================================================================== */

  _createKeyframe() {
    const prev = this.keyframes[this.keyframes.length - 1] || null;
    const kf = {
      id: (prev ? prev.id : 0) + 1,
      session: this.sessionNo || 1,
      pose: { x: this.pose.x, y: this.pose.y, theta: this.pose.theta },
      z: this.pose.z,
      cumDist: this.cumDist,
      rays: new Float32Array(1024 * KF_RAY_STRIDE),
      rayCount: 0,
      rayKeys: new Map(),
      stamps: [],
      matchTries: 0,
      matchOk: 0,
    };
    this.keyframes.push(kf);
    if (prev) {
      // Mostly failed scan matches while it was recorded: the truck was lost (slip, bump,
      // kidnap). Keep it in the pose graph, but out of the map and loop-closure references.
      prev.unreliable = prev.matchTries >= 8 && prev.matchOk / prev.matchTries < 0.5;
      if (prev.unreliable) this.mapStats.unreliableKeyframes = (this.mapStats.unreliableKeyframes || 0) + 1;
      const z = relativePose(prev.pose, kf.pose);
      const d = Math.hypot(z.x, z.y);
      // Scan-matched segments are accurate to millimetres; dead-reckoned ones are not
      const matchedFrac = prev.matchTries > 0 ? prev.matchOk / prev.matchTries : 0;
      const tight = matchedFrac > 0.8;
      const sXY = tight ? 0.004 + 0.01 * d : 0.02 + 0.05 * d;
      const sTh = tight ? 0.002 + 0.01 * Math.abs(z.theta) : 0.01 + 0.05 * Math.abs(z.theta) + 0.02 * d;
      this.poseEdges.push({
        i: this.keyframes.length - 2,
        j: this.keyframes.length - 1,
        z,
        info: [1 / (sXY * sXY), 1 / (sTh * sTh)],
        type: 'odom',
      });
    }
    return kf;
  }

  _kfPointsWorld(kf, out, start, classMask = 1 << CLS_BAND) {
    const c = Math.cos(kf.pose.theta);
    const s = Math.sin(kf.pose.theta);
    let k = start;
    const r = kf.rays;
    for (let i = 0; i < kf.rayCount; i++) {
      const o = i * KF_RAY_STRIDE;
      const flags = r[o + 6];
      if (!(flags & 1)) continue;
      if (!((1 << ((flags >> 1) & 7)) & classMask)) continue;
      if (((flags >> 4) & 7) !== SRC_D500) continue;
      if (2 * k + 1 >= out.length) break;
      out[2 * k] = kf.pose.x + r[o + 3] * c - r[o + 4] * s;
      out[2 * k + 1] = kf.pose.y + r[o + 3] * s + r[o + 4] * c;
      k++;
    }
    return k;
  }

  /**
   * Geometric loop closure for keyframe index `qi`: matches the recent local scan cloud against
   * the map built only from older, spatially close keyframes. Returns an edge or null.
   */
  _findLoopClosure(qi, { minPathSep = 2.0, maxDist = 1.6 } = {}) {
    const q = this.keyframes[qi];
    if (!q) return null;
    if (!this._hasSurroundScanner()) return null;
    const st = this.loopStats;
    st.tried++;
    // Candidate anchor: closest older keyframe with enough travelled distance in between
    let anchor = -1;
    let bestD = maxDist;
    for (let j = 0; j < qi; j++) {
      const kf = this.keyframes[j];
      if (kf.unreliable || q.cumDist - kf.cumDist < minPathSep) continue;
      const d = Math.hypot(kf.pose.x - q.pose.x, kf.pose.y - q.pose.y);
      if (d < bestD) {
        bestD = d;
        anchor = j;
      }
    }
    if (anchor < 0) { st.noAnchor++; return null; }

    // Reference cloud: older keyframes near the anchor (world frame)
    const ref = this._lcRef;
    let nr = 0;
    const anchorKf = this.keyframes[anchor];
    for (let j = 0; j < qi; j++) {
      const kf = this.keyframes[j];
      if (kf.unreliable || q.cumDist - kf.cumDist < minPathSep * 0.75) continue;
      if (Math.abs(kf.cumDist - anchorKf.cumDist) > 2.0) continue;
      if (Math.hypot(kf.pose.x - q.pose.x, kf.pose.y - q.pose.y) > 2.6) continue;
      nr = this._kfPointsWorld(kf, ref, nr);
    }
    if (nr < 40) { st.fewRef++; return null; }

    // Source cloud: this keyframe + its two predecessors, expressed in q's frame
    const src = this._lcSrc;
    let ns = 0;
    const tmp = this._lcTmp;
    const qc = Math.cos(q.pose.theta);
    const qs = Math.sin(q.pose.theta);
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    let octants = 0;
    for (let j = Math.max(0, qi - 2); j <= qi; j++) {
      const m = this._kfPointsWorld(this.keyframes[j], tmp, 0);
      for (let k = 0; k < m && ns < MAX_LC_PTS; k++) {
        const dx = tmp[2 * k] - q.pose.x;
        const dy = tmp[2 * k + 1] - q.pose.y;
        const lx = dx * qc + dy * qs;
        const ly = -dx * qs + dy * qc;
        src[2 * ns] = lx;
        src[2 * ns + 1] = ly;
        ns++;
        octants |= 1 << (((Math.atan2(ly, lx) + Math.PI) / (Math.PI / 4)) & 7);
        if (lx < minX) minX = lx; if (lx > maxX) maxX = lx;
        if (ly < minY) minY = ly; if (ly > maxY) maxY = ly;
      }
    }
    let octCount = 0;
    for (let b = 0; b < 8; b++) if (octants & (1 << b)) octCount++;
    // Needs surround coverage: narrow forward-only clouds (8x8 / 4x ToF only) give false matches
    if (ns < 80 || octCount < 6 || maxX - minX < 0.6 || maxY - minY < 0.6) { st.fewSrc++; return null; }

    this._lcField.buildFromPoints(ref, nr, q.pose.x, q.pose.y, 0.045);
    this._lcFieldCoarse.buildFromPoints(ref, nr, q.pose.x, q.pose.y, 0.09);
    const m = matchScan(this._lcField, src, ns, q.pose, {
      xyWindow: 0.30, xyStep: 0.015, thWindow: 0.12, thStep: 0.01, maxCoarsePts: 90, gnIters: 10,
      coarseField: this._lcFieldCoarse, coarseXYStep: 0.05, coarseThStep: 0.03,
    });
    if (!m || m.score < 0.55 || m.inlierFrac < 0.65) {
      st.lowScore++;
      st.lastScore = m ? +m.score.toFixed(2) : 0;
      st.lastInlier = m ? +m.inlierFrac.toFixed(2) : 0;
      return null;
    }
    // Reject degenerate (corridor-like) geometry: weakest translational curvature must be strong
    const H = m.hessian;
    if (H) {
      const tr = H[0] + H[3];
      const det = H[0] * H[3] - H[1] * H[1];
      const disc = Math.sqrt(Math.max(0, (tr * tr) / 4 - det));
      const minEig = tr / 2 - disc;
      const maxEig = tr / 2 + disc;
      st.lastEig = +(minEig / ns).toFixed(1);
      st.lastEigRatio = +(minEig / Math.max(1e-9, maxEig)).toFixed(2);
      if (minEig / ns < 1.5 || minEig / Math.max(1e-9, maxEig) < 0.12) { st.degenerate++; return null; }
    }
    const matched = { x: m.x, y: m.y, theta: m.theta };
    st.ok++;
    return {
      i: anchor,
      j: qi,
      z: relativePose(anchorKf.pose, matched),
      info: [1 / (0.03 * 0.03), 1 / (0.015 * 0.015)],
      type: 'loop',
      corrM: Math.hypot(matched.x - q.pose.x, matched.y - q.pose.y),
      corrRad: Math.abs(wrapAngle(matched.theta - q.pose.theta)),
      score: m.score,
    };
  }

  /** Runs the pose graph, moves the live pose/trail with the last keyframe and rebuilds the map. */
  /**
   * Drops the rays of redundant keyframes (more than KF_KEEP_PER_PLACE covering the same place
   * and heading). Keeps the best-localized ones (highest scan-match rate), newest on ties.
   * Pruned keyframes keep their pose, edges and bump stamps. Returns the number pruned.
   */
  _pruneRedundantKeyframes() {
    const bins = new Map();
    const n = this.keyframes.length - KF_PRUNE_PROTECT;
    for (let i = 0; i < n; i++) {
      const kf = this.keyframes[i];
      if (kf.pruned) continue;
      const hb = Math.floor((((kf.pose.theta + Math.PI) / (2 * Math.PI)) * 8) + 0.5) & 7;
      const key = `${Math.round(kf.pose.x / 0.35)},${Math.round(kf.pose.y / 0.35)},${hb}`;
      let b = bins.get(key);
      if (!b) bins.set(key, (b = []));
      b.push(kf);
    }
    let pruned = 0;
    const q = (kf) => (kf.matchTries > 0 ? kf.matchOk / kf.matchTries : 0);
    const keep = this.mapConfig?.keepPerPlace ?? KF_KEEP_PER_PLACE;
    for (const b of bins.values()) {
      // Group by visit: keyframes of one pass through this place are consecutive in travelled
      // distance. Never thin out a single pass (it is what the matcher is using); drop whole
      // older passes beyond the best `keep`.
      b.sort((a, c) => a.cumDist - c.cumDist);
      const visits = [];
      for (const kf of b) {
        const v = visits[visits.length - 1];
        if (v && kf.cumDist - v.last < 2.0) { v.kfs.push(kf); v.last = kf.cumDist; v.q += q(kf); }
        else visits.push({ kfs: [kf], last: kf.cumDist, q: q(kf), first: kf.cumDist });
      }
      if (visits.length <= keep) continue;
      // Well localized ones first, newest first among those (a place that changed: today's view
      // wins over an older session's), then best localized
      const good = (v) => (v.q / v.kfs.length >= 0.6 ? 1 : 0);
      visits.sort((a, c) => (good(c) - good(a)) || (good(a) ? c.first - a.first : (c.q / c.kfs.length - a.q / a.kfs.length) || (c.first - a.first)));
      for (let i = keep; i < visits.length; i++) {
        for (const kf of visits[i].kfs) {
          kf.pruned = true;
          kf.rays = new Float32Array(0);
          kf.rayCount = 0;
          kf.rayKeys = new Map();
          pruned++;
        }
      }
    }
    this.mapStats.prunedKeyframes += pruned;
    return pruned;
  }

  _optimizeAndRebuild({ sync = false } = {}) {
    const t0 = performance.now();
    const nodes = this.keyframes.map((kf) => kf.pose);
    const last = this.keyframes[this.keyframes.length - 1];
    const lastOld = { ...last.pose };
    const rel = relativePose(lastOld, this.pose);
    const before = nodes.map((p) => ({ x: p.x, y: p.y, theta: p.theta }));
    optimizePoseGraph(nodes, this.poseEdges, { iterations: 3, cgIters: 150 });
    // A wrong loop closure strains the solved graph: switch it off and solve again without it
    for (let round = 0; round < 4; round++) {
      let maxS = 0;
      for (const ed of this.poseEdges) if (!ed.off) maxS = Math.max(maxS, edgeSigmas(nodes, ed));
      this.mapStats.maxStrainSigmas = +maxS.toFixed(2);
      if (maxS <= MAX_STRAIN_SIGMAS) break;
      let suspect = null;
      for (let k = this.poseEdges.length - 1; k >= 0 && !suspect; k--) {
        const ed = this.poseEdges[k];
        if (ed.type !== 'odom' && !ed.off && !ed.proven) suspect = ed;
      }
      if (!suspect) {
        let worst = 0;
        for (const ed of this.poseEdges) {
          if (ed.type === 'odom' || ed.off) continue;
          const sg = edgeSigmas(nodes, ed);
          if (sg > worst) { worst = sg; suspect = ed; }
        }
      }
      if (!suspect) break;
      suspect.off = true;
      this.mapStats.rejectedLinks = (this.mapStats.rejectedLinks || 0) + 1;
      for (let k = 0; k < nodes.length; k++) Object.assign(nodes[k], before[k]);
      optimizePoseGraph(nodes, this.poseEdges, { iterations: 3, cgIters: 150 });
    }
    for (const ed of this.poseEdges) if (ed.type !== 'odom' && !ed.off) ed.proven = true;
    this.mapRevision++;
    const np = composePose(last.pose, rel);
    this.pose.x = np.x;
    this.pose.y = np.y;
    this.pose.theta = np.theta;
    this._frontRangeHits.clear();
    this._crawlerSupport.clear();
    this._terrainHazards = [];
    this._navRangeChanged = false;
    this._lastMatchPose = { x: np.x, y: np.y };
    // The pose jumped: live points were placed at the old one (the next scan is at most 0.1 s away)
    this._live.lidarT = this._live.tofT = -1e9;
    this._refreshTrail();
    this._pruneRedundantKeyframes();
    if (sync) this._rebuildGlobalMapFromKeyframes();
    else this._requestRebuild();
    return performance.now() - t0;
  }

  /** The last TRAIL_SHOW_M metres of the path (the whole history made the map unreadable). */
  _recentTrail() {
    const tr = this.vioTrail;
    const n = Math.min(tr.length, Math.ceil(TRAIL_SHOW_M / 0.04));
    return n === tr.length ? tr : tr.slice(tr.length - n);
  }

  _refreshTrail() {
    for (const pt of this.vioTrail) {
      const kf = pt.kf;
      if (!kf) continue;
      const c = Math.cos(kf.pose.theta);
      const s = Math.sin(kf.pose.theta);
      pt.x = kf.pose.x + pt.lx * c - pt.ly * s;
      pt.y = kf.pose.y + pt.lx * s + pt.ly * c;
    }
  }

  /**
   * Rebuilds the voxel map (and every derived 2D layer) from the keyframes' stored rays at their
   * optimized poses, synchronously (manual re-optimize, tests). Unreliable keyframes (recorded
   * while the scan matcher was failing, i.e. the truck was lost) are left out, so a hiccup's
   * offset copy of the room cannot be re-inserted by every later rebuild.
   */
  _rebuildGlobalMapFromKeyframes() {
    this._rebuildJob = null;
    const job = this._newRebuildJob(this.voxelMap);
    this._stepRebuildJob(job, Infinity);
    this._finishRebuild(job, false);
  }

  /**
   * Background rebuild: fills a spare voxel map ~8000 rays per frame and swaps it in when done,
   * so loop closures and map maintenance never freeze the cockpit (they took 0.2-1.3 s).
   * A new request restarts the job (the poses changed again).
   */
  _requestRebuild() {
    if (this.mapConfig?.syncRebuild) {
      this._rebuildGlobalMapFromKeyframes();
      return;
    }
    if (!this._spareMap) this._spareMap = new VoxelMap(GRID_DIM, GRID_RES_M);
    this._rebuildJob = this._newRebuildJob(this._spareMap);
  }

  _newRebuildJob(vm) {
    const live = this.voxelMap;
    if (vm !== live) {
      vm.originX = live.originX;
      vm.originY = live.originY;
    }
    vm.clear();
    vm.defaultGround = live.defaultGround;
    return { vm, phase: 0, i: 0, ray: 0, ox: live.originX, oy: live.originY, t0: performance.now(), workMs: 0 };
  }

  /** Advances a rebuild job; returns true when finished. */
  _stepRebuildJob(job, budgetRays) {
    const t0 = performance.now();
    const vm = job.vm;
    let done = 0;
    if (job.phase === 0) {
      // Footprints first: they define local ground height for every driven-over column
      for (const pt of this.vioTrail) {
        if (pt.trusted === true && !pt.kf?.unreliable) vm.setGround(pt.x, pt.y, pt.z ?? 0, 0.5);
      }
      // Earlier sessions' footprints (the lasting map's keyframes carry them)
      for (const kf of this.keyframes) {
        if (!kf.foot?.length) continue;
        const c = Math.cos(kf.pose.theta), s = Math.sin(kf.pose.theta);
        for (const f of kf.foot) vm.setGround(kf.pose.x + f.lx * c - f.ly * s, kf.pose.y + f.lx * s + f.ly * c, f.z, 0.5);
      }
      job.phase = 1;
    }
    while (job.phase === 1) {
      // The newest keyframe is still being recorded: it goes in last, in the finishing step
      const isLast = job.i >= this.keyframes.length - 1;
      const kf = this.keyframes[job.i];
      if (!kf) { job.phase = 2; break; }
      if (!kf.unreliable) {
        const c = Math.cos(kf.pose.theta);
        const s = Math.sin(kf.pose.theta);
        const r = kf.rays;
        const wOld = kf.session && kf.session !== this.sessionNo ? LASTING_OLD_WEIGHT : 1;
        const end = isLast ? kf.rayCount : Math.min(kf.rayCount, job.ray + Math.max(1, budgetRays - done));
        for (let i = job.ray; i < end; i++) {
          const o = i * KF_RAY_STRIDE;
          const flags = r[o + 6];
          const hit = (flags & 1) === 1;
          const ox = kf.pose.x + r[o] * c - r[o + 1] * s;
          const oy = kf.pose.y + r[o] * s + r[o + 1] * c;
          const ex = kf.pose.x + r[o + 3] * c - r[o + 4] * s;
          const ey = kf.pose.y + r[o + 3] * s + r[o + 4] * c;
          const oz = kf.z + r[o + 2];
          const ez = kf.z + r[o + 5];
          if (hit && ((flags >> 1) & 7) === CLS_FLOOR && ((flags >> 4) & 7) === SRC_TOF8) vm.setGround(ex, ey, ez, 0.2);
          vm.insertRay(ox, oy, oz, ex, ey, ez, hit, hit ? CARVE_STOP_M : 0, Math.min(RAY_EVIDENCE_CAP, r[o + 7]) * wOld);
        }
        done += end - job.ray;
        job.ray = end;
        if (end < kf.rayCount) {
          if (done >= budgetRays) { job.workMs += performance.now() - t0; return false; }
          continue;
        }
      }
      // Bump stamps are kept even for unreliable keyframes (a real contact happened)
      const c = Math.cos(kf.pose.theta);
      const s = Math.sin(kf.pose.theta);
      const wStamp = kf.session && kf.session !== this.sessionNo ? LASTING_OLD_WEIGHT : 1;
      for (const st of kf.stamps) {
        vm.stampObstacle(kf.pose.x + st.lx * c - st.ly * s, kf.pose.y + st.lx * s + st.ly * c, st.strength * wStamp);
      }
      job.i++;
      job.ray = 0;
      if (isLast) { job.phase = 2; break; }
      if (done >= budgetRays) { job.workMs += performance.now() - t0; return false; }
    }
    // Finish: the robot body occupied every trail point
    for (const pt of this.vioTrail) {
      if (pt.trusted !== true || pt.kf?.unreliable) continue;
      const c = Math.cos(pt.theta ?? 0);
      const s = Math.sin(pt.theta ?? 0);
      for (let fx = -0.06; fx <= 0.0601; fx += 0.03) vm.clearFootprint(pt.x + fx * c, pt.y + fx * s);
    }
    for (const kf of this.keyframes) {
      if (!kf.foot?.length) continue;
      const kc = Math.cos(kf.pose.theta), ks = Math.sin(kf.pose.theta);
      for (const f of kf.foot) {
        const x = kf.pose.x + f.lx * kc - f.ly * ks, y = kf.pose.y + f.lx * ks + f.ly * kc, th = kf.pose.theta + f.dth;
        for (let fx = -0.06; fx <= 0.0601; fx += 0.03) vm.clearFootprint(x + fx * Math.cos(th), y + fx * Math.sin(th));
      }
    }
    vm.updateAllColumns();
    job.workMs += performance.now() - t0;
    return true;
  }

  _finishRebuild(job, swap) {
    if (swap) {
      this._spareMap = this.voxelMap;
      this.voxelMap = job.vm;
      this._aliasMapLayers();
      this._mapImageKey = null;
    }
    this._recomputeExploredBounds();
    this.mapStitchCount++;
    this._mapDirtyForRender = true;
    this.mapStats.rebuilds = (this.mapStats.rebuilds || 0) + 1;
    this.mapStats.lastRebuildWorkMs = +job.workMs.toFixed(1);
    this.mapStats.lastRebuildWallMs = +(performance.now() - job.t0).toFixed(0);
  }

  /** Runs a slice of the background rebuild (called once per frame). */
  _serviceRebuild() {
    const job = this._rebuildJob;
    if (!job) return;
    // The window slid under us: start over in the new frame
    if (job.ox !== this.voxelMap.originX || job.oy !== this.voxelMap.originY) {
      this._rebuildJob = this._newRebuildJob(this._spareMap);
      return;
    }
    // Budget in rays (≈ 5 ms), not milliseconds, so results do not depend on CPU speed or load
    if (this._stepRebuildJob(job, this.mapConfig?.rebuildSliceRays ?? 8000)) {
      this._rebuildJob = null;
      this._finishRebuild(job, true);
    }
  }

  _applyFootprintGroundOnly(x, y, z) {
    this.voxelMap.setGround(x, y, z, 0.5);
  }

  _recomputeExploredBounds() {
    const b = { minX: this.pose.x - 0.6, maxX: this.pose.x + 0.6, minY: this.pose.y - 0.6, maxY: this.pose.y + 0.6 };
    const observed=this.voxelMap.observedBounds?.() || (this.remote ? this.exploredBounds : null);
    if(observed) {
      b.minX=Math.min(b.minX,observed.minX);b.maxX=Math.max(b.maxX,observed.maxX);
      b.minY=Math.min(b.minY,observed.minY);b.maxY=Math.max(b.maxY,observed.maxY);
    }
    this.exploredBounds = b;
  }

  /* ======================================================================================== */
  /* Lasting map: remembered across restarts (lasting-map.js), found on start-up, merged into    */
  /* ======================================================================================== */

  /**
   * The lasting map to find the truck on (a decoded lasting-map.js graph), or null to forget it.
   * Starts a new session (a reset at the current pose): it maps as usual in its own frame and looks
   * for its place on the lasting map; once found (and confirmed) it's merged in.
   */
  setLastingBase(graph) {
    this._lastingBase = graph && graph.keyframes?.length ? graph : null;
    this._lastingPrep = null;
    this.reset({ x: this.pose.x, y: this.pose.y, theta: this.pose.theta });
  }

  /** For the cockpit: where the lasting map stands. */
  lastingStatus() {
    const L = this.lasting || {}, b = this._lastingBase;
    return { state: L.state || 'none', session: this.sessionNo || 1, baseSessions: b?.meta?.sessions || 0, baseKeyframes: b?.keyframes.length || 0,
      searches: L.searches || 0, lastScore: L.lastScore, lastMargin: L.lastMargin, mergedAt: L.mergedAt, rejectedLinks: this.mapStats.rejectedLinks || 0 };
  }

  /** The session's own lidar points (band hits) near the truck, in its frame; null if too few or one-sided. */
  _lastingSessionCloud() {
    const tmp = this._lcTmp, src = new Float32Array(MAX_LC_PTS * 2);
    let ns = 0, octants = 0;
    const c = Math.cos(this.pose.theta), s = Math.sin(this.pose.theta);
    for (let j = this.keyframes.length - 1; j >= Math.max(0, this.keyframes.length - 5) && ns < MAX_LC_PTS; j--) {
      const kf = this.keyframes[j];
      if (kf.unreliable || kf.session !== this.sessionNo) continue;
      const m = this._kfPointsWorld(kf, tmp, 0);
      for (let k = 0; k < m && ns < MAX_LC_PTS; k++) {
        const dx = tmp[2 * k] - this.pose.x, dy = tmp[2 * k + 1] - this.pose.y;
        const lx = dx * c + dy * s, ly = -dx * s + dy * c;
        if (lx * lx + ly * ly > 2.6 * 2.6) continue;   // within the fine field's reach (224 × 2.5 cm)
        src[2 * ns] = lx; src[2 * ns + 1] = ly; ns++;
        octants |= 1 << (((Math.atan2(ly, lx) + Math.PI) / (Math.PI / 4)) & 7);
      }
    }
    let oc = 0;
    for (let b = 0; b < 8; b++) if (octants & (1 << b)) oc++;
    return ns >= 120 && oc >= 6 ? { src, ns } : null;
  }

  /** The lasting map's lidar points (5 cm apart), a coarse field over all of it, and where to look. */
  _prepLasting() {
    const base = this._lastingBase, pts = [], seen = new Set();
    let tmp = new Float32Array(2);
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const kf of base.keyframes) {
      if (kf.unreliable || !kf.rayCount) continue;
      if (tmp.length < kf.rayCount * 2) tmp = new Float32Array(kf.rayCount * 2);
      const m = this._kfPointsWorld(kf, tmp, 0);
      for (let k = 0; k < m; k++) {
        const x = tmp[2 * k], y = tmp[2 * k + 1], key = `${Math.round(x / 0.05)},${Math.round(y / 0.05)}`;
        if (seen.has(key)) continue;
        seen.add(key); pts.push(x, y);
        if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
      }
    }
    const cloud = Float32Array.from(pts), n = pts.length / 2;
    if (n < 100) { this._lastingPrep = { n: 0 }; return; }
    const res = 0.1, size = Math.min(600, Math.ceil(Math.max(x1 - x0, y1 - y0) / res) + 20);
    const coarse = new LikelihoodField(size, res);
    coarse.buildFromPoints(cloud, n, (x0 + x1) / 2, (y0 + y1) / 2, 0.12);
    // Where the truck may be: within a metre of where it has been
    const cand = new Set(), cs = 0.2;
    for (const kf of base.keyframes) {
      for (let dx = -1; dx <= 1.001; dx += cs) for (let dy = -1; dy <= 1.001; dy += cs) {
        if (dx * dx + dy * dy > 1) continue;
        cand.add(`${Math.round((kf.pose.x + dx) / cs)},${Math.round((kf.pose.y + dy) / cs)}`);
      }
    }
    const cx = [], cy = [];
    for (const k of cand) { const [a, b] = k.split(',').map(Number); cx.push(a * cs); cy.push(b * cs); }
    this._lastingPrep = { cloud, n, coarse, cx, cy };
  }

  /** Looking for the truck's place on the lasting map: a slice of work per frame. */
  _serviceLasting() {
    const L = this.lasting;
    if (!L || L.state !== 'searching' || !this._lastingBase) return;
    const now = performance.now();
    if (!L.job) {
      const wait = L.hyp ? LASTING_CONFIRM_MS : LASTING_SEARCH_MS;
      if (now - L.lastSearchT < wait && this.cumDist - L.lastSearchCum < 0.5) return;
      const sc = this._lastingSessionCloud();
      if (!sc) return;
      if (!this._lastingPrep) this._prepLasting();
      if (!this._lastingPrep.n) return;
      // 64 of its points for the coarse search, spread over the whole cloud
      const step = Math.max(1, Math.floor(sc.ns / 64)), sub = [];
      for (let k = 0; k < sc.ns; k += step) sub.push(sc.src[2 * k], sc.src[2 * k + 1]);
      L.job = { ps: { x: this.pose.x, y: this.pose.y, theta: this.pose.theta }, src: sc.src, ns: sc.ns, sub: Float32Array.from(sub), k: 0, hyps: [], top: null, r: 0, refined: [] };
      L.lastSearchT = now; L.lastSearchCum = this.cumDist; L.searches++;
      return;
    }
    const J = L.job, P = this._lastingPrep, t0 = now;
    // 1. Every place × 72 headings against the coarse field
    if (J.k < P.cx.length) {
      const nh = 72, m = J.sub.length / 2, F = P.coarse;
      while (J.k < P.cx.length && performance.now() - t0 < LASTING_SLICE_MS) {
        const cx = P.cx[J.k], cy = P.cy[J.k];
        J.k++;
        for (let h = 0; h < nh; h++) {
          const th = (h * 2 * Math.PI) / nh, c = Math.cos(th), s = Math.sin(th);
          let sc = 0;
          for (let i = 0; i < m; i++) { const px = J.sub[2 * i], py = J.sub[2 * i + 1]; sc += F.nearest(cx + px * c - py * s, cy + px * s + py * c); }
          sc /= m;
          if (sc > 0.35) J.hyps.push([sc, cx, cy, th]);
        }
      }
      return;
    }
    // 2. The best few distinct ones, refined by scan matching (one per frame)
    if (!J.top) {
      J.hyps.sort((a, b) => b[0] - a[0]);
      J.top = [];
      for (const h of J.hyps) {
        if (J.top.length >= 8) break;
        if (J.top.some((t) => Math.hypot(t[1] - h[1], t[2] - h[2]) < 0.4 && Math.abs(wrapAngle(t[3] - h[3])) < 0.35)) continue;
        J.top.push(h);
      }
      return;
    }
    if (J.r < J.top.length) {
      const [, hx, hy, hth] = J.top[J.r++];
      this._lcField.buildFromPoints(P.cloud, P.n, hx, hy, 0.045);
      this._lcFieldCoarse.buildFromPoints(P.cloud, P.n, hx, hy, 0.09);
      const m = matchScan(this._lcField, J.src, J.ns, { x: hx, y: hy, theta: hth }, {
        xyWindow: 0.3, xyStep: 0.015, thWindow: 0.12, thStep: 0.01, maxCoarsePts: 90, gnIters: 10,
        coarseField: this._lcFieldCoarse, coarseXYStep: 0.05, coarseThStep: 0.03,
      });
      if (m) {
        let degenerate = false;
        const H = m.hessian;
        if (H) {
          const tr = H[0] + H[3], det = H[0] * H[3] - H[1] * H[1], disc = Math.sqrt(Math.max(0, (tr * tr) / 4 - det));
          const minEig = tr / 2 - disc, maxEig = tr / 2 + disc;
          degenerate = minEig / J.ns < 1.5 || minEig / Math.max(1e-9, maxEig) < 0.12;
        }
        J.refined.push({ x: m.x, y: m.y, theta: m.theta, score: m.score, inlier: m.inlierFrac, degenerate });
      }
      return;
    }
    // 3. Decide: one clear winner, then the same place again on the next search
    L.job = null;
    const R = J.refined.sort((a, b) => b.score - a.score), b = R[0];
    const s2 = b && R.find((r) => r !== b && (Math.hypot(r.x - b.x, r.y - b.y) > 0.4 || Math.abs(wrapAngle(r.theta - b.theta)) > 0.35));
    L.lastScore = b ? +b.score.toFixed(2) : null;
    L.lastMargin = b ? +(b.score - (s2 ? s2.score : 0)).toFixed(2) : null;
    const good = b && b.score >= 0.55 && b.inlier >= 0.65 && !b.degenerate && (!s2 || b.score - s2.score >= 0.08);
    if (!good) { L.hyp = null; return; }
    const T = composePose(b, relativePose(J.ps, { x: 0, y: 0, theta: 0 }));   // lasting map ← session
    if (L.hyp && Math.hypot(L.hyp.T.x - T.x, L.hyp.T.y - T.y) < 0.15 && Math.abs(wrapAngle(L.hyp.T.theta - T.theta)) < 0.07) {
      this._mergeIntoLasting(T, b);
    } else L.hyp = { T, at: now };
  }

  /**
   * The session joins the lasting map: its keyframes move by T into the lasting map's frame, the
   * two graphs become one, tied by a relocalisation link (switched off like a loop closure if it
   * strains the graph), and the map is rebuilt from both.
   */
  _mergeIntoLasting(T, matched) {
    const base = this._lastingBase, L = this.lasting;
    const baseKfs = base.keyframes.map((kf) => ({ ...kf, pose: { ...kf.pose } }));
    const nb = baseKfs.length, ses = this.keyframes;
    const move = (p) => { const q = composePose(T, p); p.x = q.x; p.y = q.y; p.theta = q.theta; };
    for (const kf of ses) move(kf.pose);
    { const q = composePose(T, this.pose); this.pose.x = q.x; this.pose.y = q.y; this.pose.theta = q.theta; }
    for (const pt of this.vioTrail) if (pt.theta != null) pt.theta = wrapAngle(pt.theta + T.theta);
    // Travelled distance and ids carry on from the lasting map's (visits from different sessions stay apart)
    let cum0 = 0, id0 = 0;
    for (const kf of baseKfs) { cum0 = Math.max(cum0, kf.cumDist || 0); id0 = Math.max(id0, kf.id || 0); }
    cum0 += 10;
    for (const kf of ses) { kf.cumDist += cum0; kf.id += id0; }
    this.cumDist += cum0;
    for (const lc of this.loopClosures) lc.cumDist += cum0;
    // The tie: the lasting map's keyframe nearest the found place, and the session's newest
    let bi = 0, bd = Infinity;
    for (let k = 0; k < nb; k++) {
      const kf = baseKfs[k];
      if (kf.unreliable) continue;
      const d = Math.hypot(kf.pose.x - matched.x, kf.pose.y - matched.y) + (kf.pruned ? 0.5 : 0);
      if (d < bd) { bd = d; bi = k; }
    }
    const last = ses[ses.length - 1];
    const edges = base.edges.map((e) => ({ ...e, z: { ...e.z }, info: [...e.info] }));
    for (const e of this.poseEdges) edges.push({ ...e, i: e.i + nb, j: e.j + nb });
    edges.push({ i: bi, j: nb + ses.length - 1, z: relativePose(baseKfs[bi].pose, last.pose), info: [1 / (0.03 * 0.03), 1 / (0.015 * 0.015)], type: 'reloc' });
    this.keyframes = baseKfs.concat(ses);
    this.poseEdges = edges;
    this._refreshTrail();
    // What was in the session's frame: goals, plans, people, the view
    this.clearGoal();
    this.activeFrontier = null;
    this._people = null;
    this.followPerson = null;
    if (this.mapView) { this.mapView.cx = this.pose.x; this.mapView.cy = this.pose.y; }
    // The window round the truck's new place, then everything rebuilt there
    this.voxelMap.originX = Math.round(this.pose.x / GRID_RES_M) * GRID_RES_M;
    this.voxelMap.originY = Math.round(this.pose.y / GRID_RES_M) * GRID_RES_M;
    this.gridOriginX = this.voxelMap.originX;
    this.gridOriginY = this.voxelMap.originY;
    if (this._spareMap) { this._spareMap.originX = this.voxelMap.originX; this._spareMap.originY = this.voxelMap.originY; }
    this._rebuildJob = null;
    this._aliasMapLayers();
    this._mapImageKey = null;
    L.state = 'located';
    L.mergedAt = Date.now();
    L.T = { x: +T.x.toFixed(3), y: +T.y.toFixed(3), theta: +T.theta.toFixed(4) };
    L.hyp = null;
    this.mapStats.lastingMerges = (this.mapStats.lastingMerges || 0) + 1;
    this._optimizeAndRebuild({ sync: true });
  }

  /**
   * The lasting map to keep (lasting-map.js graph): the lasting map with this session merged in
   * (or this session alone, with none yet). With a lasting map the truck hasn't found itself on,
   * it's the lasting map as it was (changed: false). Keyframes left without scans by pruning are
   * dropped (their neighbours joined by a link at their solved poses), so the map doesn't grow
   * with every session.
   */
  exportLastingMap() {
    const base = this._lastingBase;
    if (base && this.lasting.state !== 'located') return { graph: base, changed: false };
    const kfs = this.keyframes, n = kfs.length;
    // Footprints of this session (the trail), in their keyframes' frames
    const foot = new Map();
    for (const pt of this.vioTrail) {
      if (pt.trusted !== true || !pt.kf || pt.kf.unreliable) continue;
      let a = foot.get(pt.kf);
      if (!a) foot.set(pt.kf, (a = []));
      if (a.length < 64) a.push({ lx: pt.lx, ly: pt.ly, z: pt.z ?? 0, dth: wrapAngle((pt.theta ?? 0) - pt.kf.pose.theta) });
    }
    const keep = kfs.map((kf, i) => !kf.pruned || kf.stamps.length > 0 || i === 0 || i === n - 1 || kfs[i - 1].session !== kf.session || kfs[i + 1].session !== kf.session);
    const idx = new Int32Array(n).fill(-1), out = [];
    for (let i = 0; i < n; i++) {
      if (!keep[i]) continue;
      idx[i] = out.length;
      const kf = kfs[i];
      out.push({ ...kf, foot: foot.get(kf) || kf.foot || [] });
    }
    const odom = new Map();
    for (const e of this.poseEdges) if (e.type === 'odom') odom.set(e.i, e);
    const edges = [];
    // Chains: consecutive kept keyframes of one session
    let prevKept = -1;
    for (let i = 0; i < n; i++) {
      if (!keep[i]) continue;
      if (prevKept >= 0 && kfs[prevKept].session === kfs[i].session) {
        const e = odom.get(prevKept);
        if (e && e.j === i) edges.push({ ...e, i: idx[prevKept], j: idx[i] });
        else {
          const z = relativePose(kfs[prevKept].pose, kfs[i].pose), d = Math.hypot(z.x, z.y);
          const sXY = 0.01 + 0.02 * d, sTh = 0.005 + 0.02 * Math.abs(z.theta) + 0.01 * d;
          edges.push({ i: idx[prevKept], j: idx[i], z, info: [1 / (sXY * sXY), 1 / (sTh * sTh)], type: 'odom' });
        }
      }
      prevKept = i;
    }
    for (const e of this.poseEdges) {
      if (e.type === 'odom' || idx[e.i] < 0 || idx[e.j] < 0) continue;
      edges.push({ ...e, i: idx[e.i], j: idx[e.j] });
    }
    return { graph: { keyframes: out, edges, meta: { sessions: this.sessionNo || 1, saved: Date.now(), keyframes: out.length } }, changed: true };
  }

  _recordLoopClosure(edge, elapsedMs, mode = 'LOOP') {
    const rec = {
      id: this.loopClosures.length + 1,
      a: this.keyframes[edge.i],
      b: this.keyframes[edge.j],
      corrCm: edge.corrM * 100,
      corrDeg: (edge.corrRad * 180) / Math.PI,
      cumDist: this.cumDist,
      mode,
      elapsedMs,
    };
    this.loopClosures.push(rec);
    this.lastLoopClosure = rec;
    this.lastMapStitch = rec;
    this.loopClosureBannerTimer = 2.4;
    return rec;
  }

  /**
   * Manual "re-optimize": searches loop closures for every keyframe, solves the pose graph once
   * and rebuilds the map.
   */
  stitchMapNow() {
    const t0 = performance.now();
    let added = 0;
    let maxShiftCm = 0;
    const existing = new Set(this.poseEdges.filter((e) => e.type === 'loop').map((e) => `${e.i}:${e.j}`));
    const stepQ = Math.max(1, Math.floor(this.keyframes.length / 60));
    for (let qi = 3; qi < this.keyframes.length; qi += stepQ) {
      const edge = this._findLoopClosure(qi, { minPathSep: 1.6, maxDist: 1.8 });
      if (!edge || existing.has(`${edge.i}:${edge.j}`)) continue;
      this.poseEdges.push(edge);
      existing.add(`${edge.i}:${edge.j}`);
      added++;
      maxShiftCm = Math.max(maxShiftCm, edge.corrM * 100);
    }
    const elapsedOpt = this._optimizeAndRebuild({ sync: true });
    const elapsedMs = performance.now() - t0;
    if (added > 0) {
      const lastEdge = this.poseEdges[this.poseEdges.length - 1];
      this._recordLoopClosure({ ...lastEdge, corrM: maxShiftCm / 100, corrRad: 0 }, elapsedMs, 'REOPTIMIZE');
    }
    return { stitched: added, maxShiftCm, mapStitchCount: this.mapStitchCount, elapsedMs, rebuildMs: elapsedOpt };
  }

  /**
   * Inserts keyframes every ~0.3 m / 20° and checks each new keyframe for a geometric loop closure.
   */
  _updateKeyframesAndLoopClosure(dt) {
    if (this.loopClosureBannerTimer > 0) {
      this.loopClosureBannerTimer = Math.max(0, this.loopClosureBannerTimer - dt);
    }
    const last = this.keyframes[this.keyframes.length - 1];
    const d = Math.hypot(this.pose.x - last.pose.x, this.pose.y - last.pose.y);
    const a = Math.abs(wrapAngle(this.pose.theta - last.pose.theta));
    const spacing = KF_SPACING_M * (1 + Math.floor(this.keyframes.length / 300));
    if (!(d >= spacing || a >= KF_SPACING_RAD || last.rayCount > 9000)) return;
    if (this.keyframes.length >= MAX_KEYFRAMES) return;

    this._createKeyframe();
    // Periodic maintenance: prune redundant keyframes and rebuild at optimized poses. Live
    // insertion slowly smears walls; a rebuild re-inserts everything at the corrected poses.
    const every = this.mapConfig?.rebuildEveryKf ?? KF_REBUILD_EVERY;
    if (every > 0 && this.keyframes.length % every === 0) {
      const t0 = performance.now();
      this._pruneRedundantKeyframes();
      this._requestRebuild();
      this.mapStats.maintenanceMs = performance.now() - t0;
    }
    const qi = this.keyframes.length - 2; // the keyframe that just completed
    if (qi < 3) return;
    if (this.lastLoopClosure && this.cumDist - this.lastLoopClosure.cumDist < 0.6) return;
    const tLc = performance.now();
    const edge = this._findLoopClosure(qi);
    this.mapStats.lcSearchMaxMs = Math.max(this.mapStats.lcSearchMaxMs || 0, performance.now() - tLc);
    if (!edge) return;
    this.poseEdges.push(edge);
    if (edge.corrM > 0.04 || edge.corrRad > 0.02) {
      const ms = this._optimizeAndRebuild();
      this._recordLoopClosure(edge, ms);
    } else {
      // Consistent already: keep the constraint, no rebuild needed
      this._recordLoopClosure(edge, 0, 'LOOP_OK');
      this.loopClosureBannerTimer = 0;
    }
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

  /**
   * True if the map has seen open floor around (x, y): no cell in the ring from rIn to r above the
   * free threshold, and a few seen free (rays fan out, so far floor is only partly covered). A leg
   * there stands in open space (people.js); the cells under it are skipped, since its own hits
   * (written before it was known to be a person's) mark them. A wall end or furniture edge, which
   * can seem to slide as the truck sees it from new angles, has the rest of the wall in the ring.
   */
  isSeenFree(x, y, r = 0.12, maxLo = -0.3, rIn = 0.05) {
    const lo = this.logOdds, ox = this.gridOriginX - MAP_HALF_M, oy = this.gridOriginY - MAP_HALF_M;
    const cx = Math.floor((x - ox) / GRID_RES_M), cy = Math.floor((y - oy) / GRID_RES_M), R = Math.ceil(r / GRID_RES_M);
    let known = 0;
    for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
      const d2 = (dx * dx + dy * dy) * GRID_RES_M * GRID_RES_M;
      if (d2 > r * r || d2 <= rIn * rIn) continue;
      const gx = cx + dx, gy = cy + dy;
      if (gx < 0 || gy < 0 || gx >= GRID_DIM || gy >= GRID_DIM) return false;
      const v = lo[gy * GRID_DIM + gx];
      if (v === 0) continue;
      if (v > maxLo) return false;
      known++;
    }
    return known >= 2;
  }

  /** People seen now (people.js, world [{x, y}]): temporary obstacles for planning (PEOPLE_KEEP_S). */
  setPeople(people, forget = null) {
    if (people?.length) { this._people = people.map((p) => ({ x: p.x, y: p.y })); this._peopleClock = this._clockS || 0; }
    if (forget?.length) this._forgetAt(forget, 0.1);
  }

  /**
   * Erases obstacles mapped at these world spots (a person's leg mapped before it was known to be
   * one): the map columns within r, and the D500 hits recent keyframes stored there (so a rebuild
   * doesn't bring them back; they stay as free-space rays).
   */
  _forgetAt(spots, r) {
    const vm = this.voxelMap;
    for (const [x, y] of spots) {
      for (let dy = -r; dy <= r + 1e-9; dy += GRID_RES_M) for (let dx = -r; dx <= r + 1e-9; dx += GRID_RES_M) {
        if (dx * dx + dy * dy <= r * r) vm.clearFootprint(x + dx, y + dy);
      }
    }
    const kfs = this.keyframes.slice(-6);
    for (const kf of kfs) {
      const c = Math.cos(kf.pose.theta), s = Math.sin(kf.pose.theta), R = kf.rays;
      for (let k = 0; k < kf.rayCount; k++) {
        const o = k * KF_RAY_STRIDE, flags = R[o + 6];
        if (!(flags & 1) || ((flags >> 4) & 7) !== SRC_D500) continue;
        const wx = kf.pose.x + R[o + 3] * c - R[o + 4] * s, wy = kf.pose.y + R[o + 3] * s + R[o + 4] * c;
        if (spots.some(([x, y]) => Math.hypot(wx - x, wy - y) < r)) R[o + 6] = flags & ~1;
      }
    }
    vm.updateDerived();
  }

  /**
   * Obstacle points of the scan just mapped, for live-avoid.js (world frame): obstacle-band returns
   * near the truck, plus people's legs (not in the map). A lidar point counts only with another
   * beside it, so a lone stray can't make the truck swerve.
   */
  _updateLive(d500Scan, perimeterToF) {
    const L = this._live;
    const now = this._clockS || 0;
    const w = this.lastScanWorld;
    const c = Math.cos(this.pose.theta), s = Math.sin(this.pose.theta);
    const inReach = (x, y) => {
      const dx = x - this.pose.x, dy = y - this.pose.y;
      if (dx * dx + dy * dy > LIVE.rangeM * LIVE.rangeM) return false;
      return boxDistance(c * dx + s * dy, -s * dx + c * dy) > -0.01; // not the truck itself
    };
    const lidar = [], tof = [];
    for (let i = 0; i < w.length; i += 5) {
      if (w[i + 3] !== CLS_BAND || !inReach(w[i], w[i + 1])) continue;
      if (w[i + 4] === SRC_D500) lidar.push([w[i], w[i + 1]]);
      else if (w[i + 4] === SRC_TOF4 || w[i + 4] === SRC_TOF8) tof.push([w[i], w[i + 1]]);
    }
    if (d500Scan) {
      for (const r of d500Scan) {
        if (!r.dynamic) continue;
        const bx = LAYOUT.d500Centre[0] + r.distM * Math.cos(r.relAngle), by = r.distM * Math.sin(r.relAngle);
        const x = this.pose.x + bx * c - by * s, y = this.pose.y + bx * s + by * c;
        if (inReach(x, y)) lidar.push([x, y]);
      }
      // Beam spacing allows for a coarse scan (the simulator's 90 beams: 4°)
      const step = (2 * Math.PI) / Math.max(60, d500Scan.length);
      L.lidar = lidar.filter((p, i) => {
        const tol = Math.max(0.05, 2.5 * step * Math.hypot(p[0] - this.pose.x, p[1] - this.pose.y));
        return lidar.some((q, j) => j !== i && Math.abs(q[0] - p[0]) < tol && Math.abs(q[1] - p[1]) < tol);
      });
      L.lidarT = now;
      L.fresh = true;
    }
    if (perimeterToF || tof.length) { L.tof = tof; L.tofT = now; if (tof.length) L.fresh = true; }
  }

  /** Fresh live points (world), without the person being followed. */
  _livePoints() {
    const L = this._live;
    const now = this._clockS || 0;
    let pts = now - L.lidarT <= LIVE.keepS ? L.lidar : [];
    if (now - L.tofT <= LIVE.keepS && L.tof.length) pts = pts.concat(L.tof);
    const fp = this.followPerson;
    return fp ? pts.filter((p) => Math.hypot(p[0] - fp.x, p[1] - fp.y) >= 0.45) : pts;
  }

  /** Live points plus mapped obstacle cells close to the truck, body frame. */
  _closePoints() {
    const out = toBody(this._livePoints(), this.pose, 0.5);
    const lo = this.logOdds, R = Math.ceil(0.4 / GRID_RES_M);
    const g = this._worldToGrid(this.pose.x, this.pose.y);
    const cells = [];
    for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
      const gx = g.gx + dx, gy = g.gy + dy;
      if (gx < 0 || gy < 0 || gx >= GRID_DIM || gy >= GRID_DIM || !(lo[gy * GRID_DIM + gx] >= (this.driveConfig?.softObstacles === false ? NAV_SOFT_LO : NAV_HARD_LO))) continue;
      const p = this._gridToWorld(gx, gy);
      cells.push([p.x, p.y]);
    }
    return out.concat(toBody(cells, this.pose, 0.5));
  }

  _refreshNavField() {
    const lo = this.logOdds;
    // Lost: the map is offset from where the truck thinks it is, so plan on what it sees instead
    if (this._navLost) {
      const ox = this.gridOriginX - MAP_HALF_M, oy = this.gridOriginY - MAP_HALF_M;
      const seen = new Set();
      for (const p of this._livePoints()) {
        const gx = Math.floor((p[0] - ox) / GRID_RES_M), gy = Math.floor((p[1] - oy) / GRID_RES_M);
        if (gx >= 0 && gy >= 0 && gx < GRID_DIM && gy < GRID_DIM) seen.add(gy * GRID_DIM + gx);
      }
      this._navField.build((i) => seen.has(i), ox, oy);
      this._navFieldT = this._navTime || 0;
      return this._navField;
    }
    // People seen in the last moments block a disc around them (they aren't in the map)
    let tmp = null;
    if (this._people?.length && (this._clockS || 0) - (this._peopleClock ?? -1e9) < PEOPLE_KEEP_S) {
      tmp = new Set();
      const ox = this.gridOriginX - MAP_HALF_M, oy = this.gridOriginY - MAP_HALF_M, R = Math.ceil(PERSON_R_M / GRID_RES_M);
      const fp = this.followPerson;
      for (const p of this._people) {
        if (fp && Math.hypot(p.x - fp.x, p.y - fp.y) < 0.45) continue; // the one followed: follow mode keeps its distance
        const cx = Math.floor((p.x - ox) / GRID_RES_M), cy = Math.floor((p.y - oy) / GRID_RES_M);
        for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
          if (dx * dx + dy * dy > R * R) continue;
          const gx = cx + dx, gy = cy + dy;
          if (gx >= 0 && gy >= 0 && gx < GRID_DIM && gy < GRID_DIM) tmp.add(gy * GRID_DIM + gx);
        }
      }
    }
    // Fresh front-depth hits protect the next motion immediately, even if prior
    // free-space evidence delays their becoming occupied in the persistent map.
    for (const [key, p] of this._frontRangeHits) {
      if (this._clockS - p.t > .8) { this._frontRangeHits.delete(key); continue; }
      if (this.driveConfig.frontRangeGuard === false) continue;
      const { gx, gy, inBounds } = this._worldToGrid(p.x, p.y);
      if (inBounds && !this._crawlerCanCross(p.x,p.y,p.z)) (tmp ||= new Set()).add(gy * GRID_DIM + gx);
    }
    // IMU contact evidence identifies unsafe terrain, not a measured 3D surface.
    // Keep it out of occupancy/paint and bound its lifetime in this map frame.
    this._terrainHazards = this._terrainHazards.filter(p => this._clockS - p.t <= 30);
    for (const p of this._terrainHazards) {
      const {gx, gy, inBounds} = this._worldToGrid(p.x, p.y);
      if (inBounds) (tmp ||= new Set()).add(gy * GRID_DIM + gx);
    }
    const ox=this.gridOriginX-MAP_HALF_M,oy=this.gridOriginY-MAP_HALF_M;
    // What the last scan sees and the map doesn't have yet (cells beside mapped ones are the map's
    // own walls through scan noise: adding them would only narrow passages)
    if (this.driveConfig?.liveAvoid !== false) {
      for (const p of this._livePoints()) {
        const gx = Math.floor((p[0] - ox) / GRID_RES_M), gy = Math.floor((p[1] - oy) / GRID_RES_M);
        if (gx < 1 || gy < 1 || gx >= GRID_DIM - 1 || gy >= GRID_DIM - 1) continue;
        let known = false;
        for (let dy = -1; dy <= 1 && !known; dy++) for (let dx = -1; dx <= 1; dx++) if (lo[(gy + dy) * GRID_DIM + gx + dx] > 0.75) { known = true; break; }
        if (!known) (tmp ||= new Set()).add(gy * GRID_DIM + gx);
      }
    }
    const soft = [];
    this._navField.build(i => {
      if(tmp?.has(i)) return true;
      if(lo[i]<=NAV_SOFT_LO)return false;
      const x=ox+(i%GRID_DIM+.5)*GRID_RES_M,y=oy+(Math.floor(i/GRID_DIM)+.5)*GRID_RES_M;
      const ground=this.voxelMap.groundAt(i);
      const obstacleHeight=this.voxelMap.maxZ[i]-ground;
      const minHeight=this.sensorConfig.frontTof8x8?this.navMinObstacleM():BAND_LO;
      // Low front-depth speckles remain in the 3D map for the operator, but do
      // not outweigh the proven lidar-height navigation. The existing side
      // proximity reflexes are separate and remain unchanged.
      if (!(obstacleHeight >= minHeight) || this._crawlerCanCross(x,y,this.voxelMap.maxZ[i])) return false;
      if (lo[i] >= NAV_HARD_LO || this.driveConfig?.softObstacles === false) return true;
      soft.push(i, (lo[i] - NAV_SOFT_LO) / (NAV_HARD_LO - NAV_SOFT_LO));
      return false;
    },ox,oy);
    this._stampSoft(soft);
    this._navFieldT = this._navTime || 0;
    return this._navField;
  }

  /** Spread each soft cell's weight over the footprint around it (planner cost per cell, 0..1). */
  _stampSoft(soft) {
    const g = this._navSoft || (this._navSoft = new Float32Array(GRID_DIM * GRID_DIM));
    g.fill(0);
    this._navSoftCount = soft.length / 2;
    if (!soft.length) return;
    const r1 = this._navRequiredClearance(), r2 = r1 + NAV_SOFT_COMFORT_M, R = Math.ceil(r2 / GRID_RES_M);
    for (let k = 0; k < soft.length; k += 2) {
      const i = soft[k], w = soft[k + 1], cx = i % GRID_DIM, cy = (i / GRID_DIM) | 0;
      for (let dy = -R; dy <= R; dy++) {
        const gy = cy + dy;
        if (gy < 0 || gy >= GRID_DIM) continue;
        for (let dx = -R; dx <= R; dx++) {
          const gx = cx + dx;
          if (gx < 0 || gx >= GRID_DIM) continue;
          const d = Math.max(0, Math.hypot(dx, dy) * GRID_RES_M - GRID_RES_M * 0.5);
          const v = d <= r1 ? w : d <= r2 ? 0.4 * w : 0;
          const j = gy * GRID_DIM + gx;
          if (v > g[j]) g[j] = v;
        }
      }
    }
  }

  _crawlerCanCross(x,y,z) {
    return this.driveConfig.crawlerAssist !== false && this.sensorConfig.frontTof8x8 &&
      this._crawlerSupport.permits(x,y,z,this.pose,this.attitude.pitch,this.attitude.roll,this._clockS,GRID_RES_M);
  }

  /** The planner's view of the trailer: its angle now, and no reversing without one (or jackknifed). */
  _planTrailer() {
    const t = this.trailer;
    if (!t) return null;
    return { phi: t.fresh ? t.phi : 0, noReverse: !t.fresh || t.jackknife };
  }

  /** Steering for a reverse path curvature: through the trailer controller when one is hitched. */
  _reverseSteering(kappa) {
    const t = this.trailer;
    const now = this._clockS ?? 0, last = this._revLast;
    if (!t || !t.fresh) { this._revLast = null; return steeringForCurvature(kappa, this.vehicle); }
    // Integral state carries over while reversing continuously (calls under 0.3 s apart)
    if (!this._revHold) this._revHold = new ReverseHold();
    if (!last || now - last.t > 0.3) this._revHold.reset();
    const ds = last ? Math.min(0.05, Math.hypot(this.pose.x - last.x, this.pose.y - last.y)) : 0;
    this._revLast = { t: now, x: this.pose.x, y: this.pose.y };
    return steeringForCurvature(this._revHold.step(t.phi, kappa, ds), this.vehicle);
  }

  _navRequiredClearance() {
    return this.vehicle.footprintRadius + 0.02;
  }

  navigationClearanceCost() {
    // Keep the lidar-proven baseline preference. Front-depth returns still refine
    // the map, but uncertain floor clearance must not make otherwise open paths
    // unattractive to the planner.
    return this.driveConfig.lowClearanceCost ?? (this.sensorConfig.frontTof8x8 ? 0 : (this.rangeStats.depth > 0 ? 2 : 0));
  }

  /**
   * Queues a kinematically feasible path (Hybrid A*: real turning radius, forward/reverse with
   * gear-change cost, footprint clearance) from the current pose to (goalX, goalY).
   * computeAutonomyCommand advances the search while stopped; plannedPath stays empty until ready.
   * Failed searches stop and retry; a point-robot polyline is never sent to the tracker.
   */
  planPathTo(goalX, goalY, { reason = 'new goal', budgetMs = 90 } = {}) {
    this._navBlockPend = null; this._liveBlockN = 0; // block confirmation is per plan
    if (!this.autoExplore) this._explorePending = false;
    if (!Number.isFinite(goalX) || !Number.isFinite(goalY)) {
      this.clearGoal();
      this._navStop('rejected');
      return [];
    }
    const minX = this.gridOriginX - MAP_HALF_M + 0.2;
    const maxX = this.gridOriginX + MAP_HALF_M - 0.2;
    const minY = this.gridOriginY - MAP_HALF_M + 0.2;
    const maxY = this.gridOriginY + MAP_HALF_M - 0.2;
    const gx = clamp(goalX, minX, maxX);
    const gy = clamp(goalY, minY, maxY);
    const isNewGoal = !this.goal || Math.hypot(this.goal.x - gx, this.goal.y - gy) > 1e-6;
    this.goal = { x: gx, y: gy };
    this.goalReached = false;
    this.navigationResult = null;
    this.autonomyActive = true;
    if (isNewGoal || reason === 'new goal') {
      this._jackReplans = 0;
      this._waypointCollisions = 0;
      this._navArriveTries = 0;
      this._navLastStopPose = null;
      this._navNoMotionTries = 0;
      this._navFails = 0;
      this._noRouteSince = null;
      this._partials = 0;
      this.navMessage = '';
    }
    this.navStats.lastReason=reason;
    this.navStats.replanReasons[reason] = (this.navStats.replanReasons[reason] || 0) + 1;
    if (reason !== 'follow') this.followSpeed = null;

    const field = this._refreshNavField();
    const rReq = this._navRequiredClearance();
    // A goal inside an obstacle (or too close to a wall for the chassis) moves to the nearest spot that fits
    const target = nearestFeasible(field, this.goal, rReq + 0.005, 0.6);
    if (!target) {
      this.navStats.lastFailure={reason:'no-clear-goal',pose:{...this.pose},target:{...this.goal},
        startEvidence:this._navBlockEvidence(this.pose.x,this.pose.y),
        targetEvidence:this._navBlockEvidence(this.goal.x,this.goal.y)};
      this.navTarget = null;
      this._navStop('rejected');
      return [];
    }
    this.navTarget = target;
    // On the move (live replans, a partial route's extension, lost / found, Follow): plan at once
    // from where the truck is, so it keeps driving; only if that finds nothing does it stop to search
    if (Math.abs(this.pose.v || 0) > 0.03) {
      const plan = this._planOnTheMove(field, target, budgetMs);
      this.navStats.plans++;
      this._navLastPlanT = this._navTime || 0;
      this._navSearch = null;
      if (plan) { this._acceptPlan(plan); return this.plannedPath; }
      this.navStats.failures++;
      // Looking for a better route while a checked one is being driven: keep driving it
      if (reason === 'extend' && this.navPlan) return this.plannedPath;
    }
    this.navPlan = null;
    this.plannedPath = [];
    this.lookaheadPt = null;
    this._navRetryBig = false;
    this._navSearch = {
      reason,
      budgetMs,
      precise: this._navArriveTries > 0,
      iterator: null,
      out: {},
      computeMs: 0,
      phase: 0,
    };
    this.maneuverState = 'BLOCKED';
    this.navStats.plans++;
    this._navLastPlanT = this._navTime || 0;
    return this.plannedPath;
  }

  _advanceNavSearch() {
    const job = this._navSearch;
    if (!job) return;
    // Brake first: a multi-tick search must start from a stationary pose.
    if (Math.abs(this.pose.v || 0) > 0.015) return;
    const now = () => performance.now(),
      t0 = now();
    if (!job.iterator) {
      const field = this._refreshNavField();
      const target = nearestFeasible(field, this.goal, this._navRequiredClearance() + 0.005, 0.6);
      if (!target) {
        this._navStop('rejected');
        return;
      }
      this.navTarget = target;
      // Mapping continues between slices. Freeze the search field, then validate
      // the finished path against the current map before allowing any movement.
      job.field = Object.create(field);
      job.field.dist = field.dist.slice();
      job.field.x0 = field.x0;
      job.field.y0 = field.y0;
      job.riskCost = this.navigationClearanceCost();
      job.riskGrid = job.riskCost > 0 ? this.voxelMap.clearanceRisk.slice() : null;
      job.traversalRisk = job.riskGrid ? (x,y,theta) => footprintClearanceRisk(job.field,job.riskGrid,x,y,theta) : null;
      job.softGrid = this._navSoftCount ? this._navSoft.slice() : null;
      job.start = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
      job.revision = this.mapRevision;
      job.target = target;
      job.baseOpts = {
        vehicle: this.vehicle,
        budgetMs: job.budgetMs,
        maxExpansions: job.budgetMs <= 90 ? 30000 : job.budgetMs <= 300 ? 100000 : 200000,
        sliceMs: 3,
        out: job.out,
        startDir: 0,
        riskCost: job.riskCost,
        traversalRisk: job.traversalRisk,
        heuristicRisk: job.riskGrid,
        softGrid: job.softGrid,
        trailer: this._planTrailer(),
        partial: this.driveConfig?.partialPaths !== false,
      };
      job.iterator = planHybridAStarSteps(job.field, job.start, target, {
        ...job.baseOpts,
        ...(job.precise ? { stepM: 0.04, stateResM: 0.02, goalTol: 0.02 } : {}),
      });
    }
    const result = job.iterator.next();
    job.computeMs += now() - t0;
    this.navStats.lastPlanMs = job.computeMs;
    this.navStats.maxPlanMs = Math.max(this.navStats.maxPlanMs, job.computeMs);
    if (!result.done) return;
    const plan = result.value;
    if (!plan && job.precise && job.phase === 0 && !job.out.timedOut && job.budgetMs - job.computeMs > 5) {
      this.navStats.fallbacks++;
      job.phase = 1;
      job.iterator = planHybridAStarSteps(job.field, job.start, job.target, {
        vehicle: this.vehicle,
        startDir: 0,
        sliceMs: 3,
        stepM: 0.06,
        riskCost: job.riskCost,
        traversalRisk: job.traversalRisk,
        heuristicRisk: job.riskGrid,
        softGrid: job.softGrid,
        stateResM: 0.03,
        goalTol: 0.03,
        trailer: this._planTrailer(),
        budgetMs: job.budgetMs - job.computeMs,
        maxExpansions: job.budgetMs <= 90 ? 30000 : job.budgetMs <= 300 ? 100000 : 200000,
        out: job.out,
        partial: job.baseOpts.partial,
      });
      return;
    }
    this._navSearch = null;
    this._navLastPlanT = this._navTime || 0;
    if (plan) {
      const field = this._refreshNavField();
      const rReq = this._navRequiredClearance(),
        startClear = job.field.at(job.start.x, job.start.y);
      const escape = startClear < rReq ? Math.max(0, startClear - 0.01) : rReq;
      const grace = startClear < rReq ? field.res * Math.SQRT2 : 0;
      let distance = 0,
        previous = job.start;
      const fits = plan.segments.every((seg) =>
        seg.pts.every((p) => {
          distance += Math.hypot(p.x - previous.x, p.y - previous.y);
          previous = p;
          const need = distance < 0.35 ? Math.min(rReq, escape + 0.4 * Math.max(0, distance - grace)) : rReq;
          return field.at(p.x, p.y) >= need - 1e-6;
        }),
      );
      const poseMoved =
        Math.hypot(this.pose.x - job.start.x, this.pose.y - job.start.y) > 0.02 ||
        Math.abs(wrapAngle(this.pose.theta - job.start.theta)) > 0.05;
      if (!fits || poseMoved || this.mapRevision !== job.revision) {
        this.navStats.failures++;
        this.navStats.lastFailure = {
          reason: 'search map changed', pathBlocked: !fits, poseMoved,
          revisionChanged: this.mapRevision !== job.revision,
          pose: { ...this.pose }, target: { ...job.target },
        };
        if (++this._navFails >= 3) this._navStop('unreachable');
        else this.planPathTo(this.goal.x, this.goal.y, { reason: 'search map changed', budgetMs: job.budgetMs });
        return;
      }
      if (job.near) { plan.partial = true; plan.left = job.near.d; }
      this._acceptPlan(plan);
      return;
    }
    this.navStats.failures++;
    this.navStats.lastFailure = { reason: job.reason, ...job.out, pose: { ...job.start }, target: { ...job.target },
      startEvidence:this._navBlockEvidence(job.start.x,job.start.y),
      targetEvidence:this._navBlockEvidence(job.target.x,job.target.y) };
    const limited = job.out.timedOut || job.out.exhausted === 'limit';
    if (limited && job.budgetMs < 1200) {
      this.navStats.timeouts = (this.navStats.timeouts || 0) + 1;
      this._navRetryBig = job.budgetMs < 300 ? 300 : 1200;
      return;
    }
    if (!limited && this.driveConfig?.partialPaths !== false) {
      if (!job.near) {
        // The goal can't be got to on this map: head for the reachable spot nearest it meanwhile
        const rReq = this._navRequiredClearance() + 0.005;
        const near = nearestReachable(job.field, reachableFrom(job.field, job.start, rReq), job.target, rReq);
        if (near && Math.hypot(job.start.x - job.target.x, job.start.y - job.target.y) - near.d > 0.2) {
          job.near = near;
          job.computeMs = 0;
          job.iterator = planHybridAStarSteps(job.field, job.start, near, job.baseOpts);
          this._navSearch = job;
          return;
        }
      }
      // No drivable way closer: wait for the map to change; computeAutonomyCommand looks again
      // every second, eases out of a tight spot, and gives up after NO_ROUTE_GIVE_UP_S
      if (this._noRouteSince === null) this._noRouteSince = this._navTime || 0;
      this.navStats.noRoute = (this.navStats.noRoute || 0) + 1;
      this.navMessage = 'no route: waiting for one';
      return;
    }
    if (limited) { this._navStop('planning-limit'); return; }
    if (++this._navFails >= 3) this._navStop('unreachable');
  }

  /**
   * A search done at once from the current pose while the truck moves (so it needn't brake to
   * plan): partial if the goal can't be got to, else toward the reachable spot nearest it.
   */
  _planOnTheMove(field, target, budgetMs) {
    const partialOn = this.driveConfig?.partialPaths !== false;
    const v = this.pose.v || 0;
    const riskCost = this.navigationClearanceCost();
    const riskGrid = riskCost > 0 ? this.voxelMap.clearanceRisk : null;
    const out = {};
    const start = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
    const opts = {
      vehicle: this.vehicle,
      startDir: Math.abs(v) > 0.03 ? Math.sign(v) : 0,
      budgetMs,
      partial: partialOn,
      riskCost,
      traversalRisk: riskGrid ? (x, y, theta) => footprintClearanceRisk(field, riskGrid, x, y, theta) : null,
      heuristicRisk: riskGrid,
      softGrid: this._navSoftCount && field === this._navField ? this._navSoft : null,
      out,
    };
    const t0 = performance.now();
    let plan = planHybridAStar(field, start, target, opts);
    if (!plan && partialOn && !out.timedOut) {
      const rReq = this._navRequiredClearance() + 0.005;
      const near = nearestReachable(field, reachableFrom(field, start, rReq), target, rReq);
      if (near && Math.hypot(start.x - target.x, start.y - target.y) - near.d > 0.2) {
        plan = planHybridAStar(field, start, near, opts);
        if (plan) { plan.partial = true; plan.left = near.d; }
      }
    }
    const ms = performance.now() - t0;
    this.navStats.lastPlanMs = ms;
    this.navStats.maxPlanMs = Math.max(this.navStats.maxPlanMs, ms);
    return plan;
  }

  /** A found plan (whole or partial) becomes the one driven. */
  _acceptPlan(plan) {
    this.navStats.expansions = plan.expansions;
    this._navFails = 0;
    this._navRetryBig = false;
    this._noRouteSince = null;
    if (plan.partial) {
      this.navStats.partials = (this.navStats.partials || 0) + 1;
      this.navTarget = plan.goal;
      this.navMessage = `partial route (${plan.left.toFixed(1)} m short so far)`;
    } else if (/^(partial route|no route)/.test(this.navMessage)) this.navMessage = '';
    this._setNavPlan(plan);
  }

  _setNavPlan(plan) {
    const field = this._navField;
    for (const seg of plan.segments) {
      // Clearance each point had when planned: an escape from a tight start legitimately runs
      // below the normal margin, and must not be re-flagged as "blocked" on every check.
      seg.clr = new Float32Array(seg.pts.length);
      for (let i = 0; i < seg.pts.length; i++) seg.clr[i] = field ? field.at(seg.pts[i].x, seg.pts[i].y) : 99;
      const sArr = new Float32Array(seg.pts.length);
      for (let i = 1; i < seg.pts.length; i++) {
        sArr[i] = sArr[i - 1] + Math.hypot(seg.pts[i].x - seg.pts[i - 1].x, seg.pts[i].y - seg.pts[i - 1].y);
      }
      seg.s = sArr;
      seg.length = sArr[sArr.length - 1] || 0;
    }
    this.navPlan = plan;
    this.navSeg = 0;
    this.navIdx = 0;
    this._navTimer = 0;
    this._spdI = 0;
    const flat = [];
    for (const seg of plan.segments) {
      for (let i = 0; i < seg.pts.length; i += 2) flat.push({ x: seg.pts[i].x, y: seg.pts[i].y, dir: seg.dir });
      const last = seg.pts[seg.pts.length - 1];
      flat.push({ x: last.x, y: last.y, dir: seg.dir });
    }
    this.plannedPath = flat;
    // Short corrections can finish before the steering servo reaches the planned angle.
    // When stationary, turn the wheels before engaging the new plan's first gear.
    this.maneuverState = Math.abs(this.pose.v || 0) < 0.025 ? 'PRESTEER' : plan.segments[0].dir > 0 ? 'FORWARD' : 'REVERSE';
  }

  /** Bounded diagnostic samples of the evidence that built the clearance field.
   * Captured only on an actual blocked path/search, never used to change navigation.
   */
  _navBlockEvidence(x,y,r=.25) {
    const evidence=[],vm=this.voxelMap,round=v=>Number.isFinite(v)?+v.toFixed(3):null;
    const add=(px,py,kind,extra={})=>{
      const d=Math.hypot(px-x,py-y);
      if(d<=r+GRID_RES_M+(extra.radius||0))evidence.push({kind,x:round(px),y:round(py),d:round(d),...extra});
    };
    const cell=this._worldToGrid(x,y),n=Math.ceil(r/GRID_RES_M)+1;
    for(let gy=Math.max(0,cell.gy-n);gy<=Math.min(GRID_DIM-1,cell.gy+n);gy++)
      for(let gx=Math.max(0,cell.gx-n);gx<=Math.min(GRID_DIM-1,cell.gx+n);gx++) {
        const col=gy*GRID_DIM+gx;
        const minHeight=this.sensorConfig.frontTof8x8?this.navMinObstacleM():BAND_LO;
        if(vm.maxZ[col]-vm.groundAt(col)<minHeight)continue;
        if(this.logOdds[col]<(this.driveConfig?.softObstacles === false ? .75 : NAV_HARD_LO)||this._crawlerCanCross(
          this.gridOriginX-MAP_HALF_M+(gx+.5)*GRID_RES_M,
          this.gridOriginY-MAP_HALF_M+(gy+.5)*GRID_RES_M,vm.maxZ[col]))continue;
        add(this.gridOriginX-MAP_HALF_M+(gx+.5)*GRID_RES_M,
          this.gridOriginY-MAP_HALF_M+(gy+.5)*GRID_RES_M,'voxel',
          {ground:round(vm.groundAt(col)),groundKnown:Number.isFinite(vm.groundZ[col]),
            minZ:round(vm.minZ[col]),maxZ:round(vm.maxZ[col]),odds:round(this.logOdds[col])});
      }
    for(const p of this._frontRangeHits.values())if(this.driveConfig.frontRangeGuard!==false && this._clockS-p.t<=.8 && !this._crawlerCanCross(p.x,p.y,p.z))
      add(p.x,p.y,'front-depth',{z:round(p.z),ageMs:Math.round((this._clockS-p.t)*1000)});
    for(const p of this._terrainHazards)if(this._clockS-p.t<=30)add(p.x,p.y,'terrain');
    if(this.driveConfig?.liveAvoid!==false)for(const p of this._livePoints())add(p[0],p[1],'live-scan');
    if(this._clockS-(this._peopleClock??-1e9)<PEOPLE_KEEP_S)
      for(const p of this._people||[])if(!this.followPerson||Math.hypot(p.x-this.followPerson.x,p.y-this.followPerson.y)>=.45)
        add(p.x,p.y,'person',{radius:PERSON_R_M});
    return evidence.sort((a,b)=>a.d-b.d).slice(0,8);
  }

  /** True if the remaining path (next ~1.2 m) still clears the footprint on the latest map. */
  _navPathStillClear() {
    if (!this.navPlan) return false;
    const field = this._refreshNavField();
    const need = this._navRequiredClearance() - 0.012;
    let budget = 1.2;
    for (let si = this.navSeg; si < this.navPlan.segments.length && budget > 0; si++) {
      const seg = this.navPlan.segments[si];
      const i0 = si === this.navSeg ? this.navIdx : 0;
      for (let i = i0; i < seg.pts.length; i += 2) {
        // Ignore the first few cm (the truck is already there; a bump stamp may sit under it)
        const from = si === this.navSeg ? seg.s[i] - seg.s[i0] : 1;
        const allowed = seg.clr ? Math.min(need, seg.clr[i] - 0.012) : need;
        if (from > 0.08 && field.at(seg.pts[i].x, seg.pts[i].y) < allowed) {
          this.navStats.lastBlock = { x: +seg.pts[i].x.toFixed(2), y: +seg.pts[i].y.toFixed(2), ahead: +from.toFixed(2),
            now: +field.at(seg.pts[i].x, seg.pts[i].y).toFixed(3), planned: seg.clr ? +seg.clr[i].toFixed(3) : null, need: +need.toFixed(3), allowed:+allowed.toFixed(3), atS: this._clockS,
            evidence: this._navBlockEvidence(seg.pts[i].x,seg.pts[i].y,need) };
          const bl = (this.navStats.blocks ||= []);
          bl.push(this.navStats.lastBlock);
          if (bl.length > 20) bl.shift();
          return false;
        }
        if (i > i0 && seg.s[i] - seg.s[i0] > budget) break;
      }
      budget -= seg.length;
    }
    return true;
  }

  clearGoal() {
    this._escape = null;
    this._noRouteSince = null;
    this.navMessage = '';
    this._explorePending = false;
    this._navSearch = null;
    this._navRetryBig = false;
    this.followSpeed = null;
    this.goal = null;
    this.navTarget = null;
    this.navPlan = null;
    this.navigationResult = null;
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
    this._exploreSkip.clear();
    this.autoExplore = true;
    this._explorePending = false;
    this._exploreStartedAt = this._navTime || 0;
    this._exploreHasTarget = false;
    this._exploreWaitUntil = 0;
    this._waypointCollisions = 0;
    this._pickNextExploreWaypoint();
  }

  _excludeExploreTarget() {
    const target = this.activeFrontier || this.goal;
    if (!target) return;
    const now = this._navTime || 0;
    this._exploreFailures = this._exploreFailures.filter(p => now - p.t < 60);
    this._exploreFailures.push({ x: target.x, y: target.y, t: now });
    this._exploreFailures = this._exploreFailures.slice(-32);
  }

  _exploreTargetAvailable(target) {
    return !this._exploreFailures.some(p => (this._navTime || 0) - p.t < 60 &&
      Math.hypot(target.x - p.x, target.y - p.y) < 0.4);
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
      if (this._exploreTargetAvailable(targetKf.pose) && Math.hypot(targetKf.pose.x - this.pose.x, targetKf.pose.y - this.pose.y) > 0.45) {
        this._exploreStep++;
        this.activeFrontier = { x: targetKf.pose.x, y: targetKf.pose.y, isLoopTarget: true };
        this._exploreHasTarget = true;
        this.planPathTo(targetKf.pose.x, targetKf.pose.y);
        return;
      }
    }

    // With partial paths on: only frontiers the truck can get to, however far, measured along the way there
    const roam = this.driveConfig?.partialPaths !== false;
    const roamField = roam ? this._refreshNavField() : null;
    const reach = roam ? reachableFrom(roamField, this.pose, this._navRequiredClearance()) : null;
    const reachAt = (x, y) => {
      let best = Infinity;
      for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) {
        const k = roamField.cellOf(x + dx * GRID_RES_M, y + dy * GRID_RES_M);
        if (k >= 0 && reach[k] < best) best = reach[k];
      }
      return best;
    };
    const now = this._navTime || 0;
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
      if (!this._exploreTargetAvailable(cl)) continue;
      let dist = Math.hypot(cl.x - this.pose.x, cl.y - this.pose.y);
      if (dist < 0.35 || (!roam && dist > 2.8)) continue;
      if (roam) {
        if ((this._exploreSkip.get(this._skipKey(cl)) ?? -1) > now) continue;
        const along = reachAt(cl.x, cl.y);
        if (!(along < Infinity)) continue;
        dist = Math.max(dist, along);
      }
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
      this._exploreHasTarget = true;
      this.planPathTo(bestGoal.x, bestGoal.y);
      return;
    }

    // Nothing left to explore: patrol, going back to the mapped place driven through longest ago
    if (roam) {
      let best = null;
      let bestT = Infinity;
      for (const kf of this.keyframes) {
        const p = kf.pose;
        if (Math.hypot(p.x - this.pose.x, p.y - this.pose.y) < 0.6) continue;
        const t = this._visited.get(this._visitKey(p)) ?? -1;
        if (t >= bestT || (this._exploreSkip.get(this._skipKey(p)) ?? -1) > now || !this._exploreTargetAvailable(p)) continue;
        const k = roamField.cellOf(p.x, p.y);
        if (k < 0 || !(reach[k] < Infinity) || roamField.at(p.x, p.y) < this._navRequiredClearance()) continue;
        best = p;
        bestT = t;
      }
      if (best) {
        this.activeFrontier = { x: best.x, y: best.y, isLoopTarget: true };
        this._exploreHasTarget = true;
        this.planPathTo(best.x, best.y, { reason: 'patrol' });
        this.navMessage ||= 'all explored: patrolling';
        return;
      }
      // Nowhere to go at all (boxed in, or a tiny room, or no map yet): look again every second,
      // give up after NO_ROUTE_GIVE_UP_S
      this.goal = null;
      this.navPlan = null;
      this.plannedPath = [];
      this.activeFrontier = null;
      this.autonomyActive = true;
      this._exploreTryT = now;
      if (this._exploreIdleSince === null) this._exploreIdleSince = now;
      this.navMessage = 'explore: nowhere to go yet';
      return;
    }

    // Revisit observed poses, never simulator-specific coordinates in an unknown room.
    const wp = this.keyframes.map(k => k.pose).find(p =>
      this._exploreTargetAvailable(p) && Math.hypot(p.x - this.pose.x, p.y - this.pose.y) > 0.45);
    if (wp) {
      this.activeFrontier = { x: wp.x, y: wp.y, isLoopTarget: true };
      this._exploreHasTarget = true;
      this.planPathTo(wp.x, wp.y);
      return;
    }
    // Explore may be requested before the first range frame has populated the map.
    if (!this._exploreHasTarget && (this._navTime || 0) - this._exploreStartedAt < 3) {
      this.goal = { x: this.pose.x, y: this.pose.y };
      this.autonomyActive = true;
      this._explorePending = true;
      this._exploreWaitUntil = (this._navTime || 0) + 0.5;
      this.maneuverState = 'EXPLORE_WAIT';
      return;
    }
    this.autoExplore = false;
    this.activeFrontier = null;
    this._navStop('exploration-exhausted');
  }

  _skipKey(p) { return `${Math.round(p.x / 0.4)},${Math.round(p.y / 0.4)}`; }

  _visitKey(p) { return `${Math.round(p.x / 0.5)},${Math.round(p.y / 0.5)}`; }

  /** Explore: leave the current target alone for a minute (couldn't be got to). */
  _skipFrontier() {
    if (this.activeFrontier) this._exploreSkip.set(this._skipKey(this.activeFrontier), (this._navTime || 0) + 60);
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
    const wasActive = this.autonomyActive;
    const terrainHit = this._checkTerrainTilt(dt, imuSample);
    if (wasActive && !this.autonomyActive && this.navigationResult === 'terrain-unsafe') return;
    if (this.collisionBannerTimer > 0) {
      this.collisionBannerTimer = Math.max(0, this.collisionBannerTimer - dt);
      if (this.collisionBannerTimer === 0) {
        this.collisionDetected = false;
      }
    }
    if (this.reverseCooldownTimer > 0) {
      this.reverseCooldownTimer = Math.max(0, this.reverseCooldownTimer - dt);
    }

    // Contact in the direction we're driving (sim reports contact; on hardware the stall detector covers it)
    const moveDir = this.lastCmdThrottle > 0.05 ? 1 : (this.lastCmdThrottle < -0.05 ? -1 : 0);
    const simHit = Boolean(groundTruth?.collision) && moveDir !== 0;

    // A crawler can spend a moment loading its suspension against a threshold.
    // Give it 3 s of commanded motion before treating no estimated movement as a stall.
    let stalled = false;
    if (
      this.autonomyActive &&
      (this.maneuverState === 'FORWARD' || this.maneuverState === 'REVERSE') &&
      this.reverseCooldownTimer <= 0 &&
      Math.abs(this.lastCmdThrottle) > 0.2
    ) {
      const movedDist = Math.hypot(this.pose.x - this._stallAnchor.x, this.pose.y - this._stallAnchor.y);
      const turnedAng = Math.abs(wrapAngle(this.pose.theta - this._stallAnchor.theta));
      if (movedDist > 0.03 || turnedAng > 0.15) {
        this._stallAnchor = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
        this._stallTimer = 0;
      } else {
        this._stallTimer += dt;
        if (this._stallTimer >= 3.0) {
          stalled = true;
          this._stallTimer = 0;
          this._stallAnchor = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
        }
      }
    } else {
      this._stallAnchor = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
      this._stallTimer = 0;
    }

    if ((simHit || stalled || terrainHit) && this.maneuverState !== 'COLLISION_REVERSE') {
      this.collisionDetected = true;
      this.collisionBannerTimer = 1.6;
      this.collisionCount++;
      const dir = moveDir || 1;

      // Mark the unseen obstacle along the leading edge of the footprint. The contact point is
      // unknown (most bumps are glancing, not head-on), so stamp an arc just outside the circle
      // across the leading half. A single stamp straight ahead missed side swipes, and the
      // replanned path clipped the same rock again and again. Repeat bumps at the same spot
      // widen and strengthen the arc.
      const now = this._navTime || 0;
      const prevBump = this._lastBump;
      const repeat = simHit && prevBump && now - prevBump.t < 30 && Math.hypot(prevBump.x - this.pose.x, prevBump.y - this.pose.y) < 0.15;
      const nRepeat = repeat ? prevBump.n + 1 : 0;
      const rStamp = this.vehicle.footprintRadius + 0.03;
      const heading = this.pose.theta + (dir < 0 ? Math.PI : 0);
      if (simHit) {
        this._lastBump = { x: this.pose.x, y: this.pose.y, t: now, n: nRepeat };
        const halfArc = Math.min(Math.PI / 2, 1.05 + 0.25 * nRepeat); // ±60°, wider on repeats
        for (let i = 0; i < 9; i++) {
          const a = heading - halfArc + (2 * halfArc * i) / 8;
          const centre = Math.abs(i - 4) <= 1;
          const x = this.pose.x + rStamp * Math.cos(a), y = this.pose.y + rStamp * Math.sin(a);
          this._addLogOdds(x, y, (centre ? 1.6 : 1.1) * (1 + 0.3 * nRepeat));
        }
      }
      const obsX = this.pose.x + rStamp * Math.cos(heading);
      const obsY = this.pose.y + rStamp * Math.sin(heading);
      this.lastCollisionPoint = { x: obsX, y: obsY, terrain: terrainHit, stalled: stalled && !simHit,
        mapped: simHit, t: typeof performance !== 'undefined' ? performance.now() : 0 };

      if (this.autonomyActive && this.goal) {
        if (simHit) {
          this._waypointCollisions++;
          if (!this.autoExplore && this._waypointCollisions >= 3) {
            this._navStop('recovery-failed');
            return;
          }
          if (this.autoExplore && this._waypointCollisions >= 3) {
            this._navStop('unreachable');
          }
        }
        // Back off ~12 cm straight away from the contact, then replan from there
        this.maneuverState = 'COLLISION_REVERSE';
        this.maneuverDir = -dir;
        this.maneuverTimer = 1.6;
        this.maneuverSteer = 0;
        this._recoverAnchor = { x: this.pose.x, y: this.pose.y, theta:this.pose.theta };
        this._recoverTravel = 0;
      }
    }
  }

  /** 8x8 returns lower than this above the ground don't block a route (m). */
  navMinObstacleM() { return clampLimit(this.driveConfig.navMinObstacleM, NAV_LIMITS.minObstacleM); }

  /** Body tilt (roll or pitch) at which autonomy stops (degrees). */
  stopTiltDeg() { return clampLimit(this.driveConfig.stopTiltDeg, NAV_LIMITS.stopTiltDeg); }

  /** Change the navigator stop limits live; the obstacle field is rebuilt at once. */
  setNavLimits({ minObstacleM, stopTiltDeg } = {}) {
    if (Number.isFinite(minObstacleM)) this.driveConfig.navMinObstacleM = clampLimit(minObstacleM, NAV_LIMITS.minObstacleM);
    if (Number.isFinite(stopTiltDeg)) this.driveConfig.stopTiltDeg = clampLimit(stopTiltDeg, NAV_LIMITS.stopTiltDeg);
    this._navRangeChanged = true;
    return this.navLimits();
  }

  navLimits() { return { minObstacleM: this.navMinObstacleM(), stopTiltDeg: this.stopTiltDeg() }; }

  /** Back to the built-in limits. */
  resetNavLimits() {
    delete this.driveConfig.navMinObstacleM; delete this.driveConfig.stopTiltDeg;
    this._navRangeChanged = true;
    return this.navLimits();
  }

  /** Stop only at a near-rollover (the tilt limit); ordinary suspension articulation is allowed. */
  _terrainUnsafe() {
    // Default 62° (roll) / 64° (pitch, measured on the truck's longer axis); the slider sets both
    const roll = this.stopTiltDeg() * Math.PI / 180;
    const pitch = this.driveConfig.stopTiltDeg == null ? 1.12 : roll;
    return this.driveConfig.terrainRecovery !== false && this.sensorConfig.nx1Imu &&
      (Math.abs(this.attitude.roll) > roll || Math.abs(this.attitude.pitch) > pitch);
  }

  _checkTerrainTilt(dt, imu) {
    const enabled = this.driveConfig.terrainRecovery !== false && this.sensorConfig.nx1Imu;
    const valid = [imu?.gyro?.x, imu?.gyro?.y, imu?.gyro?.z,
      imu?.accel?.x, imu?.accel?.y, imu?.accel?.z].every(Number.isFinite);
    if (!enabled || !valid || !this.autonomyActive || !this.goal) {
      this._terrainEvidenceS = 0;
      return false;
    }
    if (Number.isFinite(imu.t)) {
      if (imu.t <= this._terrainLastImuT) return false;
      if (imu.t - this._terrainLastImuT > .1) this._terrainEvidenceS = 0;
      this._terrainLastImuT = imu.t;
    }
    const {pitch, roll} = this.attitude;
    if (!Number.isFinite(pitch) || !Number.isFinite(roll)) return false;
    if (this._terrainUnsafe()) {
      this._navStop('terrain-unsafe');
      return false;
    }
    // Suspension articulation and climbing a small edge can produce large,
    // short-lived pitch/roll rates. Do not retreat or stamp the floor for those
    // events; only stop autonomy when the chassis is genuinely near its side.
    return false;
  }

  _navCmd(steering, throttle, state, extra = {}) {
    this.lastCmdSteering = steering;
    this.lastCmdThrottle = throttle;
    this.maneuverState = state;
    const distToGoal = this.goal ? Math.hypot(this.goal.x - this.pose.x, this.goal.y - this.pose.y) : 0;
    return { active: true, steering, throttle, distToGoal, maneuverState: state, ...extra };
  }

  /**
   * Zero-throttle command for the frame in which a new plan was just made. Must not overwrite
   * maneuverState: _setNavPlan already set it to the new plan's gear, and forcing 'SETTLE' here
   * made the next frame treat the fresh plan as "already stopping at the goal" (explore then
   * cycled through goals forever without moving, and final corrections never drove).
   */
  _navHold(steering = this._steerEst) {
    this.lastCmdSteering = steering;
    this.lastCmdThrottle = 0;
    const distToGoal = this.goal ? Math.hypot(this.goal.x - this.pose.x, this.goal.y - this.pose.y) : 0;
    return { active: this.autonomyActive, steering, throttle: 0, distToGoal, maneuverState: this.autonomyActive ? (this.navPlan ? this.maneuverState : 'BLOCKED') : this.maneuverState };
  }

  _navArrive() {
    if (this.autoExplore) {
      this._pickNextExploreWaypoint();
      return this._navHold(0);
    }
    this.autonomyActive = false;
    this.goalReached = true;
    this.navigationResult = this.navTarget && Math.hypot(this.navTarget.x - this.goal.x, this.navTarget.y - this.goal.y) > 0.02
      ? 'arrived-adjusted' : 'arrived';
    this.lookaheadPt = null;
    this.maneuverState = 'FORWARD';
    this.lastCmdThrottle = 0;
    this.lastCmdSteering = 0;
    return { active: false, steering: 0, throttle: 0, goalReached: true, maneuverState: 'ARRIVED' };
  }

  _navStop(result) {
    if (['recovery-interrupted', 'recovery-failed', 'localization-lost', 'terrain-unsafe', 'lidar-unavailable', 'depth-unavailable', 'trailer-jackknife', 'trailer-unseen'].includes(result)) this.autoExplore = false;
    this._navSearch = null;
    this._navRetryBig = false;
    this.autonomyActive = false;
    this.goalReached = false;
    this.navigationResult = result;
    this.navPlan = null;
    this.plannedPath = [];
    this.lookaheadPt = null;
    this.lastCmdThrottle = 0;
    this.lastCmdSteering = 0;
    // Defer target selection to the next control tick: synchronous rejection in
    // planPathTo must not recurse through a list of blocked exploration goals.
    if (this.autoExplore && ['unreachable', 'rejected', 'stopped-short', 'planning-limit'].includes(result)) {
      this._excludeExploreTarget();
      this._explorePending = true;
      this.autonomyActive = true;
      this.maneuverState = 'EXPLORE_RETRY';
      return this._navHold(0);
    }
    this._explorePending = false;
    this.maneuverState = result === 'trailer-jackknife' ? 'TRAILER_JACKKNIFE' : result === 'trailer-unseen' ? 'TRAILER_UNSEEN' : ['lidar-unavailable', 'depth-unavailable'].includes(result) ? 'RANGE_UNAVAILABLE' : result === 'terrain-unsafe' ? 'TERRAIN_UNSAFE' : result === 'localization-lost' ? 'LOCALIZATION_LOST' : result === 'recovery-failed' ? 'RECOVERY_FAILED' : result === 'recovery-interrupted' ? 'RECOVERY_INTERRUPTED' : result === 'exploration-exhausted' ? 'EXPLORE_EXHAUSTED' : result === 'stopped-short' ? 'STOPPED_SHORT' : result === 'unreachable' ? 'UNREACHABLE' : result === 'planning-limit' ? 'PLANNING_LIMIT' : 'REJECTED';
    return { active: false, steering: 0, throttle: 0, goalReached: false, maneuverState: this.maneuverState };
  }

  /**
   * Tracks the Hybrid A* path within the truck's physical limits:
   *  - pure pursuit on a latency-compensated pose (servo lag + link delay), forward and reverse
   *  - stops at cusps and pre-steers while stationary before changing direction
   *  - speed profile limited by curvature (lateral accel), steering slew, clearance and a
   *    stopping-distance brake that accounts for the ESC/motor lag, commanded through the
   *    inverse firmware throttle curve with speed feedback
   *  - replans only when the path becomes blocked or the truck drifts off it
   */
  computeAutonomyCommand(dt) {
    this._navTime = (this._navTime || 0) + dt;
    const veh = this.vehicle;
    const crawl = this.driveConfig?.crawl !== false;
    // Servo state estimate (first-order lag on the last command)
    this._steerEst += (this.lastCmdSteering - this._steerEst) * (1 - Math.exp(-dt / veh.steerTauS));

    if (this.autonomyActive && this.autoExplore && !this.goal) {
      if (this._navTime - (this._exploreIdleSince ?? this._navTime) > NO_ROUTE_GIVE_UP_S) {
        this.clearGoal();
        this.navMessage = 'explored all it can get to';
      } else {
        if (this._navTime - this._exploreTryT > 1) this._pickNextExploreWaypoint();
        return this._navHold();
      }
    } else this._exploreIdleSince = null;
    if (!this.autonomyActive || !this.goal) {
      this.lastCmdThrottle = 0;
      this.lastCmdSteering = 0;
      return { active: false, steering: 0, throttle: 0, maneuverState: 'IDLE' };
    }
    // Recovery and pending searches also depend on the map-frame pose. Stop the goal
    // before either can issue motion after tracking loss; reacquisition needs a new goal.
    // (Unless it may drive on while lost: blindDrive + liveAvoid, on the live scan, up to LOST_MAX_M)
    if (this.mapLost && (this.driveConfig?.blindDrive === false || this.driveConfig?.liveAvoid === false)) return this._navStop('localization-lost');
    if (this._terrainUnsafe()) return this._navStop('terrain-unsafe');
    const v = this.pose.v || 0;
    const speed = Math.abs(v);
    this._visited.set(this._visitKey(this.pose), this._navTime);

    if (this._explorePending) {
      if (speed > 0.015 || this._navTime < this._exploreWaitUntil) return this._navHold(0);
      this._explorePending = false;
      this._pickNextExploreWaypoint();
      return this._navHold(0);
    }

    // 1. Bump recovery: back straight off the contact, then replan from the new pose
    if (this.maneuverState === 'COLLISION_REVERSE') {
      this.maneuverTimer -= dt;
      this._recoverTravel=(this._recoverTravel||0)+Math.max(0,v*this.maneuverDir)*dt;
      const a=this._recoverAnchor,heading=a?.theta??this.pose.theta;
      const backed=a?this.maneuverDir*((this.pose.x-a.x)*Math.cos(heading)+(this.pose.y-a.y)*Math.sin(heading)):0;
      // A scan correction or sideways shove is not proof that the truck backed off.
      if(a&&Math.hypot(this.pose.x-a.x,this.pose.y-a.y)>.12&&(backed<=.12||this._recoverTravel<=.08))
        return this._navStop('recovery-interrupted');
      // Live: never back into something either
      const back = this.driveConfig?.liveAvoid !== false ? toBody(this._livePoints(), this.pose) : [];
      const backBlocked = back.length > 0 && freeDistance(back, 0, this.maneuverDir, 0.1, LIVE.bodyMargin) < 0.02;
      if (this.maneuverTimer <= 0 || (backed > 0.12 && this._recoverTravel > 0.08) || backBlocked) {
        this.reverseCooldownTimer = 1.0;
        this._stallTimer = 0;
        this.planPathTo(this.goal.x, this.goal.y, { reason: 'collision' });
      } else {
        // With a trailer, backing off steers it straight (or stops if it can't)
        if (this.maneuverDir < 0 && this.trailer && (this.trailer.jackknife || !this.trailer.fresh))
          return this._navStop(this.trailer.jackknife ? 'trailer-jackknife' : 'trailer-unseen');
        const backSteer = this.maneuverDir < 0 && this.trailer ? this._reverseSteering(0) : 0;
        return this._navCmd(backSteer, this.maneuverDir * throttleForSpeed(0.07, crawl, veh, this.maneuverDir), 'COLLISION_REVERSE', { collisionDetected: true });
      }
    }

    if (this._navSearch) {
      this._advanceNavSearch();
      return this._navHold(0);
    }
    // Too tight here to plan from (the start is inside the planner's margin): ease out first
    if (this._escape) {
      const e = this._escape;
      e.t -= dt;
      const moved = Math.hypot(this.pose.x - e.x, this.pose.y - e.y);
      const pts = this._closePoints();
      const free = freeDistance(pts, curvatureForSteering(e.steer, veh), e.dir, 0.12, LIVE.bodyMargin);
      if (e.t > 0 && moved < e.dist && free > 0.015) {
        // Wheels turned first, then at walking-out pace
        const ready = Math.abs(this._steerEst - e.steer) < 0.15;
        return this._navCmd(e.steer, ready ? e.dir * throttleForSpeed(0.08, crawl, veh, e.dir) : 0, 'ESCAPE');
      }
      this._escape = null;
      this.planPathTo(this.goal.x, this.goal.y, { reason: 'escaped' });
      return this._navHold();
    }
    if (!this.navPlan && this._noRouteSince !== null && this._navTime - this._escapeT > 0.8
      && this._navField.at(this.pose.x, this.pose.y) < this._navRequiredClearance() + 0.02) {
      this._escapeT = this._navTime;
      const e = escapeArc({ pose: this.pose, body: this._closePoints(), clearance: (x, y) => this._navField.at(x, y),
        curvature: (s) => curvatureForSteering(s, veh), pivot: SPEC.wheelbaseM / 2,
        dirs: this.trailer ? [1] : [1, -1] }); // a trailer would fold up on a short reverse arc
      if (e) {
        this.navStats.escapes = (this.navStats.escapes || 0) + 1;
        this._escape = { ...e, x: this.pose.x, y: this.pose.y, t: 4 };
        this.navMessage = 'tight spot: easing out';
        return this._navCmd(e.steer, 0, 'ESCAPE');
      }
    }

    // No route at all: look again every second; Explore goes elsewhere, a goal is given up after 15 s
    if (!this.navPlan && this._noRouteSince !== null) {
      if (this.autoExplore) {
        if (this._navTime - this._navLastPlanT < 0.5) return this._navCmd(this._steerEst, 0, 'BLOCKED');
        this._skipFrontier();
        this._pickNextExploreWaypoint();
        return this._navHold();
      }
      if (this._navTime - this._noRouteSince > NO_ROUTE_GIVE_UP_S) {
        const stopped = this._navStop('unreachable');
        this.navMessage = 'no route to that goal: stopped as near as it gets';
        return stopped;
      }
      if (this._navTime - this._navLastPlanT < 1) return this._navCmd(this._steerEst, 0, 'BLOCKED');
    }
    if (this._navRetryBig && !this.navPlan) {
      this.planPathTo(this.goal.x, this.goal.y, { reason: 'retry (search limit)', budgetMs: this._navRetryBig });
    }
    if (!this.navPlan && !this._navSearch && this.autonomyActive && this._navTime - this._navLastPlanT >= 0.5)
      this.planPathTo(this.goal.x, this.goal.y, { reason: 'no plan' });
    if (!this.navPlan) return this._navHold(0);

    // Lost / found again: plan on the live scan / on the map from now on
    const blindOn = this.driveConfig?.blindDrive !== false;
    const lost = blindOn && Boolean(this.mapLost) && this._scanAgeS < BLIND_AFTER_S && this.driveConfig?.liveAvoid !== false;
    if (lost !== this._navLost) {
      this._navLost = lost;
      this.navMessage = lost ? 'lost its place: driving on what it sees' : '';
      this.planPathTo(this.goal.x, this.goal.y, { reason: lost ? 'lost' : 'found' });
      if (!this.navPlan) return this._navCmd(this._steerEst, 0, 'BLOCKED');
    }
    // No lidar lately: a distance budget (less in a tight spot), slowing as it runs out
    let vBlind = lost ? LOST_SPEED : Infinity;
    this._lostDist = lost ? (this._lostDist || 0) + speed * dt : 0;
    if (lost && this._lostSince !== null && this._clockS - this._lostSince > LOST_GIVE_UP_S) {
      const stopped = this._navStop('localization-lost');
      this.navMessage = 'lost its place: stopped';
      return stopped;
    }
    if (this._lostDist > LOST_MAX_M) {
      this.navMessage = 'lost its place: waiting';
      return this._navCmd(this._steerEst, 0, 'BLIND');
    }
    if (blindOn && this._scanAgeS > BLIND_AFTER_S && this._scanAgeS < Infinity) {
      const room = Math.max(0, this._navField.at(this.pose.x, this.pose.y) - this._navRequiredClearance());
      const budget = clamp(0.2 + 2 * room, 0.2, BLIND_MAX_M);
      const left = 1 - this._blindDist / budget;
      this.navMessage = 'no lidar: driving on memory';
      if (left <= 0) { this.navMessage = 'no lidar: waiting for it'; return this._navCmd(this._steerEst, 0, 'BLIND'); }
      vBlind = Math.max(0.05, 0.2 * left);
    } else if (this.navMessage.startsWith('no lidar')) this.navMessage = '';

    // 2. Periodic validity check against the growing map. One scan's stray point used to abandon
    // the plan at once, and the new one often began by backing up, the point gone by then. Now the
    // first block opens a short window: the truck drives on as planned, checks every tick, and
    // re-plans at its end only if the block came back (a one-off is dropped). A fixed window, and
    // no stopping in it: a block flickering at the clearance limit in a doorway made a stop-start
    // every few ticks, which rocked the truck back and forth; slowing stalled precise final moves.
    // Close calls are still the proximity reflexes' and live avoidance's job.
    this._navCheckT += dt;
    const pend = this._navBlockPend;
    if (pend || this._navRangeChanged || (this._navCheckT >= 0.3 && this._navTime - this._navLastPlanT > 0.4)) {
      this._navRangeChanged = false;
      this._navCheckT = 0;
      const clear = this._navPathStillClear();
      if (!pend && !clear) this._navBlockPend = { since: this._navTime, n: 1 };
      else if (pend) {
        if (!clear) pend.n++;
        if (this._navTime - pend.since >= BLOCK_CONFIRM_S) {
          this._navBlockPend = null;
          if (pend.n >= 2) {
            this.planPathTo(this.goal.x, this.goal.y, { reason: 'blocked' });
            if (!this.navPlan) return this._navHold(0);
          }
        }
      }
    }

    // 2b. Live: a scan that shows something new on the path replans at once, on the move
    const liveOn = this.driveConfig?.liveAvoid !== false;
    const livePts = liveOn ? this._livePoints() : [];
    if (livePts.length && this._live.fresh && this._navTime - this._navLastPlanT > LIVE.replanS) {
      this._live.fresh = false;
      const sg = this.navPlan.segments[this.navSeg];
      // Two scans in a row showing it, not one
      if (pathBlocked(sg.pts, sg.s, this.navIdx, surprises(livePts, this._navField), this._navRequiredClearance() - 0.012)) {
        if ((this._liveBlockN = (this._liveBlockN || 0) + 1) >= LIVE_CONFIRM_SCANS) {
          this._liveBlockN = 0;
          this.planPathTo(this.goal.x, this.goal.y, { reason: 'live' });
          if (!this.navPlan) return this._navCmd(this._steerEst, 0, 'BLOCKED');
        }
      } else this._liveBlockN = 0;
    }

    // Driving a partial route: look for the rest of it as the map grows
    if (this.navPlan.partial && this._navTime - this._navLastPlanT > 1.2 && this.maneuverState !== 'CUSP' && this.maneuverState !== 'SETTLE') {
      this.planPathTo(this.goal.x, this.goal.y, { reason: 'extend' });
      if (!this.navPlan) return this._navCmd(this._steerEst, 0, 'BLOCKED');
    }

    let seg = this.navPlan.segments[this.navSeg];
    const dir = seg.dir;
    if (this.maneuverState === 'PRESTEER') {
      const k0 = seg.pts[Math.min(2, seg.pts.length - 1)].k;
      const preSteer = dir < 0 ? this._reverseSteering(k0) : steeringForCurvature(k0, veh);
      this._navTimer += dt;
      if (speed < 0.02 && this._navTimer > 3 * veh.steerTauS && Math.abs(this._steerEst - preSteer) < 0.1) {
        this.maneuverState = dir > 0 ? 'FORWARD' : 'REVERSE';
        this._navTimer = 0;
      } else return this._navCmd(preSteer, 0, 'PRESTEER');
    }

    // 3. Latency-compensated pose: where the truck will be when this command takes effect
    const tau = veh.steerTauS + veh.latencyS;
    const kNow = curvatureForSteering(this._steerEst, veh);
    const offset=veh.referenceOffsetM;
    const [px,py,pth]=advanceMidpoint(this.pose.x,this.pose.y,this.pose.theta,v*tau,v*kNow*tau,offset);
    const rearX=px-offset*Math.cos(pth),rearY=py-offset*Math.sin(pth);

    // 4. Progress along the current segment (monotonic search window)
    const pts = seg.pts;
    let bestI = this.navIdx;
    let bestD = Infinity;
    for (let i = this.navIdx; i < pts.length; i++) {
      if (seg.s[i] - seg.s[this.navIdx] > 0.45) break;
      const d = Math.hypot(pts[i].x - px, pts[i].y - py);
      if (d < bestD) { bestD = d; bestI = i; }
    }
    this.navIdx = bestI;
    const cp = pts[bestI];
    const tangent=cp.th+Math.atan(offset*cp.k);
    const tanX = Math.cos(tangent) * dir;
    const tanY = Math.sin(tangent) * dir;
    const beyond = (px - cp.x) * tanX + (py - cp.y) * tanY; // + if we're past the closest point
    const remaining = seg.length - seg.s[bestI] - beyond;
    const isLast = this.navSeg === this.navPlan.segments.length - 1;

    // Off-path: replan (rate-limited)
    if (bestD > 0.16 && this._navTime - this._navLastPlanT > 0.6) {
      this.planPathTo(this.goal.x, this.goal.y, { reason: 'off path' });
      return this._navHold();
    }

    // 5. End of segment: stop, then either change direction (cusp) or finish
    // A 3 cm early gear change can skip most of an 8 cm parking primitive and
    // lose its planned heading. Finish the turn before steering for the next gear.
    const endTol = isLast ? 0.012 : 0.006;
    if (remaining <= endTol || this.maneuverState === 'CUSP' || this.maneuverState === 'SETTLE') {
      if (!isLast) {
        const next = this.navPlan.segments[this.navSeg + 1];
        const k0 = next.pts[Math.min(2, next.pts.length - 1)].k;
        const preSteer = next.dir < 0 ? this._reverseSteering(k0) : steeringForCurvature(k0, veh);
        if (this.maneuverState !== 'CUSP') this._navTimer = 0;
        this._navTimer += dt;
        // Stopped and wheels turned (≈3 servo time constants) → engage the other gear
        if (speed < 0.02 && this._navTimer > 3 * veh.steerTauS && Math.abs(this._steerEst - preSteer) < 0.1) {
          this.navSeg++;
          this.navIdx = 0;
          this._spdI = 0;
          seg = this.navPlan.segments[this.navSeg];
          return this._navCmd(preSteer, 0, seg.dir > 0 ? 'FORWARD' : 'REVERSE');
        }
        return this._navCmd(preSteer, 0, 'CUSP');
      }
      // Final stop
      if (this.maneuverState !== 'SETTLE') this._navTimer = 0;
      this._navTimer += dt;
      // Not here before it knows where here is
      if (this._navLost && this._navTimer < 4) return this._navCmd(this._steerEst, 0, 'SETTLE');
      if (speed < 0.015 && this._navTimer > 0.25) {
        // End of a partial route: the next piece, or (Explore) somewhere else
        if (this.navPlan.partial) {
          if (this.autoExplore && ++this._partials > 3) {
            this._skipFrontier();
            this._pickNextExploreWaypoint();
          } else if (!this.autoExplore && ++this._partials > 40) {
            this.clearGoal();
            this.navMessage = 'no route to that goal: stopped as near as it got';
            return { active: false, steering: 0, throttle: 0, maneuverState: 'BLOCKED' };
          } else {
            this.navPlan = null;
            this.planPathTo(this.goal.x, this.goal.y, { reason: 'partial end' });
          }
          return this._navHold();
        }
        const err = Math.hypot(this.goal.x - this.pose.x, this.goal.y - this.pose.y);
        // With the trailer hitched a few cm is out of reach: each correction is a reverse and a
        // forward, which leaves the trailer angled and as often worse off (10 cm, 2 tries)
        const arriveTol = this.trailer ? TRAILER_ARRIVE_M : 0.05, maxTries = this.trailer ? 2 : 4;
        const tgt = this.navTarget || this.goal;
        const errTarget = Math.hypot(tgt.x - this.pose.x, tgt.y - this.pose.y);
        // Fresh scans can clear an initially obstructed click while we approach its
        // adjusted destination. Reconsider it while stopped, using the same footprint
        // margin and bounded correction budget. Never drive straight through the gap.
        if (err > arriveTol && this._navArriveTries < maxTries && Math.hypot(tgt.x - this.goal.x, tgt.y - this.goal.y) > 0.03) {
          const field = this._refreshNavField();
          const closer = nearestFeasible(field, this.goal, this._navRequiredClearance() + 0.005, 0.6);
          if (closer && Math.hypot(closer.x - this.goal.x, closer.y - this.goal.y) + 0.03 < Math.hypot(tgt.x - this.goal.x, tgt.y - this.goal.y)) {
            this._navArriveTries++;
            this.planPathTo(this.goal.x, this.goal.y, { reason: 'goal clearance improved' });
            return this._navHold();
          }
        }
        if (Math.min(err, errTarget) <= arriveTol) return this._navArrive();
        // A parking correction may improve heading while temporarily increasing position
        // error. Detect actual lack of motion, rather than forbidding that necessary turn.
        const previousStop = this._navLastStopPose;
        const noMotion = previousStop && Math.hypot(this.pose.x - previousStop.x, this.pose.y - previousStop.y) < 0.01 &&
          Math.abs(wrapAngle(this.pose.theta - previousStop.theta)) < 0.035;
        this._navNoMotionTries = noMotion ? this._navNoMotionTries + 1 : 0;
        this._navLastStopPose = {x:this.pose.x,y:this.pose.y,theta:this.pose.theta};
        if (this._navArriveTries >= maxTries || this._navNoMotionTries >= 2) {
          return this._navStop('stopped-short');
        }
        // Stopped short / overshot by more than 5 cm: plan a short correction
        this._navArriveTries++;
        this.planPathTo(this.goal.x, this.goal.y, { reason: 'final correction' });
        return this._navHold();
      }
      return this._navCmd(this._steerEst, 0, 'SETTLE');
    }

    // 6. Pure pursuit (works for both gears: arc tangent to the body x-axis through the target)
    const Ld = this._navArriveTries > 0 ? clamp(0.06 + 0.3 * speed, 0.06, 0.12) : clamp(0.10 + 0.6 * speed, 0.10, 0.26);
    let tx = null;
    let ty = null;
    let targetHeading=null;
    for (let i = bestI; i < pts.length; i++) {
      if (Math.hypot(pts[i].x - px, pts[i].y - py) >= Ld) { tx = pts[i].x; ty = pts[i].y; targetHeading=pts[i].th; break; }
    }
    if (tx === null) {
      // Beyond the segment end: aim along the end tangent so we arrive straight
      const end = pts[pts.length - 1];
      targetHeading=end.th;
      if (seg.length < 0.25 || this._navArriveTries > 0) {
        // Extending a 4 cm arc by another 5 cm flattens its steering and misses
        // the parking pose. Follow its actual endpoint before changing gear.
        tx = end.x;
        ty = end.y;
      } else {
        const ex = Math.cos(end.th) * dir;
        const ey = Math.sin(end.th) * dir;
        const ext = Math.max(0.05, Ld - Math.hypot(end.x - px, end.y - py));
        tx = end.x + ex * ext;
        ty = end.y + ey * ext;
      }
    }
    this.lookaheadPt = { x: tx, y: ty };
    const dx = tx-offset*Math.cos(targetHeading)-rearX;
    const dy = ty-offset*Math.sin(targetHeading)-rearY;
    const xb = Math.cos(pth) * dx + Math.sin(pth) * dy;
    const yb = -Math.sin(pth) * dx + Math.cos(pth) * dy;
    let kappa = (2 * yb) / Math.max(1e-4, xb * xb + yb * yb);
    if (seg.length < 0.25 || this._navArriveTries > 0) {
      // A few-centimetre parking arc changes heading more than image/pose position.
      // Track that heading explicitly; endpoint-only pursuit can cut it almost straight.
      const referenceK = pts[Math.min(bestI + 1, pts.length - 1)].k;
      const referenceTh = cp.th + referenceK * dir * clamp(beyond/Math.hypot(1,offset*referenceK), -0.02, 0.02);
      const headingError = wrapAngle(referenceTh - pth);
      const referenceX=cp.x-offset*Math.cos(cp.th),referenceY=cp.y-offset*Math.sin(cp.th);
      const lateralError = -(referenceX - rearX) * Math.sin(referenceTh) + (referenceY - rearY) * Math.cos(referenceTh);
      kappa = referenceK + dir * 10 * headingError + 25 * lateralError;
    }
    const articulating=dir>0&&this.driveConfig.crawlerAssist!==false&&this.sensorConfig.frontTof8x8&&
      Math.abs(this.attitude.roll)>.07&&
      this._crawlerSupport.expectedContact(this.pose,this._clockS);
    if(articulating) {
      // As with holding forward manually, let the tyres finish climbing before
      // chasing lateral path corrections. Only straighten into verified clearance.
      const field=this._refreshNavField(),need=this._navRequiredClearance();
      let clear=true;
      for(let d=.025;d<=.15;d+=.025)if(field.at(px+d*Math.cos(pth),py+d*Math.sin(pth))<need){clear=false;break;}
      if(clear)kappa=0;
    }
    // Reversing with the trailer: it leads, so the trailer controller turns the path's curvature
    // into the angle to hold it at. Never into a jackknife, and not blind.
    if (dir < 0 && this.trailer) {
      if (this.trailer.jackknife) {
        // Folded past what reversing can follow (often just a tight forward turn before a cusp):
        // plan again, which is forward-only while it's folded and straightens it; a few tries
        if ((this._jackReplans = (this._jackReplans || 0) + 1) <= 3) {
          this.navMessage = 'trailer angled too far to back up: going forward first';
          this.planPathTo(this.goal.x, this.goal.y, { reason: 'trailer angled' });
          return this._navHold();
        }
        return this._navStop('trailer-jackknife');
      }
      if (!this.trailer.fresh) {
        this._trailerWaitS = (this._trailerWaitS || 0) + dt;
        if (this._trailerWaitS > 1) return this._navStop('trailer-unseen');
        return this._navHold();
      }
    }
    this._trailerWaitS = 0;
    let steering = dir < 0 && this.trailer ? this._reverseSteering(kappa) : steeringForCurvature(kappa, veh);

    // 6b. Live: steer around what the plan doesn't know yet; speed by the room left on that arc
    let vLive = Infinity;
    const tauDown = (veh.motion ? veh.motion.taus().down : 0.18) + veh.latencyS;
    const bodyPts = livePts.length ? toBody(livePts, this.pose) : [];
    // Not while reversing with the trailer: it leads, so the body's free room says little, and a
    // swerve would override the trailer controller (the planner keeps the trailer's footprint clear)
    if (bodyPts.length && !(dir < 0 && this.trailer)) {
      const a = avoid({
        steer: steering, dir, curvature: (s) => curvatureForSteering(s, veh), body: bodyPts,
        bodySurprise: toBody(surprises(livePts, this._navField), this.pose), tau: tauDown,
      });
      steering = a.steer;
      vLive = a.vMax;
      this.liveState = { free: a.free, swerved: a.swerved, limited: false };
    } else this.liveState = { free: null, swerved: false, limited: false };
    // No room at all this way: look for another route, then back off if there still is none
    if (vLive <= 0) {
      this._liveBlockedT += dt;
      if (this._liveBlockedT > LIVE.blockedBackS) {
        this._liveBlockedT = 0;
        this._liveReplanned = false;
        if (freeDistance(bodyPts, 0, -dir, 0.2, LIVE.bodyMargin) > 0.06) {
          this.maneuverDir = -dir;
          this.maneuverTimer = 1.6;
          this._recoverAnchor = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
          this._recoverTravel = 0;
          return this._navCmd(0, 0, 'COLLISION_REVERSE');
        }
      } else if (this._liveBlockedT > LIVE.blockedReplanS && !this._liveReplanned) {
        this._liveReplanned = true;
        this.planPathTo(this.goal.x, this.goal.y, { reason: 'live blocked' });
        return this._navHold();
      }
    } else { this._liveBlockedT = 0; this._liveReplanned = false; }

    // 7. Speed profile
    const vTop = maxSpeed(crawl, veh) * 0.9;
    // Forward cruise is capped at what can stop within the short sensing range for low obstacles:
    // rocks under the D500's ~10 cm scan plane only appear in the map ~20 cm out (ToF), and at
    // Full-mode speeds the truck reached them before it could react. Manual driving is unaffected.
    // Following a person (leg-follow.js sets followSpeed; cleared with the goal): it may go faster, at their pace,
    // along the ground they just walked; and it doesn't brake for the end of a path that keeps moving
    const fs = this.followSpeed && dir > 0 ? this.followSpeed : null;
    const cruise = fs
      ? Math.min(this.driveConfig?.maxFollowSpeed ?? 0.6, vTop)
      : Math.min(dir > 0 ? (this.driveConfig?.maxAutoSpeed ?? 0.23) : this.trailer ? TRAILER.reverseSpeed : 0.20, vTop * (dir > 0 ? 1 : 0.75));
    let kAhead = Math.abs(kappa);
    let plannedTurn = Math.abs(curvatureForSteering(steering, veh));
    for (let i = bestI; i < pts.length && seg.s[i] - seg.s[bestI] < 0.25; i++) {
      const curvature = Math.abs(pts[i].k);
      kAhead = Math.max(kAhead, curvature);
      plannedTurn = Math.max(plannedTurn, curvature);
    }
    const vCurv = Math.sqrt(0.5 / Math.max(kAhead, 1e-3));
    // Keep tight turns slow enough for camera tracking and the 5 Hz front-depth stream.
    const vYaw = (this.driveConfig?.maxAutoYawRate ?? .65) / Math.max(plannedTurn, 1e-3);
    const vSteer = cruise * (1 - 0.65 * Math.min(1, Math.abs(steering - this._steerEst)));
    const clear = this._navField.at(this.pose.x, this.pose.y);
    const vClear = cruise * clamp((clear - this._navRequiredClearance()) / 0.12, 0.45, 1);
    const coast = speed * (0.18 + veh.latencyS); // distance covered while the ESC/motor spins down
    const stopArcScale=Math.hypot(1,offset*curvatureForSteering(steering,veh));
    const brakeDist = Math.max(0, remaining/stopArcScale + (fs ? fs.lead : 0) - coast - (isLast ? 0.005 : 0.0));
    const vStop = Math.sqrt(2 * 0.30 * brakeDist);
    const vMin = 0.035;
    let vRef = Math.min(cruise, vCurv, vYaw, vSteer, vClear, vStop, fs ? fs.v : Infinity);
    if (brakeDist > 0.004) vRef = Math.max(vRef, Math.min(vMin, cruise, vYaw));
    else vRef = 0;
    if (vLive < vRef) { vRef = vLive; this.liveState.limited = true; }
    vRef = Math.min(vRef, vBlind);

    // Feed-forward through the inverse throttle curve + PI on the speed estimate
    const sameDir = v * dir >= -0.005;
    const err = vRef - (sameDir ? speed : -speed);
    this._spdI = clamp(this._spdI + err * dt, -0.08, 0.08);
    let thr = vRef > 0 ? throttleForSpeed(vRef, crawl, veh, dir) + 1.2 * err + 1.5 * this._spdI : 0;
    thr = clamp(thr, 0, 1);
    // Much faster than it can stop from here: neutral (drag brake) at once
    if (this.liveState.limited && sameDir && speed > vRef + 0.06) thr = 0;
    return this._navCmd(steering, dir * thr, dir > 0 ? 'FORWARD' : 'REVERSE', { kappa, vRef, remaining });
  }

  /* ======================================================================================== */
  /* Rendering                                                                                */
  /* ======================================================================================== */

  /**
   * Robust colour range for the height ramp: 1st..99th percentile of every occupied voxel
   * (including floor returns), smoothed over time. New sensors that see higher or lower
   * surfaces automatically widen the ramp.
   */
  _updateHeightRange() {
    const now = performance.now();
    if (now - this._heightRangeT < 500) return;
    this._heightRangeT = now;
    const bins = this._heightHist;
    bins.fill(0);
    let total = 0;
    const b = this.exploredBounds;
    const zMin = -0.30;
    const binW = 0.01;
    this.voxelMap.forEachOccupied(b.minX - 0.5, b.minY - 0.5, b.maxX + 0.5, b.maxY + 0.5, (x, y, z) => {
      const k = Math.max(0, Math.min(bins.length - 1, Math.floor((z - zMin) / binW)));
      bins[k]++;
      total++;
    });
    this.voxel3DCount = total;
    if (total < 20) return;
    const pick = (q) => {
      let acc = 0;
      const target = q * total;
      for (let k = 0; k < bins.length; k++) {
        acc += bins[k];
        if (acc >= target) return zMin + (k + 0.5) * binW;
      }
      return zMin + bins.length * binW;
    };
    let lo = Math.min(pick(0.01), this.pose.z);
    let hi = pick(0.99);
    if (hi - lo < 0.20) hi = lo + 0.20;
    const r = this.heightRange;
    const a = r.init ? 0.35 : 1;
    r.lo += (lo - r.lo) * a;
    r.hi += (hi - r.hi) * a;
    r.init = true;
  }

  /** Rasterises the 2D floor plan (free floor + height-coloured obstacles) into a cached image. */
  _refreshMapImage() {
    const vm = this.voxelMap;
    const key = `${vm.version}|${this.heightRange.lo.toFixed(3)}|${this.heightRange.hi.toFixed(3)}`;
    if (this._mapImageKey === key) return;
    this._mapImageKey = key;
    if (!this._mapImageCanvas) {
      this._mapImageCanvas = document.createElement('canvas');
      this._mapImageCanvas.width = GRID_DIM;
      this._mapImageCanvas.height = GRID_DIM;
      this._mapImageCtx = this._mapImageCanvas.getContext('2d');
      this._mapImageData = this._mapImageCtx.createImageData(GRID_DIM, GRID_DIM);
      this._mapImagePix = new Uint32Array(this._mapImageData.data.buffer);
    }
    const pix = this._mapImagePix;
    const lo = this.heightRange.lo;
    const hi = this.heightRange.hi;
    const lut = HEIGHT_LUT_RGB;
    const floorStrong = (0xff << 24) | (0x3a << 16) | (0x2e << 8) | 0x26; // #262e3a
    const floorWeak = (0xff << 24) | (0x2b << 16) | (0x23 << 8) | 0x1c;   // #1c232b
    for (let gy = 0; gy < GRID_DIM; gy++) {
      const row = (GRID_DIM - 1 - gy) * GRID_DIM;
      for (let gx = 0; gx < GRID_DIM; gx++) {
        const col = gy * GRID_DIM + gx;
        const l = this.logOdds[col];
        let px = 0;
        if (l > 0.65) {
          const k = heightIndex(this.maxHeightGrid[col] || 0.05, lo, hi) * 3;
          px = ((Math.round(255 * confidenceAlpha(l)) & 255) << 24) | (lut[k + 2] << 16) | (lut[k + 1] << 8) | lut[k];
        } else if (this.maxHeightGrid[col] > 0 && l <= 0) {
          // Overhang only (drivable underneath): translucent height colour over the floor
          const k = heightIndex(this.maxHeightGrid[col], lo, hi) * 3;
          px = (0x70 << 24) | (lut[k + 2] << 16) | (lut[k + 1] << 8) | lut[k];
        } else if (l < -0.35) {
          px = floorStrong;
        } else if (l < -0.05) {
          px = floorWeak;
        }
        pix[row + gx] = px;
      }
    }
    this._mapImageCtx.putImageData(this._mapImageData, 0, 0);
  }

  _drawHeightLegend(ctx, x, y, h) {
    const lo = this.heightRange.lo;
    const hi = this.heightRange.hi;
    const w = 10;
    ctx.save();
    ctx.fillStyle = 'rgba(8, 12, 22, 0.78)';
    ctx.fillRect(x - 6, y - 18, 62, h + 30);
    ctx.font = '600 10px "JetBrains Mono", ui-monospace, monospace';
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'left';
    ctx.fillText('Height', x, y - 6);
    const steps = 64;
    for (let i = 0; i < steps; i++) {
      const t = 1 - i / (steps - 1);
      ctx.fillStyle = HEIGHT_LUT_CSS[Math.round(t * (HEIGHT_LUT_CSS.length - 1))];
      ctx.fillRect(x, y + (i * h) / steps, w, h / steps + 1);
    }
    ctx.fillStyle = '#cbd5e1';
    const label = (z) => `${Math.round(z * 100)} cm`;
    ctx.textBaseline = 'middle';
    ctx.fillText(label(hi), x + w + 5, y + 2);
    ctx.fillText(label((lo + hi) / 2), x + w + 5, y + h / 2);
    ctx.fillText(label(lo), x + w + 5, y + h - 2);
    ctx.restore();
  }

  /**
   * Renders the map: 2D floor plan or 3D point cloud, depending on mapView.is3D.
   * layers: { trajectory, keyframes, scan, loops }
   */
  /**
   * deferTruck (3D): the truck isn't drawn here but kept for drawDeferredTruck, so the cockpit can
   * draw the camera picture and the splat around it in depth order (truck-occlusion.js).
   */
  renderTopDownMap(ctx, width, height, { layers = {}, deferTruck = false } = {}) {
    this._updateMapCamera(width, height);
    this._updateHeightRange();
    const L = { trajectory: true, keyframes: false, scan: true, loops: true, ...layers };
    this._deferredTruck = null;

    if (this.mapView.is3D) {
      this._render3DOrbitMap(ctx, width, height, { layers: L, deferTruck });
      return;
    }

    const size = Math.min(width, height);
    const spanM = this.mapView.spanM;
    const scale = size / spanM;
    const camCx = this.mapView.cx;
    const camCy = this.mapView.cy;
    const toPx = (wx, wy) => ({
      px: width * 0.5 + (wx - camCx) * scale,
      py: height * 0.5 - (wy - camCy) * scale,
    });

    ctx.save();
    ctx.fillStyle = '#0a0f1a';
    ctx.fillRect(0, 0, width, height);

    // World layer is drawn unrotated and the canvas is rotated about its centre (heading-up)
    ctx.save();
    const rot = this.mapView.rot2D || 0;
    if (rot !== 0) {
      ctx.translate(width * 0.5, height * 0.5);
      ctx.rotate(rot);
      ctx.translate(-width * 0.5, -height * 0.5);
    }

    // Metric grid (under the map); covers the rotated viewport's corners
    const gridR = (Math.hypot(width, height) / scale) * 0.55;
    const viewMinX = camCx - gridR;
    const viewMaxX = camCx + gridR;
    const viewMinY = camCy - gridR;
    const viewMaxY = camCy + gridR;
    const gridStep = spanM > 9.0 ? 1.0 : 0.5;
    ctx.lineWidth = 1;
    for (let mx = Math.floor(viewMinX / gridStep) * gridStep; mx <= viewMaxX; mx += gridStep) {
      const major = Math.abs(mx - Math.round(mx)) < 0.01;
      ctx.strokeStyle = major ? 'rgba(148, 163, 184, 0.10)' : 'rgba(148, 163, 184, 0.05)';
      const a = toPx(mx, viewMaxY);
      const b = toPx(mx, viewMinY);
      ctx.beginPath();
      ctx.moveTo(a.px, a.py);
      ctx.lineTo(b.px, b.py);
      ctx.stroke();
    }
    for (let my = Math.floor(viewMinY / gridStep) * gridStep; my <= viewMaxY; my += gridStep) {
      const major = Math.abs(my - Math.round(my)) < 0.01;
      ctx.strokeStyle = major ? 'rgba(148, 163, 184, 0.10)' : 'rgba(148, 163, 184, 0.05)';
      const a = toPx(viewMinX, my);
      const b = toPx(viewMaxX, my);
      ctx.beginPath();
      ctx.moveTo(a.px, a.py);
      ctx.lineTo(b.px, b.py);
      ctx.stroke();
    }

    // Floor plan image
    this._refreshMapImage();
    const tl = toPx(this.gridOriginX - MAP_HALF_M, this.gridOriginY + MAP_HALF_M);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(this._mapImageCanvas, tl.px, tl.py, GRID_DIM * GRID_RES_M * scale, GRID_DIM * GRID_RES_M * scale);
    ctx.imageSmoothingEnabled = true;

    // Trajectory
    if (L.trajectory && this.vioTrail.length > 1) {
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.85)';
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      this._recentTrail().forEach((pt, i) => {
        const p = toPx(pt.x, pt.y);
        if (i === 0) ctx.moveTo(p.px, p.py); else ctx.lineTo(p.px, p.py);
      });
      ctx.stroke();
    }

    if (L.keyframes) {
      ctx.fillStyle = '#c4b5fd';
      for (const kf of this.keyframes) {
        if (kf.pruned) continue;
        const p = toPx(kf.pose.x, kf.pose.y);
        ctx.fillRect(p.px - 1.5, p.py - 1.5, 3, 3);
      }
    }

    if (L.loops && this.loopClosures.length) {
      ctx.strokeStyle = 'rgba(236, 72, 153, 0.75)';
      ctx.lineWidth = 1.4;
      ctx.setLineDash([3, 3]);
      for (const lc of this.loopClosures) {
        if (!lc.a || !lc.b) continue;
        const p0 = toPx(lc.a.pose.x, lc.a.pose.y);
        const p1 = toPx(lc.b.pose.x, lc.b.pose.y);
        ctx.beginPath();
        ctx.moveTo(p0.px, p0.py);
        ctx.lineTo(p1.px, p1.py);
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    // Live scan returns
    if (L.scan && this.lastScanWorld.length) {
      const sw = this.lastScanWorld;
      for (let i = 0; i < sw.length; i += 5) {
        const cl = sw[i + 3];
        ctx.fillStyle = cl === CLS_FLOOR ? 'rgba(148, 163, 184, 0.55)' : 'rgba(255, 255, 255, 0.9)';
        const p = toPx(sw[i], sw[i + 1]);
        ctx.fillRect(p.px - 1.2, p.py - 1.2, 2.4, 2.4);
      }
    }

    // A* path & goal
    if (this.plannedPath && this.plannedPath.length > 1) {
      // Forward legs blue, reverse legs amber
      ctx.lineWidth = 2.2;
      ctx.setLineDash([6, 4]);
      let i = 0;
      const P = this.plannedPath;
      while (i < P.length - 1) {
        const dirHere = P[i + 1].dir ?? 1;
        ctx.strokeStyle = dirHere < 0 ? '#f59e0b' : '#38bdf8';
        ctx.beginPath();
        const p0 = toPx(P[i].x, P[i].y);
        ctx.moveTo(p0.px, p0.py);
        while (i < P.length - 1 && (P[i + 1].dir ?? 1) === dirHere) {
          i++;
          const p = toPx(P[i].x, P[i].y);
          ctx.lineTo(p.px, p.py);
        }
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }
    if (this.goal) {
      const gp = toPx(this.goal.x, this.goal.y);
      const adjusted = this.navTarget && Math.hypot(this.navTarget.x - this.goal.x, this.navTarget.y - this.goal.y) > 0.02;
      ctx.strokeStyle = this.navigationResult === 'stopped-short' ? '#f59e0b' : adjusted ? '#94a3b8' : this.goalReached ? '#22c55e' : '#38bdf8';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(gp.px, gp.py, 7, 0, Math.PI * 2);
      ctx.moveTo(gp.px - 11, gp.py); ctx.lineTo(gp.px + 11, gp.py);
      ctx.moveTo(gp.px, gp.py - 11); ctx.lineTo(gp.px, gp.py + 11);
      ctx.stroke();
      if (adjusted) {
        const tp = toPx(this.navTarget.x, this.navTarget.y);
        ctx.setLineDash([3, 3]);
        ctx.beginPath(); ctx.moveTo(gp.px, gp.py); ctx.lineTo(tp.px, tp.py); ctx.stroke();
        ctx.setLineDash([]);
        ctx.strokeStyle = this.goalReached ? '#22c55e' : '#f59e0b';
        ctx.beginPath(); ctx.arc(tp.px, tp.py, 7, 0, Math.PI * 2); ctx.stroke();
      }
    }

    if (this.lastCollisionPoint && this.collisionBannerTimer > 0) {
      const cp = toPx(this.lastCollisionPoint.x, this.lastCollisionPoint.y);
      ctx.strokeStyle = '#f43f5e';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cp.px, cp.py, 9, 0, Math.PI * 2);
      ctx.stroke();
    }

    // Lag prediction (cockpit): where the truck will be when the current input lands, and the
    // path it then takes. Set by driving-aids.js; display only.
    const gh = this.ghost;
    if (gh && gh.path && gh.path.length > 1) {
      ctx.strokeStyle = 'rgba(250, 204, 21, 0.85)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      gh.path.forEach(([x, y], i) => { const p = toPx(x, y); if (i) ctx.lineTo(p.px, p.py); else ctx.moveTo(p.px, p.py); });
      ctx.stroke();
      // The truck is drawn where the input will land; the dashed box is where it really is now
      this._drawTrailer2D(ctx, toPx, scale, this.pose, true);
      const gp = toPx(this.pose.x, this.pose.y);
      ctx.save();
      ctx.translate(gp.px, gp.py);
      ctx.rotate(-this.pose.theta);
      const gL = Math.max(10, 0.16 * scale);
      const gW = Math.max(6, 0.10 * scale);
      ctx.setLineDash([3, 3]);
      ctx.strokeStyle = 'rgba(250, 204, 21, 0.95)';
      ctx.lineWidth = 1.5;
      ctx.strokeRect(-gL * 0.5, -gW * 0.5, gL, gW);
      ctx.setLineDash([]);
      ctx.restore();
    }

    // Vehicle (with the lag prediction on: where it will be when the current input lands)
    const shown = this._shownPose();
    this._drawTrailer2D(ctx, toPx, scale, shown, false);
    const rp = toPx(shown.x, shown.y);
    ctx.save();
    ctx.translate(rp.px, rp.py);
    ctx.rotate(-shown.theta);
    const carL = Math.max(10, 0.16 * scale);
    const carW = Math.max(6, 0.10 * scale);
    const isReversing = this.lastCmdThrottle < -0.05 || this.maneuverState.includes('REVERSE');
    ctx.fillStyle = this.collisionDetected ? '#f43f5e' : (isReversing ? '#f59e0b' : '#0ea5e9');
    ctx.strokeStyle = '#f8fafc';
    ctx.lineWidth = 1.5;
    ctx.fillRect(-carL * 0.5, -carW * 0.5, carL, carW);
    ctx.strokeRect(-carL * 0.5, -carW * 0.5, carL, carW);
    ctx.fillStyle = '#f8fafc';
    ctx.beginPath();
    ctx.moveTo(carL * 0.5 + 4, 0);
    ctx.lineTo(carL * 0.22, -4);
    ctx.lineTo(carL * 0.22, 4);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
    ctx.restore(); // end rotated world layer

    if (width >= 380) this._drawHeightLegend(ctx, 16, 30, Math.min(120, height * 0.3));
    this._drawMapBadge(ctx, width, height, `${spanM.toFixed(1)} m view`);
    ctx.restore();
  }

  /** Where the truck is drawn: the lag prediction's pose when it's on (driving-aids.js), else the estimate. */
  _shownPose() {
    const gh = this.ghost;
    return gh && gh.path && gh.path.length > 1 ? { x: gh.x, y: gh.y, theta: gh.theta, z: this.pose.z || 0 } : { x: this.pose.x, y: this.pose.y, theta: this.pose.theta, z: this.pose.z || 0 };
  }

  /**
   * The hitched trailer behind a truck pose, as world points: outline of its load, the drawbar to
   * the hitch, and the pole. trailerView (set by the cockpit from brain_state): {phi, known, jackknife}.
   */
  _trailerOutline(pose) {
    const tv = this.trailerView;
    if (!tv) return null;
    const T = TRAILER, c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    const hx = pose.x + T.hitchX * c, hy = pose.y + T.hitchX * s;
    const tt = pose.theta - this._trailerPhiAt(pose, tv), tc = Math.cos(tt), ts = Math.sin(tt);
    const at = (back, left) => [hx - back * tc - left * ts, hy - back * ts + left * tc];
    const w = T.box.halfWidth;
    return {
      hitch: [hx, hy],
      heading: tt,     // the trailer's +x (toward the truck), map frame
      box: [at(T.box.from, -w), at(T.box.to, -w), at(T.box.to, w), at(T.box.from, w), at(T.box.from, -w)],
      pole: at(T.poleAt.back, T.poleAt.side),
      wheels: [-1, 1].map((sd) => ({ c: at(T.axleM, sd * (w + 0.006)), dir: [tc, ts] })),
      // Reversing: teal while assist holds the trailer, amber while the stick has the wheels
      colour: tv.jackknife ? '#f43f5e' : this.trailerReverse === 'assisted' ? '#2dd4bf' : this.trailerReverse === 'manual' ? '#f59e0b'
        : tv.known ? '#a78bfa' : '#64748b',
    };
  }

  /**
   * The trailer's angle with the truck at pose: as measured at the estimated pose, carried along
   * the move from there (one arc) for the predicted pose, the way the trailer follows (trailer.js).
   */
  _trailerPhiAt(pose, tv) {
    const phi = tv.phi || 0, P = this.pose;
    if (!tv.known || (pose.x === P.x && pose.y === P.y && pose.theta === P.theta)) return phi;
    const dx = pose.x - P.x, dy = pose.y - P.y;
    const dth = Math.atan2(Math.sin(pose.theta - P.theta), Math.cos(pose.theta - P.theta));
    const mid = P.theta + dth / 2;
    const travel = dx * Math.cos(mid) + dy * Math.sin(mid);   // signed: reversing is negative
    if (Math.abs(travel) < 1e-4) return phi;
    return propagatePhi(phi, dth / travel, travel);
  }

  _drawTrailer2D(ctx, toPx, scale, pose, ghostly) {
    const o = this._trailerOutline(pose);
    if (!o) return;
    ctx.save();
    ctx.strokeStyle = ghostly ? 'rgba(250, 204, 21, 0.95)' : o.colour;
    ctx.lineWidth = ghostly ? 1.2 : 1.8;
    if (ghostly) ctx.setLineDash([3, 3]);
    ctx.beginPath();
    o.box.forEach(([x, y], i) => { const p = toPx(x, y); if (i) ctx.lineTo(p.px, p.py); else ctx.moveTo(p.px, p.py); });
    const h = toPx(...o.hitch), m = o.box[0], m2 = o.box[3];
    const f = toPx((m[0] + m2[0]) / 2, (m[1] + m2[1]) / 2);
    ctx.moveTo(h.px, h.py); ctx.lineTo(f.px, f.py);
    ctx.stroke();
    if (!ghostly) {
      ctx.fillStyle = o.colour + '40';
      ctx.beginPath();
      o.box.forEach(([x, y], i) => { const p = toPx(x, y); if (i) ctx.lineTo(p.px, p.py); else ctx.moveTo(p.px, p.py); });
      ctx.fill();
      ctx.lineWidth = Math.max(2, 0.012 * scale);           // wheels, from above
      ctx.beginPath();
      for (const wh of o.wheels) {
        const a = toPx(wh.c[0] - TRAILER.wheelR * wh.dir[0], wh.c[1] - TRAILER.wheelR * wh.dir[1]);
        const b = toPx(wh.c[0] + TRAILER.wheelR * wh.dir[0], wh.c[1] + TRAILER.wheelR * wh.dir[1]);
        ctx.moveTo(a.px, a.py); ctx.lineTo(b.px, b.py);
      }
      ctx.stroke();
      const pp = toPx(...o.pole);
      ctx.fillStyle = o.colour;
      ctx.beginPath(); ctx.arc(pp.px, pp.py, Math.max(2, 0.006 * scale), 0, Math.PI * 2); ctx.fill();
    }
    ctx.restore();
  }

  _drawTrailer3D(line3, pose, ghostly) {
    const o = this._trailerOutline(pose);
    if (!o) return;
    const z = pose.z || 0, col = ghostly ? 'rgba(250, 204, 21, 0.95)' : o.colour, dash = ghostly ? [3, 3] : null;
    line3(o.box.map(([x, y]) => [x, y, z + 0.02]), col, ghostly ? 1.2 : 1.6, dash);
    const m = o.box[0], m2 = o.box[3];
    line3([[...o.hitch, z + 0.03], [(m[0] + m2[0]) / 2, (m[1] + m2[1]) / 2, z + 0.02]], col, ghostly ? 1.2 : 1.6, dash);
    if (ghostly) return;
    line3(o.box.map(([x, y]) => [x, y, z + 0.07]), col, 1.2);           // the battery pack's top
    for (const [x, y] of o.box.slice(0, 4)) line3([[x, y, z + 0.02], [x, y, z + 0.07]], col, 1.2);
    line3([[...o.pole, z + 0.02], [...o.pole, z + 0.14]], col, 2);      // the pole the lidar tracks
    const R = TRAILER.wheelR;
    for (const wh of o.wheels) {                                         // wheels: upright rings
      line3(Array.from({ length: 13 }, (_, i) => {
        const a = (i / 12) * Math.PI * 2;
        return [wh.c[0] + R * Math.sin(a) * wh.dir[0], wh.c[1] + R * Math.sin(a) * wh.dir[1], z + R + R * Math.cos(a)];
      }), '#94a3b8', 1.2);
    }
  }

  _drawMapBadge(ctx, width, height, text) {
    ctx.save();
    ctx.font = '600 10px "JetBrains Mono", ui-monospace, monospace';
    const w = ctx.measureText(text).width + 14;
    ctx.fillStyle = 'rgba(8, 12, 22, 0.78)';
    ctx.fillRect(width - w - 8, height - 24, w, 16);
    ctx.fillStyle = '#cbd5e1';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, width - 15, height - 16);
    ctx.restore();
  }

  _get3DCameraParams(width, height) {
    const yaw = this.mapView.orbitYaw;
    const pitch = this.mapView.orbitPitch;
    const spanM = this.mapView.spanM;
    const cam = {
      width,
      height,
      cx: this.mapView.cx,
      cy: this.mapView.cy,
      cz: 0,
      dist: Math.max(0.35, spanM * 1.15),
      focalPx: Math.min(width, height) * 1.05,
      cosY: Math.cos(yaw),
      sinY: Math.sin(yaw),
      cosP: Math.cos(pitch),
      sinP: Math.sin(pitch),
      spanM,
      // near walls above the truck drawn as ghosts (map-cutaway.js; Layers: Cut away near walls)
      cut: null,
      // the truck and trailer as boxes (truck-occlusion.js), from the last 3D frame
      truckBoxes: this._truckBoxes3D || null,
    };
    // the dollhouse cutaway (map-cutaway.js): the walls on the side you look in from, lowered
    const eye = [cam.cx + cam.sinY * cam.cosP * cam.dist, cam.cy - cam.cosY * cam.cosP * cam.dist, cam.cz + cam.sinP * cam.dist];
    cam.cut = this.cutawayView(this.mapView.cutaway !== false, eye, [cam.cx, cam.cy]);
    return cam;
  }

  /**
   * The dollhouse cut for a view (map-cutaway.js Diorama.cutFor): its walls from the map's own
   * columns (now and then, as the map grows) and whatever else was given (diorama.setSource: the
   * splat's). eye: the camera (map xyz), at: the middle of the view (map xy).
   */
  cutawayView(on, eye, at) {
    if (!this.diorama) this.diorama = new DioramaWorker();
    const now = performance.now();
    if (!(now - (this._wallsAt || -1e9) < 2000)) { this._wallsAt = now; this.diorama.setSource('map', voxelWalls(this.voxelMap, this.pose?.z || 0)); }
    return this.diorama.cutFor(on, eye, at, this.pose?.z || 0);
  }

  _project3D(wx, wy, wz, cam) {
    const dx = wx - cam.cx;
    const dy = wy - cam.cy;
    const dz = wz - cam.cz;
    const rx = dx * cam.cosY + dy * cam.sinY;
    const ry = -dx * cam.sinY + dy * cam.cosY;
    // Camera sits behind (-ry) and above the target looking down at `pitch`, so +ry recedes
    // up the screen and +rx goes right: same right-handed layout as the 2D map (x right, y up).
    const zCam = cam.dist + ry * cam.cosP - dz * cam.sinP;
    if (zCam <= 0.15) return null;
    const yCam = ry * cam.sinP + dz * cam.cosP;
    const s = cam.focalPx / zCam;
    return { px: cam.width * 0.5 + rx * s, py: cam.height * 0.5 - yCam * s, depth: zCam, scale: s };
  }

  _ensureSplatBuffers(w, h) {
    if (this._splat && this._splat.w === w && this._splat.h === h) return this._splat;
    const canvas = document.createElement('canvas');
    canvas.width = w;
    canvas.height = h;
    const cctx = canvas.getContext('2d');
    const img = cctx.createImageData(w, h);
    this._splat = { w, h, canvas, ctx: cctx, img, pix: new Uint32Array(img.data.buffer), zbuf: new Float32Array(w * h), gpix: new Uint32Array(w * h), gz: new Float32Array(w * h) };
    return this._splat;
  }

  /**
   * True 3D point-cloud view: every occupied voxel is splatted with a z-buffer and coloured by
   * its refined height on a continuous ramp; free floor is drawn as a dim ground layer.
   */
  _render3DOrbitMap(ctx, width, height, { layers = {}, deferTruck = false } = {}) {
    const cam = this._get3DCameraParams(width, height);
    const sp = this._ensureSplatBuffers(width, height);
    const { pix, zbuf, gpix, gz } = sp;
    pix.fill(0);
    zbuf.fill(1e9);
    const cut = cam.cut;
    let ghosts = 0;
    if (cut) gz.fill(Infinity);

    ctx.save();
    const bg = ctx.createLinearGradient(0, 0, 0, height);
    bg.addColorStop(0, '#05080f');
    bg.addColorStop(1, '#0c1322');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, width, height);

    // Ground grid
    const half = cam.spanM * 0.75;
    const g0x = Math.floor((cam.cx - half) * 2) / 2;
    const g1x = Math.ceil((cam.cx + half) * 2) / 2;
    const g0y = Math.floor((cam.cy - half) * 2) / 2;
    const g1y = Math.ceil((cam.cy + half) * 2) / 2;
    ctx.lineWidth = 1;
    const seg = (x0, y0, z0, x1, y1, z1) => {
      const a = this._project3D(x0, y0, z0, cam);
      const b = this._project3D(x1, y1, z1, cam);
      if (!a || !b) return;
      ctx.beginPath();
      ctx.moveTo(a.px, a.py);
      ctx.lineTo(b.px, b.py);
      ctx.stroke();
    };
    for (let x = g0x; x <= g1x + 1e-6; x += 0.5) {
      ctx.strokeStyle = Math.abs(x - Math.round(x)) < 0.01 ? 'rgba(148,163,184,0.12)' : 'rgba(148,163,184,0.05)';
      seg(x, g0y, 0, x, g1y, 0);
    }
    for (let y = g0y; y <= g1y + 1e-6; y += 0.5) {
      ctx.strokeStyle = Math.abs(y - Math.round(y)) < 0.01 ? 'rgba(148,163,184,0.12)' : 'rgba(148,163,184,0.05)';
      seg(g0x, y, 0, g1x, y, 0);
    }

    // Splat helper (inline projection for speed)
    const W = width;
    const Hh = height;
    const near = Math.max(0.2, cam.dist - cam.spanM * 0.9);
    const far = cam.dist + cam.spanM * 0.9;
    // rim: a 1 px outline in this colour, drawn just behind the point so a cluster of such points
    // is outlined only at its edges (neighbours at the same depth cover the inner rims)
    const splat = (wx, wy, wz, r, g, b, sizeM, minPx, rim = null) => {
      const dx = wx - cam.cx;
      const dy = wy - cam.cy;
      const dz = wz - cam.cz;
      const rx = dx * cam.cosY + dy * cam.sinY;
      const ry = -dx * cam.sinY + dy * cam.cosY;
      const zc = cam.dist + ry * cam.cosP - dz * cam.sinP;
      if (zc <= 0.15) return false;
      const yv = ry * cam.sinP + dz * cam.cosP;
      const ghost = cut !== null && isGhost(cut, wx, wy, wz, zc, rx / zc, yv / zc);
      const s = cam.focalPx / zc;
      const px = W * 0.5 + rx * s;
      const py = Hh * 0.5 - yv * s;
      let sz = sizeM * s;
      if (sz < minPx) sz = minPx;
      if (sz > 9) sz = 9;
      const x0 = Math.max(0, Math.round(px - sz * 0.5));
      const y0 = Math.max(0, Math.round(py - sz * 0.5));
      const x1 = Math.min(W, Math.round(px + sz * 0.5) + (sz < 1.5 ? 1 : 0));
      const y1 = Math.min(Hh, Math.round(py + sz * 0.5) + (sz < 1.5 ? 1 : 0));
      if (x1 <= x0 || y1 <= y0) return false;
      const fog = 1 - 0.5 * Math.min(1, Math.max(0, (zc - near) / (far - near)));
      const val = (0xff << 24) | ((b * fog) << 16) | ((g * fog) << 8) | (r * fog);
      if (ghost) {   // between the camera and the truck: kept aside, laid over faintly at the end
        ghosts++;
        for (let yy = y0; yy < y1; yy++) {
          let idx = yy * W + x0;
          for (let xx = x0; xx < x1; xx++, idx++) if (zc < gz[idx]) { gz[idx] = zc; gpix[idx] = val; }
        }
        return true;
      }
      for (let yy = y0; yy < y1; yy++) {
        let idx = yy * W + x0;
        for (let xx = x0; xx < x1; xx++, idx++) {
          if (zc < zbuf[idx]) {
            zbuf[idx] = zc;
            pix[idx] = val;
          }
        }
      }
      if (rim) {
        const zr = zc + 0.03;
        const rv = (0xff << 24) | ((rim[2] * fog) << 16) | ((rim[1] * fog) << 8) | (rim[0] * fog);
        const put = (xx, yy) => {
          if (xx < 0 || yy < 0 || xx >= W || yy >= Hh) return;
          const idx = yy * W + xx;
          if (zr < zbuf[idx]) { zbuf[idx] = zr; pix[idx] = rv; }
        };
        for (let xx = x0 - 1; xx <= x1; xx++) { put(xx, y0 - 1); put(xx, y1); }
        for (let yy = y0; yy < y1; yy++) { put(x0 - 1, yy); put(x1, yy); }
      }
      return true;
    };
    // Dark camera colours vanish against the dark backdrop: outline them
    const DARK_RIM = [148, 163, 184];
    const isDark = (r, g, b) => 0.299 * r + 0.587 * g + 0.114 * b < 70;

    // Free floor layer (dim), on the locally estimated ground height
    const vm = this.voxelMap;
    const viewR = cam.spanM * 1.25;
    const gA = this._worldToGrid(cam.cx - viewR, cam.cy - viewR);
    const gB = this._worldToGrid(cam.cx + viewR, cam.cy + viewR);
    const x0w = this.gridOriginX - MAP_HALF_M;
    const y0w = this.gridOriginY - MAP_HALF_M;
    for (let gy = gA.gy; gy <= gB.gy; gy++) {
      for (let gx = gA.gx; gx <= gB.gx; gx++) {
        const col = gy * GRID_DIM + gx;
        if (this.logOdds[col] >= -0.3) continue;
        splat(x0w + (gx + 0.5) * GRID_RES_M, y0w + (gy + 0.5) * GRID_RES_M, vm.groundAt(col) - 0.005, 38, 48, 62, GRID_RES_M * 1.12, 1);
      }
    }

    // The floor layer is a navigation hint. Its estimated height must not hide
    // measured returns that lie slightly below it. Keep its pixels as a backdrop,
    // then let measured points/voxels establish their own depth ordering.
    zbuf.fill(1e9); // Free-floor backdrop is not measured occluding geometry.

    // Camera colours annotate measured geometry. A painted sample must never suppress a whole
    // vertical obstacle column: colour evidence is indexed in XYZ, at the map's voxel resolution.
    const camColour = Boolean(layers.camColour && this.colorCloud);
    let colouredDrawn = 0;
    let colours = null;
    const colourKey = (x, y, z) => surfaceCell(vm, x, y, z);
    if (camColour) {
      const stamp = this.colorCloud.renderStamp, cache = this._paintColourCache;
      if (typeof stamp === 'string' && cache?.source === this.colorCloud && cache.stamp === stamp &&
          cache.map === vm && cache.originX === vm.originX && cache.originY === vm.originY) colours = cache.colours;
      else {
        colours = new Map();
        this.colorCloud.forEachColoured(-1e9,-1e9,1e9,1e9,(x,y,z,r,g,b,isFloor)=>{
          if(isFloor)return;
          const key=colourKey(x,y,z);
          if(key<0)return;
          const col=Math.floor(key/Z_DIM),layer=key%Z_DIM;
          const cx=vm.originX-vm.half+(col%vm.dim+.5)*vm.res;
          const cy=vm.originY-vm.half+(Math.floor(col/vm.dim)+.5)*vm.res;
          const cz=Z_MIN+(layer+.5)*Z_RES;
          const distance=(x-cx)**2+(y-cy)**2+(z-cz)**2;
          if(!colours.has(key)||distance<colours.get(key).distance)colours.set(key,{r,g,b,distance});
        });
        this._paintColourCache = {source:this.colorCloud,stamp,colours,map:vm,originX:vm.originX,originY:vm.originY};
      }
      // Sizes a little over the cell pitch so neighbours overlap (no stripes between rows)
      this.colorCloud.forEachColoured(cam.cx - viewR, cam.cy - viewR, cam.cx + viewR, cam.cy + viewR, (x, y, z, r, g, b, isFloor) => {
        if (isFloor) { if (splat(x, y, z - 0.002, r, g, b, 0.025 * 1.5, 2)) colouredDrawn++; }
        else {
          if (splat(x, y, z, r, g, b, 0.02 * 1.3, 2, isDark(r, g, b) ? DARK_RIM : null)) colouredDrawn++;
        }
      });
    } else this._paintColourCache = null;

    // Occupied voxels coloured by height
    const lo = this.heightRange.lo;
    const hi = this.heightRange.hi;
    const lut = HEIGHT_LUT_RGB;
    let drawn = 0;
    vm.forEachOccupied(cam.cx - viewR, cam.cy - viewR, cam.cx + viewR, cam.cy + viewR, (x, y, z, l, isFloor, cell) => {
      // Floor returns are already represented by the ground layer; drawing them adds speckle
      if (isFloor) return;
      const k = heightIndex(z, lo, hi) * 3;
      // A refined height can round to the top boundary of its stored layer.
      // The map's explicit address still identifies the occupied voxel correctly.
      const colour = colours?.get(cell ?? colourKey(x, y, z));
      // In camera mode, unpainted geometry remains visible without posing as
      // camera colour or competing with it using the unrelated height palette.
      // ("Both": unpainted points take their height colour instead)
      const grey = camColour && !layers.heightFill;
      // Faded toward the backdrop by confidence (opaque splats, so this is their opacity)
      const a = confidenceAlpha(l);
      const r=(colour?.r ?? (grey ? 120 : lut[k])) * a + 8 * (1 - a);
      const g=(colour?.g ?? (grey ? 140 : lut[k+1])) * a + 12 * (1 - a);
      const b=(colour?.b ?? (grey ? 164 : lut[k+2])) * a + 22 * (1 - a);
      if (splat(x, y, z, r, g, b, GRID_RES_M * 0.95, 1.5, colour && isDark(colour.r, colour.g, colour.b) ? DARK_RIM : null)) drawn++;
    });

    // Live scan returns (white) on top of the cloud
    if (layers.scan && this.lastScanWorld.length) {
      const sw = this.lastScanWorld;
      for (let i = 0; i < sw.length; i += 5) {
        const colour = colours?.get(colourKey(sw[i], sw[i + 1], sw[i + 2]));
        splat(sw[i], sw[i + 1], sw[i + 2] + 0.004, colour?.r ?? 255, colour?.g ?? 255, colour?.b ?? 255, 0.018, 2);
      }
    }

    if (ghosts) compositeGhosts(pix, zbuf, gpix, gz, 1e9);
    sp.ctx.putImageData(sp.img, 0, 0);
    ctx.drawImage(sp.canvas, 0, 0);

    // Vector overlays
    const line3 = (pts, color, widthPx, dash = null) => {
      ctx.strokeStyle = color;
      ctx.lineWidth = widthPx;
      if (dash) ctx.setLineDash(dash);
      ctx.beginPath();
      let started = false;
      for (const [x, y, z] of pts) {
        const p = this._project3D(x, y, z, cam);
        if (!p) { started = false; continue; }
        if (!started) { ctx.moveTo(p.px, p.py); started = true; } else ctx.lineTo(p.px, p.py);
      }
      ctx.stroke();
      if (dash) ctx.setLineDash([]);
    };

    if (layers.trajectory && this.vioTrail.length > 1) {
      line3(this._recentTrail().map((p) => [p.x, p.y, (p.z || 0) + 0.01]), 'rgba(56, 189, 248, 0.85)', 1.6);
    }
    if (layers.loops) {
      for (const lc of this.loopClosures) {
        if (!lc.a || !lc.b) continue;
        line3([[lc.a.pose.x, lc.a.pose.y, lc.a.z + 0.05], [lc.b.pose.x, lc.b.pose.y, lc.b.z + 0.05]], 'rgba(236,72,153,0.7)', 1.2, [3, 3]);
      }
    }
    if (this.plannedPath && this.plannedPath.length > 1) {
      line3(this.plannedPath.map((p) => [p.x, p.y, this.pose.z + 0.02]), '#38bdf8', 2.2, [5, 4]);
    }
    if (this.goal) {
      const adjusted = this.navTarget && Math.hypot(this.navTarget.x - this.goal.x, this.navTarget.y - this.goal.y) > 0.02;
      line3([[this.goal.x, this.goal.y, 0], [this.goal.x, this.goal.y, 0.25]], this.navigationResult === 'stopped-short' ? '#f59e0b' : adjusted ? '#94a3b8' : this.goalReached ? '#22c55e' : '#38bdf8', 2);
      if (adjusted) {
        line3([[this.goal.x, this.goal.y, 0.01], [this.navTarget.x, this.navTarget.y, 0.01]], '#94a3b8', 1.5, [3, 3]);
        line3([[this.navTarget.x, this.navTarget.y, 0], [this.navTarget.x, this.navTarget.y, 0.25]], this.goalReached ? '#22c55e' : '#f59e0b', 2);
      }
    }

    // Lag prediction ghost (see the 2D map)
    const gh = this.ghost;
    if (gh && gh.path && gh.path.length > 1) {
      line3(gh.path.map(([x, y]) => [x, y, this.pose.z + 0.015]), 'rgba(250, 204, 21, 0.85)', 2);
      const ct = Math.cos(this.pose.theta), st = Math.sin(this.pose.theta);
      const box = [[-0.08, -0.05], [0.08, -0.05], [0.08, 0.05], [-0.08, 0.05], [-0.08, -0.05]]
        .map(([bx, by]) => [this.pose.x + bx * ct - by * st, this.pose.y + bx * st + by * ct, this.pose.z + 0.02]);
      line3(box, 'rgba(250, 204, 21, 0.95)', 1.5, [3, 3]);
      this._drawTrailer3D(line3, this.pose, true);
    }
    // The scanned truck and trailer (truck-model.js) in place of the wireframe once loaded, unless
    // switched off (Layers: Scanned truck)
    if (layers.truckModel !== false && !this._truckModel) {
      this._truckModel = new TruckModelView();
      this._truckModel.load(new URL('../models/truck-mesh.tms', import.meta.url).href, { r: TYRE_R, w: TYRE_W });
    }
    const drawModel = layers.truckModel !== false && Boolean(this._truckModel?.ready);
    if (!drawModel) this._drawTrailer3D(line3, this._shownPose(), false);
    else {
      // reversing / jackknife: the trailer's outline on the floor in that colour, under the model
      const o = this._trailerOutline(this._shownPose());
      if (o && (this.trailerView?.jackknife || this.trailerReverse)) line3(o.box.map(([x, y]) => [x, y, (this._shownPose().z || 0) + 0.002]), o.colour, 2);
    }

    // The truck and trailer as boxes, for the layers drawn after the map (truck-occlusion.js)
    this._truckBoxes3D = this.truckBoxes(this._shownPose());

    // Vehicle wireframe (truck-shape.js: body, phone, D500, camera, wheels that steer and roll),
    // pitched / rolled by the estimated attitude; drawn now, or kept for drawDeferredTruck
    const drawVehicle = () => {
      const sp0 = this._shownPose();
      const ct = Math.cos(sp0.theta), st = Math.sin(sp0.theta);
      const cp = Math.cos(this.attitude.pitch), spp = Math.sin(this.attitude.pitch);
      const cr = Math.cos(this.attitude.roll), sr = Math.sin(this.attitude.roll);
      const BW = (bx, by, bz) => {   // body -> map
        const y1 = by * cr - bz * sr;
        const z1 = by * sr + bz * cr;
        const x2 = bx * cp - z1 * spp;
        const z2 = bx * spp + z1 * cp;
        return [sp0.x + x2 * ct - y1 * st, sp0.y + x2 * st + y1 * ct, sp0.z + z2];
      };
      const P = (bx, by, bz) => this._project3D(...BW(bx, by, bz), cam);
      // Wheels: steering (Ackermann) and rolling from the pose stream
      this._wheelMotion = this._wheelMotion || new WheelMotion();
      const wm = this._wheelMotion.update(this.pose, performance.now() / 1000, Number.isFinite(this.lastCmdSteering) ? this.lastCmdSteering : null);
      const [fl, fr] = frontWheelAngles(wm.steer);
      if (drawModel) {
        const o0 = BW(0, 0, 0);
        const axis = (v) => { const p = BW(...v); return [p[0] - o0[0], p[1] - o0[1], p[2] - o0[2]]; };
        const Mb = [...axis([1, 0, 0]), ...axis([0, 1, 0]), ...axis([0, 0, 1])];
        const draws = [{ set: 'truck', rot: Mb, trans: o0 }];
        for (const w of WHEELS) {
          const s = w.front ? (w.y > 0 ? fl : fr) : 0;
          draws.push({ set: 'wheel', rot: mat3.mul(Mb, mat3.mul(mat3.rotZ(s), mat3.rotY(wm.spin))), trans: BW(w.x, w.y, TYRE_R) });
        }
        const tro = this._trailerOutline(sp0), tw = this._truckModel.meta.trailerWheel;
        if (tro) {
          const Mt = mat3.rotZ(tro.heading), z0 = sp0.z || 0;
          draws.push({ set: 'trailer', rot: Mt, trans: [tro.hitch[0], tro.hitch[1], z0] });
          if (tw) {
            const spinT = (wm.spin * TYRE_R) / tw.r;   // same distance rolled
            for (const sd of [-1, 1]) {
              const c = mat3.apply(Mt, [tw.x, sd * tw.y, tw.r]);
              draws.push({ set: 'trailerWheel', rot: mat3.mul(Mt, mat3.rotY(spinT)), trans: [tro.hitch[0] + c[0], tro.hitch[1] + c[1], z0 + c[2]] });
            }
          }
        }
        ctx.drawImage(this._truckModel.render(cam, width, height, draws), 0, 0);
      }
      const hex = (c) => `#${c.toString(16).padStart(6, '0')}`;
      const strokePoly = (pts, closed) => {
        if (!pts.every(Boolean)) return;
        ctx.moveTo(pts[0].px, pts[0].py);
        for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i].px, pts[i].py);
        if (closed) ctx.lineTo(pts[0].px, pts[0].py);
      };
      ctx.lineWidth = 1.4;
      // Proximity (set by the cockpit each frame): clearances per side and the raw ToF readings
      const prox = this.proximity || null;
      const warn = (side) => proximityWarning(prox?.clear?.[side], Boolean(prox?.clear));
      for (const b of TRUCK_BOXES) {
        const [cx, cy, cz] = b.c, [hx, hy, hz] = b.s.map((v) => v / 2);
        const w = b.tof && !(b.tof === 'rear' && prox?.hideRear) ? warn(b.tof) : null;
        // over the scanned model: only a side that warns, and the body when it has hit something
        if (drawModel && !(w && w.level > 0) && !(b.edge === 0x38bdf8 && this.collisionDetected)) continue;
        ctx.strokeStyle = w ? `rgb(${w.rgb.join(',')})` : b.edge === 0x38bdf8 && this.collisionDetected ? '#f43f5e' : hex(b.edge);
        ctx.lineWidth = w ? 1.4 + 2 * w.level : 1.4;
        ctx.beginPath();
        if (b.round) {
          const r = Math.min(hx, hy), ring = (z) => Array.from({ length: 14 }, (_, i) => P(cx + r * Math.cos((i / 14) * Math.PI * 2), cy + r * Math.sin((i / 14) * Math.PI * 2), z));
          strokePoly(ring(cz - hz), true);
          strokePoly(ring(cz + hz), true);
          for (const a of [0, Math.PI / 2, Math.PI, 1.5 * Math.PI]) strokePoly([P(cx + r * Math.cos(a), cy + r * Math.sin(a), cz - hz), P(cx + r * Math.cos(a), cy + r * Math.sin(a), cz + hz)], false);
        } else {
          const k = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]].map(([a, bb, c]) => {
            const [ox, oy] = yawOffset(a * hx, bb * hy, b.yaw || 0);
            return P(cx + ox, cy + oy, cz + c * hz);
          });
          for (const [i, j] of [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]]) strokePoly([k[i], k[j]], false);
        }
        ctx.stroke();
      }
      ctx.lineWidth = 1.4;
      // ToF beams: out to the reading (dot at the hit), coloured by that side's warning
      if (prox?.tof) {
        for (const t of TOF_SENSORS) {
          const d = prox.tof[t.key];
          if (!(d > 0) || d > 1.2) continue;
          const w = warn(t.key);
          const [ex, ey] = yawOffset(d, 0, t.yaw);
          const a = P(t.x, t.y, t.z), e = P(t.x + ex, t.y + ey, t.z);
          if (!a || !e) continue;
          ctx.strokeStyle = `rgba(${w.rgb.join(',')}, 0.85)`;
          ctx.setLineDash([3, 3]);
          ctx.beginPath(); ctx.moveTo(a.px, a.py); ctx.lineTo(e.px, e.py); ctx.stroke();
          ctx.setLineDash([]);
          ctx.fillStyle = `rgb(${w.rgb.join(',')})`;
          ctx.beginPath(); ctx.arc(e.px, e.py, 3 + 2 * w.level, 0, Math.PI * 2); ctx.fill();
        }
      }
      // Wheels (wireframe): rim circle, tyre width, and spokes that turn with the distance rolled
      for (const w of (drawModel ? [] : WHEELS)) {
        const s = w.front ? (w.y > 0 ? fl : fr) : 0, cs = Math.cos(s), ss = Math.sin(s);
        const at = (lx, ly, lz) => P(w.x + lx * cs - ly * ss, w.y + lx * ss + ly * cs, TYRE_R + lz);
        const rim = (ly) => Array.from({ length: 16 }, (_, i) => { const a = (i / 16) * Math.PI * 2; return at(TYRE_R * Math.sin(a), ly, TYRE_R * Math.cos(a)); });
        ctx.strokeStyle = '#94a3b8';
        ctx.beginPath();
        strokePoly(rim(TYRE_W / 2), true);
        strokePoly(rim(-TYRE_W / 2), true);
        ctx.stroke();
        ctx.strokeStyle = '#f8fafc';
        ctx.beginPath();
        const side = Math.sign(w.y) * TYRE_W / 2;
        for (let k = 0; k < 3; k++) {
          const a = wm.spin + (k * Math.PI) / 3;
          strokePoly([at(-0.85 * TYRE_R * Math.sin(a), side, -0.85 * TYRE_R * Math.cos(a)), at(0.85 * TYRE_R * Math.sin(a), side, 0.85 * TYRE_R * Math.cos(a))], false);
        }
        ctx.stroke();
      }
    };
    if (deferTruck) this._deferredTruck = drawVehicle;
    else drawVehicle();

    if (width >= 380 && (!camColour || layers.heightFill)) this._drawHeightLegend(ctx, 16, 30, Math.min(120, height * 0.3));
    if (width >= 380 && camColour && !layers.heightFill) {
      ctx.font='10px ui-monospace, monospace'; ctx.fillStyle='#94a3b8';
      ctx.fillText('Unpainted points: blue-grey',16,20);
    }
    const pitchDeg = Math.round((this.mapView.orbitPitch * 180) / Math.PI);
    const count=camColour ? `${drawn.toLocaleString()} map · ${colouredDrawn.toLocaleString()} coloured` : `${drawn.toLocaleString()} pts`;
    this._drawMapBadge(ctx, width, height, `${count} · tilt ${pitchDeg}° · ${cam.spanM.toFixed(1)} m`);
    ctx.restore();
  }

  /** The truck (and the trailer, when hitched) at pose as boxes (truck-occlusion.js obb), map frame. */
  truckBoxes(pose) {
    if (!pose) return [];
    const z0 = pose.z || 0, ct = Math.cos(pose.theta), st = Math.sin(pose.theta);
    const B = TRUCK_BOX_LOCAL;
    const boxes = [obb([pose.x + B.c[0] * ct - B.c[1] * st, pose.y + B.c[0] * st + B.c[1] * ct, z0 + B.c[2]], pose.theta, B.h)];
    const tro = this._trailerOutline(pose);
    if (tro) {
      const L = TRAILER.box.to + 0.01, hw = TRAILER.box.halfWidth + 0.016, tc = Math.cos(tro.heading), ts = Math.sin(tro.heading);
      boxes.push(obb([tro.hitch[0] - (L / 2) * tc, tro.hitch[1] - (L / 2) * ts, z0 + 0.023], tro.heading, [L / 2, hw, 0.023]));
    }
    return boxes;
  }

  /** Draws the truck kept by renderTopDownMap(..., { deferTruck: true }), if any. */
  drawDeferredTruck(ctx) {
    const fn = this._deferredTruck;
    this._deferredTruck = null;
    if (!fn) return;
    ctx.save();
    fn();
    ctx.restore();
  }

  /** Navigation picking uses measured obstacles independently of display colours/layers. */
  pickNavigationGoal(canvasX, canvasY, width, height) {
    if (![canvasX, canvasY, width, height].every(Number.isFinite) || width <= 0 || height <= 0) return null;
    if (canvasX < 0 || canvasY < 0 || canvasX >= width || canvasY >= height) return null;
    const goal = this.canvasToWorld(canvasX, canvasY, width, height);
    if (!this.mapView.is3D) return goal;
    const cam = this._get3DCameraParams(width, height);
    const u = (canvasX - width * 0.5) / cam.focalPx;
    const w = -(canvasY - height * 0.5) / cam.focalPx;
    const denom = cam.sinP - w * cam.cosP;
    if (denom <= 1e-4) return null; // Sky/horizon must not become the map centre.
    const ry = w * cam.dist / denom, depth = cam.dist + ry * cam.cosP, rx = u * depth;
    const x = cam.cx + rx * cam.cosY - ry * cam.sinY, y = cam.cy + rx * cam.sinY + ry * cam.cosY;
    if (Math.abs(x - goal.x) > 1e-4 || Math.abs(y - goal.y) > 1e-4) return null; // Outside the map.
    let occluded = false;
    this.voxelMap.forEachOccupied(this.gridOriginX - MAP_HALF_M, this.gridOriginY - MAP_HALF_M,
      this.gridOriginX + MAP_HALF_M, this.gridOriginY + MAP_HALF_M, (vx, vy, vz, l, isFloor) => {
        if (isFloor || occluded) return;
        const p = this._project3D(vx, vy, vz, cam);
        if (!p || p.depth >= depth - 0.025) return;
        if (cam.cut && isGhost(cam.cut, vx, vy, vz, p.depth, (p.px - width * 0.5) / cam.focalPx, (height * 0.5 - p.py) / cam.focalPx)) return;   // cut away: doesn't hide what's behind
        const radius = Math.max(2, Math.min(9, GRID_RES_M * 0.95 * p.scale) / 2) + 2;
        if (Math.abs(p.px - canvasX) <= radius && Math.abs(p.py - canvasY) <= radius) occluded = true;
      });
    return occluded ? null : goal;
  }

  /** Converts pixels to the z=0 plane; camera pan/zoom uses this even over an obstacle. */
  canvasToWorld(canvasX, canvasY, width, height) {
    let wx;
    let wy;
    if (this.mapView.is3D) {
      const cam = this._get3DCameraParams(width, height);
      const u = (canvasX - width * 0.5) / cam.focalPx;
      const w = -(canvasY - height * 0.5) / cam.focalPx;
      // On the floor (dz = -cz = 0):  w * (dist + ry cosP) = ry sinP  ->  ry = w dist / (sinP - w cosP)
      const denom = cam.sinP - w * cam.cosP;
      let ry = 0;
      let rx = 0;
      if (denom > 1e-4) {
        ry = (w * cam.dist) / denom;
        const zc = cam.dist + ry * cam.cosP;
        rx = u * zc;
      }
      wx = cam.cx + rx * cam.cosY - ry * cam.sinY;
      wy = cam.cy + rx * cam.sinY + ry * cam.cosY;
    } else {
      const size = Math.min(width, height);
      const scale = size / this.mapView.spanM;
      const r = this.mapView.rot2D || 0;
      const sx = (canvasX - width * 0.5) / scale;
      const sy = -(canvasY - height * 0.5) / scale;
      wx = this.mapView.cx + sx * Math.cos(r) - sy * Math.sin(r);
      wy = this.mapView.cy + sx * Math.sin(r) + sy * Math.cos(r);
    }
    return {
      x: clamp(wx, this.gridOriginX - MAP_HALF_M + 0.20, this.gridOriginX + MAP_HALF_M - 0.20),
      y: clamp(wy, this.gridOriginY - MAP_HALF_M + 0.20, this.gridOriginY + MAP_HALF_M - 0.20),
    };
  }

  worldToCanvas(wx, wy, width, height) {
    if (this.mapView.is3D) {
      const p = this._project3D(wx, wy, 0, this._get3DCameraParams(width, height));
      return p ? { px: p.px, py: p.py } : { px: -1, py: -1 };
    }
    const size = Math.min(width, height);
    const scale = size / this.mapView.spanM;
    const r = this.mapView.rot2D || 0;
    const dx = wx - this.mapView.cx;
    const dy = wy - this.mapView.cy;
    return {
      px: width * 0.5 + (dx * Math.cos(r) + dy * Math.sin(r)) * scale,
      py: height * 0.5 - (-dx * Math.sin(r) + dy * Math.cos(r)) * scale,
    };
  }
}
