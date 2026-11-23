# Mapping and environment painting improvement plan

Objective: capable click-to-drive navigation and point painting that users prefer to keep enabled.
The phone remains the only live SLAM/navigation process. Simulator truth is for scoring only.

## Acceptance evidence

- Navigation: run the full existing goal suite through SLAM, planner, firmware emulator and
  physics, with noisy sensors, both current lidar/perimeter hardware and the replacement 8x8.
  Reach feasible goals within 15 cm, stop without sustained contact, and reject unsafe goals.
  Also exercise actual cockpit click selection, cancellation, E-STOP and changes while moving.
- Mapping: score surface precision, missing coverage, ghosts, loop correction and pose error
  against independent simulator geometry. Preserve the collision geometry when colours toggle.
- Painting: compare painted positions, visibility and colours with a separate semantic/depth
  render. Include object edges, low rocks, floor-like objects, turns, textureless ground,
  shadows, delay/jitter, missing depth and disturbed poses. Inferred floor must demonstrate
  high precision (target >=99%) and useful coverage before it is enabled.
- Runtime: bound image/point history and per-frame work; measure painting and rendering costs
  against height-only view. Colour updates must not stall driving or make control depend on
  camera availability. Actual phone performance still requires device evidence.
- User experience: compare rendered before/after views and keep the regular cockpit simple.
  Preference across users cannot be established by a unit test; retain user review as evidence.

## Work sequence

1. Establish reproducible navigation, geometry, paint and performance baselines; record failures.
2. Fix geometry/colour rendering disagreement and exposure/pose/scan alignment. Preserve measured
   range and uncertainty, colour visibility and loop-corrected anchors; reject stale observations.
3. Evaluate conservative multi-frame ground-plane evidence, independent of simulator truth.
   Fuse measured depth checks and local plane support; avoid painting unsupported object edges.
4. Improve navigation where baselines show concrete failures, then rerun held-out goal routes
   and real cockpit click interactions with painting on and off.
5. Audit all evidence against the objective. Keep hardware and preference gaps explicit; do not
   declare the full objective complete based only on narrow simulator checks.

## Starting evidence

The measured-only painter passes its browser regressions and avoids invented floor samples.
The initial single-pair ground-flow experiment has only 76.7–92.8% floor precision on forward
paths despite exact camera poses, so it is not suitable for automatic floor painting yet.
The initial 3D renderer suppressed occupied voxels using an XY-only painted-column key. This
has been fixed and has a silhouette-preservation regression test.

## Verified progress

- Full 11-goal navigation suite: 11/11, no reported physics collisions. The realistic-sensor
  run with current lidar/perimeter hardware also reached 11/11. Mesh-based sensor geometry
  reaches 11/11 with no reported collisions and 4.7 cm average final error; some goals stop
  around 10–12 cm away and need more scrutiny. These use the benchmark's existing 15 cm gate.
- Exposure-stamped JPEGs, sensor-clock pose interpolation, restart/map-frame invalidation and
  legacy compatibility have browser regressions. The actual Kotlin encoder passes JVM tests.
- Accurate static sensor geometry is available for evaluation through a triangle BVH. It is
  still opt-in while sensor/physics/painting comparisons are expanded.
- Scene-level estimated-pose paint consistency is 91.8%; the exact-pose control is 99.4%.
  Floor inference is still disabled. See point-painting.md for commands and metric definitions.
- Floor inference now has independent semantic/depth and floor-only RGB scoring. The RGB
  reference preserves visible floor exactly in all four paths. The simple rule still has
  false positives; a stricter multi-frame candidate accepts no rendered tracks, so it has
  zero useful coverage. Neither candidate is ready to enable in the live painter.
- Navigation now distinguishes arrival, arrival at an adjusted target, rejection and stopping
  short. Targets that move to fit the vehicle have separate map markers and a status message.
  The two-correction unconditional success has been removed. Stationary plans align the wheels
  before driving; final corrections use a finer state lattice and shorter tracking lookahead.
- Actual cockpit pointer tests cover selecting and replacing goals while moving, cancellation,
  panning, E-STOP persistence, obstacle/horizon rejection and state replication to an operator.
  Navigation math/planner checks also pass under Node, including a short lateral correction.
- Latest realistic mesh-sensor suite: current lidar/perimeter 11/11, 3.2 cm average error;
  VL53L7CX with the corrected 60-degree FoV 10/11, 4.9 cm average error. Both report no physics
  collisions. The remaining L7CX failure is a corner exit that now correctly stops short.
- Planar pose/loop fitting uses D500 returns, while ToF returns continue to map 3D geometry.
  Latest estimated-pose paint consistency is 93.2%, with 1.47 cm pose RMSE and RGB MAE 4.25/255.

## Remaining work

Improve edge/occlusion rejection and multi-frame surface evidence without losing useful colour
coverage. Evaluate floor inference across held-out geometry, weak texture, moving objects,
lighting and pose/timing disturbances. Fix the L7CX corner-exit correction and test additional
held-out routes, moving obstacles, map changes and lost localization. The regular cockpit still
samples simulated ranges faster than the realistic benchmark; align their sensor cadence and
geometry before treating interactive demonstrations as hardware-equivalent. Measure
representative phone cost and verify the Android build.
These gaps prevent declaring the full objective achieved.
