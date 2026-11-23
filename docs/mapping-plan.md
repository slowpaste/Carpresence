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

- Lidar-only (`sensors=d500`) reaches 11/11 original goals but reports two physics contacts
  totalling 0.74 s. Reaching a goal is therefore not collision-free navigation with the user's
  currently described camera/lidar hardware. Low objects below the scan plane remain a gap.
- Latest original 11-goal realistic mesh-sensor suites: lidar/perimeter configuration 11/11,
  4.3 cm mean requested-goal error; VL53L7CX at 60 degrees 11/11, 4.6 cm mean error.
  No physics contacts are reported. These retain the existing 15 cm success gate and
  distinguish arrival at an adjusted target from the requested click.
- Six held-out routes in the same room score 5/6, with no reported physics contacts.
  Annex reverse stops short (6.5 cm estimated target error, 11.1 cm actual requested-goal
  error). One initial test start overlapped a rock; it was corrected before claiming
  held-out evidence, and invalid starts are now flagged rather than counted as successes.
- The point-robot fallback and its unused grid planner were removed. Failed searches clear
  old plans, retry while stopped and terminate as unreachable. Planner tests cover a
  quantized tight start, bounded escape, a solid dividing wall and steering-arc continuity.
- Short parking arcs track planned curvature and heading. Gear changes finish their arcs;
  up to four corrections are permitted, with earlier termination after repeated lack of
  translation/rotation. Exact-pose firmware/MuJoCo diagnostics pass all four forward/reverse
  turn combinations, ending 1.7–2.1 cm away. This isolates control, not live localization.
- Actual cockpit pointer tests cover selecting/replacing goals while moving, cancellation,
  panning, E-STOP, obstacle/horizon rejection and phone-state replication. Adjusted targets
  have separate markers and a displacement message; failures never count as arrival.
- Interactive simulated range delivery uses mesh geometry, 10 Hz rolling/delayed lidar,
  5 Hz front depth, 20 Hz perimeter readings, noise/filtering and bounded motion histories.
  Unit/browser checks verify cadence, skipped intervals, fresh paint and walking-leg returns.
  Walking people remain range-only models, not complete camera/physics actors.
- Exposure-stamped JPEGs, shared sensor-clock interpolation, map-frame/clock restart handling
  and legacy compatibility have browser regressions. The Kotlin JPEG encoder passes JVM
  tests. A full Android build and hardware timing/calibration still need device evidence.
- Measured paint depth consistency is 93.2%, with 1.47 cm pose RMSE and RGB MAE 4.25/255;
  the matched exact-pose diagnostic scores 99.0%. Geometry/cache regressions pass.
- Floor inference has independent semantic/depth and floor-only RGB scoring. The RGB reference
  preserves visible floor exactly in all four paths. The simple flow rule has false positives;
  the stricter multi-frame candidate accepts no rendered tracks (zero useful coverage).
  Inferred floor painting remains disabled.

## Remaining work

Fix the held-out annex reverse and broaden dynamic, lost-localization and map-change cases.
Resolve lidar-only low-obstacle contacts using validated camera/ground evidence or measured
depth; do not treat goal arrival as sufficient safety evidence.
The user described current hardware as camera plus flat lidar: report lidar-only evidence
separately from configurations with perimeter/front ToF. The route bench currently disables
camera VO to isolate range localization; it is not full camera-plus-range validation.
Audit per-source range ingestion between mapping steps: timed delivery alone does not prove
that every depth/perimeter frame reaches the map. Also audit the phone's 10 Hz state publishing
so short range observations are not lost before painting. Improve edge/occlusion rejection and
multi-frame surface evidence without sacrificing useful colour coverage; evaluate weak texture,
lighting, timing/pose disturbances and moving objects. Camera-frame freshness and actual phone
runtime/build/calibration remain necessary, as does user review of the resulting map.
These gaps prevent declaring the full objective achieved.
