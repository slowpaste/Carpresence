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

- Eighteen simulator furniture/trim cuboids now share rendering, mesh ranges, MuJoCo and kinematic collisions.
  Books, cardboard box, sofa, trim and door previously appeared in camera/range data but not
  physics contacts. Direct range/contact tests cover books, box and sofa; all 18 shapes agree.
  Rock meshes and detailed doorframes still differ from the simplified rock/wall physics proxies.
- The survey route now avoids furniture and completes all 20 waypoints with zero contacts.
  Bench results report survey completion, actual physics availability and fixture version.
  The first corrected-world run stalled against the sofa and is invalid as a premapped baseline;
  its apparently good route scores were not used. Original route fixtures remain available;
  `suite=furniture` moves one book-overlapping goal and one book-overlapping start to free space.
- Current `room-solids-v2` lidar-only reaches 11/11 furniture-aware destinations, mean error
  4.3 cm, but reports two low-obstacle contacts totalling 0.38 s. Goal arrival is not safety.
- Lidar plus front VL53L7CX without perimeter sensors reaches 10/11 furniture-aware goals,
  with no contacts. Home reports unreachable about 3 m from the goal, with repeated planner
  failures and up to 126 ms command work on the desktop test host. The failure repeats with
  trace enabled; the saved result includes its occupied-cell map for planner reproduction.
  Six held-out routes in
  the same room pass 6/6, no contacts, mean error 2.7 cm. This configuration remains incomplete.
- Lidar/front-depth/perimeter reaches 11/11 furniture-aware goals (3.4 cm mean error) and 6/6
  held-out goals (3.8 cm), no physics contacts. Negative conservative circle-clearance scores
  can still disagree with the rigid-body geometry. All these route suites disable camera VO.
- The original book-overlapping click is scored separately: requested footprint clearance is
  -7 cm; navigation reports adjusted arrival 13.9 cm away, with no contacts. This is not
  evidence that the footprint can occupy the requested point. The 15 cm gate is unchanged.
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
- Paired live-publication replay on the corrected survey route retains 4,908–4,912 coloured
  cells at all three state phases versus legacy 4,880/4,872/0, with 94.66–94.67% depth
  consistency and RGB MAE 3.94–3.96/255. Source pose RMSE is 1.10 cm. This uses all three
  sensor types, so it cannot establish current lidar-only quality. The same-source A/B
  establishes timing robustness, not a general accuracy gain from changing the route.
  Fresh range ingestion, bounded sequenced publication, exposure matching and map-revision
  invalidation have controlled browser and isolated relay/WebView regressions. Input
  overwrite/rejection counters expose deliberate latest-packet loss under overload.
- Floor inference has independent semantic/depth and floor-only RGB scoring. The RGB reference
  preserves visible floor exactly in all four paths. The simple flow rule has false positives;
  the stricter multi-frame candidate accepts no rendered tracks (zero useful coverage).
  Inferred floor painting remains disabled.

## Remaining work

Fix front-depth-only home planning failures and long synchronous retry work. Broaden dynamic,
lost-localization and map-change cases; improve the remaining rock/collision proxy mismatch.
Resolve lidar-only low-obstacle contacts using validated camera/ground evidence or measured
depth; do not treat goal arrival as sufficient safety evidence.
The user described current hardware as camera plus flat lidar: report lidar-only evidence
separately from configurations with perimeter/front ToF. The route bench currently disables
camera VO to isolate range localization; it is not full camera-plus-range validation.
Measure actual-phone ingestion/overwrite rates; controlled source accounting does not establish
lossless physical delivery. Improve edge/occlusion rejection and
multi-frame surface evidence without sacrificing useful colour coverage; evaluate weak texture,
lighting, timing/pose disturbances and moving objects. Camera-frame freshness and actual phone
runtime/build/calibration remain necessary, as does user review of the resulting map.
These gaps prevent declaring the full objective achieved.
