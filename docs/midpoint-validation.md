# Midpoint model and phone-input validation

Body pose is the ground point under the wheelbase midpoint (vehicle-spec), 49.5 mm ahead of
its rear axle. Constant longitudinal wheel travel `d` and yaw `a` move that point by the rear
arc displacement plus `offset * [cos(theta+a)-cos(theta), sin(theta+a)-sin(theta)]`.
The exact sinc integration handles straight travel and measured yaw independently. The helper
is shared by VIO, scan/depth deskew history, display latency prediction, Hybrid A* primitives,
its analytic goal connector, controller latency and the kinematic simulation fallback.
Controller pursuit converts body targets to rear-axle coordinates. Search costs, escape length
and collision sampling remain measured in midpoint path metres. Clearance and arrival gates
are unchanged; the ordinary MuJoCo world is unchanged.

## Independent checks

- `midpoint_kinematics_test.cjs`: independent instantaneous-centre rotation, inverse/half steps,
  30 forward/reverse analytic connectors, singular straight reverse and infeasible lateral goal.
- `midpoint_history_test.cjs`: closed-form motion in both gears/yaw directions, inverse history,
  lidar mount lever arm/deskew and lag prediction.
- `midpoint_projection_browser.cjs`: independently projected physical ground points recover
  +/-0.2 m/s under both yaw directions; VIO prediction matches that known geometry.
- `kinematic_reference_browser.cjs`: an additional empty-flat MuJoCo fixture (normal room intact)
  uses measured physical speed/yaw. Near-90-degree turns reduce integration miss from
  7.83-8.97 cm to 1.57-2.39 cm. This does not eliminate physical skid or calibration error.
- `navigation_yaw_browser.cjs`: default and configured yaw-speed caps, left/right/reverse,
  straight cruise unchanged, and minimum crawl cannot override a lower yaw-speed bound.
- `recovery_motion_browser.cjs`: unsupported pose jump/sideways shove stops recovery; signed
  estimated retreat with a speed integral and the timeout retain bounded replanning; three click-goal stalls stop,
  while an explicit new click resets the attempt budget.
- `range_tracking_browser.cjs`: unusable full lidar frames invalidate established tracking,
  while partial revolutions, depth-only updates, stationary scans and bootstrap do not invent
  failures. The map-loss flag no longer expires after four seconds without matching evidence.
- `navigation_loss_browser.cjs`: declared map tracking loss brakes active goals, reverse
  recovery, pending searches and exploration, cancels stale plans and serializes the failure.
  Clearing the map-loss flag alone cannot restart an old goal.

## Navigation evidence and limits

All runs use realistic rolling lidar, mesh geometry, noisy sensors, camera at 15 Hz with 50 ms
image delay, full firmware emulator and MuJoCo. Truth scores results only, except the explicitly
labelled older measured-speed/contact control. Counts are simulator outcomes, not safety proof.
Some wheel contacts with low rocks are excluded by the existing wall/body contact metric;
negative conservative proxy clearance is also retained rather than treated as collision truth.

| Run artifact under runs/ | Arrivals | Contact-free arrivals | Counted contact time | Notes |
| --- | --- | --- | --- | --- |
| navigation-midpoint-bounded.json | 10/11 | 10/11 | 1.02 s | Correct midpoint, bounded recovery, before yaw cap |
| navigation-midpoint-bounded-front.json | 10/11 | 10/11 | 3.33 s | Prospective front depth, no perimeter |
| navigation-midpoint-yaw-full.json | 10/11 | 10/11 | 0 s | 0.65 rad/s planned-yaw cap; between-rocks still fails |
| navigation-midpoint-yaw-isolated.json | 1/1 | 1/1 | 0 s | Isolated between-rocks, 3 cm final error |
| navigation-midpoint-yaw-isolated-control.json | 0/1 | 0/1 | 0 s | Same isolated fixture, yaw cap effectively disabled (100 rad/s) |
| navigation-midpoint-phone-full.json | 9/11 | 9/11 | 1.78 s | ESC prior, no contact input; before tracking-loss stop |
| navigation-midpoint-phone-guard-reset.json | 9/11 | 9/11 | 0 s | Stop on declared loss; reset stale loss only at explicit known-pose task initialization |
| navigation-midpoint-phone-front-guard.json | 7/11 | 7/11 | 0 s | Front depth; exposes unusable-scan confidence gap |
| navigation-midpoint-phone-quality.json | 9/11 | 9/11 | 0 s | Unusable full scans now count; low-object goal stops on loss, corner ends 15.3 cm from requested goal |
| navigation-midpoint-phone-front-quality.json | 10/11 | 10/11 | 0 s | Front-depth repeat stops low-object goal at 6.6 s / 12.3 cm pose error; remaining goals pass |

The repeated timed-reverse experiment (`navigation-midpoint-recovery.json`) was rejected:
15 contacts / 4.53 s, still 10/11 arrivals. Interrupting unsupported recovery displacement
and bounding attempts replaced it. The rear-reference estimator control reached 11/11 with
4 contacts / 0.35 s; this is not an overall navigation win for midpoint integration yet.
Midpoint geometry is independently correct, but downstream behavior must meet the original
route requirements. Parking uses fewer corrections on some runs with mixed final error.

The original benchmark gives SLAM the simulator's actual longitudinal speed (scaled/noisy)
and contact bit. The phone has neither encoder speed nor a contact sensor. `inputs=phone`
feeds `SpeedCurve.speed(escPwmUs)` and measured gyro; the same curve learns from scan fixes.
Only selected range packets enter the fifth processFrame argument. True pose/speed/contact
are retained separately for scoring. This is not a complete phone-runtime twin: telemetry
is available every simulation tick, drive-model adaptation and network faults are not reproduced.
Known pose initialization/teleports and scripted mapping laps also remain benchmark conveniences.

The first full phone-input run reaches 9/11. Between-rocks physically stalls while its ESC
prior stays about 0.19 m/s; image support becomes sparse, scan matching fails, and localization
error grows to 1.67 m while driving continues. Map loss was already declared around 6 seconds,
but navigation did not consult it. A repeat with estimator traces reproduces the problem.
The tracking-loss stop now covers that path. Subsequent front-depth traces exposed another
confidence gap: full scans with too few usable match points did not count as failures and
could leave an old success flag visible. They now count once after matching was established;
partial revolutions and depth-only ticks do not. The repeated current-hardware run stops
that goal at 7.0 s with 19.3 cm pose error; it does not reach the goal. Some later/adjusted
goals still fail the unchanged 15 cm truth gate. A stopped, lost mapper continues attempting
matching and never resumes insertion merely because four seconds passed. It is an honest failure outcome, not arrival,
and cannot replace better low-obstacle observation, motion estimation and relocalization.

Run with bundled Node/Playwright and the local server, for example:

```text
node tests/browser_bench.cjs "http://127.0.0.1:18081/navbench.html?physics=1&lidarReal=1&geometry=mesh&sensors=d500&laps=1&timeout=75&suite=furniture&camera=1&cameraHz=15&cameraDelay=50&trace=1&inputs=phone" runs/navigation-midpoint-phone-guard.json
```

Use `sensors=d500,tof8` for prospective VL53L7CX without perimeter. Omit `inputs=phone` only
for the measured-speed/contact diagnostic control; results identify their input mode.
`maxAutoYawRate=100` disables the practical yaw cap for a controlled benchmark. This affects
autonomous speed only; manual steering/throttle handling is unchanged.

## Paired painting evidence

`live_painting_quality_bench.cjs --camera-vo --lidar-only [--legacy-reference]` holds the
corrected kinematic simulator trajectory and range data fixed. The rear-reference comparator
sets estimator/deskew offsets to zero; it is not a bit-exact previous binary. In the first
phase, midpoint vs rear-reference gives pose RMSE 1.10 vs 1.18 cm, retained surface median
error 1.327 vs 1.324 cm, and RGB MAE 2.315 vs 2.307 /255. Coloured point counts are 1260 vs
1283. This is mixed/nearly unchanged painting, not a claimed visual improvement. The
painted/height measured silhouette invariant still passes.

`--front-only` selects lidar plus prospective front depth without assuming perimeter ToFs.
It is mutually exclusive with `--lidar-only`; the scorer asserts that perimeter contributes
no mapped rays and prospective front depth contributes some. Simulator truth remains scorer-only.
Speculative ground-flow/patch painting and measured-floor smoothing remain disabled because
they failed precision, coverage or pose-error robustness controls.


The prospective-front-only paint run (ordinary trajectory, measured speed prior rather than
phone ESC prior) maps 300 lidar and 150 front-depth frames, zero perimeter frames. Phase 0
retains 4,430 colours, 4,038 within 2 cm and 4,394 within 4 cm of a modeled surface. Median/p95
surface error is 0.65/2.62 cm and visible-surface RGB MAE is 6.68/255; 171 occluded, 70 offscreen
and 12 unknown reference samples are reported separately. No measured-silhouette pixels are
missing when colours toggle. Desktop paint mean/p95 is 0.83/1.70 ms, not a phone guarantee.
The screenshot still looks scattered around unpainted surfaces. A new `occupiedGeometry`
scorer includes all displayed occupied voxel centres, including normal XY quantization.
It finds 2,741/2,896 within 4 cm, median/p95 error 2.5/4.5 cm, one beyond 10 cm (10.5 cm) and
none beyond 20 cm. The view's apparent scatter is not evidence of metre-scale ghosts on this
ordinary replay. Coloured-point precision alone still cannot validate the complete mapping
view; preserve these all-geometry tail scores when improving its appearance. The colour and
height screenshots were both inspected. Rendering timing uses only ten desktop samples and
is too weak for a phone performance or paint-versus-height speed claim.


## Loss-write freeze and fresh front-depth guard

The tracking-loss pause previously skipped occupancy ray insertion but still called
`setGround` for floor returns and `_applyFootprint` at the untrusted pose. Those operations
could change ground height and clear real low obstacles while supposedly frozen. Ground
samples, footprint carving and the fallback ground height now remain unchanged during loss.
`paint_loss_browser.cjs` snapshots occupancy, ground arrays, version and fallback ground;
the guarded update changes none. `--legacy-loss-writes` restores the three old operations
only in an intercepted test module and demonstrates that the same fixture changes geometry.

The physical trace now records exact body height/rotation for scorer-only sensor replay.
`front_observability_browser.cjs` replays those poses against the original mesh and counts
front-depth returns from rock-7. In the troublesome turn, its centre is far to the sensor's
right. At the sampled 4.47-second pose, six zones see the rock but only two endpoints exceed
the 2.5 cm obstacle band threshold. Conservative circle clearance is already -4.5 cm; this is
not proof of rigid-body contact. Earlier half-second samples see no rock. This is sparse pose
sampling, not every exposure, and does not establish whether an earlier mapping lap saw it.
It demonstrates the poor side coverage of the current 60-degree front sensor in this turn.

A temporary front-range guard now overlays fresh measured obstacle-band ToF endpoints on the
navigation clearance field, independently of mature occupancy log odds. A new cell forces
path revalidation on the next control tick instead of waiting for the normal periodic check
and post-plan cooldown. The overlay is capped at 512 entries and expires after 0.8 seconds;
reset, recovery levelling and pose-graph correction clear it. It does not paint points or
change persistent occupied/free geometry. Floor and overhang returns are excluded; tracking
loss admits no new endpoints. The currently described camera/lidar-only hardware cannot
benefit from front-depth returns that do not exist yet.

`front_range_guard_browser.cjs` starts with strongly free persistent evidence. A fresh measured
band hit still has -1.125 persistent log odds after insertion but now blocks the next motion,
causing a zero-throttle replan before the usual cooldown. The disabled control keeps driving;
floor, overhang and expired-point controls keep driving and reset clears the overlay.
`legacyRangeGuard=1` disables only this guard in navbench and result metadata identifies it.

The initial physical camera/lidar/front three-goal sequence now reaches 3/3 with zero counted
contacts, mean final error 5.2 cm and minimum conservative circle clearance +2.2 cm. Previously
the same sequence ended the low-object goal on tracking loss. This is promising rather than
completion. The subsequent full furniture suite reaches 11/11, all contact-free, mean final
error 4.0 cm and minimum conservative clearance +2.0 cm (`navigation-front-range-full.json`).
It uses the same phone-input configuration and unchanged truth/arrival/clearance gates.
The held-out and current-hardware runs remain separate acceptance evidence.


The held-out prospective-front suite also reaches 6/6, all contact-free, mean final error
2.6 cm and minimum conservative clearance +5.8 cm (`navigation-front-range-heldout.json`).
These tests keep the same sensor calibration, noise seed and room; they are route generalization,
not proof across devices or arbitrary environments. The existing current-hardware and
front-guard-disabled controls remain necessary to distinguish depth support from unrelated
tracking changes. `front_range_guard_browser.cjs` also stresses the 512-entry cap and expiry.


The matched guard-disabled three-goal control (`navigation-front-range-control.json`,
`legacyRangeGuard=1`) reaches only 2/3: between-rocks ends on localization loss at 6.2 seconds,
13.9 cm pose error and negative conservative clearance. With the guard, all three pass with
positive clearance. The current-hardware full repeat (`navigation-loss-write-lidar-full.json`)
remains 9/11 and zero counted contacts, with the same low-object loss and a 15.9 cm adjusted
corner endpoint. These failures remain acceptance gaps; the prospective sensor is not silently
assumed to be fitted. Browser regression checks cover actual cockpit click/cancel/E-STOP,
cooperative planning, phone range publication and both loss-write controls.


## Noise generalization and depth diagnosis

`navbench.html?seed=<uint32>` now selects independent deterministic simulation/IMU and range
noise streams and records both seeds in results. With no seed parameter it preserves the
original streams (42069 / 987654321). A seed fixes sensor randomness, not browser scheduling
or every wall-clock planner outcome. `depthTrace=1` optionally records the calibrated depth
endpoints and local ground before classification, raw zone readings, guard count and actual
pose separately. These are scorer diagnostics and are never supplied to navigation. The
runner suppresses large trace arrays from progress logs while preserving them in JSON.

| Prospective front, phone inputs | Goals | Counted contacts | Remaining failures |
| --- | --- | --- | --- |
| Baseline seed, furniture | 11/11 | 0 | None in that run |
| Seed 1, furniture | 9/11 | 0 | between-rocks and home stop on localization loss |
| Seed 2, furniture | 10/11 | 0 | between-rocks stops on localization loss |
| Seed 3, held-out, camera delay 150 ms | 6/6 | 0 | None in that run |

Artifacts are navigation-front-seed1.json, navigation-front-seed2.json and
navigation-front-seed3-delay150.json. They supersede any inference that the single clean
baseline established robust front-depth navigation. The held-out delayed-image result has
mean final error 2.5 cm and +2.6 cm minimum conservative clearance; the two main-suite failures
have negative conservative clearance even though counted contacts are zero.

`navigation-front-seed1-depth.json` reproduces the failing three-goal sequence with diagnostics.
At 4.1-4.7 seconds, observed points near rock-7 are mostly 5-23 mm above world floor; locally
learned ground is around 0-12 mm and their height above that ground is at most about 16 mm.
They do not meet the 25 mm obstacle-band threshold, so the band-only fresh guard cannot protect
this shallow visible edge consistently. This does not justify lowering a global threshold:
real floor roughness/noise and traversable terrain need independent controls first. Next
investigate supported local surface slope/discontinuity evidence and observation coverage,
keeping inferred floor painting disabled. The device source at 192.168.88.153:8080 timed out
on read-only status/page requests; no real-device validation was possible in this pass.

## Exact paint addresses

The orbit renderer used 5 cm bins for all colour lookup axes while VoxelMap has 5 cm XY cells
and 4 cm vertical layers offset by Z_MIN. Consequently one painted point could colour an
adjacent height layer, or fail to colour its own layer across an unrelated 5 cm boundary.
Colour lookup now uses the map's actual integer surface address, and nearest-sample selection
uses the correct anisotropic cell centre. Voxel traversal supplies the stored address too:
quantized sub-voxel height can round to its upper boundary without moving the stored voxel.
The colour cache also invalidates when the rolling map origin changes.

`paint_voxel_address_browser.cjs` first failed on the original adjacent-height leakage. It now
passes separate adjacent-layer, same-layer/different-5cm-bin, rounded-boundary, real stored-
address and rolling-cache controls. Existing geometry silhouette, anchor/cache and map
publication controls pass. The ordinary prospective-front painting replay retains exactly the
same 4,430 coloured points and 0.65/2.62 cm surface median/p95 error, with zero missing silhouette
pixels. This is a rendered colour-association correction, not a change in measured geometry,
source RGB accuracy, or proof of user preference. The updated screenshot was inspected.


The independent `front_depth_classification_browser.cjs` replay uses the exact recorded body
rotation/height and original mesh to identify rock-7 returns, keeping those identities out of
navigation. It confirms eleven rock returns across four depth frames at 4.13-4.73 s, with true
sample heights 8-24 mm. All eleven are below the guard's 25 mm threshold after estimated-ground
subtraction. The sensor sees the shallow edge rather than the taller part of the rock. This
strengthens the case for surface-shape/coverage evidence rather than simply trusting a larger
floor-height estimate; changing ground updates alone cannot reveal the unseen top.

One current-hardware option to investigate is navigation cost for unobserved low clearance:
a horizontal lidar free ray is not proof that the lower vehicle band is clear. Prefer measured
or previously traversed corridors without fabricating occupied geometry or relaxing clearance.
This requires explicit volume-coverage and localization-quality controls, not an oracle route.
The exact-address paint cache is also cleared on map reset so it does not retain the prior map.
