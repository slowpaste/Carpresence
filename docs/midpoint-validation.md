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
