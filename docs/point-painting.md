# Measured point painting

The cockpit and current navigation/painting benchmarks use the
[installed truck geometry and calibrated camera](measured-truck-simulation.md).
Fresh live depth is protected against [repeated and expired observations](tof-frame-freshness.md).
Stamped camera images are also protected against [replay and backwards exposure times](camera-replay.md).

The phone runs its built-in SLAM and navigation. The regular cockpit colours its published range
returns from the camera stream; simulator mode paints locally in the same page. No desktop brain,
GPU trainer, model service or second machine is required. Select Camera beside the 3D map.
Unpainted measured geometry stays blue-grey in camera mode; height colours remain available
with Camera off. Both views preserve the measured obstacle geometry.

The estimated floor backdrop no longer hides measured colors slightly below it. Matched
rendering evidence and coverage-aware color experiments are in [paint visibility](paint-visibility.md).

Only D500 and physical ToF return positions receive colour. Camera-derived obstacle estimates and
unmeasured floor are excluded. Unknown camera-space depth is rejected. A floating camera picture
is a visual reference enabled by default in Map, and optional in Split; it is not mapped geometry.

Painting is capped at 10 Hz on 240-pixel-wide images. Colours use bilinear samples, sparse depth
occlusion tests and bounded observation weights. Repeated/stale images and queued range returns
older than 250 ms are skipped. The phone publishes bounded, sequenced measured clouds between
state messages; the cockpit assigns each once to a camera exposure within 75 ms, rather than
mixing the entire delay buffer or replaying the latest cloud. Updated phone builds stamp JPEGs with
camera exposure time on the IMU's sensor clock; published poses use that same clock. Frames are
interpolated at exposure time, without depending on client clock synchronization or packet delay.
Old unstamped streams retain approximate arrival-time alignment. Calibrate the camera and mounts.

SLAM also consumes each camera observation once. Stamped phone JPEGs use exposure identity/time;
legacy JPEG and WebRTC sources use decoded/presented frame identity and approximate arrival time.
Between images, IMU prediction, range ingestion and navigation continue. KLT buffers change only
for a fresh image; visual velocity uses the image-to-image interval and yaw integrated over that
interval. Stale images (over 250 ms), clock changes and long gaps cannot become large visual
motions: tracking is reseeded. Backwards or repeated exposure times are rejected without
replacing KLT's current image. Map reset drops the old decoded image and any pre-reset decode.
Speculative camera rays are inserted only with a fresh image, never repeatedly at newer poses.

`tests/visual_frames_test.cjs` covers 15 Hz images on 60 Hz control, exposure intervals,
integrated yaw, missing/stale images and clock/enable resets. `tests/phone_camera_freshness.cjs`
uses real stamped/ordinary JPEGs, an isolated relay and the production brain page. Repeated JPEGs
run KLT once while IMU prediction continues; exposure timing, stale rejection and reset pass.

Visual odometry, measured-point colours and the ToF image overlay now share the same
calibrated lens/mount model. Independent horizontal/vertical resizing, lens distortion,
mount yaw/pitch/roll and body tilt are applied consistently. Estimated pitch/roll are sampled
at each exposure, with a one-tick gyro prediction for the newest estimate. Changing calibration
reseeds visual tracks; the range/attitude filter update order is preserved.

`tests/vo_projection_browser.cjs` projects known points using independent rotation matrices
and lens equations. It checks ground recovery, pixel projection, ideal translation versus
tilt-only motion, ToF overlay and calibration changes. Errors are below 1e-5 m / 1e-6 pixels;
these are geometric controls, not image-tracker or physical-calibration accuracy claims.

The 20-second `tests/camera_cadence_bench.cjs` has a 15 Hz camera, 50–66 ms delay, dropped
frames and a one-second outage. All 30 Hz rows follow the same controlled trajectory with
lidar as the only range source; the fixed projection is a benchmark-only prior implementation.

| Observation / projection / fusion | Pose RMSE | Velocity RMSE |
| --- | --- | --- |
| Repeated images, fixed projection, confidence filter | 1.29 cm | 1.90 cm/s |
| Fresh images, fixed projection, confidence filter | 0.98 cm | 0.93 cm/s |
| Fresh images, shared calibration, confidence filter | 0.99 cm | 0.86 cm/s |
| Fresh shared calibration, former median fusion (A/B control) | 1.14 cm | 2.31 cm/s |
| Shared calibration, known tilt, confidence filter (diagnostic only) | 1.15 cm | 0.68 cm/s |

These results include the fractional-template KLT fix. Previously the old patch was rounded
while the new patch used the fractional feature position, accumulating drift. The independent
known-image-translation test (`tests/tracker_subpixel_browser.cjs`) reduced mean endpoint error
from 3.26/3.33 pixels to 0.058/0.046 pixels after 11 fractional translations, with at least 39
long-lived tracks per moving case. Stationary images retain zero error. Template and gradient
patches share the fractional centre and use three reusable 25-element arrays.

Fresh runs process the 268 unique images once, versus 598 repeated-image updates. A matched
former-fusion control retains the original upper-median and fixed variance; the production
confidence filter with centre-aware calibration reduces velocity RMSE from 2.31 to 0.86 cm/s
and pose RMSE from 1.14 to 0.99 cm. It accepts 216 observations, rejects 48 for broad velocity
spread and one for local support, and has three with too few tracks. It does not certify any track as floor. The known-
tilt diagnostic is never a production input. A 60 Hz sensitivity case processes 269 images
once and scores 0.98 cm pose / 0.88 cm/s velocity RMSE. It is not a matched 30/60 Hz trajectory
comparison or actual-phone performance evidence.

### Confidence for visual motion

`visual-velocity.js` uses a median and robust spread instead of treating any four apparent
ground tracks as a velocity measurement. It rejects broad or mixed motion, requires inliers
on at least two horizontal image buckets and two proposed depth bands, and gates implausible
innovations against predicted velocity uncertainty. Spread increases measurement variance;
adding many corners cannot divide away shared plane/attitude uncertainty. A coherent wide
object can still pass: this is motion filtering, not semantic floor recognition or dense depth.

`tests/visual_velocity_test.cjs` covers distributed motion, isolated outliers, mixed motion,
a local object, depth leverage, innovation and correlated uncertainty. The browser integration
control projects physical ground points, proves accepted forward/reverse motion changes the
filter, and proves rejected local/mixed/spike input preserves IMU/prior prediction. Decision
counts and the last observation's age are published to cockpits; repeated images cannot add
confidence decisions, and map resets clear them. Real JPEG tests exercise that accounting.

Simulation accuracy scores are versioned. The current evaluator uses native single-sample
truth images and pixel-centre/world-XY scoring. Historical paint/floor scores below predate
those corrections; current results and limits are recorded in the final two sections.

## Applying camera calibration

Solve the camera calibration at `/calibrate.html`, then choose **Apply to phone**. The phone
stops driving, clears the map and saves the lens/mount values. Live cockpits use the calibration
published by that phone rather than an unrelated browser-local value. Simulator mode retains
its own calibration. Copy/JSON export remain available. Applying a previously saved result
does not require reloading the board detector; synthetic calibration mode cannot apply to a phone.

`tests/phone_camera_calibration.cjs` uses the real Apply button, separate browser storage,
a fake phone and an isolated relay to verify acknowledgement, immediate neutral, map reset,
phone persistence/restart, invalid-data rejection and live painting synchronization.
`tests/camera_calibration_test.cjs` checks bounded numeric transport and invalid saved-data
fallback. No physical device was reconfigured; camera/mount measurements still need hardware
validation. A saved calibration is not proof that those measurements are accurate.

Phone map resets and pose-graph revisions discard old world-anchored colours, including manual
optimization without a new loop-closure count. A map-frame
identifier also invalidates colours across reconnects/restarts. Simulator
colours follow the local SLAM keyframes. Capture folder/zip exports remain available for offline
experiments, containing measured points and posed camera frames.

## Frame timing and rendering

JPEGs remain ordinary JPEGs: an APP15 segment is inserted immediately after SOI. Its length field
is 30 (28 payload bytes), payload magic is ASCII `CPV1`, followed by sequence u32 LE, exposure
sensor milliseconds f64 LE, exposure epoch milliseconds f64 LE, one flags byte and three reserved
bytes. Flag 1 means the camera timestamp matches the phone's sensor clock; flag 0 means an
approximate arrival timestamp. Implausible camera clock bases are marked approximate. Recordings
keep their original JPEGs and existing sensor timestamps. The segment adds 32 bytes per image.

Colours annotate XYZ voxels; they never suppress an entire XY column of obstacle geometry.
World-point and colour lookup caches invalidate when observations, anchor membership or corrected
poses change. Navigation geometry remains visible when camera colouring is selected.

Protocol/renderer checks: `tests/frame_timing_browser.cjs`, `tests/map_render_browser.cjs` and
`tests/painting_browser.cjs` (Playwright + Chrome). `FrameStampTest.kt` covers the phone encoder.
The [full Android debug build and all 41 JVM tests](android-build-verification.md) now pass
with JDK 21/Kotlin 2.0.21. Installation and actual hardware timing remain unverified.

## Scene-level evaluation

`tests/painting_quality_bench.cjs` records accepted paint samples against independent rendered
RGB, semantic labels and camera-space depth. `--mesh-geometry` uses a triangle BVH so simulated
range sensors see the same static surfaces as the camera; ordinary SLAM still receives only
range returns and images. `--real-sensors` adds sweeping/delayed/noisy 10 Hz lidar, sparse ToF
updates and the production lidar preparation path. `--oracle-pose` is a diagnostic positive
control and must not be used to claim live mapping accuracy. Outputs and paired renders go to
`runs/painting-quality*.json/png`.

The original analytic sensor shapes disagreed with visible mesh geometry: even the exact-pose
control passed only 77.2% of depth-consistency checks. Tracing the actual meshes raises that
positive control to 99.4%. Estimated poses with realistic timing pass 91.8%, with 1.93 cm pose
RMSE and mean RGB absolute error 4.49/255 on depth-consistent samples. These are controlled
simulator measurements, not proof of phone/hardware performance or user preference.

Before the room-collision/survey-route correction, the direct-source run with shared VL53L7CX 60-degree FoV and D500-only planar pose/loop fitting:
93.2% estimated-pose depth consistency, 1.47 cm SLAM pose RMSE and RGB MAE 4.25/255. It accepts
17,068 samples into 7,686 coloured cells. The matched realistic-sensor exact-pose diagnostic
scores 99.0% consistency and RGB MAE 1.57/255. Both retain all ToF geometry in the 3D map;
front depth points are excluded only from the planar localization fit, which needs a consistent
scan height. Neither result validates inferred floor painting.

`tests/live_painting_quality_bench.cjs` replays the same 30-second source through both legacy
and sequenced phone publication, at three publication phases (0/33/67 ms) with independent
image/state jitter. Source geometry, images and range-SLAM poses are identical; semantic/depth
truth is scorer-only. Camera VO is disabled. With lidar, perimeter and front depth enabled,
the corrected-room survey route retains 4,908–4,912 coloured cells across phases, versus
4,880/4,872/0 in the
legacy path. The poor legacy phase loses lidar clouds when newer perimeter clouds replace
them before publication; this is not a lidar-only result. New-path depth consistency is
94.66–94.67%, RGB MAE 3.94–3.96/255 on depth-consistent samples, and source pose RMSE 1.10 cm.
It fixes timing-dependent coverage collapse without materially changing accuracy. This differs
from the longer direct-source benchmark above and is not evidence of solved depth accuracy.

## Click-to-drive validation

Navigation now reports `arrived`, `arrived-adjusted`, `stopped-short`, `unreachable` or `rejected`.
Exhausting correction attempts does not imply arrival. An occupied requested point may move to a nearby
point where the footprint fits (up to the existing 60 cm search limit); the cockpit displays both
markers and the displacement, including in the phone-driven replica. If no such point exists,
the command stops and reports rejection. A 3D click through an occupied voxel or above the
horizon is rejected instead of being projected onto distant floor. Picking is independent of
camera-colour display settings. E-STOP remains latched until its release control is used.

Stationary plans turn the wheels before engaging a gear. Final corrections use 4 cm primitives,
a 2 cm state lattice/tolerance and a shorter tracking lookahead. Browser tests exercise the
actual pointer handler, replacing a goal while moving, cancellation, dragging, E-STOP, invalid
targets, geometry picking, outcome replication and reset behavior:

```sh
node tests/navigation_browser.cjs http://127.0.0.1:18081/
node tests/browser_bench.cjs 'http://127.0.0.1:18081/navbench.html?physics=1&lidarReal=1&geometry=mesh&sensors=d500,tof4&laps=1&timeout=75' runs/navigation-current.json
```

The fixed synthetic routes retain the existing 15 cm requested-goal success gate. Analytic
circle-clearance scores can disagree with the mesh/physics contact model. Held-out routes,
dynamic obstacles, loss of localization and device tests remain necessary.

The latest controller removes the point-robot grid fallback and clears stale plans after search
failure. It retries while stopped and reports unreachable after bounded failed searches. A
second curvature-constrained state lattice can recover from discretization failure. A short
escape grace covers one quantized cell diagonal; it does not permit moving deeper into an
obstacle or indefinitely following a wall with insufficient clearance. The coarse Dijkstra
graph is a heuristic, not a hard reachability gate for continuous vehicle poses.

Goal connectors are now sampled, footprint-checked steering arcs. The previous connector could
append a sideways chord labelled straight steering; independent arc-continuity tests detect it.
Short parking segments track curvature, heading and lateral offset instead of only pursuing
an endpoint. They finish their turn before changing gear. Four corrections are allowed at most;
repeated lack of both movement and rotation stops earlier. The isolated firmware/MuJoCo parking
diagnostic passes all four forward/reverse turn combinations (1.7–2.1 cm final error). It uses
exact poses to isolate control and must not be claimed as live localization accuracy.

The `room-solids-v2` simulator shares 18 furniture/trim cuboids between rendering, mesh ranges,
MuJoCo, and a conservative kinematic/collision-scoring proxy. The box, books and sofa previously
had no physics contacts. Rocks and detailed doorframes retain approximate rock/wall proxies. Direct
contact/range checks are in `tests/room_collision_browser.cjs`. The revised 20-waypoint survey
completes with zero contacts; incomplete surveys are explicitly invalid premapping baselines.

Current results (`suite=furniture`, one survey lap, mesh geometry, realistic sensors):

| Sensors | Arrivals | Physics contacts | Mean requested-goal error |
| --- | --- | --- | --- |
| Lidar only | 11/11 | 1 (0.40 s) | 5.4 cm |
| Lidar + front VL53L7CX | 11/11 | 0 | 2.5 cm |
| Lidar + front VL53L7CX + perimeter | 11/11 | 0 | 2.4 cm |

The front-only configuration's six held-out routes also pass 6/6, no contacts, mean error
2.6 cm. These results use cooperative planning and do not establish full camera-plus-range
navigation: camera VO is disabled in these route benches. The live front-only home route now
passes, but its prior frozen map remains blocked at the unchanged 2 cm margin. Different
braking/search timing changes the trajectory and subsequent measurements; this is not proof
that the original mapping bottleneck has been resolved.

A separate camera-enabled lidar/IMU run (`camera=1&cameraHz=15&cameraDelay=50`) reaches 11/11,
mean requested-goal error 2.8 cm, with two low-obstacle contacts totalling 0.38 s (10/11
contact-free arrivals). Its survey completes without contacts. It observes 4,683 camera frames
once and skips 14,025 repeated-image ticks, reseeding after each test teleport. This extends
the range-only baseline to ordinary rendered images; it does not solve low-obstacle safety.
VO now shares calibrated projection and exposure-time attitude with painting. The velocity
regression in the paired replay remains explicit; geometry consistency alone does not establish
reliable visual floor/obstacle evidence.

Interactive Hybrid A* and its Dijkstra heuristic now yield at approximately 3 ms intervals.
The truck brakes before searching and holds zero throttle throughout. Paused ticks do not
consume the total active-compute budget. Search fields are snapshots; before motion, the
whole path is checked against the latest field, and pose/map corrections trigger a restart.
Cancellation/reset discards pending work; collision recovery cannot replace the same pending
job every tick. Retry budgets of 90/300 ms are spread over ticks instead of blocking one tick.
The route benchmark distinguishes total search compute from a single command call. Current
worst command calls are 10.1–11.8 ms on the desktop host, including synchronous field work;
actual phone performance remains unverified.

`tests/planner_slicing_test.cjs` verifies identical routes and budget accounting, including
heuristic construction. `tests/planner_slicing_browser.cjs` replays the committed blocked-map
fixture and tests zero-throttle search, bounded failure, cancellation, braking, newly blocked
paths, map revision and recovery. Its isolated maximum command call is 4.2 ms versus the
previous 126 ms blocking live retry. The blocked map still stops as unreachable rather than
lowering clearance to get a passing path. `trace=1` retains failure maps and trajectories.

The original task suite is retained. Its south click overlaps the book stack (requested
footprint clearance -7 cm); a separate run stops at an explicitly adjusted target, 13.9 cm
from the click, with no contacts. `suite=furniture` moves only that goal and the subsequent
book-overlapping start to free space. The requested-goal success gate stays 15 cm; arrival
and contact-free arrival counts are separate. This is a different fixture/world version
from older results, not an improvement claim based on moving the test's goalposts.

At an adjusted destination the controller now checks fresh clearance while stopped. If a
new footprint-feasible point improves requested-goal distance by over 3 cm, it plans another
steering-constrained correction within the existing four-attempt budget. Persistent obstacles
still produce an explicit adjusted arrival. This does not remove the book-stack adjustment.

The user's currently described camera-plus-flat-lidar hardware must be separated from
ToF-equipped configurations. Its low-obstacle contacts remain unresolved. Low objects below
a planar scan cannot be assumed absent because the beam passes above them. The optional
measured-depth sensor changes the evidence but does not yet make every route reliable.

## Interactive sensor delivery

The cockpit now shares the benchmark's rolling/delayed lidar and noise model: 450 rays per
revolution at 10 Hz, a 100 ms sweep and 50 ms delivery lag, front depth at 5 Hz, and perimeter
readings at 20 Hz. Range rays use the rendered static meshes. Fresh lidar is prepared using
gyro/speed history before SLAM. Missed delivery slots are skipped instead of being duplicated;
histories and noise state are bounded and reset with the simulation/map. Camera painting queues
returns only when the map's range-frame generation changes. ToF overlays retain the last
measurement briefly for display without mapping it again, then expire. Walking legs remain
range-only models; mesh sensing preserves their returns, but they are not complete visual or
physical actors. Camera rendering still follows the display cadence.

Fresh measured range frames now bypass the speculative camera-mapping rate limiter. A
two-second controlled test delivers/maps 20 lidar, 10 depth and 40 perimeter frames. The
phone preserves measured clouds between 10 Hz state messages, bounded to 12 frames, 2,048
points and 250 ms. Map corrections/epochs invalidate queued world coordinates. Input slots
still deliberately keep the newest packet if delivery outruns the phone tick; per-source
received/overwritten/rejected counters expose this loss. These counters and mapping counts
reset per map; paint-stream counters are cumulative over the page lifetime.

Checks: `tests/sim_sensors_test.cjs`, `tests/sim_sensors_browser.cjs`,
`tests/range_paint_stream_test.cjs`, `tests/range_pipeline_browser.cjs` and
`tests/phone_range_pipeline.cjs`. The latter starts an isolated relay and real brain WebView
JS with a fake phone, verifies packet accounting, unique cloud publication, correction/reset
handling and deliberate overload. A 100-packet perimeter burst mapped one and explicitly
counted 99 overwritten packets. It does not prove lossless hardware delivery or phone performance.

Latest mapping/recovery changes and synthetic validation are in
[observed clearance and trusted traversal](clearance-confidence.md), including source-side
paint queue quarantine and trust-aware footprint reconstruction.

## Experimental floor inference

`tests/ground_flow_bench.cjs` compares existing 160x120 KLT feature tracks to the motion predicted
by a flat ground plane, with a translation gate and a 0.6-pixel residual threshold. It is an
offline feasibility experiment, not enabled in the painter. The classifier receives camera
poses and ordinary images; a separate simulator render supplies semantic floor labels and
camera-space depth only to the evaluator. Neither colour agreement nor a free navigation cell
counts as ground truth. The render uses the actual floor/rug, room and rock meshes.

In the initial deterministic four-path experiment, accepted-track floor precision was 76.7%
for forward motion, 92.8% past a low rock and 100% sideways. Only 7.6–13.9% of tracked floor
features were accepted. Turning in place accepted none, as required. These are feature-track
metrics, not dense painted-area coverage. Camera poses were exact, so this is an optimistic
test; real pose error, lighting and timing remain additional sources of error. The object
false positives are too frequent to enable speculative floor painting. Multi-frame consistency,
depth checks and boundary handling need evaluation before a floor layer is exposed.

Run `node tests/ground_flow_bench.cjs http://127.0.0.1:8080` with Playwright and Chrome. It writes
all counts, temporal colour errors and depth errors to `runs/ground-flow-results.json`.

The evaluator now fixes **all** single-pair and multi-frame decisions before rendering truth,
including candidates that fall on unknown/background pixels. The stricter count gives 91.2%
precision past the low rock (rather than the initial 92.8% that omitted two background samples).
A separate `referenceFloorOnly` render reveals the real floor/rug RGB behind objects, preserving
scene shadows. This scores the colour that would actually be smeared onto the floor, rather
than assuming that matching colours between consecutive camera frames proves correctness.
Single-pair floor-reference RGB mean absolute errors are 12.4, 8.6 and 4.9 on a 0–255 scale
for the forward, low-rock and sideways routes respectively.

`GroundFlowEvidence` is an experimental, bounded 12-observation track classifier. It requires
8 cm of translation, consistency with one fixed floor point, and enough parallax to distinguish
surfaces 2 cm above/below that plane. It passes independent ideal-track positive/negative tests
(`node tests/ground_flow_test.cjs`), but **accepts no tracks** on the four rendered routes.
That is zero coverage, not perfect precision or a usable floor painter. It remains disconnected
from production. Improving tracking, local plane estimates and measured depth support must
produce useful held-out coverage as well as high precision before enabling floor painting.

## Replacement front 8x8 ToF

The legacy front single-distance reading is **not** expanded into 64 fake measurements.
The confirmed replacement is **VL53L7CX**, selected by default in `tof8_config.h` and both build
paths. Install the official `STM32duino VL53L7CX` library, alongside the sketch's existing
dependencies. A VL53L5CX driver remains available with model 5; model 0 keeps the original
single-zone front sensor. With arduino-cli:

```sh
firmware/build.sh                   # VL53L7CX; TOF8_MODEL=5 selects VL53L5CX
```

This compiles but does not flash. `firmware/build.sh --upload` remains an explicit hardware step.
PlatformIO includes the VL53L7CX library. For VL53L5CX, add `-DCARPRESENCE_TOF8_MODEL=5` and its
matching STM32duino library. Existing VL53L1X/VL53L3CX dependencies remain required by the sketch.

The selected driver starts after the perimeter sensors have been readdressed, uses I2C 0x35,
and samples 64 zones at 5 Hz. It chooses the nearest fully valid target (ST status 5) per zone.
No-target, bad-range and merged-target readings are not inserted into the map. Sensor failure
takes the new sensor offline without requiring it for the rest of the mapping pipeline.

The optional BLE characteristic is `c7d42a10-53a5-4b78-9a6b-0808a1b2c3d4`. One 202-byte `T8`
v1 notification carries:

| Bytes | Field |
| --- | --- |
| 0..1 | `0x54 0x38` |
| 2 | Version 1 |
| 3 | Frame sequence (wraps at 256) |
| 4..7 | ESP32 `millis()`, little-endian u32 |
| 8..9 | Field of view in hundredths of a degree, little-endian u16 |
| 10..137 | 64 little-endian u16 distances in millimetres |
| 138..201 | 64 ST target statuses |

Zones are **top-left first, row major, looking out of the sensor**. The firmware's configurable
column/row flips and quarter turns correct the optical/board orientation. Verify this with a
hand at all four corners before collecting a map. The ST example reverses each raw row; the
default column flip follows that convention. Do not interpolate the 64 measurements into a
fictional dense depth image, particularly across object boundaries.

The Android app subscribes only if the negotiated BLE MTU can carry the complete frame. It maps
the ESP32 timestamp to the existing phone sensor clock and publishes `tof8x8` JSON with
`data: {seq, xiaoMs, t, fovDeg, distancesMm[64], status[64]}`. The WebBluetooth bridge supports
the same optional characteristic. Existing firmware without it still connects normally.

The brain consumes each depth frame once, drops stale frames, and uses the lidar's planar
motion history to compensate timestamped depth frames for translation/yaw. Pitch/roll use the
current attitude estimate. Valid zone points then enter SLAM and measured point painting.
The same path is supported by the simulator and recorded-run replay.

Use the cockpit's **8x8 ToF alignment** controls while holding the truck still at a flat target.
They adjust yaw, pitch, height trim and FoV. **Calibrate** sets pitch and height trim by itself:
with the truck still on flat, open floor it collects 15 frames (3 s), takes each zone's median,
finds the floor as the plane through the most zones (facing up within 25°), and searches the pitch
that makes those zones flattest in the levelled frame the mapping uses (the body's IMU pitch and
roll applied, so a body sitting nose-down on its suspension isn't read as sensor tilt). The height
trim follows. It refuses a moving truck, a tilted one (over 6°), too few floor zones or rows, and a
floor that doesn't fit a plane (over ±10 mm), and warns if the sensor leans sideways by more than 2°
(not modelled). Yaw can't be seen in a floor and stays manual. `tof8caltest.html` checks it on
synthetic frames (`python3 tests/mapping_bench.py --page tof8caltest.html`). On the real truck these settings are sent to the
phone, persisted there and applied after clearing the map. Reset restores automatic sensor FoV.
Set the actual mount position in `vehicle-spec.js`. The physical driver, board orientation and
calibration still need bench verification. The [stationary collection checks](live-tof-calibration.md#stationary-floor-calibration-collection)
also reject reported motion during capture, changing body attitude, stale phone state and
replayed frames; a rejected run preserves the previous calibration. The [Android debug build](android-build-verification.md)
is verified; physical firmware behavior remains part of the vehicle trial.


### Fractional tracking and floor evidence diagnostic

After the fractional-template fix, the same rendered floor-flow routes score single-pair
precision 91.2% forward, 90.4% past the low rock and 96.2% sideways. Tracked-floor recall is
10.2%, 19.7% and 7.7%; floor-reference RGB errors are 7.0, 9.8 and 4.8/255 respectively.
Forward improves but the other precision scores regress; this is not a uniformly better
floor classifier. Multi-frame evidence still accepts no tracks. Rejection counters now show
that 520/408/757 candidates fail the floor residual check, while only four low-rock candidates
reach and fail the parallax test. Turning-only candidates stop at the baseline gate. This
locates the remaining problem before any painting is enabled; thresholds are unchanged.

The complete post-fix camera-enabled lidar/IMU navigation suite reaches 11/11 goals, but mean
final error increases from 2.8 to 5.7 cm and contact-free arrivals fall from 10/11 to 9/11.
Four low-obstacle contacts total 0.68 s versus the prior 0.38 s; the survey remains contact-free.
`runs/navigation-subpixel-vo-lidar.json` records the regression. The correctly sampled tracker
is a foundation for fixing visual fusion, not evidence that navigation is ready for release.

### Confidence-filter validation

The camera-enabled lidar/IMU furniture suite with confidence filtering reaches 11/11 goals,
mean final error 5.5 cm. Contact-free arrivals recover from 9/11 to 10/11; two south-corridor
contacts total 0.35 s versus the preceding 0.68 s. The survey completes 20/20 without contact,
with 4.3 cm final pose error. This still does not recover the earlier 2.8 cm mean final error
or resolve the low obstacle. Max desktop control call is 11.9 ms. A separate camera-enabled
lidar/front-VL53L7CX held-out suite reaches 6/6 goals without contact, mean error 4.3 cm; the
front sensor is prospective, not fitted current hardware. See runs/navigation-visual-confidence-
lidar.json and runs/navigation-visual-confidence-tof-heldout.json.

Run `node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo` to score the
live painter with visual motion active. This uses 10 Hz images delayed 50–66 ms for tracking,
all three measured range sensors, independent depth/RGB scoring, network delay/jitter and three
state publication phases. The stream retains 4,846-4,849 coloured cells, depth consistency
95.17%, median depth discrepancy 1.22 cm, RGB MAE 3.43-3.47/255 on depth-consistent samples;
source pose RMSE is 1.06 cm. The old latest-cloud control still paints zero cells at one phase.
300 camera frames are consumed once, 255 accepted for visual velocity and 38 rejected for
broad/mixed motion (seven have few tracks). This extends painting validation to camera-based
localization; it does not prove lidar-only paint quality, inferred floor, physical calibration
or universal user preference. The range-only control remains the default benchmark mode.

Add `--lidar-only` for the user's current camera-plus-flat-lidar configuration. In that separate
camera-VO run, 300 lidar frames are mapped with zero front/perimeter frames. Across three state
phases it retains 1,316 coloured cells, scores 99.36-99.37% depth consistency, 1.08 cm median
depth discrepancy and RGB MAE 1.81-1.85/255 on consistent samples; source pose RMSE is 0.99 cm.
Coverage is much sparser than with 3D ToF: these are measured scan-plane surfaces, not a dense
floor or full 3D reconstruction. The source simulator still samples unused perimeter data for
its cadence diagnostics, but sensor gates exclude it and the benchmark asserts zero mapped
front/perimeter frames. Results: runs/live-paint-quality-camera-vo-lidar-only.json.

## Evaluator integrity and perspective-aware floor patches

Current outputs record `truthVersion: native-single-sample-v2` and `scoringVersion:
pixel-centres-v3` (floor inference uses `pixel-centres-world-xy-v3`). Earlier truth images
passed encoded depth through antialiased default-framebuffer resolve and Canvas resizing.
Blending RGB bytes is invalid for packed depth and creates intermediate semantic labels.
Truth now renders into a reusable single-sample RGBA8/depth framebuffer at the requested
resolution and copies bytes directly into ImageData. Ordinary RGB rendering is unchanged.

`tests/truth_render_browser.cjs` compares truth with independent CPU triangle intersections
at two poses and four sizes, including 127x79. Labels are exactly 0/128/255. Depth stays within
1.5 mm of the CPU envelope over the reported raster subpixel grid (this device reports four
bits). Pixel-centre depth alone can select a different surface at a silhouette, so that
quantization is reported rather than hidden in a looser absolute-depth tolerance. Eight
before/after RGB controls are identical. This verifies the evaluator, not physical sensors.

Scorers now respect pixel centres when resizing feature locations and sampling the reference.
For inferred floor, colour is compared with the actual floor surface at the proposed WORLD XY,
using a scorer-only vertical floor-mesh intersection and floor-only RGB render. Comparing the
same projected camera pixel could hide misplaced colours. Missing references are counted
separately. Floor-only RGB controls compare interior floor; antialiased object-edge colours
are reported separately because those pixels genuinely blend surfaces in the ordinary camera.

Before the production pixel-centre fix, the corrected measured-paint replay scored 99.37-99.38% depth consistency / 2.42-2.44 RGB MAE
for camera plus lidar, and 95.32-95.33% / 4.01-4.10 for all three range sensors. Cell counts and
source poses were unchanged at that checkpoint. Those differences from prior percentages came from evaluator
corrections, not improved live painting. That oracle-pose/mesh/real-sensors diagnostic scored
99.72% depth consistency, 0.72 cm median depth discrepancy and RGB MAE 2.50/255; truth pose is
never a production input. Old percentages must not be compared as algorithm gains.

`GroundPatchEvidence` is a disconnected experiment. It stores up to 48 textured 5x5 reference
patches, warps them through competing proposed planes (-4 to +12 cm), and compares normalized
appearance over translated views. It needs at least 8 cm baseline and three separated views,
distinguishable +/-2 cm alternatives and a fitted height near ground. Fitted millimetre-scale
height is preserved rather than flattened, because grazing rays amplify small height errors.
Inputs are ordinary grayscale, image features, calibration and camera poses; labels, mesh
intersections and floor-reference colours are evaluator-only. Analytic plane controls verify
floor, small rug height, brightness changes, raised/lower surfaces, occlusion and insufficient
motion. Correct pixel-centre calibration also recovers sparse tracks in the older KLT-based
multi-frame filter: its previous zero coverage was partly a coordinate mismatch.

Current patch results with exact camera poses:

| Route | Accepted / true floor | Unique floor tracks | Mean depth error | World-XY RGB MAE |
| --- | --- | --- | --- | --- |
| Forward | 16 / 15 | 5 | 1.32 cm | 9.0/255 |
| Past low rock | 20 / 20 | 4 | 1.44 cm | 5.9/255 |
| Sideways | 15 / 15 | 4 | 0.42 cm | 6.7/255 |
| Held-out reverse | 5 / 5 | 2 | 3.95 cm | 24.5/255 |
| Held-out doorway | 10 / 10 | 5 | 0.17 cm | 0.0/255 |
| Held-out translate/turn | 13 / 13 | 4 | 0.49 cm | 2.8/255 |
| Held-out slow travel | 8 / 7 | 4 | 1.46 cm | 26.7/255 |

Book approach and both rotation-only controls accept none. Counts include repeated observations
of each patch; they are not dense area coverage or independent trials. Two routes admit an
object patch, so this fails the 99% precision target even before real pose error. The held-out
pose-jitter control (2 mm position / 0.0035 rad angle amplitudes) retains only three observations
from two tracks, with RGB errors 57.8 and 23.0/255. These are deterministic perturbations of
known poses, not an end-to-end SLAM accuracy test. The experiment remains disabled in mapping,
navigation and painting. Better plane/pose estimates,
measured depth support and useful held-out coverage are required before enabling it.

Run `node tests/ground_flow_bench.cjs http://127.0.0.1:18081`, then add `--heldout` and optionally
`--pose-jitter`. `--legacy-pixel-corners` retains the earlier uncorrected inference coordinates
as an explicit diagnostic control; scorers always use correct pixel centres. JSON outputs in
runs/ground-flow-results*.json include reference misses, false positives, depth, colour and
compute costs. These results supersede earlier floor scores. Production painting/navigation gates are unchanged.

## Production pixel-centre alignment

The live model now uses integer pixel centres throughout (OpenCV/ImageData). Estimated native
principal points are ((width-1)/2,(height-1)/2); measured calibration values are preserved.
Resizing uses (principalPoint+0.5)*scale-0.5. Calibration mount fitting, visual odometry, measured
colour sampling and undistortion share this rule. Undistortion handles the final row/column
without shifting or blending outside the image. KLT and ToF overlays convert centres to Canvas
coordinates only when drawn. Current code identifies `opencv-pixel-centres-v2`.

COLMAP and the exported NeRF formats use image-corner intrinsics, so only the export adds 0.5
to cx/cy. capture.json labels the native/export conventions explicitly. This follows the
[COLMAP calibration convention](https://colmap.github.io/faq.html#using-calibration-from-opencv-kalibr-or-other-tools)
and [Nerfstudio ray generator](https://github.com/nerfstudio-project/nerfstudio/blob/main/nerfstudio/cameras/cameras.py).
Existing measured lens values are not shifted on load, and old datasets are not rewritten.

`tests/camera_pixels_browser.cjs` compares projected fiducials with actual Canvas resizing at
three sizes, including anisotropic reduction and enlargement. Maximum centre error is 0.044
pixels versus 0.56 for the old control. Pure tests cover off-centre resize round trips,
independent polynomial distortion on an image ramp (<=0.5 intensity quantization), exact
identity edges and actual binary/JSON dataset exports at a resized frame size. Calibrated VO,
ToF overlays, Apply-to-phone persistence/synchronization and measured-paint browser checks pass.

Using the same scorer/route as the prior checkpoint, camera/lidar paint RGB MAE falls from
2.42-2.44 to 1.81-1.85/255, depth consistency stays 99.36-99.37%, and retained cells rise from
1,295-1,298 to 1,316. With all range sensors, RGB MAE falls from 4.01-4.10 to 3.43-3.47/255,
while depth consistency falls slightly from 95.32-95.33% to 95.17% and source pose RMSE rises
from 1.02 to 1.06 cm. These are image-sampling gains with mixed geometry effects, not a blanket
mapping improvement. The matched 30 Hz camera replay scores 0.99 cm pose / 0.86 cm/s velocity
RMSE, versus the prior 1.05 / 0.90. No inferred floor is enabled.

The quiet camera/lidar navigation repeat reaches 11/11 goals, 10/11 contact-free, mean final
error 4.8 cm and two contacts totalling 0.37 s. A preceding run with concurrent replay browsers
reaches only 10/11: corner-pocket stops short after four corrections, with 12.7 cm true error
but no reported arrival. The requested 15 cm gate is unchanged. Both outcomes are retained in
runs/navigation-pixel-centres-{lidar,trace}.json; the trace run is the quiet repeat. Timing and
outcome sensitivity under load need work; neither proves real-phone performance or resolves
low-obstacle sensing. No physical device was calibrated or driven.

The post-fix camera/lidar/front-VL53L7CX held-out suite reaches 6/6 goals without contact,
mean true final error 4.4 cm. The future front sensor remains separate from current hardware.
The post-fix oracle-pose paint diagnostic scores 99.72% depth consistency, 0.72 cm median depth
discrepancy and RGB MAE 1.23/255, versus 2.50 before this production change under the same scorer.
It isolates sampling/geometry correctness; it does not establish physical-device accuracy or
navigation performance. Its desktop render p95 is 3.2 ms painted versus 3.0 ms height-only,
with paint-update p95 16.6 ms at 10 Hz. Phone costs and user preference remain unverified.

## Complete map publication and visual review

Map publication now derives its crop from observed occupancy, ground heights and occupied
voxel columns, independently of GUI rendering. Previously MAP1 used display/explored bounds:
a hidden phone could omit far measured surfaces until a later view update or rebuild. In the
regression fixture, two measured obstacles 2.5 m from the stationary vehicle became zero received
voxels; 56 occupancy cells and one ground-height cell were omitted. The new packet preserves
both obstacles, all known cells within transport quantization and the ground sample. It also
survives a 4 m rolling-grid shift, rejects clicks through received obstacles, clears on reset,
and rejects malformed packets before replacing local storage. The decoder initializes replica
storage itself; callers cannot silently decode into the local VoxelMap representation.

Observed bounds are cached by map version and rolling origin, and local fit/rebuild bounds use
the same evidence. The MAP1 layout is unchanged. Since the crop now covers observed data,
metres of unknown grid padding are removed: the fixture packet is 51,224 bytes, versus 102,024
with padding (the old clipped packet was smaller because it lost evidence). The current replay
publishes at most 68,900 bytes with lidar and 81,832 with all range sensors; mean desktop encode
work is about 0.7 ms per 1 Hz map publication. Physical phone/network costs remain unverified.

The live-paint benchmark now explicitly uses the actual cockpit replica and asserts that each
phase receives the entire latest voxel snapshot. The earlier setup populated replica fields on
a local VoxelMap, so its height rendering was empty; earlier numeric point-colour scores did
not validate the displayed geometry. Current lidar replay receives 1,201 occupied voxels versus
351 with the clipped publication. It retains 1,287-1,290 coloured cells, scores 99.46% depth
consistency, median depth discrepancy 1.08 cm and RGB MAE 1.74-1.79/255 on consistent samples.
All-range replay receives 2,819 voxels, retains 4,565-4,572 coloured cells, scores 95.88-95.89%
depth consistency and RGB MAE 3.39-3.43/255. Source trajectories/pose errors are unchanged. Full
map evidence lets the existing occlusion check reject more paint; fewer colours alone would
not prove better quality. Counts, consistency and publication-phase stability are separate.

`--screenshots` saves painted/height PNGs after settling Auto Fit and freezing the same camera.
The complete depth silhouette survives colour toggling (zero missing geometry pixels in both
sensor configurations). Unpainted voxels now use a neutral blue-grey in camera mode, with a
small legend, instead of unrelated height-ramp colours competing with camera RGB. The badge
reports both map and coloured samples. This changes display styling, not occupancy or safety.

Run `node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --lidar-only --screenshots`.
The pair is runs/live-paint-quality-camera-vo-lidar-only-{painted,height}.png. Repeat without
`--lidar-only` for the prospective three-sensor map. Short render timings are diagnostic: the
height-first sample includes an approximately 60 ms outlier, so it does not establish a general
rendering speed advantage. These images support user review, not a universal preference claim.

`tests/map_publication_browser.cjs`, existing geometry/cache and real cockpit click/cancel/
E-STOP tests, isolated fake-phone range publication and HTTP/protocol/relay checks pass. gjs
remains unavailable; that check is skipped. The full camera/lidar click-drive suite still
reaches 11/11 goals, 10/11 contact-free, mean final error 4.8 cm, two contacts totalling 0.37 s.
A separate 120 s autonomous-exploration test stops after a failed frontier, with low-obstacle
contacts and long inactivity. That failure is retained in runs/exploration-observed-map-final-
lidar.json and still needs recovery/target-selection work. Navigation is not fully solved.

## Exploration target recovery

Failed exploration goals now brake and defer selection to the next control tick rather than
leaving exploration enabled with autonomy inactive. Rejected, unreachable and stopped-short
targets are excluded within 40 cm for 60 seconds of control time (at most 32 world-coordinate
records). Loop-return targets use the same exclusion. Three contacts at a target also exclude
it. This does not relax footprint clearance or enable a point-robot fallback. Manual clicks,
cancel and E-STOP retain their stopping behavior; replacing exploration with a manual goal
discards pending exploration selection.

The simulator-room fallback coordinates are removed. With no frontier, patrol can revisit
previously observed keyframe poses. If neither is available, exploration reports "No exploration
targets available" and stops. A request before the first map scan waits stationary for up to
three seconds, checking at half-second intervals. The first test without this startup wait
stopped immediately and drove zero metres; it is retained in runs/exploration-recovery-lidar.json.

The corrected camera/flat-lidar, mesh-geometry, physical-simulation 120-second repeat
(runs/exploration-recovery-startup-lidar.json) drives 15.6 m through nine target selections,
with zero inactive time, two stalls totaling 8.5 s and one contact. The previous final-map run
drove 4.1 m with about 81 s inactive and four contacts. The route changed, so this is evidence
of continued exploration, not a matched-route collision-rate claim. The new run has no path
search failures; deterministic browser controls separately verify rejected/unreachable target
skipping, bounded exhaustion, braking, startup timeout, world-coordinate cooldown and cancel/
manual replacement. Existing real cockpit click/cancel/E-STOP checks also pass. Contact and
stall behavior remain unresolved; no physical-device performance is established.

## Retiring paint on cleared surfaces

Paint previously outlived the occupied geometry indefinitely. The voxel map now records cells
that held measured endpoints and subsequently accumulated free-space log odds of -0.75 or
lower (quantized -12). Paint is retired only when its current, corrected anchor position falls
in such a cell and no occupied voxel survives in its 3x3x3 neighborhood. This allows one cell
of registration error (5 cm XY, 4 cm Z). Unknown space, a single contradictory scan and rays at
unrelated heights do not retire paint. A higher lidar beam cannot erase a low ToF sample.
The neighboring-cell allowance can retain a ghost close to surviving geometry; it is a bounded
uncertainty allowance, not complete dynamic-scene reconstruction.

Retired accumulator entries are compacted and removed from the cell index. New geometry at the
same position starts fresh colour evidence instead of inheriting an old object's RGB. Cached
world points and colour lookup invalidate with the accumulator version. Reconciliation happens
after paint insertion and on rendering/export, so delayed JPEGs cannot immediately resurrect
paint in still-cleared cells. This does not change occupancy or navigation clearance.

Cleared-cell addresses follow rolling-grid shifts and are reset with the map. MAP2 retains the
68-byte MAP1 header/body layout and appends a little-endian uint32 count followed by uint32
voxel addresses `(gy*GRID_DIM+gx)*Z_DIM+gz`. The magic is MAP2; maps without cleared cells still
use MAP1. New decoders accept both, rebuild occupied-neighbor membership, and validate the exact
payload length and every cleared-cell address before changing storage. Update the phone and
cockpit assets together: old readers do not recognize MAP2. A full snapshot avoids depending on
delivery of a transient deletion event. No additional mapping process is introduced.

`tests/paint_retirement_browser.cjs` covers real 3D ray carving, local/replica parity, preserved
low/unknown/adjacent surfaces, new-object colour, corrected anchors, rolling shift/reset,
malformed/truncated MAP2 and actual camera projection followed by a delayed stale return.
The existing MAP1 publication, cockpit painting and HTTP/protocol/relay checks pass; gjs remains
unavailable. Camera/lidar and prospective all-range replays use matched estimated trajectories,
ordinary images, three publication phases and scorer-only truth. `--keep-cleared-paint` disables
retirement only as an explicit diagnostic control and writes a separate `-keep-cleared.json`.

The replay now also scores the FINAL weighted retained points in their latest observation
view, selected by observation history rather than best truth agreement. Earlier depth/RGB
scores measured incoming individual observations; they did not verify accumulated points.
Offscreen and unknown-reference counts are separate. These two metrics must not be compared
as if they measured the same samples.

| Configuration | Retained cells, control -> cleanup | Retained depth consistency | Retained RGB MAE, control -> cleanup |
| --- | --- | --- | --- |
| Current camera/lidar | 1,287-1,290 -> 1,254-1,257 | 98.05-98.15% -> 98.41-98.51% | 1.91-2.03 -> 1.84-1.96/255 |
| Prospective front/perimeter + camera/lidar | 4,565-4,572 -> 4,428-4,435 | 87.29-87.33% -> 89.27-89.31% | 8.04-8.11 -> 7.97-8.04/255 |

About 97% of cells remain in both configurations. An initial exact-cell-only variant removed
roughly a third of the lidar colours, including many within the scorer's geometry tolerance;
the current neighboring-surface check addresses that excessive removal. The retained all-range
cloud still has view-depth/color discrepancies that need investigation; the following surface
diagnostic separates physical surface error from grazing-view depth discrepancy. Improved
incoming-observation scores alone do not establish satisfactory painting.

Current map messages peak at 70,784 bytes for lidar and 84,724 with all range sensors, versus
68,900/81,832 before cleared-cell transport. Desktop mean encoding remains about 0.6-0.7 ms;
paint-update p95 is about 1.5-1.7 ms in these replays. Matched frozen screenshots lose zero
pixels of the measured depth silhouette. Short rendering samples still include height-first
outliers and do not establish a speed advantage. Physical phone/network costs and user preference
remain unverified. Commands and outputs are the existing live-paint-quality-camera-vo[-lidar-only]
replay artifacts, with `--screenshots` for image pairs and `--keep-cleared-paint` for controls.

The current camera/lidar furniture click-drive repeat still reaches 11/11 goals, 10/11 without
contact, with mean true final error 3.5 cm. Two low-obstacle contacts total 0.37 s; these remain
unresolved. Maximum desktop command call is 8.3 ms and mean SLAM work 0.62 ms. This timing sample
does not establish phone performance. The colour/geometry renderer and isolated phone range
pipeline also pass (28 lidar, 15 depth and 51 perimeter frames mapped without ordinary loss;
the deliberate 100-frame burst maps the latest frame and counts 99 overwrites explicitly).

## Separating surface geometry from grazing-view paint error

The latest-observation depth test remains useful for projection/visibility, but its failure
rate is not the fraction of points far from a real surface. In the prospective all-range
phase-0 replay, 467 of 468 retained view-depth failures are already present in the latest raw
return; only one is introduced by averaging within a colour cell. Of those failures, 423 are
near floor height and 439 lie within 1 cm of an actual mesh surface. A point 5 mm above a floor,
seen from a 7 cm high camera a metre away, can differ from its camera ray's floor intersection
by over 7 cm. Flattening everything or replacing colour averaging based on this percentage
would target the wrong problem.

`tests/surface-score.mjs` independently computes the closest point on finite scene triangles,
using the simulator BVH only to prune distant boxes. This scorer is served solely by a
Playwright route; it is not a production module and never supplies SLAM or the painter with
truth. Analytic tests cover triangle faces, edges, vertices, repeated/collinear vertices,
rigid transforms, multiple BVH leaves, empty scenes and the grazing-floor example. The actual
weighted cloud is scored at the same three publication phases as before. Every retained point
must be accounted for. Empty legacy-publication negative controls report null surface accuracy,
not perfect accuracy; the current stream must retain useful RGB support.

Both geometry measures remain in the output under retainedScoringVersion
`latest-observation-plus-nearest-surface-v1`. Surface RGB compares the accumulated colour with
the ordinary camera image at the closest actual surface location in its latest observation
view. An independent scene ray tests visibility of that location; occluded, offscreen and
missing references are counted separately. This corrects the location of the colour reference,
not the production point. Nearest-surface distance does not by itself prove correct placement
along a surface, and nearest image-pixel RGB still contains ordinary rendering/sampling error.

Current phase-0 diagnostics (identical production code/route; these are new measurements,
not algorithm improvements):

| Configuration | Retained points | Median / p95 surface distance | Within 2 cm / 4 cm | Surface RGB MAE |
| --- | --- | --- | --- | --- |
| Current camera/lidar | 1,254 | 1.30 / 3.60 cm | 991 / 1,228 | 2.05/255 |
| Prospective front/perimeter + camera/lidar | 4,435 | 0.60 / 2.54 cm | 4,086 / 4,401 | 6.50/255 |

The prospective cloud improves physical surface-distance coverage but remains worse in colour.
Its visible-surface RGB breakdown is 11.57/255 for 1,608 floor samples, 3.09 for 2,285 wall
samples and 5.15 for 254 rock samples; 222 surface references are occluded, 57 offscreen and
nine unknown. This directs the next production investigation toward depth/height uncertainty
in floor colour projection and boundaries, rather than indiscriminately deleting ToF points
or changing accumulation. Hardware calibration, dynamic scenes, navigation contacts and user
preference remain unresolved. Run `node tests/surface_score_test.cjs`, then the existing
`tests/live_painting_quality_bench.cjs` with `--camera-vo` and repeat with `--lidar-only`.

## Floor-projection experiment and tracking-loss paint guard

The measured-floor experiment is deliberately test-only: tests/measured-floor.mjs fits nearby
near-ground ToF returns, requires non-collinear support and low residuals, and bounds the
candidate set. It does not generate floor points. An initial variant moved paint heights and
slightly reduced surface accuracy, so it was rejected. The retained experiment changes only
the height used for camera colour lookup, accumulating the original XYZ measurements. Raw
navigation inputs remain untouched. Its projected depth buffer is separate from the normal
one, so unrefined samples retain their ordinary visibility test. Analytic floor/rug/sparse/
collinear/non-ToF controls and a browser check of unchanged raw/stored measurements pass.
These do not prove that all low objects or boundaries can be safely smoothed.

The initial prospective-sensor route improves floor surface RGB MAE from 11.57-11.87 to
11.19-11.31/255. The separate `--heldout` trajectory regresses: 42.78-42.96 becomes
43.07-43.26/255, with source pose RMSE 16.06 cm and median surface error about 3.7 cm. Both
versions consume identical estimated source poses. This is a failed generalization result,
not evidence to enable smoothing. The module and its interception hook are served only by
Playwright routes; production imports no floor fitter. `--smooth-measured-floor` and `--heldout`
write distinct replay JSON files. The replay now records per-second truth/estimated pose,
attitude errors, scan-match and visual-motion diagnostics for investigation.

The held-out route is an additional kinematic paint/pose stress trajectory, not the validated
physical click-drive suite. Its 30 trace checkpoints report mapLost=false despite the drift.
Between about 8 and 14 s, estimated speed is repeatedly zero while visual motion estimates are
around 2-3 cm/s and true position continues moving; scan matching is not attempted at those
checkpoints. This requires a separate motion/localization investigation. The new guard below
does not fix undetected drift or this held-out result.

The investigation did expose a concrete loss-handling bug: when map insertion is paused for
declared tracking loss, lastScanWorld can still contain those untrusted returns and the painter
previously accepted them. brain_state now carries mapLost and replicas apply it. Local capture
discards pending returns and skips images while the flag is set. LiveColourFeed drops queued
images, ranges and pose history, ignores frames during the pause, and resumes from fresh
history after recovery. Established colours remain. A map reset clears the loss flag. No
additional mapping process or user action is required.

`tests/paint_loss_browser.cjs` verifies actual local camera painting, loss-state transport,
pending-return discard, preserved trustworthy colour, blocked delayed frames, fresh recovery
and reset. Existing cockpit painting, isolated phone range publication and real click/cancel/
E-STOP browser checks pass. This guards against declared loss only; a better detector for
slow/unmodelled movement and drift remains necessary. Floor fitting remains disabled.

## Visual motion keeps slow tracking awake

The stress trace identified a stationary/mapping interaction: near-zero ESC speed satisfied
the zero-velocity gate between camera observations, despite recent coherent visual motion.
That forced velocity to zero, learned actual slow yaw as gyro bias, and left lidar matching
asleep. The simulator's contact/projection handling can change XY while its reported forward
speed stays around 6 mm/s; this is a low-speed/unmodelled-motion stress case, not clean wheel
odometry. The trace now includes reported true speed/yaw and the exact control prior.

`_hasRecentVisualMotion` uses only an accepted scene-supported visual observation, at most
250 ms old in the existing processed-time clock, with speed above both 12 mm/s and twice its
robust dispersion. While present, this hint prevents stationary zeroing/bias learning and
permits the existing lidar matcher to run. It does not increase visual fusion gain, weaken
scan-match acceptance, treat optical flow as floor geometry or drive the vehicle. Camera-off,
rejected/local, uncertain, stale/future and tiny observations cannot wake mapping. No separate
brain or sensor is added.

Matched 30 s stress replays, floor smoothing disabled, phase 0:

| Sensors | Pose RMSE before -> after | Median / p95 surface cm before -> after | Retained colours before -> after | Colours within 4 cm before -> after | Surface RGB MAE before -> after |
| --- | --- | --- | --- | --- | --- |
| Current camera/lidar | 16.01 -> 2.99 cm | 4.87/18.50 -> 1.56/7.87 | 4,008 -> 3,760 | 1,802 -> 3,135 | 21.14 -> 5.69/255 |
| Prospective front/perimeter + camera/lidar | 16.06 -> 2.76 cm | 3.67/18.00 -> 1.06/6.40 | 6,001 -> 5,857 | 3,098 -> 5,222 | 21.17 -> 7.10/255 |

Prospective floor surface RGB MAE is 12.66-12.77/255 across publication phases, versus the
previous 42.78-42.96. Reference membership changes with the corrected geometry, so those are
cloud-level scores, not errors on an identical retained point subset. Correctly placed point
counts increase even though the total cloud shrinks. The ordinary current-sensor replay is
unchanged: 0.99 cm pose RMSE and phase-0 1,254 retained colours, 1.30 cm median surface distance,
2.05/255 surface RGB MAE. Large stress-route surface outliers remain; no physical-device
accuracy or user preference is established.

`--legacy-stationary` overrides only the visual wake predicate and writes a separate control
artifact; route, camera/ranges, confidence estimator and scorer are identical. Run the live
paint benchmark with `--camera-vo --heldout`, then add `--legacy-stationary`; repeat both with
`--lidar-only` for current hardware. `tests/visual_wake_browser.cjs` verifies forward/reverse
hints, rejection/expiry/disabled behavior, actual scan matching from zero speed, and a 10 s
tracked static-image sequence with gyro bias: drift stays below 2 mm and stationary calibration
recovers. Existing distributed/mixed/local/outlier visual-fusion controls pass. This addresses
the reproduced creep failure; it is not a general detector of arbitrary undetected drift.

Physical camera/lidar click-drive validation is mixed. The matched previous-behavior full
control reaches 11/11 goals, 10/11 contact-free, with two contacts totaling 0.37 s. The first
visual-wake full run reaches 10/11, 8/11 contact-free: out-of-corner stops short after four
corrections (9.3 cm true goal error, no false arrival). A subsequent traced full run reaches
11/11, 9/11 contact-free, mean true final error 5.6 cm; both new runs have three contacts
totaling 0.69 s. The additional between-rocks contact is in space the flat lidar reports clear.
This is not a navigation safety improvement, and sequence/planner-time sensitivity remains.

The isolated out-of-corner comparison reaches the adjusted goal with both versions, same
3.2 cm true final error and no contact. Its full-sequence failure therefore still needs
map/history/parking investigation. No clearance, 5 cm controller arrival tolerance, 15 cm
truth gate or correction limit was relaxed. The navigation bench accepts diagnostic
`legacyStationary=1` and records it in new results. Artifacts are navigation-visual-wake-
{control-full,lidar,traced-full,corner-control,corner}.json. The traced new run's maximum
desktop command call is 7.8 ms, mean SLAM work 0.61 ms. Real cockpit click/cancel/E-STOP and
declared-loss paint controls pass after the final source change. Keep this draft: stress
localization/painting gains are substantial, but contacts and parking robustness remain open.

## Recovery reset and physical kinematic-reference diagnosis

Recovery now clears lastVisualMotion together with image tracking. Otherwise a fresh-looking
hint from before a fall/reposition could wake mapping or suppress stationary calibration for
up to 250 ms at the replacement pose. The navigation bench already discarded queued images
and the previous image pairing on its known pose teleport; it now discards that motion hint
too. The recovery control in visual_wake_browser verifies that the old hint cannot wake after
levelFromImu. No ordinary valid motion is discarded on goal cancellation.

The full camera/lidar physical navigation repeat after this reset change reaches 11/11 goals,
9/11 contact-free, mean true final error 4.5 cm; three contacts total 0.69 s. The corner still
uses four corrections, so this does not establish robust parking. Its adjusted target stays
fixed through the correction sequence. Planned versus next-stop lateral errors are around
4-6 cm, pointing beyond target-selection jitter. No arrival, correction or clearance gate
was changed. The artifact is runs/navigation-motion-reset-full.json.

Code inspection identifies a frame mismatch to resolve: vehicle-spec declares the ground
point under the wheelbase midpoint as the body origin, and MuJoCo state returns the chassis
root there. navigation.js integrates a rear-axle bicycle model (also named as such in its
footprint comment); VIO prediction and kinematic simulation use the same longitudinal-only
translation. A turning midpoint also has lateral velocity. Treating it as the rear axle
can create position error even with exact forward speed and yaw.

tests/kinematic_reference_browser.cjs isolates this on a separate flat, empty MuJoCo fixture.
It removes terrain/contacts only for this diagnostic, leaving all normal room tests intact.
For both gears and steering directions, it integrates the same measured physical forward
speed and yaw twice: longitudinal-only, then with the known 49.5 mm midpoint/rear-axle offset.
Over 85-88 degree turns, the former misses by 7.83-8.97 cm; offset-aware integration misses by
1.57-2.39 cm. Every run has zero wall/rock contact. Remaining error reflects physical
effects/integration not captured by that simple model; this is not a proof of exact Ackermann
motion or of physical-device calibration. The output is runs/kinematic-reference.json.

The shared production model now uses the declared midpoint consistently for planner
primitives/connectors, controller reference/latency, VIO, scan motion history, display prediction
and kinematic fallback. Normal MuJoCo dynamics are unchanged. Independent geometry and camera
projection checks pass, but navigation remains incomplete. The newer phone-input benchmark
exposes a stall/localization failure hidden by measured simulator speed and contact feedback.
See [midpoint validation](midpoint-validation.md) for controls, mixed painting results and
remaining work; earlier navigation numbers must not be read as phone-hardware guarantees.
