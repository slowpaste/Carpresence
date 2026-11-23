# Measured point painting

The phone runs its built-in SLAM and navigation. The regular cockpit colours its published range
returns from the camera stream; simulator mode paints locally in the same page. No desktop brain,
GPU trainer, model service or second machine is required. Select Camera beside the 3D map.

Only D500 and physical ToF return positions receive colour. Camera-derived obstacle estimates and
unmeasured floor are excluded. Unknown camera-space depth is rejected. A floating camera picture
is an optional visual reference, disabled by default; it is not mapped geometry.

Painting is capped at 10 Hz on 240-pixel-wide images. Colours use bilinear samples, sparse depth
occlusion tests and bounded observation weights. Repeated/stale images and queued range returns
older than 250 ms are skipped. The cockpit matches a delayed camera frame to a nearby published
scan instead of mixing all scans received during the delay. Updated phone builds stamp JPEGs with
camera exposure time on the IMU's sensor clock; published poses use that same clock. Frames are
interpolated at exposure time, without depending on client clock synchronization or packet delay.
Old unstamped streams retain approximate arrival-time alignment. Calibrate the camera and mounts.

Phone map resets and reported loop corrections discard old world-anchored colours. A map-frame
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
Its JVM tests were compiled and run with JDK 21/Kotlin 2.0.21; a full Android SDK build is still
required to validate the app as a whole.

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

Latest run with the shared VL53L7CX 60-degree FoV and D500-only planar pose/loop fitting:
93.2% estimated-pose depth consistency, 1.47 cm SLAM pose RMSE and RGB MAE 4.25/255. It accepts
17,068 samples into 7,686 coloured cells. The matched realistic-sensor exact-pose diagnostic
scores 99.0% consistency and RGB MAE 1.57/255. Both retain all ToF geometry in the 3D map;
front depth points are excluded only from the planar localization fit, which needs a consistent
scan height. Neither result validates inferred floor painting.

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

Latest realistic mesh-sensor results are **11/11 lidar/perimeter configuration** (4.3 cm mean requested-goal
error) and **11/11 VL53L7CX** (4.6 cm). Six held-out routes in the same room score **5/6**; the
annex reverse stops short at 6.5 cm estimated target error, 11.1 cm actual requested-goal error.
All report zero physics contacts. The held-out failure remains a real gap even though its
actual distance happens to be inside the benchmark's 15 cm radius. Use `suite=heldout` to run it.

The user's currently described camera-plus-flat-lidar hardware must be separated from those
ToF-equipped configurations. The lidar-only range-localization run (`sensors=d500`) reaches
11/11 but reports **two physics contacts, 0.74 s total**, including low-obstacle interaction.
This is not collision-free click-to-drive. These route benches disable camera VO to isolate
range localization; camera/range freshness and end-to-end visual obstacle handling still need
validation. Low objects below a planar scan cannot be assumed absent just because the scan
passes over them. The optional measured-depth sensor materially changes that evidence.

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

Checks: `tests/sim_sensors_test.cjs`, `tests/sim_sensors_browser.cjs`,
`tests/navigation_browser.cjs`, `tests/js/navigation_test.js` and
`tests/parking_control_bench.cjs`. Timed delivery alone does not prove every source is ingested:
depth/perimeter observations between scheduled map steps and observations between phone state
publications still need ingestion/painting accounting. Full phone performance is unverified.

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
They adjust yaw, pitch, height trim and FoV. On the real truck these settings are sent to the
phone, persisted there and applied after clearing the map. Reset restores automatic sensor FoV.
Set the actual mount position in `vehicle-spec.js`. The physical driver, board orientation and
calibration still need bench verification; Android and firmware SDKs are unavailable here.

