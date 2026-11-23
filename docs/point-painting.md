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
scan instead of mixing all scans received during the delay. Live arrival-time alignment remains
approximate; this is not exposure-synchronized RGB-D. Calibrate the camera and sensor mounts.

Phone map resets and reported loop corrections discard old world-anchored colours. Simulator
colours follow the local SLAM keyframes. Capture folder/zip exports remain available for offline
experiments, containing measured points and posed camera frames.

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

