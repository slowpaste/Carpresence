# Live painted points and Gaussian mapping

The desktop brain can paint incoming range returns immediately and refine a Gaussian map with
Brush in the background. The navigation map and control link continue separately. No splat data
is inserted into the phone's droppable binary map slot.

## Start the desktop trainer

Requires Python 3.10+, a WebGL2 browser (Chrome/Edge tested), a working GPU driver, and the
official [Brush 0.3 executable](https://github.com/ArthurBrussee/brush/releases/tag/v0.3.0).
There are no additional Python packages or browser CDN dependencies.

```sh
python server.py --brush /path/to/brush_app --splat-steps 400 --splat-max 100000
```

On Windows use the path to `brush_app.exe`. This command serves the project on port 8080. Open
`http://localhost:8080/desktop.html`, press **Start live mapping**, and select **Painted points**
or **Trained splat**. Orbit with drag and zoom with the wheel. The cyan dot is the vehicle's
current SLAM position. **Pause live mapping** stops training/uploads; starting again resumes the
same checkpoint. Clearing capture starts a new map session. Capture's folder/zip exports remain
available. The service retains sessions under gitignored `runs/splats/` for inspection.

For another browser on the LAN, open `http://<desktop-address>:8080/splats.html`. This viewer
does not join as an operator or brain. It only receives the latest complete trained model. The
first few snapshots are rough; the service keeps refining through at least 4,000 total steps,
then trains another batch whenever the capture changes. Pose and image quality still determine
the reconstruction quality.

### Real vehicle

Serve `desktop.html` from the desktop trainer, and point its sensor connection at the phone:

```
http://localhost:8080/desktop.html?truck=wss%3A%2F%2F192.168.88.153%3A8443%2Fws
```

Use the phone's actual address. Set the phone to **SLAM: elsewhere**, as for the existing
desktop brain, and keep a cockpit connected for driving. The browser must already trust the
phone's HTTPS certificate. The explicit `truck` URL affects the brain's sensor/control socket;
training uploads stay on the desktop's same-origin connection. The default path still connects
to the server that served the page. The Internet relay does not yet have a dedicated trainer
role; this implementation uses the existing LAN desktop-brain path.

### Simulator

Open the cockpit from the desktop server, select Simulator, and enable **Be the truck for
desktop.html** under Capture. Enable the 8x8 sensor in Sensors to exercise multizone depth.
Open `desktop.html?sim=1` in another tab, then start live mapping. The simulator sends camera,
IMU, lidar, and optional canonical 8x8 frames to the brain. No physical truck is needed.

## Better point painting

- A camera image is painted once; repeated frame IDs and images older than 250 ms are rejected.
- Measured points supply a sparse camera-space depth buffer. Points/floor behind nearer returns
  at the same image location are not painted with foreground colour. Unknown depth stays unknown.
- Bilinear colour sampling avoids nearest-pixel jumps. Large colour disagreements receive less
  weight, and accumulated weights are bounded so old mistakes do not become permanent.
- Actual range returns and inferred floor samples remain separate. Floor occupies at most one
  quarter of the live initialization budget; it is not presented as measured depth.
- Camera calibration/undistortion from `calibrate.html` continues to apply. The ToF-to-camera
  projection uses that camera model, its mount, and the vehicle's measured attitude.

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
current attitude estimate. Valid zone points then enter SLAM, painting, and Gaussian seeds.
The same path is supported by the simulator and recorded-run replay.

In the desktop Camera panel, enable **Show measured 8x8 depth points**, hold the truck still,
and align points against a flat target and its edges. **8x8 depth alignment** adjusts yaw, pitch,
height trim and optional FoV override. Set the real mount position in `vehicle-spec.js`; trims
are saved per browser address (simulation uses separate settings). Applying alignment clears
capture because old points were reconstructed with different extrinsics. Hardware acquisition,
board orientation, and physical calibration require bench verification on the selected board.

## Training and return protocol

The browser uploads new JPEGs once, then sends bounded capture snapshots. The service freezes a
dataset per batch, invokes Brush without a shell, and warm-starts from the previous PLY. New
range/floor seeds are added in newly observed 10 cm cells. At the Gaussian cap, a small number
of the least opaque Gaussians are retired to make room. Brush optimizer moments reset between
batches; this is incremental training in batches, not a patched continuously running optimizer.

When an anchor moves more than 1 cm or 0.01 rad relative to the current geometry epoch, the old
render is invalidated and the next batch rebuilds from corrected poses and seeds. This first
implementation rebuilds the whole bounded map; it does not yet deform independently anchored
splat sections. Arbitrary viewpoint coverage is still limited by the vehicle's low camera.

Defaults: 160 sampled training frames spread over the capture, 40,000 seed points, 100,000
Gaussians, SH degree 0, 400 steps per batch. The server permits at most 200,000 Gaussians,
1,200 uploaded JPEGs per session, and 12 MiB per request. Change to a new capture session at the
image limit. Old sessions are retained on disk; remove unwanted runs separately when finished.

All endpoints are under `/api/splat/`, enabled only by `--brush`:

| Method/path | Purpose |
| --- | --- |
| `POST session` | Start a new session and stop the previous trainer |
| `POST <session>/image/00001.jpg` | Immutable keyframe JPEG |
| `POST <session>/update` | Poses, anchors, measured points, inferred floor |
| `POST <session>/pause` or `resume` | Control background training |
| `GET status` | Session, epoch, version, training progress/error and model URL |
| `GET <session>/model` | Complete packed Gaussian snapshot |

Models use standard 32-byte `.splat` records: XYZ float32, linear XYZ scales float32, RGBA
uint8, normalized quaternion WXYZ uint8 (`q*127+128`). Positions retain the input Z-up world
frame. The renderer projects anisotropic covariance, sorts back to front, and alpha composites.
The browser checks session/epoch/version before replacing the entire model. It polls only for
new snapshots; failed downloads leave the previous complete model intact. Clear/pose-correction
epochs remove stale geometry. Same-origin checks apply to the HTTP API. Keep the desktop
server on your trusted LAN; no new phone relay credentials or control roles are introduced.

## Verification

```sh
python tests/test_suite.py --spawn --port 18080
python -m unittest discover -s tests -p live_splat_test.py -v

# With Playwright installed and Chrome available, while the trainer server is running:
node tests/live_splat_browser.cjs http://127.0.0.1:8080
node tests/live_splat_e2e.cjs http://127.0.0.1:8080
```

The Python tests cover validation, packing, new-region seeds, checkpoint reuse, loop correction,
pause and session cancellation. The browser test checks visibility, interpolation, frame reuse,
8x8 packet/filter/timing logic and actual WebGL output. The integration test uses simulator
camera/lidar/8x8 data, uploads real capture frames, runs the configured Brush executable, loads
trained models in another browser page, and saves `runs/live-splat-view.png`.

The software path was exercised with Brush 0.3 on an AMD Radeon RX 9070 XT and the simulator.
Android and firmware builds need their respective SDK/toolchain; neither was available on the
development host. No firmware was flashed and the physical VL53L7CX has not been tested. Verify
sensor orientation, timing and the depth overlay on the installed mount before mapping with it.
