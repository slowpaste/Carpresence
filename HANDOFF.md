# Axial SCX30 Telepresence, BLE RC & 3D Multi-Sensor VSLAM — Project Handoff

**Project Root:** `/home/ecca/Documents/Teleplisence`  
**Live Dev Server:** `python3 /home/ecca/Documents/Teleplisence/server.py --port 8080` (`http://localhost:8080`)  
**Automated Test Suite:** `python3 /home/ecca/Documents/Teleplisence/tests/test_suite.py --spawn --port 18080`

---

## 1. Target Hardware Stack

| Component | Role & Key Specs |
| :--- | :--- |
| **Chassis / Servo** | **Axial SCX30** 1/30 crawler (`141g` stock, `WHEELBASE = 0.099m` (Axial spec), 35 mm tyres, ~59 mm track, 131.58:1, `VEHICLE_RADIUS = 0.11m`, stock `SX112` micro steering servo `1150..1850 µs`) |
| **Drivetrain / ESC** | **GOUPRC 5000KV 1621 Brushless Motor** + **GP-M32 30A ESC** (`5V` BEC, `1000..2000 µs` PWM, `D1`) |
| **Microcontroller** | **Seeed Studio XIAO ESP32-C6** (50 Hz BLE GATT RC Receiver + sensor hub) |
| **Onboard Compute / Phone** | **Bluefox NX1** Android 15 mini phone (`106g`, mounted sideways (landscape) at the windshield, rear camera `68° HFOV` @ ~`0.092m` height, 9-DOF IMU: Gyro + Accel + Magnetometer Compass, Wi-Fi/4G LTE WebRTC + WebBluetooth bridge) |
| **Tier 1 (Low `z = 40mm`)** | **4× TOF400C (`VL53L1X` 4m)** laser ranging sensors (`Front-Low 0° @ 0x33 / XSHUT D8`, `Left +65° @ 0x30 / D3`, `Right -65° @ 0x31 / D6`, `Rear 180° @ 0x32 / D7`, shared I²C `SDA D4 / SCL D5` on **`3V3`**) |
| **Tier 2 (`z = 110mm`)** | **ST `VL53L5CX` 8×8 Multizone ToF** (`45° × 45°` FOV, 64 zones, `15mm` below NX1 lens, on the hood) |
| **Tier 3 (cab roof, scan plane `z ≈ 110mm`)** | **LDROBOT D500 360° 12m Spinning DTOF LiDAR** (`+45g`, `290 mA` on `5V` BEC, `230,400` baud 3.3V UART TX → XIAO `D9` / `Serial1`, `0x54 0x2C` 47-byte packets) |

### XIAO ESP32-C6 Pinout (`firmware/xiao_esp32c6_ble_rc/xiao_esp32c6_ble_rc.ino`)
- `D1 (GPIO1)`: GP-M32 ESC throttle PWM (50 Hz, 3s arming, 250ms failsafe, 45% cubic crawl curve, `65mm` rear ToF reflex stop)
- `D2 (GPIO2)`: Axial SX112 steering servo PWM (50 Hz, clamped `1150..1850 µs`)
- `D4 (GPIO22)` / `D5 (GPIO23)`: Shared 400 kHz I²C `SDA` / `SCL` (powered from `3V3`, Pin 12)
- `D3` / `D6` / `D7` / `D8`: `XSHUT` lines for Left (`0x30`), Right (`0x31`), Rear (`0x32`), Front-Low (`0x33`) `TOF400C` modules
- `D9 (GPIO20)`: `Serial1` RX (`230400` bps) from D500 360° LiDAR `Tx`

---

## 2. File Inventory & Architecture

| File | Purpose |
| :--- | :--- |
| `server.py` | Zero-dependency Python 3 `asyncio` HTTP static server + RFC 6455 WebSocket relay (`/ws?role=operator` ↔ `/ws?role=phone`) + `/api/status` + optional `--https`. |
| `public/index.html` | Operator cockpit. Header: `[Simulator \| Live hardware]`, ESC status + Arm now, input pill, `[Crawl 45% \| Full]`, Phone bridge, E-STOP. Stage toolbar: `[Camera \| Map]` main view, `[Onboard \| Chase]`, scene select, **Layers** menu (checkboxes). Map overlay: `[2D \| 3D]`, `[Follow \| Free]` (Follow again recenters; Free again fits the room inside the walls, `fitMapToWalls`; dragging the truck off screen in Follow switches to Free), zoom, compass button (`mapView.orient` `'map'`/`'car'`; car = heading-up with critically damped springs on yaw and position, `_updateMapCamera`). Action bar: Explore, Stop & clear goal, Re-optimize map, Clear map, Reset simulation. Sidebar: 4 stat tiles, collapsible Sensors (switches), 8×8 ToF alignment, Link & PWM, virtual stick (compass on Map: the stick points the way to go on the map, `map-stick.js`). **Rule:** modes are segmented controls whose highlighted segment *is* the current state; binary options are checkboxes/switches. |
| `public/css/styles.css` | Dark cockpit styling (`.seg`/`.seg-btn.active`, `.switch-row`, `.section` details, PiP `primary-view`/`secondary-pip`). Keeps the classes `phone.html` uses (`card`, `card-title`, `btn-*`, `status-pill`, `dot`, `mini-stats`, `ble-hex`, `phone-*`, `brand-*`). |
| `public/js/app.js` | 60 Hz loop, UI wiring, live relay/WebRTC, 8×8 + KLT overlays, map interaction (2D drag-pan, 3D orbit, Shift+drag pan, wheel zoom, click-to-drive; clicking the PiP map enlarges it). Debug handle `window.__SCX30_APP__`. |
| `public/js/mapping.js` | Pure mapping core (no DOM): `VoxelMap` dense 3D log-odds voxels (320×320×40 @ 5 cm × 5 cm × 4 cm, `Z_MIN` −0.30 m, Amanatides–Woo free-space carving, per-voxel sub-voxel mean z, per-column hit centroid, derived 2D nav grid from the 2.5–16.5 cm obstacle band above local ground); `LikelihoodField` (exact EDT); `matchScan` (correlative + Gauss–Newton, returns Hessian); `optimizePoseGraph` (SE(2) GN + PCG); Turbo height LUT (`heightIndex`, `heightColorCss`). |
| `public/js/vslam.js` | `MonocularIMUVSLAM`: KLT flow + EKF + ZUPT + compass; gravity-based pitch/roll and leaky height integration; 20 Hz **scan-to-map matching** (D500 required) with information-weighted fusion and online speed-scale learning (`odomScale`); keyframes every 0.3 m / 0.35 rad storing local-frame rays; geometric loop closure + pose graph + exact map rebuild (`stitchMapNow`, `_rebuildGlobalMapFromKeyframes`); smooth full-3D height colouring in 2D and 3D orbit views (`renderTopDownMap(..., {layers})`); click-to-drive autonomy: `planPathTo` (Hybrid A* via `navigation.js`, grid A* `_planGridPath` fallback) and `computeAutonomyCommand` (latency-compensated pure pursuit, cusp handling, curvature/clearance/stopping-distance speed profile, inverse-ESC feed-forward + PI). Autonomy forward speed is capped at `driveConfig.maxAutoSpeed` (0.23 m/s) in both modes; bumps stamp an arc across the leading half of the footprint; a planner timeout stops and retries with a 300 ms budget instead of using the grid fallback. |
| `public/js/navigation.js` | Pure planning core (no DOM): vehicle model (`DEFAULT_VEHICLE`: wheelbase 0.115 m, steer ±0.56 rad → R_min 0.183 m, footprint r 0.11 m, servo/ESC lags), `steeringForCurvature`, `throttleForSpeed` (inverse firmware crawl curve), `ClearanceField` (exact EDT), `planHybridAStar` (72 heading bins, forward/reverse, gear-change cost, obstacle-aware heuristic, 90 ms budget), `nearestFeasible`. Unit tests: `gjs -m tests/js/navigation_test.js` (run by `test_suite.py` if gjs is installed). |
| `public/js/sim-world.js` | Self-contained WebGL2 PBR + `1024×1024` PCF shadow-mapped 3D indoor living room (`4m × 4m`) + connected North Annex Room (`y = +2.0..+4.6m` via doorway `x ∈ [-1.45, -0.45]`), 9-DOF IMU + compass noise/motor interference model, `sampleToFGrid8x8()`, `samplePerimeterToF3()` (4× `TOF400C` at `z = 40mm`), `sampleD500Lidar360()` (with pitch/roll 3D tilt sweep + sofa overhang). |
| `public/js/gamepad.js` | HTML5 Gamepad API (includes Linux `hid-playstation` DualSense raw `axes[2]/axes[5]` trigger fix), keyboard (`WASD`/Arrows/`V`/`C`/`M`/`Space`), virtual stick. |
| `public/js/protocol.js` | 8-byte binary BLE control frame (`0xA5`, seq, steer, throt, flags, XOR CRC) + 8/11-byte telemetry decoder + `ESP32C6Emulator`. |
| `public/phone.html` & `public/js/phone-bridge.js` | Bluefox NX1 Chrome WebBluetooth + WebRTC/JPEG rear camera + `DeviceMotionEvent` + `DeviceOrientationEvent` compass bridge. |
| `tests/test_suite.py` | Automated HTTP, firmware UUID/protocol invariant, and WebSocket relay tests. |
| `public/bench.html`, `public/js/bench.js`, `tests/mapping_bench.py` | Headless-Firefox mapping benchmark: drives a 2-lap GT route with noisy sensors and a 12 % wrong speed prior, scores trajectory RMSE and map precision/recall/ghosting vs ground truth. `python3 tests/mapping_bench.py --assert` (RMSE ≤ 6 cm, precision ≥ 0.85, recall ≥ 0.80, ghost ≤ 5 %). Options: `--extra "sensors=d500&odomScale=1.35"`, `--camera`, `--trace`. |
| `public/navbench.html`, `public/js/navbench.js`, `tests/nav_bench.py`, `public/js/bench-common.js` | Navigation benchmark: 2 mapping laps, then 11 independent tasks from teleported start poses (tight starts, goals behind, doorway, corner pockets, precise stops) through the real `encodeControlPacket` → `ESP32C6Emulator` → sim chain. Scores success, collisions, true clearance, final error (`ctrlErrCm` = control error, `slamErrCm` = localization error), path efficiency vs a ground-truth shortest path, gear changes. `python3 tests/nav_bench.py --workers 3 --assert`. **Explore mode:** `python3 tests/nav_bench.py --explore 240 --assert` presses Explore on a blank map in crawl and full mode, scoring coverage of reachable floor, collisions (with obstacle, speed and mapped clearance per hit) and stalls (moved < 4 cm in 4 s, with autonomy state). URL options: `tasks=`, `timeout=`, `laps=`, `crawl=`, `noise=`, `explore=`, `trFrom=`/`trTo=` (frame trace). Use ≤ 3 workers (each is a Firefox). |
| `public/uitest.html` | UI smoke test: drives the real cockpit in an iframe, fails on any JS error, saves map/camera snapshots: `python3 tests/mapping_bench.py --page uitest.html --save-shots DIR`. |

---

## 3. Recently Completed Features & Verified Invariants

1. **Mapping rewrite (robot-vacuum-grade stability):** dense 3D voxel map + scan-to-map matching + pose graph replace the old submap ICP / tiered grids. Bench (127 s, 2 laps, noisy): trajectory RMSE **27 cm → ~1.0 cm**, map precision **0.09 → 0.95**, ghost walls **83 % → 0 %**, recall 0.49 → 0.97; ~1.6 ms mean per frame.
2. **Smooth height colouring:** every occupied voxel is coloured by its true mean z through a Turbo colormap, auto-ranged (1st–99th percentile, smoothed). No height tiers; inclined or tilted captures and any future denser sensor just add voxels. New sensors plug in by pushing rays into `_collectRays` with a source id.
3. **Attitude-correct geometry:** sim D500/perimeter beam tilt sign fixed (nose-up now tilts beams up); rays are levelled with the estimated pitch/roll before insertion.
4. **UI simplification:** see the `index.html` row above. Keyboard: `T` toggles 2D/3D, `V` swaps the main view, `C` camera, `M` crawl, `R` clear map, `Space` E-stop.
5. **Navigation rewrite** (nav bench, crawl mode, old → new): success **6/11 → 11/11**, collisions **21 → 0**, mean final error **19.3 → 2.0 cm**, total task time **339 → 176 s**, gear changes **46 → 0** (reversing is planned, not a bump reaction). Planning is about 5–20 ms.
6. **Explore fixes** (240 s from a blank map): explore used to stall within ~10 s, cycling through 350 goals without moving (a fresh plan's state was overwritten with `SETTLE`, see `_navHold`); now 99 % coverage, 32–38 m driven, 0–1 slow grazes per run in crawl and full mode. Also: low rocks (below the D500 plane) appear only ~20 cm out, so autonomy speed is capped at 0.23 m/s; bumps are stamped as an arc, not a single point; escapes from tight starts must gain clearance as they go.
7. **Compass offset calibration:** the map-frame offset is now the circular mean of the first 120 samples instead of a single noisy sample, which had left a permanent ~1–2° yaw bias. Heading RMSE 0.41° → 0.33°; SLAM error after the nav-bench mapping laps 5.7 → 1.5 cm. (An online slow refinement of that offset tested worse and was dropped.)
8. **Lifelong mapping** (the map used to degrade as data piled up and could not recover from a pose hiccup):
   - *Per-place pruning:* keyframes are binned by 35 cm cell and heading octant; only the 2 best-localized **visits** per bin keep their rays (a single pass is never thinned, since the matcher depends on it). After 12 laps, 600 of 800 keyframes are pruned, holding ~340k rays instead of ~1M.
   - *Periodic background rebuild:* every 40 keyframes the map is rebuilt from the pruned keyframes at their optimized poses. The rebuild goes into a spare voxel map at 8000 rays per frame (a fixed ray budget rather than a time budget, so runs stay deterministic) and is then swapped in, so frames no longer freeze (previously 0.6–1.3 s; now max frame ~50 ms).
   - *Quarantine:* keyframes whose scans matched the map in under 50 % of 8+ tries are left out of the rebuild and of loop-closure anchoring. They still serve as loop-closure sources, so a closure can fix them.
   - *Lost guard:* after 10 consecutive failed scan matches, live ray insertion pauses for up to 4 s, so a wrong pose does not paint a second copy of the room.
   - *Recent trail:* only the last 30 m of path is drawn.
   - *Results:* 12 laps, with a 40 cm / 15° pose kick at 200 s. Precision is 0.97 at lap 1 and 0.93 at lap 12, ghost walls 0 %, pose RMSE 1.08 cm. Before these changes: precision fell to 0.90, occupied cells grew 1421 → 1705, and the kicked run showed 14 % ghosts plus frames over 1 s. Pose-graph solver: 3 iterations / 150 CG (≤ 40 ms).
9. **ToF-only odometry scale:** with no surround scanner, the front/rear ToF range-rate against distance driven (least-squares, residual-gated) learns `odomScale`. ToF-only remains weak: ~15–20 cm error, 20–30 % ghosts, and a pose kick is never recovered.
10. Retained from before: 9-DOF compass fusion, ZUPT stationary lock, smart reversing manoeuvres.

**Known limitation (long featureless corridors):** along a straight wall the scan match constrains only the across-wall position and heading; the along-wall axis is then carried by dead reckoning (information-weighted fusion, `scanMatch.weakAxis`). In live mode the speed prior is currently the SLAM's own velocity (`app.js` passes `vslam.pose.v`), and ZUPT can lock the speed to zero beside a blank wall. Planned fix: a commanded-throttle speed prior through the inverse ESC curve, ZUPT gated on zero commanded throttle, and a long-corridor sim scene to measure it.

**Simulator physics (MuJoCo):** the sim truck is a rigid multibody in the official MuJoCo WASM build (vendored in `public/vendor/mujoco/`, Apache-2.0, ~11 MB; `sim-physics.js`). Free chassis with mass/inertia (phone + D500 high up) and box/cylinder collision shapes (skid, bumpers, shell, phone, turret). Four slide-joint suspension corners (spring + damper, ±12 mm). Ackermann steering knuckles on position servos. Cylinder tyres on spin hinges. **Fixed 4WD like the real truck:** the four spin joints are locked together by equality constraints and driven by one torque-limited velocity-servo motor, so the tyres scrub and the truck understeers (turning circle 0.34 m against 0.24 m kinematic). World: walls and partition as boxes, rocks as the same half-buried ellipsoids the sensors ray-cast, floor bumps as a height field. It climbs the 7.5 / 8.5 cm rocks, hangs up its belly on the 11 cm one, and is stopped by the tall ones. The IMU is MuJoCo's accelerometer/gyro averaged over each frame (a real IMU low-passes internally), plus bias and noise. The camera, D500, perimeter ToF and 8x8 are mounted on the body frame (MuJoCo's rotation matrix), so their positions and beams tilt correctly at any angle, and the body and tyres are drawn from MuJoCo's poses. The kinematic model remains as the fallback while the WASM loads, and via bench `physics=0`. Check: `python3 tests/mapping_bench.py --page physicstest.html` (`&shots=1` adds chase/onboard snapshots).

**Vehicle spec (`public/js/vehicle-spec.js`):** one sourced parts list drives the MuJoCo model, the renderer, the kinematic fallback and the planner. Published: 99 mm wheelbase, 162×72×71 mm body, ~35 mm tyres, 131.58:1 final drive, 2S, 5000KV, NX1 100×49×12.5 mm / 106 g, D500 54×46×35 mm / 45 g, SX112 servo. Everything else is tagged `[est]` (component masses, track = width − tyre width, shock rate/travel, current limit): weigh and measure the real truck and edit that file. Body: hood (to 54 mm) + cabin (to 71 mm) boxes, lower edge 40 mm (`BODY`). Layout: the NX1 stands sideways on the cowl at the windshield line (100 mm wide, so it overhangs the 72 mm body by ~14 mm a side), screen facing forward, leaning back ~8° (`LAYOUT.phoneTiltRad`, so the horizon sits 2/3 down the frame); the operator video is its front camera, 42 mm left of centre at mid-phone height (~79 mm, `CAM_OFFSET_Y`, `CAM_PITCH_DOWN` < 0). The 8x8 is a separate mount centred on the hood (~62 mm up, 0.21 rad down); the calibration slider is now a height trim around it (default 0). Camera visual odometry only uses floor features within 1 m (`voMaxRangeM`): pitched up, most visible floor is far and bump pitch corrupts it. The D500 sits on the cabin roof on a ~14 mm standoff (scan plane ~110 mm, 7 mm above the phone's top edge). Masses: the body moulding is nearly weightless (4.5 g); the truck's own mass sits in the frame/gearbox/battery (low) and the axles and wheels (unsprung 47.5 g). Result: 0.33 kg, CoM 56 mm up, static tip-over 28°. Physics: two solid axles with heave + articulation (two shocks each), diff pumpkins collide, speed servo calibrated to the no-load speed (0.515 m/s, same ESC curve in crawl and full; crawl caps the pulse at 45 %), current-limited torque, torque-limited steering servo. It reaches the crest of the 7.5 cm rock (whether it clears the far side within the test's 5 s flips on millimetres of layout); 8.5 cm and up hang it on the pumpkins/skid. Turn circle at 80 % lock 0.28 m (bicycle 0.21 m, scrub). Debug knobs on bench.html: `pd_ks` (spring scale), `pd_wm` (wheel kg), `pd_kv`, `pd_imux`/`pd_imuz`, `planeTol`.

**SLAM changes for the real geometry:** (1) attitude now integrates proper Euler rates (pitch rate = −q·cosφ + r·sinφ): small-angle integration drifted pitch ~2°/s when the truck turned at 1.2 rad/s rolled 2°; (2) D500 hits within 2.5 cm + 1.4 cm/m of the floor are inserted as free space (tilted scan plane striking the floor); (3) scan matching uses only D500 points within 4 cm of the nominal plane height. Mapping on 4 seeds (aligned RMSE): 1.2 / 1.3 / 1.3 / 1.1 cm, precision 0.96–0.98, default seed 2.6 cm (assert PASS), with camera 1.3 cm; the old oversized truck gave 1.2–1.5 cm. The short wheelbase and small tyres pitch the body up to ~3.4° over the sim's 2–3 cm floor mounds, and the scan plane then sees other surfaces: the main open issue for the real truck (options: stiffer/locked suspension, a rigid lidar mount, a tilt-aware matcher, or a 3D sensor). Nav bench 11/11, 0 collisions, 2.8 cm mean final error (run it alone: CPU contention makes it time out).

**IMU convention (changed):** vehicle body frame, x forward / y left / z up. `accel` = specific force (a left-side-up roll reads +g·sin(roll) on y), `gyro` = right-hand body rates (nose-up pitch rate = −gyro.y). The tilt filter predicts the lateral reading as v·ω plus the IMU's lever arm ahead of the rear axle times yaw acceleration, and down-weights gravity while the reading disagrees (bumps, contact jolts). **Live mode still passes raw phone axes (`phone-bridge.js`)**: on hardware, add the phone-mount → vehicle-frame rotation there.

**Results on the MuJoCo truck:** mapping over 4 seeds gives 1.2–1.5 cm offset-aligned pose error, heading ~0.33°, precision 0.95–0.97, no ghosts. Nav bench 11/11, 0 collisions, mean final error 2.3 cm. Explore 99 % coverage, 0 collisions. Pose error can still settle as a constant few-cm whole-map shift at start-up (harmless; `attitudeErr.poseRmseAlignedCm` removes it), so compare several `seed=N`. The nav bench's `clear` column uses circular rock footprints; the real body is a box, so small negative values without collisions are fine.

**Known limitation (floor):** the sim D500 now returns floor hits when the scan plane tilts (`hitType: 'floor'`), and the bench option `realism=1` (`mountPitchDeg`, default −1°) adds a lidar mount tilt the SLAM does not know about. (These numbers were measured before the chassis physics, with a hand-tuned squat/roll model.) With the default 1° nose-down mount, precision drops to 0.93 and pose RMSE rises to ~4.4 cm; with 2° plus a soft chassis, it falls to 0.78 and ~9.5 cm. Two fixes were tried and rejected: online tilt calibration from floor returns (did not converge to the true tilt), and dropping far D500 hits over known-clear floor (no gain; the default run worsened). **Mount the D500 level, as rigid as possible.** Floor/obstacle classification relies on the D500 plane sitting 14 cm above ground. The real fix is a measured mount pitch (one-off calibration) or a 3D/tilted sensor.

**Known limitation (live mode):** `app.js` calls `processFrame(..., null)`, so live mode has no ToF or D500 data at all: no range mapping, no scan matching, no floor/obstacle classification. Wiring the D500 into live mode (next step 3) is the prerequisite for any of the mapping quality above.

**Known limitation:** scan matching and loop closure only run with the D500 (`_hasSurroundScanner()`). With ToF-only loadouts the map is dead-reckoned and will drift (bench ~43 cm); the 4× single-point ToF + 8×8 do not constrain pose well enough to match safely.

**Phone app (`android/`, Kotlin, `android/build.sh --install`):** a foreground service on the NX1 owns the truck link:
- **Server:** NanoHTTPD HTTP/WebSocket on :8080 that serves `public/` from the APK assets (`sourceSets.main.assets.srcDirs("../../public")`).
- **BLE:** client to the ESP32 (`BleLink.kt`).
- **Camera:** CameraX front camera → binary JPEG WebSocket frames.
- **IMU:** rotated into the vehicle frame (`ImuSource.kt`: phone sideways, screen forward, leaning back `tilt`, lens at the truck's left by default; *Calibrate level* measures the tilt from gravity).
- **Brain:** `public/brain.html` in an off-screen WebView (`BrainHost.kt`).

Wire protocol additions (`brain-link.js`):
- `role=brain` WebSocket clients.
- `brain_state` (10 Hz JSON) and a binary `MAP1` map (1 Hz): the explored window of the 2D log-odds and max-height grids, the occupied voxels, the trail, keyframes and loops.
- `brain_cmd` (goto / explore / clearGoal / reset / stitch / config).
- `phone_status` (1 Hz).

In live mode the cockpit turns its `vslam` into a display replica (`makeReplica`) whenever a brain is publishing. Map clicks and buttons then go to the brain, and while the brain drives, the cockpit stops sending control frames. The brain cancels autonomy on any manual packet, on E-STOP, or when no operator is connected. Speed prior: the ESC pulse from ESP32 telemetry (else the commanded throttle) × no-load speed, replacing live mode's old self-feedback. `server.py` relays `role=brain` as well, so the brain can run on a laptop or server.

Measured on the NX1 (Helio G85, Android 15, WebView 137):
- Brain at 30 Hz, 3.5–5.5 ms per SLAM tick with the camera.
- Map message 20 kB, encoded in 3–15 ms.
- Camera 10–13 fps at ~8 kB/frame.
- The phone's Chrome runs the mapping bench at 4.7 ms per frame and the nav bench at 11/11 (`mapping_bench.py --adb`).

**Telepresence call:**
- *Operator side:* `public/js/call.js` (`TruckCall`; **Call truck**, **Mic on/off** and **Cam on/off** in the cockpit header. The toggles enable or disable the tracks and send `call_media` so the screen shows a camera-off card or a muted badge; self view in the camera view).
- *Phone side:* `public/face.html` + `js/face.js` run full screen in the app's activity as WebSocket `role=face`. It shows the operator's webcam and plays their voice; the NX1's microphone goes back. The front camera stays with CameraX.
- *Hub:* `Hub.kt` tags operator → face `call_*` messages with `from` and delivers face → operator ones by `to`. A second caller gets `call_busy`; with no screen page connected, the caller gets `call_unavailable`; an operator disconnecting ends the call.
- *HTTPS:* port 8443 (self-signed `res/raw/tls.p12`, generated by `android/build.sh`, not committed), because `getUserMedia` needs a secure origin.
- *Audio:* during a call the activity routes audio to the loudspeaker (`setCommunicationDevice`). Between calls the screen page releases the microphone so Android leaves call-audio mode.
- *Measured* laptop → NX1 over Wi-Fi with `calltest.html` (Firefox fake devices): connected in under 1 s, RTT 13–15 ms, audio both ways, video to the phone.

**XIAO ESP32-C6 bring-up:**
- *Toolchain:* `firmware/build.sh --upload` (arduino-cli, ESP32 core 3.3.13, USB CDC serial). A udev rule tags vendor 303a with `uaccess`.
- *Without the other parts:* the firmware boots and advertises as `SCX30-XIAO-C6`; the ToF sensors and D500 are reported offline. It prints a status line once a second on serial.
- *Pairing:* the phone app found and connected to it in ~18 s (RSSI −52).
- *Control test,* laptop → Wi-Fi → app → BLE: pulse widths match the cockpit mapping exactly (steer +0.5 → 1675 µs, crawl throttle +0.3 → 1534 µs, steer −1 → 1150 µs clamp, crawl −0.5 → 1434 µs). The E-STOP flag gives FAILSAFE at neutral, and stopping the frames gives FAILSAFE within 1 s. Telemetry comes back through the phone.
- *Command rate:* 30–46 of 50 frames/s arrived, because Wi-Fi bursts hit a write already in flight. `BleLink` now parks the newest frame and sends it from the write callback: 46–48 of ~48 sent frames/s now arrive.

Not yet verified on the truck: the camera/IMU axis conventions with the phone actually mounted, BLE with the real ESP32, and Wi-Fi latency. **Live mode still has no range data** (D500/ToF are not streamed), so on-phone autonomy is camera + IMU dead reckoning with an empty obstacle map: test it only in an open area, in crawl mode.

---

## 4. Suggested Next Steps (Hardware Bring-Up & Software)

1. **Live BLE Telemetry Expansion for 4th `TOF400C` & `D500` Sector Data**:
   - `xiao_esp32c6_ble_rc.ino` already polls `tofFront` (`0x33`, `D8`) and parses `D500` `0x54 0x2C` frames into `d500SectorMinMm[8]`. Extend `publishTelemetry()` (beyond the current 11-byte packet) and `decodeTelemetryPacket()` in `public/js/protocol.js` if you want live `D500` / `front` ToF ranges streamed back over BLE from the ESP32-C6 (or pipe D500 directly into the Bluefox NX1 over USB-C OTG for full 90+ ray resolution).
2. **Traversability costs:** the nav grid uses the 2.5–16.5 cm obstacle band, so 2–3 cm mounds count as obstacles (harmless: a few extra replans). Filtering cells by mapped height was tried and removed, because ground-height estimates drift by a few cm and real 7–8 cm rocks then read as drivable. Next: per-column slope from `voxelMap.groundZ` as a Hybrid A* cost. Also consider raising the planner hard margin (`margin` 2 cm) on real hardware, where localization error is larger than in the sim (the tightest bench pass is 2–4 cm).
3. **Live D500 path:** stream the full D500 scan (USB-C OTG to the phone, or extended BLE telemetry) into `processFrame`'s `d500Scan` so live mode gets scan matching too.
4. **Physical Bench & Floor Test**:
   - Compile & flash `firmware/xiao_esp32c6_ble_rc/` with PlatformIO, start `server.py --https` (required for Chrome WebBluetooth + Camera + `DeviceOrientation` on non-localhost phones), and open `/phone.html` on the Bluefox NX1.

---

## 5. Ready-to-Paste Prompt for Claude

```text
I am continuing development on the Axial SCX30 Telepresence, BLE RC, and 3D Multi-Sensor VSLAM project at:
/home/ecca/Documents/Teleplisence

Please read `/home/ecca/Documents/Teleplisence/HANDOFF.md` and `/home/ecca/Documents/Teleplisence/README.md` first to get full context on the hardware (Axial SCX30, GP-M32 ESC, XIAO ESP32-C6, Bluefox NX1 phone, 4x TOF400C, 8x8 VL53L5CX, D500 360° LiDAR), the browser VSLAM + 3D Orbit map codebase (`public/js/vslam.js`, `public/js/sim-world.js`, `public/js/app.js`), and the tests (`python3 tests/test_suite.py --spawn --port 18080`, `python3 tests/mapping_bench.py --assert`).

After reading those files, confirm you're ready and let's work on: [DESCRIBE YOUR NEXT TASK HERE].
```
