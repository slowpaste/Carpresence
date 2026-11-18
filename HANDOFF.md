# Axial SCX30 Telepresence, BLE RC & 3D Multi-Sensor VSLAM — Project Handoff

**Project Root:** `/home/ecca/Documents/Carpresence`  
**Live Dev Server:** `python3 /home/ecca/Documents/Carpresence/server.py --port 8080` (`http://localhost:8080`)  
**Automated Test Suite:** `python3 /home/ecca/Documents/Carpresence/tests/test_suite.py --spawn --port 18080`

---

## 1. Target Hardware Stack

| Component | Role & Key Specs |
| :--- | :--- |
| **Chassis / Servo** | **Axial SCX30** 1/30 crawler (`141g` stock, `WHEELBASE = 0.115m`, `VEHICLE_RADIUS = 0.11m`, stock `SX112` micro steering servo `1150..1850 µs`) |
| **Drivetrain / ESC** | **GOUPRC 5000KV 1621 Brushless Motor** + **GP-M32 30A ESC** (`5V` BEC, `1000..2000 µs` PWM, `D1`) |
| **Microcontroller** | **Seeed Studio XIAO ESP32-C6** (50 Hz BLE GATT RC Receiver + sensor hub) |
| **Onboard Compute / Phone** | **Bluefox NX1** Android 15 mini phone (`106g`, rear camera `68° HFOV` @ `0.125m` height, 9-DOF IMU: Gyro + Accel + Magnetometer Compass, Wi-Fi/4G LTE WebRTC + WebBluetooth bridge) |
| **Tier 1 (Low `z = 40mm`)** | **4× TOF400C (`VL53L1X` 4m)** laser ranging sensors (`Front-Low 0° @ 0x33 / XSHUT D8`, `Left +65° @ 0x30 / D3`, `Right -65° @ 0x31 / D6`, `Rear 180° @ 0x32 / D7`, shared I²C `SDA D4 / SCL D5` on **`3V3`**) |
| **Tier 2 (`z = 110mm`)** | **ST `VL53L5CX` 8×8 Multizone ToF** (`45° × 45°` FOV, 64 zones, `15mm` below NX1 lens) |
| **Tier 3 (Top `z = 142mm`)** | **LDROBOT D500 360° 12m Spinning DTOF LiDAR** (`+45g`, `290 mA` on `5V` BEC, `230,400` baud 3.3V UART TX → XIAO `D9` / `Serial1`, `0x54 0x2C` 47-byte packets) |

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
| `public/index.html` | Operator cockpit. Header: `[Simulator \| Live hardware]`, ESC status + Arm now, input pill, `[Crawl 45% \| Full]`, Phone bridge, E-STOP. Stage toolbar: `[Camera \| Map]` main view, `[Onboard \| Chase]`, scene select, **Layers** menu (checkboxes). Map overlay: `[2D \| 3D]`, `[Fit \| Follow \| Free]`, zoom, compass button (`mapView.orient` `'map'`/`'car'`; car = heading-up with critically damped springs on yaw and position, `_updateMapCamera`). Action bar: Explore, Stop & clear goal, Re-optimize map, Clear map, Reset simulation. Sidebar: 4 stat tiles, collapsible Sensors (switches), 8×8 ToF alignment, Link & PWM, virtual stick. **Rule:** modes are segmented controls whose highlighted segment *is* the current state; binary options are checkboxes/switches. |
| `public/css/styles.css` | Dark cockpit styling (`.seg`/`.seg-btn.active`, `.switch-row`, `.section` details, PiP `primary-view`/`secondary-pip`). Keeps the classes `phone.html` uses (`card`, `card-title`, `btn-*`, `status-pill`, `dot`, `mini-stats`, `ble-hex`, `phone-*`, `brand-*`). |
| `public/js/app.js` | 60 Hz loop, UI wiring, live relay/WebRTC, 8×8 + KLT overlays, map interaction (2D drag-pan, 3D orbit, Shift+drag pan, wheel zoom, click-to-drive; clicking the PiP map enlarges it). Debug handle `window.__SCX30_APP__`. |
| `public/js/mapping.js` | Pure mapping core (no DOM): `VoxelMap` dense 3D log-odds voxels (320×320×40 @ 5 cm × 5 cm × 4 cm, `Z_MIN` −0.30 m, Amanatides–Woo free-space carving, per-voxel sub-voxel mean z, per-column hit centroid, derived 2D nav grid from the 2.5–16.5 cm obstacle band above local ground); `LikelihoodField` (exact EDT); `matchScan` (correlative + Gauss–Newton, returns Hessian); `optimizePoseGraph` (SE(2) GN + PCG); Turbo height LUT (`heightIndex`, `heightColorCss`). |
| `public/js/vslam.js` | `MonocularIMUVSLAM`: KLT flow + EKF + ZUPT + compass; gravity-based pitch/roll and leaky height integration; 20 Hz **scan-to-map matching** (D500 required) with information-weighted fusion and online speed-scale learning (`odomScale`); keyframes every 0.3 m / 0.35 rad storing local-frame rays; geometric loop closure + pose graph + exact map rebuild (`stitchMapNow`, `_rebuildGlobalMapFromKeyframes`); smooth full-3D height colouring in 2D and 3D orbit views (`renderTopDownMap(..., {layers})`); A* + Pure Pursuit autonomy (reads `logOdds`, unchanged). |
| `public/js/sim-world.js` | Self-contained WebGL2 PBR + `1024×1024` PCF shadow-mapped 3D indoor living room (`4m × 4m`) + connected North Annex Room (`y = +2.0..+4.6m` via doorway `x ∈ [-1.45, -0.45]`), `.glb` binary glTF 2.0 loader (`loadCustomGlb`), 9-DOF IMU + compass noise/motor interference model, `sampleToFGrid8x8()`, `samplePerimeterToF3()` (4× `TOF400C` at `z = 40mm`), `sampleD500Lidar360()` (with pitch/roll 3D tilt sweep + sofa overhang). |
| `public/js/gamepad.js` | HTML5 Gamepad API (includes Linux `hid-playstation` DualSense raw `axes[2]/axes[5]` trigger fix), keyboard (`WASD`/Arrows/`V`/`C`/`M`/`Space`), virtual stick. |
| `public/js/protocol.js` | 8-byte binary BLE control frame (`0xA5`, seq, steer, throt, flags, XOR CRC) + 8/11-byte telemetry decoder + `ESP32C6Emulator`. |
| `public/phone.html` & `public/js/phone-bridge.js` | Bluefox NX1 Chrome WebBluetooth + WebRTC/JPEG rear camera + `DeviceMotionEvent` + `DeviceOrientationEvent` compass bridge. |
| `public/assets/scanned_crawler_room.glb` | Pre-generated 4,608-triangle binary glTF 2.0 room scan asset. |
| `tests/test_suite.py` | Automated HTTP, firmware UUID/protocol invariant, and WebSocket relay tests. |
| `public/bench.html`, `public/js/bench.js`, `tests/mapping_bench.py` | Headless-Firefox mapping benchmark: drives a 2-lap GT route with noisy sensors and a 12 % wrong speed prior, scores trajectory RMSE and map precision/recall/ghosting vs ground truth. `python3 tests/mapping_bench.py --assert` (RMSE ≤ 6 cm, precision ≥ 0.85, recall ≥ 0.80, ghost ≤ 5 %). Options: `--extra "sensors=d500&odomScale=1.35"`, `--camera`, `--trace`. |
| `public/uitest.html` | UI smoke test: drives the real cockpit in an iframe, fails on any JS error, saves map/camera snapshots: `python3 tests/mapping_bench.py --page uitest.html --save-shots DIR`. |

---

## 3. Recently Completed Features & Verified Invariants

1. **Mapping rewrite (robot-vacuum-grade stability):** dense 3D voxel map + scan-to-map matching + pose graph replace the old submap ICP / tiered grids. Bench (127 s, 2 laps, noisy): trajectory RMSE **27 cm → ~1.0 cm**, map precision **0.09 → 0.95**, ghost walls **83 % → 0 %**, recall 0.49 → 0.97; ~1.6 ms mean per frame.
2. **Smooth height colouring:** every occupied voxel is coloured by its true mean z through a Turbo colormap, auto-ranged (1st–99th percentile, smoothed). No height tiers; inclined or tilted captures and any future denser sensor just add voxels. New sensors plug in by pushing rays into `_collectRays` with a source id.
3. **Attitude-correct geometry:** sim D500/perimeter beam tilt sign fixed (nose-up now tilts beams up); rays are levelled with the estimated pitch/roll before insertion.
4. **UI simplification:** see the `index.html` row above. Keyboard: `T` toggles 2D/3D, `V` swaps the main view, `C` camera, `M` crawl, `R` clear map, `Space` E-stop.
5. Retained from before: 9-DOF compass fusion, ZUPT stationary lock, smart reversing manoeuvres.

**Known limitation:** scan matching and loop closure only run with the D500 (`_hasSurroundScanner()`). With ToF-only loadouts the map is dead-reckoned and will drift (bench ~43 cm); the 4× single-point ToF + 8×8 do not constrain pose well enough to match safely.

---

## 4. Suggested Next Steps (Hardware Bring-Up & Software)

1. **Live BLE Telemetry Expansion for 4th `TOF400C` & `D500` Sector Data**:
   - `xiao_esp32c6_ble_rc.ino` already polls `tofFront` (`0x33`, `D8`) and parses `D500` `0x54 0x2C` frames into `d500SectorMinMm[8]`. Extend `publishTelemetry()` (beyond the current 11-byte packet) and `decodeTelemetryPacket()` in `public/js/protocol.js` if you want live `D500` / `front` ToF ranges streamed back over BLE from the ESP32-C6 (or pipe D500 directly into the Bluefox NX1 over USB-C OTG for full 90+ ray resolution).
2. **3D Voxel-Aware A\* Traversal Costs**:
   - The nav grid already ignores voxels below 2.5 cm and above 16.5 cm over local ground (ramps / overhangs). Next: per-column slope from `voxelMap.groundZ` for traversability costs.
3. **Live D500 path:** stream the full D500 scan (USB-C OTG to the phone, or extended BLE telemetry) into `processFrame`'s `d500Scan` so live mode gets scan matching too.
4. **Physical Bench & Floor Test**:
   - Compile & flash `firmware/xiao_esp32c6_ble_rc/` with PlatformIO, start `server.py --https` (required for Chrome WebBluetooth + Camera + `DeviceOrientation` on non-localhost phones), and open `/phone.html` on the Bluefox NX1.

---

## 5. Ready-to-Paste Prompt for Claude

```text
I am continuing development on the Axial SCX30 Telepresence, BLE RC, and 3D Multi-Sensor VSLAM project at:
/home/ecca/Documents/Carpresence

Please read `/home/ecca/Documents/Carpresence/HANDOFF.md` and `/home/ecca/Documents/Carpresence/README.md` first to get full context on the hardware (Axial SCX30, GP-M32 ESC, XIAO ESP32-C6, Bluefox NX1 phone, 4x TOF400C, 8x8 VL53L5CX, D500 360° LiDAR), the browser VSLAM + 3D Orbit map codebase (`public/js/vslam.js`, `public/js/sim-world.js`, `public/js/app.js`), and the tests (`python3 tests/test_suite.py --spawn --port 18080`, `python3 tests/mapping_bench.py --assert`).

After reading those files, confirm you're ready and let's work on: [DESCRIBE YOUR NEXT TASK HERE].
```
