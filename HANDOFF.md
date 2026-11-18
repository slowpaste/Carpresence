# Axial SCX30 Telepresence, BLE RC & 3D Multi-Sensor VSLAM — Project Handoff

**Project Root:** `/home/ecca/.gemini/antigravity/scratch/scx30-telepresence`  
**Live Dev Server:** `python3 /home/ecca/.gemini/antigravity/scratch/scx30-telepresence/server.py --port 8080` (`http://localhost:8080`)  
**Automated Test Suite:** `python3 /home/ecca/.gemini/antigravity/scratch/scx30-telepresence/tests/test_suite.py --spawn --port 18080`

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
| `public/index.html` | Main Operator Cockpit UI: Picture-in-Picture stage (`#pip-stage`), toolbar (`Auto-Explore`, `Stitch Map`, `3D Height Map: ON`, `Clear Goal`, `Reset Map`, `Reset Car`), **Hardware Sensor Loadout** toggles (`#btn-hw-camera`, `#btn-hw-imu`, `#btn-hw-compass`, `#btn-hw-tof400c`, `#btn-hw-d500`, `#btn-hw-tof8x8`), 8×8 ToF extrinsic calibration sliders, PWM/BLE telemetry, virtual joystick. |
| `public/css/styles.css` | Dark cockpit styling, PiP viewport layout (`primary-view` / `secondary-pip`), responsive sidebar. |
| `public/js/app.js` | 60 Hz main loop, PiP view swap (`V` key), 8×8 ToF + KLT overlays, `window.__SCX30_APP__` debug handle, interactive map controls (2D drag-pan, 3D orbit drag, Shift+drag pan in 3D, wheel zoom, click-to-drive). |
| `public/js/vslam.js` | Core VSLAM & Autonomy (`MonocularIMUVSLAM`, ~3,850 lines): Shi-Tomasi + KLT optical flow, 6-state EKF + ZUPT + Magnetometer Compass fusion, Keyframe-owned ego-frame submaps (`egoObstacles`, `egoFreeRays`), spatial-hash-accelerated 2D Correlative + SVD ICP submap matching (`stitchMapNow`, `_rebuildGlobalMapFromKeyframes`), 3D Multi-Tier Voxel Elevation grids (`maxHeightGrid`, `minHeightGrid`, `tierMaskGrid`), 2D Top-Down + **true 3D Perspective Orbit Renderer** (`_render3DOrbitMap`), inflated A* + string-pulling + smart reverse Pure Pursuit (`REVERSE_LONG_PATH`, `REVERSE_CLEARANCE`, `REVERSE_K_TURN`, `COLLISION_REVERSE`). |
| `public/js/sim-world.js` | Self-contained WebGL2 PBR + `1024×1024` PCF shadow-mapped 3D indoor living room (`4m × 4m`) + connected North Annex Room (`y = +2.0..+4.6m` via doorway `x ∈ [-1.45, -0.45]`), `.glb` binary glTF 2.0 loader (`loadCustomGlb`), 9-DOF IMU + compass noise/motor interference model, `sampleToFGrid8x8()`, `samplePerimeterToF3()` (4× `TOF400C` at `z = 40mm`), `sampleD500Lidar360()` (with pitch/roll 3D tilt sweep + sofa overhang). |
| `public/js/gamepad.js` | HTML5 Gamepad API (includes Linux `hid-playstation` DualSense raw `axes[2]/axes[5]` trigger fix), keyboard (`WASD`/Arrows/`V`/`C`/`M`/`Space`), virtual stick. |
| `public/js/protocol.js` | 8-byte binary BLE control frame (`0xA5`, seq, steer, throt, flags, XOR CRC) + 8/11-byte telemetry decoder + `ESP32C6Emulator`. |
| `public/phone.html` & `public/js/phone-bridge.js` | Bluefox NX1 Chrome WebBluetooth + WebRTC/JPEG rear camera + `DeviceMotionEvent` + `DeviceOrientationEvent` compass bridge. |
| `public/assets/scanned_crawler_room.glb` | Pre-generated 4,608-triangle binary glTF 2.0 room scan asset. |
| `tests/test_suite.py` | Automated HTTP, firmware UUID/protocol invariant, and WebSocket relay tests. |

---

## 3. Recently Completed Features & Verified Invariants

1. **Keyframe-Submap Pose-Graph SLAM & Fast Global Re-Stitching (`vslam.js`)**:
   - Every keyframe stores `egoObstacles` and 36-sector `egoFreeRays` in its local frame.
   - `stitchMapNow()` and automatic loop closures use a 5 cm spatial hash (`_buildSpatialRefIndex` / `_findNearestInSpatialIndex`) for `< 4 ms` non-blocking 2D ICP alignment, relax all intermediate keyframe poses + `vioTrail`, and call `_rebuildGlobalMapFromKeyframes()` to rebuild `logOdds`, `maxHeightGrid`, `minHeightGrid`, `tierMaskGrid`, and `landmarks`.
2. **9-DOF IMU + Magnetometer Compass Fusion (`vslam.js`, `sim-world.js`, `phone-bridge.js`)**:
   - Calibrates initial geomagnetic declination, gates out `> 38°` ferromagnetic spikes, and fuses compass yaw into `pose.theta` & `P[14]` (`#btn-hw-compass` toggle).
3. **Zero-Velocity Stationary Lock (`vslam.js`)**:
   - ZUPT runs *before* EKF pose integration and Scan-to-Map ICP is gated on active motion (`isVehicleMoving`) so the pose and map view never creep when parked.
4. **Smart Long-Distance & Clearance-Aware Reversing (`vslam.js`)**:
   - Supports `REVERSE_LONG_PATH` (rear-axle Pure Pursuit down narrow corridors until space opens up), `REVERSE_CLEARANCE` (backs up when `_isForwardArcBlocked()` detects insufficient nose swing room), `REVERSE_K_TURN`, and adaptive `COLLISION_REVERSE`.
5. **3D Multi-Tier Height Mapping & Interactive 3D Orbit View (`vslam.js`, `sim-world.js`, `index.html`, `app.js`)**:
   - Fuses `4× TOF400C @ 40mm`, `8×8 ToF @ 110mm`, and `D500 360° @ 142mm` (with IMU pitch/roll 3D tilt) into `maxHeightGrid` / `minHeightGrid` / `tierMaskGrid`.
   - Click **`🧊 3D View`** (`#btn-map-3d-orbit`) on the map canvas for true 3D perspective orbit (Drag = orbit yaw/pitch, Shift+Drag = pan, Wheel = zoom, Click = `z=0` floor raycast goal).

---

## 4. Suggested Next Steps (Hardware Bring-Up & Software)

1. **Live BLE Telemetry Expansion for 4th `TOF400C` & `D500` Sector Data**:
   - `xiao_esp32c6_ble_rc.ino` already polls `tofFront` (`0x33`, `D8`) and parses `D500` `0x54 0x2C` frames into `d500SectorMinMm[8]`. Extend `publishTelemetry()` (beyond the current 11-byte packet) and `decodeTelemetryPacket()` in `public/js/protocol.js` if you want live `D500` / `front` ToF ranges streamed back over BLE from the ESP32-C6 (or pipe D500 directly into the Bluefox NX1 over USB-C OTG for full 90+ ray resolution).
2. **3D Voxel-Aware A\* Traversal Costs**:
   - Currently `_buildInflatedCostmap()` treats all `logOdds > 0.75` cells equally. You can use `maxHeightGrid` + `minHeightGrid` so cells with `maxZ <= 0.032m` (gentle ramps) remain traversable and `minZ >= 0.16m` overhangs above the `14.8cm` D500 turret can be driven under.
3. **Physical Bench & Floor Test**:
   - Compile & flash `firmware/xiao_esp32c6_ble_rc/` with PlatformIO, start `server.py --https` (required for Chrome WebBluetooth + Camera + `DeviceOrientation` on non-localhost phones), and open `/phone.html` on the Bluefox NX1.

---

## 5. Ready-to-Paste Prompt for Claude

```text
I am continuing development on the Axial SCX30 Telepresence, BLE RC, and 3D Multi-Sensor VSLAM project at:
/home/ecca/.gemini/antigravity/scratch/scx30-telepresence

Please read `/home/ecca/.gemini/antigravity/scratch/scx30-telepresence/HANDOFF.md` and `/home/ecca/.gemini/antigravity/scratch/scx30-telepresence/README.md` first to get full context on the hardware (Axial SCX30, GP-M32 ESC, XIAO ESP32-C6, Bluefox NX1 phone, 4x TOF400C, 8x8 VL53L5CX, D500 360° LiDAR), the browser VSLAM + 3D Orbit map codebase (`public/js/vslam.js`, `public/js/sim-world.js`, `public/js/app.js`), and the test suite (`tests/test_suite.py --spawn --port 18080`).

After reading those files, confirm you're ready and let's work on: [DESCRIBE YOUR NEXT TASK HERE].
```
