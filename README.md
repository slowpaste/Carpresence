# Axial SCX30 Telepresence, BLE Control & Monocular+IMU VSLAM

A complete browser-based telepresence driving, BLE RC bridge, **Monocular + IMU Visual-Inertial SLAM**, **Click-to-Drive Autonomy**, and **3D Synthetic Testing Platform** for:
- **Truck:** Axial SCX30 (1/30 rock crawler, stock `SX112` micro steering servo)
- **Drivetrain:** GOUPRC 5000KV 1621 Brushless Motor + Aluminum Transmission + **GP-M32 30A Brushless ESC**
- **Microcontroller:** **Seeed Studio XIAO ESP32-C6** (acting as a 50 Hz BLE RC Receiver)
- **Onboard Phone:** **Bluefox NX1** (Android 15 mini smartphone, rear camera + 9-DOF IMU & Magnetometer Compass + Wi-Fi / 4G LTE)

---

## System Architecture

```
[Operator Browser (/index.html)]
   ├── Gamepad / Keyboard / Click-on-VSLAM-Map (A* + Pure Pursuit)
   ├── Monocular + IMU + LiDAR SLAM (3D voxel map + scan-to-map matching + loop-closing pose graph)
   └── WebRTC + WebSocket Relay (/ws?role=operator)
           ▲
           │ Wi-Fi or 4G LTE (Tailscale / Reverse Proxy / LAN HTTPS)
           ▼
[Bluefox NX1 Chrome (/phone.html)]
   ├── Streams Rear Camera (WebRTC + JPEG fallback) & DeviceMotionEvent IMU
   └── Relays 8-byte Control Frames over WebBluetooth (GATT WriteNR, 50 Hz)
           ▲
           │ Bluetooth Low Energy (BLE)
           ▼
[Seeed Studio XIAO ESP32-C6]
   ├── D1 -> GP-M32 30A ESC Throttle PWM (50 Hz, 3s arming, 250ms failsafe, crawl curve)
   └── D2 -> Axial SX112 Steering Servo PWM (50 Hz, 1150..1850 µs endpoint clamp)
```

### Phone app (recommended): `android/`

**Mount:** the NX1 lies flat on the roof, screen up, its top end over the hood. The main camera
looks down into a small 45° mirror on the hood (the app un-mirrors and crops the picture to
640 × 400; **⚙ → Camera** cycles the flip if your mirror sits differently). The D500 sits on the
bottom half of the screen, so the app is portrait and everything is in the top half. **⚙ → Level**
measures how the phone sits on the roof (truck on flat floor).

**Built-in login:** put the relay address and a device token in `android/truck-key.properties`
(gitignored; `relayUrl=`, `relayUser=`, `relayToken=`) and `android/build.sh` compiles them in.
The app then goes online on launch, even from a locked screen, with nothing typed; it renews the
token weekly (`POST /api/renew`) so it never expires. Anyone who scans the QR code is driving
straight away (2-hour guest session); at glub.plub.club the driver logs in once per browser.

The **Teleplisence** Android app makes the NX1 the whole truck computer. No laptop or browser is needed on the truck.

```
[Operator browser]  http://<phone-ip>:8080/   (same cockpit; switches to Live hardware on its own)
        ▲  WebSocket: control / brain_cmd ↑   video (JPEG) · IMU · telemetry · lidar · SLAM state + map ↓
        ▼
[NX1: Teleplisence app, foreground service]
   ├── HTTP + WebSocket server on :8080 (serves public/, relays like server.py)
   ├── BLE GATT client → XIAO ESP32-C6 (auto scan/reconnect, WriteNR control, telemetry notify,
   │     247-byte MTU + full D500 scan stream: 5 checksummed LD packets per notify, ~18 KB/s,
   │     assembled into revolutions → `{"type":"lidar"}` to the brain, or to operators when no brain runs)
   ├── Front camera (CameraX) → 640×480 JPEG, ~12 fps
   ├── IMU (accel + gyro + rotation vector) → vehicle frame, 50 Hz, mount tilt calibrated from gravity
   └── Brain: public/brain.html in an off-screen WebView = the same vslam.js + navigation.js
       (30 Hz, ~4–6 ms per tick on the Helio G85); drives autonomously only while an operator is connected
```

- **Build and install** (the phone is on USB with debugging allowed): `android/build.sh --install`. The JDK 21, Android SDK and Gradle live in `~/.local/share`.
- **Use:** scan the "Scan to drive" QR code on the phone's screen (glub.plub.club when the phone is logged in, otherwise its own address), `http://<phone-ip>:8080/`, from any browser on the same network. Over USB instead: `adb forward tcp:18888 tcp:8080`, then `http://localhost:18888/`.
- **On the phone's screen:**
  - **Front camera: truck's left/right** sets which end of the sideways phone the lens is on. It controls the image rotation, the IMU axes and the screen orientation.
  - **Calibrate level:** with the truck still on flat floor, it measures the phone's lean-back angle (8° by spec) and saves it.
  - **SLAM: on phone / elsewhere** turns the on-phone brain off. To run the brain somewhere else, open `http://<phone-ip>:8080/brain.html` on a laptop or server. The `server.py` + `phone.html` setup also accepts a brain at `/brain.html`.
- **Telepresence call:** open the cockpit as `https://<phone-ip>:8443/` and click **Call truck**. Accept the self-signed certificate warning once, because browsers only allow the webcam on HTTPS or localhost.
  - Your webcam and voice appear full screen on the NX1, which faces the room, and play on its loudspeaker. The NX1's microphone plays back to you.
  - **Mic on/off** and **Cam on/off** are separate toggles. Set them before calling or change them during a call; they carry over between calls. With your camera off, the truck screen shows an "Operator camera off" card; with your mic off, its badge reads "operator muted". Your own picture shows in the camera view's corner while your camera is on.
  - It is WebRTC peer-to-peer, with signalling over the cockpit's WebSocket (`call_*` messages that the app routes to `public/face.html`, the page on the phone's screen).
  - The truck's own camera stays on the JPEG feed, because CameraX holds the front camera for the video and SLAM.
  - It works on the same network; calls over 4G or the internet would need a TURN server.
  - Automated check: `public/calltest.html` places a call with Firefox's fake devices and reports WebRTC stats.
- **Live cockpit check:** `public/livetest.html` runs the real cockpit against the phone in an iframe. It reports JS errors, whether the frame loop is still advancing, and the camera frame rate actually drawn. The results go to `role=brain` WebSocket listeners.
  - The phone screen's control panel hides during a call; the ⚙ corner button brings it back.
- **Phone benchmarks** (Chrome on the NX1, `python3 tests/mapping_bench.py --adb <path-to-adb>`):
  - Mapping: 4.7 ms mean / 82 ms max SLAM per frame; the phone simulates the 130 s run in 104 s.
  - Navigation bench: 11/11 tasks, 0 collisions, 2.2 cm mean final error, worst plan 64 ms.

---

## Hardware Wiring (SCX30 + GP-M32 + XIAO ESP32-C6 + D500 + 3× TOF400C + 8x8 VL53L5CX)

Everything runs from the truck's 2S LiPo through the ESC's 5 V output (BEC); the phone only
powers itself. The D500 talks to the XIAO (not the phone's USB).

### 1. Physical XIAO ESP32-C6 Top-Down Pin Map
```
                       ┌───────────[ USB-C ]───────────┐
 (D500 PWM, opt.) D0 ──┤ 1                          14 ├── 5V   <── 5 V bus: ESC red + servo middle + D500 P5V
  (ESC throttle)  D1 ──┤ 2                          13 ├── GND  <── Ground bus: ESC black, servo, D500, ToFs, 8x8
 (Servo signal)   D2 ──┤ 3                          12 ├── 3V3  ──> 3.3 V sensor bus: 3× TOF400C VIN + 8x8 VIN
  (XSHUT Left)    D3 ──┤ 4                          11 ├── D10  ──> 8x8 VL53L5CX XSHUT (enable)
  (I2C SCL)       D4 ──┤ 5                          10 ├── D9   <── D500 Tx (230400 baud)
  (I2C SDA)       D5 ──┤ 6                           9 ├── D8   (free: optional front ToF XSHUT)
  (XSHUT Right)   D6 ──┤ 7                           8 ├── D7   ──> Rear TOF400C XSHUT
                       └───────────────────────────────┘
```

### 2. Master Connection Table

| Signal / Bus | Wire on this truck | XIAO ESP32-C6 pin |
| :--- | :--- | :--- |
| **5 V bus** | ESC lead **red** (BEC out) · servo **middle black** (+5 V) · D500 pin 4 `P5V` (dotted-with-dots wire) | **`5V`** (pin 14) |
| **Ground bus** | ESC lead **black** · servo **outer black** · D500 pin 3 `GND` (dotted-with-+ wire) · all ToF `GND` · 8x8 `GND` | **`GND`** (pin 13) |
| **3.3 V sensor bus** | All 3 TOF400C `VIN` · 8x8 `VCC` (*never on 5 V*) | **`3V3`** (pin 12) |
| **Throttle** | ESC lead **white with red line** | **`D1`** (`GPIO1`) |
| **Steering** | Servo **gray** (outer) | **`D2`** (`GPIO2`) |
| **I²C `SDA`** | All 3 TOF400C `SDA` + 8x8 `SDA` (daisy-chained) | **`D5`** (`GPIO23`) |
| **I²C `SCL`** | All 3 TOF400C `SCL` + 8x8 `SCL` (daisy-chained) | **`D4`** (`GPIO22`) |
| **Left ToF `XSHUT`** | Left TOF400C (`+60°`, 30° forward of straight out) → I²C `0x30` | **`D3`** (`GPIO21`) |
| **Right ToF `XSHUT`** | Right TOF400C (`−60°`) → I²C `0x31` | **`D6`** (`GPIO16`) |
| **Rear ToF `XSHUT`** | Rear TOF400C (`180°`) → I²C `0x32` | **`D7`** (`GPIO17`) |
| **8x8 `XSHUT`** | VL53L5CX enable (stays at I²C `0x29`, switched on after the ToFs are moved) | **`D10`** (`GPIO18`) |
| **D500 `Tx`** | D500 pin 1 (**long-dashed** wire; the circle on the LDROBOT board marks it) | **`D9`** (`GPIO20`, `Serial1` RX) |
| **D500 `PWM`** | D500 pin 2 (**mostly white** wire). Optional: unconnected = its own 10 Hz | **`D0`** (`GPIO0`), or leave it loose and insulated |
| *Unused* | `GPIO1` on every ToF and on the 8x8 (interrupt outputs) | — |

**Identifying wires.** Servo plugs put **+5 V in the middle** (signal · + · ground), whatever the
colours: on the SX112 the gray outer wire is the signal and the *middle black* is +5 V. The D500
cable's markings mean nothing electrically: go by the order from the circle-marked end (Tx, PWM,
GND, P5V) and check with a meter before the XIAO is involved (P5V ≈ 5 V, GND 0 V, Tx 2.5–3.3 V
flickering, with the lidar on its own driver board).

**Reversed motors.** This truck's ESC and servo run the other way round from the commands; the
firmware mirrors both pulses at the output (`REVERSE_ESC`, `REVERSE_STEER`). Everything else
(the cockpit, the brain, the reflexes, the telemetry) keeps "+ = forward / right".

### 3. Practical Harness & Soldering Tips for 1/30 Scale
1. **Why the ToFs and the 8x8 are on `3V3` (pin 12), not `5V`:**
   - The breakouts' I²C (and `XSHUT`) pull-ups go to their `VIN`; the ESP32-C6 is **3.3 V logic**
     and not 5 V tolerant, so `VIN` from **`3V3`** keeps every bus line at 3.3 V.
   - Three `10 kΩ` TOF400C pull-ups in parallel make `3.33 kΩ`, fine for 400 kHz I²C; the 8x8
     board's own pull-ups add in parallel, still fine. Don't remove any.
   - The 8x8 draws ~100 mA while ranging (ToFs ~20 mA each). If the XIAO browns out with
     everything running, give the 8x8 its own small 3.3 V regulator from the 5 V bus.
2. **Compact daisy-chain harness (no breadboard):**
   - **28–30 AWG silicone wire**, soldered straight into the boards' through-holes (no headers).
   - Daisy-chain **`3V3`, `GND`, `SDA`, `SCL`** from the XIAO (`3V3, GND, D5 = SDA, D4 = SCL`) to the Left →
     Right → Rear TOF400C → 8x8.
   - Single wires for the enables: **`D3`** (Left), **`D6`** (Right), **`D7`** (Rear), **`D10`** (8x8 `XSHUT`).
3. **The 5 V bus is the ESC's BEC:** it carries the servo, the XIAO and the D500 (~290 mA). If the
   XIAO or the lidar resets when steering hard, the BEC can't keep up: add a separate 5 V
   regulator for the electronics.
4. **USB safety (no diode fitted):** never have the XIAO's USB-C plugged in while the LiPo is
   connected; the computer's 5 V and the ESC's 5 V would back-feed each other. Unplug the LiPo to
   flash or debug. (Alternative: a Schottky diode, `1N5817` / `SS14`, on the BEC wire into `5V`.)
5. **Mounting:** the D500 level and rigid on the cabin roof, its **270° mark facing forward**; the
   8x8 centred on the hood, ~62 mm up, tilted ~12° down, clear of the bumper.

> **SDA on `D5`, SCL on `D4`:** that's how this truck's harness was soldered; the ESP32-C6 can
> put I²C on any pins, so the firmware follows the harness (`PIN_I2C_SDA` / `PIN_I2C_SCL`).
>
> **The "8x8" board is a VL53L3CX** (its ID registers read `EA AA`; a VL53L5CX reads `F0 02`):
> single zone, ~3 m, multi-target. It's wired the same way; it just has no 8×8 grid.

> **Firmware status:** the front VL53L3CX is read (moved to I²C `0x34`, short mode, 33 ms) and
> sent as `frontCm`, byte 11 of the now 12-byte telemetry; targets near the floor's distance
> (`FRONT_FLOOR_MM`, 200 mm: 44 mm up and level, measured) are ignored. A VL53L7CX is on order to
> replace it (same wiring; its `LPn` goes to `D10`). The D500 speed control on `D0` is not driven yet.

---

## Quick Start: 3D Synthetic Simulator (No Hardware Required)

1. Start the zero-dependency server:
   ```bash
   python3 server.py --port 8080
   ```
2. Open `http://localhost:8080` in your browser.
3. Wait 1.5 seconds (or click **Arm Now**) for the virtual GP-M32 ESC arming sequence (`ARMING` → `READY`).
4. Drive using:
   - **Xbox / PlayStation / USB Gamepad** (`Left Stick` steer (and throttle), `R2/L2` throttle, `Right Stick` orbit the 3D map, hold `R1`/`L1` zoom in/out, `R3` map/car lock, `A` Crawl Mode, `B` E-Stop, `Y` onboard/chase camera, `Select` main view camera/map; in the simulator with the chase camera as the main view, `Right Stick` / `R1`/`L1` orbit and zoom the chase camera instead and `R3` re-centres it)
   - **Keyboard** (`W/A/S/D` or Arrow keys, `Space` E-Stop, `C` switch camera, `M` toggle Crawl Mode, `V` swap camera/map, `T` map 2D/3D)
   - **Mouse / Touch Virtual Joystick**
   - **Click-to-Drive on the Top-Down VSLAM Map:** Choose **Map** as the main view (or click the small map), then click anywhere on it to plan a **kinematically feasible Hybrid A\*** path (real 18 cm turning radius, forward and planned reversing, footprint clearance) and let the speed-profiled **Pure Pursuit** tracker drive the SCX30 there (or click **Explore**). The path is drawn blue for forward and amber for reverse.
5. Map views: `[2D | 3D]` and `[Fit | Follow | Free]` on the map show the *current* mode highlighted. The **compass** (bottom-right of the map) always points north; The cockpit opens on an expanded 3D map that follows the truck. It is map-locked while you use the mouse/keyboard and car-locked (heading-up) once you use a gamepad; each device remembers your own compass choice. Click it to switch between *Map* (north-up / fixed 3D camera) and *Car* (view turns with the truck's heading and follows it on a soft spring). Points are coloured by height on a smooth gradient (legend top-left). **Re-optimize map** searches all keyframes for loop closures and rebuilds the map.
6. Mapping benchmark: `python3 tests/mapping_bench.py --assert` (headless Firefox).
   Long-run / robustness options via `--extra`: `laps=12` (per-lap precision, ghosts, pruning, frame times), `kick=200:0.4:0:15` (inject a 40 cm / 15° pose error at 200 s), `realism=1` (1° lidar mount tilt), `physics=0` (kinematic model instead of the MuJoCo rigid-body truck), `seed=N` (noise realisation; compare several), `sensors=tof4,tof8`. Pass `--seconds` for long runs.
   Truck physics check (MuJoCo): `python3 tests/mapping_bench.py --page physicstest.html` (rest, launch/brake, turning, rock climbing; `--extra shots=1` for snapshots).
7. Navigation benchmark: `python3 tests/nav_bench.py --workers 3 --assert` (11 click-to-drive tasks through the full control chain; about 4 min). Explore check: `python3 tests/nav_bench.py --explore 240 --assert`.

### Manual driving over lag (Driving menu)

Driving by stick over the internet means steering from video that is a few hundred milliseconds old, with commands that arrive as late. The cockpit's **Driving** menu turns on aids borrowed from game netcode; all of them can be tried in the simulator with **Link lag** set to 150–800 ms.

- **Assisted** (default on). The stick asks for a *speed and a turn* instead of raw ESC/servo pulses. The loop runs where SLAM runs: in the brain on the phone (the cockpit sends `drive` intents) or in the cockpit itself when SLAM runs there. It holds the asked speed through the learned ESC curve plus a speed controller on the lidar-anchored pose, and limits speed to what can still stop 3 cm short of anything the D500 or the side/rear ToFs see along the arc the body will sweep (`public/js/assist.js`, `proximity.js`). If intents stop arriving, the brain sends neutral and then goes quiet, so the ESP32's 250 ms failsafe holds. E-STOP is always sent raw.
- **Predict through lag** (default on). Display only; nothing here ever drives the truck. It works like client-side prediction in games (`public/js/predict.js`). The pose shown is `age` old (brain states carry the phone's clock), and input reaches the truck half a round trip later. Replaying the commands already in flight gives a dashed yellow **ghost** on the map: where the truck will be when the current input lands. From the ghost, a yellow **path ribbon** shows where the current stick takes it, drawn on both the map and the camera picture, with a red bar where assisted driving would stop. While turning, the camera picture is shifted by the predicted turn (VR-style reprojection), which leaves a dark strip on the edge it turns toward.
- **Proximity glow** (default on). A red glow on the camera view's left and right edges for something beside the body. The bottom edge glows for something in front, and both bottom corners for the rear. It fades in from 15 cm of clearance to full at 4 cm, and is stronger on the side you steer toward.
- **Lag readout.** The HUD shows `link N ms`, a round trip measured by ping/pong with the phone, which answers with its own clock. Control and `drive` messages carry the phone-clock send time and an allowance (half a round trip + 200 ms, 300–900 ms). The phone drops any that arrive later than that (`late dropped` in the HUD; `clients.staleControl` in `/api/status`).
- **ESC speed curve.** The brain learns ESC pulse → ground speed in 20 µs bins per direction from the lidar. While a pulse is held steady, it compares how far the scan matcher says the truck moved with the time taken. This captures the ESC's dead band and non-linear response, which the physics line (speed ∝ pulse) can't. The curve is the speed prior for SLAM and the throttle model for autonomy and assisted driving. It is saved in the brain's storage on the phone, and the Driving menu shows its state. Reset it (and the driving model below) by sending the brain `{"type":"brain_cmd","cmd":"resetSpeedCurve"}`.
- **Learned driving model** (`motion-model.js`). Alongside the speed curve, the brain learns what the truck does with each servo pulse and how quickly it responds:
  - **Turning:** curvature per 25 µs of steering pulse, each side separately, from heading change ÷ distance driven (scan matching). This captures the real full-lock radius, left/right asymmetry and any drift at centre.
  - **Speed response**, separately for speeding up and slowing down: fitted to the distance covered after each throttle step.
  - **Steering response:** fitted to the gyro's turn rate after each steering step.

  It is used by the planner (turning radius), assisted driving and autonomy (steering for a wanted curvature, servo lag) and the cockpit's lag prediction (the brain sends it as `brain_model` every 2 s). It is saved next to the speed curve, and the Driving menu shows its progress. Until a bin or response time has data, the bicycle model and default times stand in. The simulator always uses the spec truck.
- **Falling over.** The phone stops all input when the truck stays tilted past 60° for 0.3 s. The brain stops mapping sooner, past 50° for 0.15 s from its own IMU, and takes back everything it mapped since the truck started tipping (past 12°, plus 0.4 s for the lidar's lag). A short undo journal in the voxel map, keyframes, trail and pose makes that exact. The cockpit shows "Controls paused due to a catastrophic tragedy". Driving and mapping stay paused until the truck is flat (under 15°) and steady for 1.5 s and a driver ticks "I have taken a motor vehicle safety course" and presses Resume. The throttle then has to be released once.
- **Hand-speed ramps.** The firmware ramps the ESC pulse only away from neutral, 0 to full in 60 ms; easing off follows immediately, and crossing neutral stops at neutral first. The phone limits steering steps to centre-to-lock in 40 ms, so a late burst of frames comes out as a quick ramp rather than a jump. Both are faster than a thumb or trigger finger.
- **Reflex stops in the firmware**, which work whatever the lag. The rear ToF under 65 mm blocks reverse. A side ToF under 50 mm blocks forward while steering toward that side by more than 30 %, which catches the inner side clipping a corner the camera can't see. Both cut straight to neutral instead of through the slew limit. The simulator's firmware twin does the same.

---

## Flashing the XIAO ESP32-C6 Firmware

Using **PlatformIO**:
```bash
cd firmware/xiao_esp32c6_ble_rc
pio run -t upload
```
Or open `firmware/xiao_esp32c6_ble_rc/xiao_esp32c6_ble_rc.ino` in the **Arduino IDE** with board `XIAO_ESP32C6` and library `ESP32Servo`.

---

## Live Hardware Mode (Bluefox NX1 + Wi-Fi or 4G LTE)

Chrome requires **HTTPS** (secure context) for `navigator.bluetooth` and `getUserMedia` when connecting from a phone over LAN Wi-Fi or 4G LTE (e.g., via Tailscale):
```bash
python3 server.py --port 8443 --https
```
1. On the **Bluefox NX1**, open Chrome to `https://<your-host>:8443/phone.html`.
2. Tap **Pair SCX30-XIAO-C6 (BLE)** and select `SCX30-XIAO-C6`.
3. Tap **Start Camera + IMU + Relay**.
4. On your driving computer, open `https://<your-host>:8443`, choose **Live hardware** in the header, and drive with your gamepad!
