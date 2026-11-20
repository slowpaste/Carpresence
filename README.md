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

## Hardware Wiring (SCX30 + GP-M32 + XIAO ESP32-C6 + 3× TOF400C VL53L1X)

### 1. Physical XIAO ESP32-C6 Top-Down Pin Map
```
                   ┌───────────[ USB-C ]───────────┐
      (Free)  D0 ──┤ 1                          14 ├── 5V   <── GP-M32 ESC 5V BEC + Servo Red + D500 P5V
  (ESC PWM)   D1 ──┤ 2                          13 ├── GND  <── Common Ground (ESC + Servo + 3x ToF + D500)
 (Servo PWM)  D2 ──┤ 3                          12 ├── 3V3  ──> 3x TOF400C VIN Bus (Safe 3.3V Logic!)
(XSHUT Left)  D3 ──┤ 4                          11 ├── D10  (Free / Aux)
  (I2C SDA)   D4 ──┤ 5                          10 ├── D9   <── D500 360° LiDAR UART TX (230400 baud)
  (I2C SCL)   D5 ──┤ 6                           9 ├── D8   (Free / Optional Front ToF XSHUT)
(XSHUT Right) D6 ──┤ 7                           8 ├── D7   ──> Rear TOF400C XSHUT
                   └───────────────────────────────┘
```

### 2. Master Connection Table

| Signal / Bus | GP-M32 30A ESC | Axial SX112 Servo | 3× TOF400C (`VL53L1X`) | XIAO ESP32-C6 Pin |
| :--- | :--- | :--- | :--- | :--- |
| **5V Power Bus** | 5V BEC (Red) | Servo Red (+5V) | *Do NOT connect to 5V* | **`5V` (Pin 14)** *(splice Servo Red directly to ESC BEC Red)* |
| **3.3V Sensor Bus** | — | — | All 3 **`VIN`** pins (Daisy-chained) | **`3V3` (Pin 12)** *(keeps I²C pull-ups strictly at 3.3V)* |
| **Ground Bus** | GND (Black) | Servo Black/Brown | All 3 **`GND`** pins (Daisy-chained) | **`GND` (Pin 13)** |
| **Throttle PWM** | White / Signal | — | — | **`D1` (`GPIO1`)** |
| **Steering PWM** | — | White / Signal | — | **`D2` (`GPIO2`)** |
| **I²C Data (`SDA`)** | — | — | All 3 **`SDA`** pins (Daisy-chained) | **`D4` (`GPIO22`)** |
| **I²C Clock (`SCL`)** | — | — | All 3 **`SCL`** pins (Daisy-chained) | **`D5` (`GPIO23`)** |
| **Left ToF `XSHUT`** | — | — | **Left** Sensor `XSHUT` (`+65°`) | **`D3` (`GPIO21`)** → Assigned I²C `0x30` |
| **Right ToF `XSHUT`** | — | — | **Right** Sensor `XSHUT` (`-65°`) | **`D6` (`GPIO16`)** → Assigned I²C `0x31` |
| **Rear ToF `XSHUT`** | — | — | **Rear** Sensor `XSHUT` (`180°`) | **`D7` (`GPIO17`)** → Assigned I²C `0x32` |
| **D500 360° LiDAR `Tx`**| — | — | D500 Pin 1 `Tx` (`3.3V` UART, `230400` bps) | **`D9` (`GPIO20`)** (`Serial1` RX) *(or USB-UART to NX1 USB-C OTG)* |
| **D500 360° LiDAR `P5V`**| 5V BEC (Red) | — | D500 Pin 4 `P5V` (`~290 mA`) + Pin 3 `GND` | **`5V` / `GND` Bus** *(leave D500 Pin 2 `PWM` floating for default 10 Hz spin)* |
| **ToF `GPIO1` (`INT`)**| — | — | Leave unconnected | — |

### 3. Practical Harness & Soldering Tips for 1/30 Scale
1. **Why power the `TOF400C` modules from `3V3` (Pin 12) instead of `5V`:**
   - Each `TOF400C` board includes onboard `10 kΩ` pull-up resistors on `SDA`, `SCL`, and `XSHUT` tied to `VIN`. Because the ESP32-C6 is a **3.3V logic chip** (not 5V-tolerant on GPIOs), powering `VIN` from the XIAO's **`3V3`** pin guarantees all I²C and `XSHUT` lines stay strictly at 3.3V.
   - Three `10 kΩ` pull-ups in parallel equal **`3.33 kΩ`**, which is the ideal pull-up resistance for 400 kHz Fast-Mode I²C—you do **not** need to remove any resistors from the breakout boards.
2. **Compact Y-Splice / Daisy-Chain Harness (No Breadboard Needed):**
   - Use flexible **28–30 AWG silicone wire**.
   - Daisy-chain the 4 shared bus wires (**`3V3`**, **`GND`**, **`SDA`**, **`SCL`**) from the XIAO (`3V3, GND, D4, D5`) to the **Left** `TOF400C` → **Right** `TOF400C` → **Rear** `TOF400C`.
   - Run 3 single wires for **`XSHUT`** from **`D3`** (Left), **`D6`** (Right), and **`D7`** (Rear).
   - Leave the standard pin headers **unsoldered** on the `TOF400C` boards and solder the 30 AWG silicone wires directly into the plated through-holes to save height and weight on the 1/30 chassis.
3. **USB Flashing Safety Note:** Disconnect the truck's 2S LiPo battery before plugging USB-C into the XIAO ESP32-C6, or place a small Schottky diode (`1N5817` / `SS14`) on the 5V BEC wire into the XIAO `5V` pin so your computer's USB 5V and the ESC's 5V BEC do not back-feed each other.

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
- **ESC speed curve.** The brain learns ESC pulse → ground speed in 20 µs bins per direction from the lidar. While a pulse is held steady, it compares how far the scan matcher says the truck moved with the time taken. This captures the ESC's dead band and non-linear response, which the physics line (speed ∝ pulse) can't. The curve is the speed prior for SLAM and the throttle model for autonomy and assisted driving. It is saved in the brain's storage on the phone, and the Driving menu shows its state. Reset it by sending the brain `{"type":"brain_cmd","cmd":"resetSpeedCurve"}`.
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
