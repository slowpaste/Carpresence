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
token weekly (`POST /api/renew`) so it never expires. There is no login screen on the phone (its
keyboard is under the lidar): get a token with `curl -s https://<relay>/api/login -H 'Content-Type:
application/json' -d '{"user":"…","password":"…"}'` and rebuild. A refused key is retried on Start link. Anyone who scans the QR code is driving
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
- **Telepresence call:** the cockpit calls the truck by itself whenever it is live with the phone on the link, with everything off. Open it as `https://<phone-ip>:8443/` (accept the self-signed certificate once), because browsers only allow the webcam and microphone on HTTPS or localhost.
  - Three buttons choose what goes each way, all off at first: **truck sound** (the NX1's microphone on your speakers), **microphone** (your voice on the truck's loudspeaker) and **webcam** (you, full screen on the NX1, which faces the room). The microphone and webcam are only opened when turned on and are closed again when turned off, so there's no permission prompt or webcam light until you ask. They go onto the running call without renegotiating, and carry over to the next call.
  - With your webcam off, the truck screen shows a head-and-shoulders silhouette, which the picture sway still moves. With your mic off, its badge shows a muted microphone. Your own picture shows in the camera view's corner while your webcam is on.
  - If another cockpit already holds the call, this one retries every 30 s; after a failure it retries after 8 s.
  - It is WebRTC peer-to-peer, with signalling over the cockpit's WebSocket (`call_*` messages that the app routes to `public/face.html`, the page on the phone's screen).
  - The truck's own camera stays on the JPEG feed, because CameraX holds the front camera for the video and SLAM.
  - It works on the same network; calls over 4G or the internet would need a TURN server.
  - Automated check: `public/calltest.html` places a call with Firefox's fake devices and reports WebRTC stats.
- **Lidar preparation** (`public/js/lidar-prep.js`, in the brain before SLAM): each D500 turn has weak returns (intensity < 25), edge ghosts (the "mixed" points a beam gives between a near edge and the wall behind) and lone strays removed; a turn with a big gap or far fewer points than usual (lost BLE batches) is still mapped but doesn't correct the pose; and every point is moved from where the truck was when it was measured to where it is now, from the gyro and speed of the last 2 s. That undoes both the smear of a turn taken while turning and the delay before it reaches the brain. Scan matching then uses evenly spaced points (one per 4 cm, so near walls don't drown out far ones), with glancing returns counting less. The brain's `perf.lidarPrep` shows what was dropped per turn and how old turns are when mapped. Every lidar turn is now mapped: before, a turn arriving between two of SLAM's 20 Hz mapping steps was thrown away, often several in a row.
- **Replaying a recorded run** (`tests/replay_run.py runs/<run>.zip`): runs a downloaded run through the brain's SLAM in headless Firefox, faster than real time (`public/js/replay.js`, `public/replay.html`; it mirrors brain.js's step), with one or more settings (`--configs '[{}, {"prep": false}, {"minIntensity": 25}, {"lidarShiftMs": 20}, {"yawDeg": 1}, {"camera": false}]'`), and prints map scores for each: occupied and lone (speckle) cells of SLAM's map, how closely walls seen from far-apart keyframes agree, scan-match rate, loop closures. `--save-shots DIR` writes the map of each. The run is unpacked to `public/replays/` (not committed, like `runs/`). Findings on the first run (8 minutes, gentle driving): the replay ends within 9 cm of where the live brain was; the preparation gives 9% fewer occupied cells and 30% fewer lone ones; lidar timing ±30 ms and mounting yaw ±1.5° make no difference (calibration fine); the camera's visual odometry costs half the SLAM time without changing the map; beyond 2 m, mid-strength returns are the noisy ones, and an intensity cut of 25 trims the map 3% more without losing coverage.
  Findings on the next two runs: driving quickly (turns up to 2 rad/s), the raw lidar's map slipped (walls doubled, the end heading 24° off), while the prepared, motion-corrected one stayed consistent (20% fewer occupied cells, 4× less speckle); motion correction off costs 16%, and shifting the lidar's time ±40 ms makes it worse either way (the timing is right). A turn only counts as broken from gaps in everything the D500 sent (no-return points included), not from open doorways or out-of-range directions. The lidar's turns reach the phone 20–35 ms after their last point, steadily. `public/followreplay.html?run=…&from=…&to=…` re-runs the leg tracker on a recorded run with the brain's recorded poses.
- **Timestamps:** IMU samples, lidar turns (`t`, `dur`, `clk`), ESP32 telemetry (`t`, `linkMs`) and camera frames (run log `ts`) carry their time on the phone's sensor clock (`elapsedRealtime`, s). The lidar's comes from the D500's own packet stamps (USB, or BLE with firmware that passes them through: 44-byte packets), else the BLE arrival time less 15 ms; the XIAO's `millis()` rides in telemetry bytes 14–17. Both are mapped onto the phone's clock from the least-delayed packets (`ClockSync.kt`). Older firmware still works without them.
- **Run log** (Capture menu, live): **Record run** / **End run** records everything the truck's sensors send, on the phone (`RunRecorder.kt`), for replaying a drive offline. Each run is a folder: `events.jsonl.gz` (one JSON line per lidar revolution, IMU sample, ESP32 telemetry, phone status, brain pose update and control frame, `t` = phone clock in ms; hub messages verbatim under `m`), `frames/<t>.jpg` (camera, up to 10 per second) and `meta.json` (phone status and calibration at start and end). The phone keeps writing on its own thread, so a weak link can't drop data. The menu lists finished runs: click to download a `.zip` (`/api/runs/<name>.zip`, on the truck's Wi-Fi; the relay can start and end runs but not download them) or ✕ to delete. A forgotten recording ends after 30 minutes, and the oldest runs are deleted to keep them under 4 GB.
- **Follow** (action bar; on the brain when it drives the real truck): follows the person standing in front of the truck by their legs in the D500 scan, keeping 0.7 m behind (`public/js/leg-follow.js`). Legs are leg-sized runs of points (3–25 cm) standing in front of what's around them, paired 8–60 cm apart; it starts on the person nearest straight ahead (within 2.5 m and ±75°), then only accepts what's near where they're predicted to be, so passers-by don't take over. It drives by re-planning a path to a spot just short of them, so the planner and driving aids still keep it off obstacles, at their pace: its speed is theirs plus a pull on the gap (up to 0.6 m/s in Full mode, above the 0.23 m/s cap for goals and Explore), and it doesn't brake for the end of each re-planned path while they keep walking. Legs right beside a wall or furniture don't stand out from it: while something is still where they were, the track is held there (up to 8 s since their legs were last seen) instead of being dropped. It waits while they stand (within 0.9 m: closing the last few cm would only be shuffling), stops if they're lost for 2.5 s or nobody is found in 4 s, and any driving input, goal, Explore or Stop ends it. The map shows the legs it sees (orange) and the person (pink ring). It needs the lidar running. Tests: `followtest.html` (cockpit simulator, with a walking person the lidar sees, `simWorld.addWalker`) and `followbraintest.html` (the brain, through desktop.html).
- **Live avoidance** (Driving menu → Autonomy; on by default; `public/js/live-avoid.js`): Go to, Explore and Follow react to the last lidar turn and ToF readings, not only to the map. A scan that shows something new on the path replans at once, on the move; meanwhile the truck takes the nearest steering arc with more room, and its speed follows the room left on that arc and the learned slow-down time. It stops only when no arc has room, then looks for another route (0.4 s) and backs off if there is none (1.2 s). Only points the plan doesn't know about change the steering, so planned passes close to walls aren't disturbed; a lone lidar point is ignored; floor and overhang returns are already out; the person being followed doesn't count. The free-distance check (also used by assisted manual) turns the body about the rear axle, as the truck does. It can't see what the lidar and ToFs can't: low things, stairs, glass. Tests: `tests/js/live_avoid_test.js`, `nav_bench.py` (`--extra live=0` turns it off).
- **Partial routes and patrol** (Driving menu → Autonomy; `driveConfig.partialPaths`): where the whole way isn't drivable (yet), the truck goes as far as it is and looks for the rest every ~1.2 s; with no way closer it retries for 15 s, then gives up. Too tight to plan from: it eases out along a checked arc. Explore goes to any reachable frontier, then patrols the place visited longest ago. The grid path (which ignores the turning radius) isn't used.
- **Keep moving through sensor gaps** (`driveConfig.blindDrive`): a lidar gap over 0.35 s is driven through from memory for 0.2–0.5 m (less in tight spots), slowing, then it waits. When scans stop matching the map and contradict it, nothing is written, a wider search looks for the pose (two scans must agree), and driving goes on at 0.12 m/s on what the scan shows, for at most 1.5 m.
- **Short plans** (`driveConfig.shortPlan`): the brain adds the next 0.4 s of commands to each `control` message (`short-plan.js`). If the next one is over 80 ms late the phone plays them, easing to a stop, instead of holding the last command. Needs the matching app; older apps ignore them.
- **People** (always, not only in Follow; `public/js/people.js`, in the brain, the cockpit simulator and the replay tool): every leg-shaped cluster in the D500 scan is tracked in room coordinates. One that has moved more than 22 cm, and stood twice where the map had already seen open floor in a ring 5–12 cm around it, is a person's leg, and stays one while it's in view. A new leg right beside one is the same person's. Their points are flagged: SLAM doesn't write them into the map as walls or match against them, but still clears the floor up to them, and where a leg was mapped while it stood still before walking off is erased. People block the planner (a 12 cm disc per leg) while seen and for 1.5 s after, except the person being followed (Follow keeps its own distance); the driving aids see every return anyway. They're pink dots on the map. Table and chair legs never move, so they stay. The open-floor test is what keeps wall ends and furniture edges out: they seem to slide 20–40 cm as the truck sees them from new angles (54 false people on the fast recording without it, 11 with it, holding back about 1 point per turn of ~500), but the rest of the wall is in the ring. Limits: someone needs to walk about half a metre before they count (2.2 s on the follow recording), someone standing right against a wall isn't recognised, and someone who stands still the whole time is mapped like furniture until later scans clear the spot once they've gone. Test: `peopletest.html` (someone walks across in front of the truck and back: no trail in the map, blocks the planner while seen; `?off=1` for comparison).
- **Phones** (touch and a small screen; `?mobile=1` / `?mobile=0` forces it): the view covers the whole screen. The bars hide in a drawer: the **▾** arrow at the top centre slides them in as rounded panels, well inside the screen's rounded corners and notch, with their buttons wrapping; **▴** puts them away. **E-STOP** stays on screen at all times (top right, clear of the corner). The joystick floats bottom-left (hidden while a gamepad is connected). Where the browser allows it, the first touch also hides the browser's own bars; iPhone Safari doesn't, so use Share → **Add to Home Screen** and open it from there for a true full screen (`manifest.webmanifest`). Two views: **Map** shows the map alone, in 3D with the camera picture projected into it; **Split** shows map and camera side by side, stacked when the phone is upright (`?mview=split`). On the map, tap to drive there; drag to pan (2D) or orbit (3D); pinch to zoom; twist two fingers to turn the view (the twist stays until the compass button resets it); two fingers drag to pan. Test: `python3 tests/mapping_bench.py --page mobiletest.html --window 1500,950` checks both views at iPhone sizes, the gestures, and the desktop minimise.
- **Minimising the camera window** (desktop): with the map as the main view and the camera picture projected into it, the **–** button on the camera window shrinks it to a small "Camera ▴" tab; click that to bring it back.
- **Live mode hides simulator-only controls** (`sim-only` class): Arm now, Onboard/Chase, simulated link lag, the desktop-brain and VR-sharing switches, the 8×8 ToF overlay, the sensor loadout and the 8×8 alignment.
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
   Real-lidar options: `lidarReal=1` makes the D500 behave like the real one (10 turns/s swept while the truck moves, 50 ms delay, edge ghosts, weak returns, lost batches; `bench-common.js realisticD500`), `lidarOff=lag,sweep,ghost,weak,drop,gap` turns flaws off, `lidarPrep=0` hands SLAM the raw turns, `matchEven=0` the old matching, `lidarHz`/`lidarN` the rate and points per turn. `preptest.html` checks the preparation itself on synthetic scans.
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
- **Perimeter ToFs on the map.** The brain also maps the four ToFs' returns (front, rear, and the sides turned 60° forward), each reading once, at each sensor's measured position and height. Only hits are used, because the telemetry can't tell "nothing in range" from "not fitted". The truck model on the cockpit's 3D map and in VR shows each ToF on the body, coloured by that side's proximity warning, with a dashed beam out to its reading. The colours use the same thresholds as the camera's red edge glow: green when clear, then amber from 15 cm to red at 4 cm, and grey with no data. The brain publishes the readings (`tof`) alongside `prox` in brain_state.
- **Camera picture in the 3D map** (Layers): **sphere** (default) puts the picture on a 1.5 m sphere around the camera, like VR's projection; it passes straight through the floor and only the lens's curve is applied. **depth (experimental)** follows each ray until the floor or an occupied map cell and tears at depth steps. **off** hides it. **Distance** (0.3–4 m, shown while it's on) sets how far from the camera the picture floats. Drawn as one half-transparent layer, framed in yellow.
- **Perimeter ToFs map close returns only** (≤ 0.2 m, `TOF_MAP_MAX_M` in `vslam.js`): they're there for low obstacles the D500 passes over, they're only trusted very close, so slightly-off mounts can't smear walls further out. Test: `python3 tests/mapping_bench.py --page camnavtest.html --window 1500,950` checks colours and the sphere projection on by default and that the left ToF warns with the truck parked 6 cm from a wall.
- **Falling over.** The phone stops all input when the truck stays tilted past 70° for 0.5 s (really over, not a steep climb). The brain stops mapping a little sooner, past 65° for 0.4 s from its own IMU. The cockpit shows "Controls paused due to a catastrophic tragedy". Driving and mapping stay paused until the truck is back on its wheels (under 35°, generous for uneven ground) for 1 s and a driver ticks "I have taken a motor vehicle safety course" and presses Resume. The throttle then has to be released once.
  - **Override:** clicking outside the notice's box takes control back straight away, upright or not: the phone's guard is reset (and won't trip again until the truck has been flat once) and the brain clears the map and maps again. Test: `--extra "override=1"` on the fall test.
  - **The map starts over.** A truck that fell has usually been picked up and set down somewhere else, so once it's upright the brain clears the map and starts a fresh one from where it stands, with its tilt estimate reset from gravity and visual tracking restarted. Camera colours are cleared with it.
  - **Colours.** Camera frames aren't used while the truck leans past 12°. In the cockpit's live colouring they're held for 0.9 s first, so the frames of a fall are still queued and are dropped when the brain reports it.
  - **Test:** `python3 tests/mapping_bench.py --page falltest.html --window 2000,900` explores in the simulator, knocks the truck onto its side, then sets it down elsewhere (`--extra "move=0.6&turn=2.5"`). Mapping must pause, the map must be cleared once it's upright, and the fresh map must land on the simulator's real walls and rocks.
- **Hand-speed ramps.** The firmware ramps the ESC pulse only away from neutral, 0 to full in 60 ms; easing off follows immediately, and crossing neutral stops at neutral first. The phone limits steering steps to centre-to-lock in 40 ms, so a late burst of frames comes out as a quick ramp rather than a jump. Both are faster than a thumb or trigger finger.
- **Reflex stops in the firmware**, which work whatever the lag. The rear ToF under 65 mm blocks reverse. A side ToF under 50 mm blocks forward while steering toward that side by more than 30 %, which catches the inner side clipping a corner the camera can't see. Both cut straight to neutral instead of through the slew limit. The simulator's firmware twin does the same.

### Camera colours and splat capture (Capture menu, `desktop.html`)

The driving camera colours the map, and the same frames make a Gaussian-splat dataset (`public/js/splat-capture.js`). It runs wherever SLAM runs, on the frame SLAM just processed:

- **On by default.** The 3D map shows camera colours where the camera has coloured cells and height colours elsewhere, so the map never looks empty before colours arrive. The VR view's Colours also start on camera.
- **Real truck, brain on the phone:** the cockpit colours the map itself (`live-colour.js`) from the phone's camera frames and the brain's published poses and lidar returns. Each frame is coloured about 0.2 s after it arrives, at the pose interpolated for when it was taken. Colours are tied to the world frame, so unlike `desktop.html` they don't move with loop closures. Pick **Camera** (or **Height**) in the colour buttons beside the map's 2D/3D buttons; Height is the default.

- **Colours.** Each tick's range returns (D500, perimeter ToF, 8×8) are projected into the picture and coloured. The suspension pitches and rolls the truck, so the D500 sweeps a band of heights near the floor rather than one ring. The free floor around the truck is painted the same way (2.5 cm cells on the SLAM ground height). Views blocked by an obstacle in the 2D map are skipped. The 3D map then shows camera colours instead of height colours (`T` for 3D).
- **Keyframes.** While capturing, it keeps the sharpest frame (variance of the Laplacian) each time the truck has moved about 8 cm or turned about 8°, with its camera pose.
- **Loop closures.** Colours and keyframe poses are stored relative to the SLAM keyframe they were seen from, like the map itself, so they move when a loop closure corrects the map.
- **Dataset.** **Save into a folder…** (Chrome/Edge) writes the frames as they are taken and refreshes poses and points every 10 s. **Download .zip** writes the same thing at once. It contains `images/`, COLMAP `sparse/0/*.bin` (PINHOLE), nerfstudio `transforms.json` and `points3D.ply` (coloured points, the splat's starting cloud). Train with [Brush](https://github.com/ArthurBrussee/brush) (any GPU, including AMD on Windows) by pointing it at the folder. The camera model comes from `camera-model.js`: the calibration from `calibrate.html` when there is one, otherwise the estimates in `vehicle-spec.js`. Colours are sampled through the lens distortion, and keyframes are saved undistorted, so the dataset stays PINHOLE.
- **Brain on a stronger computer: `desktop.html`.** It runs the brain (SLAM + navigation, `brain.js`) plus colours and capture, with a 3D map and the camera picture. Against the truck, open `https://<phone>:8443/desktop.html` on the same Wi-Fi and set the phone to ⚙ → **SLAM: elsewhere**, since only one brain may drive. Keep the tab visible: browsers slow background tabs to about one tick a second.
- **Testing it in the simulator.** In the cockpit (simulator mode), tick Capture → **Be the truck for desktop.html**. The simulator then connects to `server.py` as the phone, sending camera JPEGs, IMU, D500 revolutions and telemetry, and is driven by the brain's control frames while nobody steers in the cockpit. Open `http://<this server>:8080/desktop.html?sim=1` in another tab or on another computer. Explore there works because the cockpit also counts as a watching operator.
- **Headless check:** `python3 tests/mapping_bench.py --camera --extra "laps=1&capture=1" --save-capture /tmp/cap.zip --save-shots /tmp/shots`, then `python3 tests/splat_check.py /tmp/cap.zip --assert`. That checks the COLMAP and nerfstudio poses agree and that the points, projected with the exported poses, land on pixels of their own colour.


### Camera calibration (`calibrate.html`)

This measures the driving camera's lens and how it sits on the truck, using a ChArUco board (a checkerboard with ArUco markers) drawn on the screen of the computer showing the page. It uses OpenCV.js 4.10, loaded from the OpenCV docs site, so it needs internet. It takes frames from the same JPEG stream the cockpit gets: open it from the phone (`https://<phone>:8443/calibrate.html`) or the relay while the link is running.

1. **Screen size.** Hold any bank or ID card (85.60 × 53.98 mm) on the screen and drag the red outline to match it. This gives the board's real square size. It is remembered per screen and zoom level; changing the browser zoom or resizing the window redraws the board and clears the lens views.
2. **Lens.** Move the camera, or the truck, around the board: near, far, tilted, and with the board in each corner of the picture. A view is taken automatically when the camera holds still somewhere new. The preview shows the corners collected so far. After 18 views (or **Solve now** from 8 onward) it solves focal length, image centre and distortion (k1, k2, p1, p2) and reports the error in pixels, which should be well under 1.
3. **Mount.** Put the truck on the floor or a desk, facing the screen squarely at 30–50 cm. Enter the screen's backward tilt and the lens position measured with a ruler, then press **Measure**. The median of 15 views gives the camera's pitch, roll and yaw on the truck. Yaw is only as good as how square the truck is, so if it wasn't square, tick the box to keep yaw 0.
4. **Result.** The calibration is saved in this browser for this address; the cockpit and `desktop.html` opened from the same address use it. Calibrations are per address, so for other computers use **Copy for vehicle-spec.js** and paste the result over `CAMERA_CAL` in `public/js/vehicle-spec.js`. The truck's calibration of 2026-11-21 is built in there: 49° across, the camera rolled about 6° and pitched about 4° down. A calibration saved in a browser still takes precedence there. `lenstest.html` checks the built-in lens: undistortion round-trips and never folds over.

The simulator always uses its own, undistorted camera. To try the page without the truck, open `calibrate.html?synth=1`, which uses a simulated camera with a known lens and a crooked mount, and shows the true values next to the result. Headless tests: `python3 tests/mapping_bench.py --page calibtest.html` checks the maths against a known lens, the mount angles and the undistortion. `--page calibrate.html --extra "synth=1&auto=1"` runs the whole page by itself. Expect about ±0.3° on pitch and yaw and about ±0.05° on roll.

For now only the colours and the splat datasets use the calibration. Clicking the camera view to drive somewhere and the visual odometry still use the estimates.
---

### VR view (vr.html)

`/vr.html` (cockpit: **VR view ↗**) shows the brain's map as a 3D point cloud, with the truck, its trail and the live camera. It works in a WebXR headset (needs https, e.g. glub.plub.club; press **Enter VR**) or as a flat view in a browser. It joins as an operator like the cockpit, with the same login. It shows whatever is publishing: the real truck's brain, `desktop.html`, or a cockpit in simulator mode.

- **Simulator** (`sim-share.js`): while no phone is on the link, a cockpit in simulator mode publishes the simulated truck like a real one: pose, map and camera.
  - VR viewers on the same login see it and can drive it, send goals and use E-STOP. Their control frames take over the simulated ESP32 while nobody steers in the cockpit.
  - It only uploads while a VR page is asking (`sim_watch` every 2 s), so nothing goes out when nobody watches.
  - It's on by default; the switch is in the cockpit's Capture menu ("Share the simulator with VR viewers"). It's off while the simulator is the truck for `desktop.html`, because that brain publishes instead.
  - `server.py` passes these messages between operators only while no phone is connected. The relay does the same, and only between sessions of the same login. Text messages are limited to the sharing types; binary is the map and the JPEGs.

- **Dashboard:** live camera view, link status, and a compass showing the truck's heading. Tap the compass to switch between god view and driver view. The buttons cover:
  - projection on/off, its opacity and the image plane's distance;
  - painting the points from the camera, and point colours (height, or camera colours built up over time);
  - the trail, the driver-view variant and its smoothing time;
  - world or driver scale, the floor, point size and resetting the view.
- **God view (tabletop):** the world floats in front of you. Grip one controller to drag or turn it, or grip both to scale and turn it. The right stick also turns and scales.
- **Driver view:** your head sits at the truck's camera.
  - *Smoothed* (the default) follows a filtered, level copy of the truck's pose, so the truck's bouncing shows as the projection moving around you.
  - *Locked* follows the true pose but keeps your view level.
  - *Raw* includes the truck's pitch and roll, which can cause motion sickness.
  - Flicking the stick snap-turns 30°.
  - The camera projection is always placed at the true camera pose of its frame, so it lines up with the map.
- **Driving** (`vr-drive.js`, the same messages as the cockpit):
  - Right trigger drives forward and left trigger reverses or brakes; the left stick steers.
  - It sends the brain's assisted speed-and-turn requests when the brain offers them and assist is on, otherwise raw control frames.
  - It only sends while you're giving input, during E-STOP, or for 0.4 s after you let go. A VR viewer who isn't driving never fights a cockpit that is.
  - Any input cancels autonomy. A trigger pulled while its ray is on the dashboard clicks instead of driving, and a hand-tracking pinch never drives.
  - **Go to a spot:** point either ray at the ground (a yellow ring shows where) and press A or X. The brain plans a path there and a green ring marks the goal. Rays work from below the floor too, as in driver view at 1:1.
  - **B** toggles E-STOP and **Y** shows or hides the dashboard.
  - Dashboard row: Drive here on/off, E-STOP, Speed (slow by default, as in the cockpit), Explore, Stop autonomy, Honk.
- **View height (driver view):** grip either controller and move the hand down to rise above the truck, or up to sink back. You stay at the truck, straight above its camera. Driver views never show the truck itself or the yellow camera frustum, only the outline of the truck's base on the ground. The dashboard has View up / View down and a reset; the mouse wheel does the same in the flat view, and Reset view returns to the cab.
- **Arc pointer:** clicking the right thumbstick switches between a straight laser and an arc (the default), which follows a thrown object's path and lands on the ground with the wrist held level. With the arc, pushing the right stick forward throws further and pulling it back throws shorter; in god view this replaces the stick's world scaling, which the two-hand grip still does. A grey arc means it lands out of reach; A / X sends the truck to where it lands.
- **Truck model:** the same shape in VR and on the cockpit's 3D map (`truck-shape.js`, from `vehicle-spec.js`): hood, cabin, the phone on the roof with the D500 on it, the camera, the front ranging board, and the rear ToF on the spare-tyre holder. The body's tail ends 1 cm short of the 162 mm overall length; the rear ToF makes up the rest (`BODY_REAR_X` in `vehicle-spec.js`, also used by the simulator's body). The front wheels steer with Ackermann geometry and all four roll with the distance driven. Steering is taken from the path the truck actually drives (wheelbase × turn rate ÷ speed); when the truck is stopped it follows the steering command instead.
- **Camera calibration:** the projection, the dashboard view and the colouring all use the calibrated lens (`camera-model.js`). The projection and dashboard view are meshes, each vertex on its pixel's undistorted ray, so straight lines stay straight. The projection follows the measured mount angles. A shared simulator automatically uses the simulator's own camera.
  - **Image surface** cycles through flat planes at 0.5, 1, 2 and 4 m, and **floor + 3 m dome**. The floor option lays the picture on the ground in front of the truck, where it lines up with the map's floor, and puts the rest on a sphere 3 m from the camera.
- **Controls:**
  - Point and pull the trigger (or pinch) to press buttons. Grip the dashboard to move it. The right stick turns or scales the world in god view and snap-turns in driver view.
  - Flat view: drag to orbit or look, wheel to zoom, and click the dashboard. Keys: V switches the view, 1/2/3 pick the driver variant, P toggles the projection and R resets. W A S D, the arrows or a gamepad drive as in the cockpit, and Space is E-STOP. Shift+click or G sends the truck to the spot under the mouse.
- **Limits:** it uses the camera calibration saved in the headset browser, or `CAMERA_CAL` in `vehicle-spec.js`. Nothing has been tried on a real headset yet.
- **Sharing test:** `python3 tests/mapping_bench.py --page vrsharetest.html --window 2000,900` runs the cockpit simulator and `vr.html` with no brain. It checks that VR gets the sim's pose, map and camera, that VR controllers drive it, that a laser goal and an arc goal become the cockpit's goal, that gripping raises the driver view, that driver views show only the base outline, that a thumbstick click toggles the arc and the stick changes its reach, that the model's wheels roll forward and steer right in a right turn, that E-STOP stops it, and that sharing stops when the viewer leaves. The harness listens as `role=listener`, which hears operators like a phone does but doesn't count as one.
- **Test:** `python3 tests/mapping_bench.py --page vrtest.html --port 18300 --window 2400,1200 --extra explore=30 --save-shots DIR` runs the simulator as the truck, `desktop.html?sim=1` as the brain, and `vr.html` in its flat view. It checks the data arriving, the view modes, the projection's pose and the controller input. It also checks driving with synthetic controllers: the trigger moves the truck and cancels exploring, the truck stops on release, a pinch doesn't drive, the laser lands within a few mm of the pointed spot and the brain's path ends there, and B toggles E-STOP.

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
