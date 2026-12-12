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
[Bluefox NX1 phone app (android/)]
   ├── Streams the camera & IMU, runs the brain (SLAM + navigation)
   └── Relays 8-byte Control Frames over BLE (GATT WriteNR, 50 Hz)
           ▲
           │ Bluetooth Low Energy (BLE)
           ▼
[Seeed Studio XIAO ESP32-C6]
   ├── D1 -> GP-M32 30A ESC Throttle PWM (50 Hz, 3s arming, 250ms failsafe, crawl curve)
   └── D2 -> Axial SX112 Steering Servo PWM (50 Hz, 1150..1850 µs endpoint clamp)
```

### Phone app: `android/`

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
- **Use, directly (default):** the NX1 runs its own Wi-Fi (an Android local-only hotspot, `DirectHotspot.kt`) and its screen shows **1/2 · Join Wi-Fi**: scan it with the other phone's camera to join. Then **hold** the screen to show **2/2 · Open cockpit** (`https://<hotspot-ip>:8443/`, accept the certificate warning once); holding again goes back to 1/2. The screen fits only one code, and Android doesn't tell an ordinary app when someone joins its hotspot, so it doesn't advance by itself. No relay, router or internet is involved. Android picks a new network name and password each time it starts, so a code works for that session only. It runs alongside the NX1's normal Wi-Fi (the chip supports STA + AP concurrency). Needs the "Nearby Wi-Fi devices" permission (asked at launch). Anyone on that network can drive, as on any network the NX1 is on.
- **Use, normal:** tap the code to switch to the normal QR code (glub.plub.club when the phone is logged in, otherwise its own address on the current Wi-Fi), and tap again to go back. Switching away stops the truck's Wi-Fi, dropping anyone on it. `http://<phone-ip>:8080/` works from any browser on the same network. Over USB instead: `adb forward tcp:18888 tcp:8080`, then `http://localhost:18888/`.
- **On the phone's screen:**
  - **Front camera: truck's left/right** sets which end of the sideways phone the lens is on. It controls the image rotation, the IMU axes and the screen orientation.
  - **Calibrate level:** with the truck still on flat floor, it measures the phone's lean-back angle (8° by spec) and saves it.
  - SLAM and navigation run automatically on the phone; no external brain is needed.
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
- **Live avoidance** (Driving menu → Autonomy; on by default; `public/js/live-avoid.js`): Go to, Explore and Follow react to the last lidar turn and ToF readings, not only to the map. A scan that shows something new on the path replans at once, on the move; meanwhile the truck takes the nearest steering arc with more room, and its speed follows the room left on that arc and the learned slow-down time. It stops only when no arc has room, then looks for another route (0.4 s) and backs off if there is none (1.2 s). Only points the plan doesn't know about change the steering, so planned passes close to walls aren't disturbed; a lone lidar point is ignored; floor and overhang returns are already out; the person being followed doesn't count. The free-distance check (also used by assisted manual) turns the body about the rear axle, as the truck does. It can't see what the lidar and ToFs can't: low things, stairs, glass. Tests: `tests/js/live_avoid_test.js`, `nav_bench.py` (`--extra live=0` turns it off).
- **Partial routes and patrol** (Driving menu → Autonomy; `driveConfig.partialPaths`): where the whole way isn't drivable (yet), the truck goes as far as it is and looks for the rest every ~1.2 s; with no way closer it retries for 15 s, then gives up. Too tight to plan from: it eases out along a checked arc. Explore goes to any reachable frontier, then patrols the place visited longest ago. The grid path (which ignores the turning radius) isn't used.
- **Keep moving through sensor gaps** (`driveConfig.blindDrive`): a lidar gap over 0.35 s is driven through from memory for 0.2–0.5 m (less in tight spots), slowing, then it waits. When scans stop matching the map and contradict it, nothing is written, a wider search looks for the pose (two scans must agree), and driving goes on at 0.12 m/s on what the scan shows, for at most 1.5 m; nothing is written until a scan matches again, and after 20 s without one the goal ends (lost its place).
- **Short plans** (`driveConfig.shortPlan`): the brain adds the next 0.4 s of commands to each `control` message (`short-plan.js`). If the next one is over 80 ms late the phone plays them, easing to a stop, instead of holding the last command. Needs the matching app; older apps ignore them.
- **People** (always, not only in Follow; `public/js/people.js`, in the brain, the cockpit simulator and the replay tool): every leg-shaped cluster in the D500 scan is tracked in room coordinates. One that has moved more than 22 cm, and stood twice where the map had already seen open floor in a ring 5–12 cm around it, is a person's leg, and stays one while it's in view. A new leg right beside one is the same person's. Their points are flagged: SLAM doesn't write them into the map as walls or match against them, but still clears the floor up to them, and where a leg was mapped while it stood still before walking off is erased. People block the planner (a 12 cm disc per leg) while seen and for 1.5 s after, except the person being followed (Follow keeps its own distance); the driving aids see every return anyway. They're pink dots on the map. Table and chair legs never move, so they stay. The open-floor test is what keeps wall ends and furniture edges out: they seem to slide 20–40 cm as the truck sees them from new angles (54 false people on the fast recording without it, 11 with it, holding back about 1 point per turn of ~500), but the rest of the wall is in the ring. Limits: someone needs to walk about half a metre before they count (2.2 s on the follow recording), someone standing right against a wall isn't recognised, and someone who stands still the whole time is mapped like furniture until later scans clear the spot once they've gone. Test: `peopletest.html` (someone walks across in front of the truck and back: no trail in the map, blocks the planner while seen; `?off=1` for comparison).
- **Phones** (touch and a small screen; `?mobile=1` / `?mobile=0` forces it): the view covers the whole screen. The bars hide in a drawer: the **▾** arrow at the top centre slides them in as rounded panels, well inside the screen's rounded corners and notch, with their buttons wrapping; **▴** puts them away. **E-STOP** stays on screen at all times (top right, clear of the corner). The joystick floats bottom-left (hidden while a gamepad is connected). With the compass on *Map* the stick is map-relative (marked MAP): push it the way you want the truck to go on the screen and it turns and drives that way, backing up when the way is behind it; on *Car* it is ordinary steering, up is forward. Where the browser allows it, the first touch also hides the browser's own bars; iPhone Safari doesn't, so use Share → **Add to Home Screen** and open it from there for a true full screen (`manifest.webmanifest`). Two views: **Fused** shows the map alone, in 3D with the camera picture projected into it; **Split** shows map and camera side by side, stacked when the phone is upright (`?mview=split`). On the map, tap to drive there; drag to pan (2D) or orbit (3D); pinch to zoom; twist two fingers to turn the view (the twist stays until the compass button resets it); two fingers drag to pan. Test: `python3 tests/mapping_bench.py --page mobiletest.html --window 1500,950` checks both views at iPhone sizes, the gestures, and the shared desktop Fused / Split controls.
- **Fused / Split** (desktop and phones): Fused is the default, with the camera projected on a sphere and no separate camera thumbnail. Split shows camera and map side by side (stacked in portrait); its map has a projection-cone button in the lower-right corner to show or hide the sphere. Split starts with projection off and remembers its choice while switching views. **V** or gamepad **Select** switches Fused / Split. Zoom can reach 0.35 m across the short map dimension, close enough for the truck to fill much of the view.
- **Live mode hides simulator-only controls** (`sim-only` class): Arm now, Onboard/Chase, simulated link lag, the desktop-brain and VR-sharing switches and the sensor loadout. The 8×8 alignment and the 8×8 ToF zones overlay stay: live, the cockpit draws the phone's `tof8x8` frames on the camera picture with the current alignment, and the alignment is sent to the phone (saved there). Its **Calibrate** button sets the 8×8's pitch and height from the floor ([8x8 setup](docs/point-painting.md#replacement-front-8x8-tof)).
- **Navigator stops** (Driving menu, so phones have it too; live and simulator): two sliders for what makes click-to-navigate stop. **Obstacle height** (0–20 cm, default 10) is how high above the floor an 8×8 return must be before it blocks a route: lower is more cautious, so thresholds and floor bumps may block again; higher drives over more. **Tilt limit** (15–65°, default 62°, and 64° front-to-back until you move it) is the lean, sideways or front to back, at which autonomy stops. The lidar and bumper sensors still stop it separately. Changes go to the phone's brain when you let go of a slider, take effect at once and are saved on the phone (`carpresence.navLimits.v1`); **Defaults** restores them. The panel shows the phone's current values.
- **Camera visual odometry** (Options → Driving → Autonomy, live only; off by default): whether the brain also estimates motion from the camera's floor features. Replays showed it costs about half of SLAM's time without improving the lidar map, so it's off to keep the phone cooler. Off, the brain neither decodes camera frames nor asks for them (`{type:'video', on:false}`), and the phone encodes JPEGs only while an operator watches or a run is recorded. Kept on the phone (`carpresence.visualOdometry.v1`); needs the matching app for the encoding saving.
- **Splats** (Options → Splats, or drop the file on the map): load a Gaussian splat or 3D scan of a place the truck drives (Spirula Studio or any 3DGS `.ply`, `.splat`, `.spz`). The cockpit reads it in a worker and uploads a compact copy (positions and colours, at most 600k points) to the server, which keeps it for every device that logs in (`/data/splats`, `relay.py` `SplatStore`). It's placed on the map by itself (`splat-align.js`): a splat trained from video has no fixed scale or orientation, so it finds the splat's floor and wall directions, then searches scale, rotation and position against the map (the splat's walls on the map's obstacles, its floor over the space the lidar saw empty), and refines at 5 cm. It finds the floor as the lowest wide flat layer with almost nothing below it (a kitchen counter is often the strongest flat surface in a splat), and when the splat's walls are too faint to give the rotation it searches all round (5° steps, a few seconds in the background). Once the scale is known, placements are judged on the slice the lidar sees (3-45 cm). When no placement is confident yet, the best guess is used anyway (shown as "placed (best guess)"): it follows the map like any placement, on a looser test, and the search goes on as the map grows (or every 30 s), so a confident placement or a clearly better guess (score 0.02 higher) replaces it, and it becomes confident by itself once the map agrees enough. If it's wrong, untick **Show on the map** and press **Re-match** later: a fresh search that takes what it finds. A best guess is saved with the splat only over nothing or another best guess, never over a confident placement. Once placed it follows the map and saves the placement with the splat, so the next device starts from it. Drawn top-down in 2D and, in the 3D map, photographic: every Gaussian with its size and rotation, blended back to front as a 3DGS viewer does (`splat-gl.js`, WebGL2, using the 3D map's own camera), with its view-dependent colour (spherical harmonics up to degree 3, a byte a coefficient, in its own file of up to 96 MB, `/api/splats/<id>/sh`; phones leave it out). The full Gaussians (up to 2M, about 17 bytes each, `splat-gauss.js`) are uploaded next to the compact copy and sorted in their own worker; phones draw at most 500k. The 3D map shows the splat only this way: splats uploaded before the full Gaussians were kept, plain point clouds, or browsers without WebGL2 show nothing in 3D (still top-down in 2D and still placed). When the server has exactly one splat it loads by itself on a device that hasn't chosen one; choosing None is remembered. The ceiling is left out. Test pages: `public/splataligntest.html` (matching on synthetic rooms with known placements), `public/splatuitest.html` (the cockpit end to end in the simulator).
- **Lasting map** (Options → Lasting map): the truck remembers its map between drives, as a robot vacuum keeps its home map. What's kept is the brain's pose graph, not a painted grid: every keyframe with its scan in its own frame (rays as millimetres), its bump stamps and the truck's footprints, and every link between keyframes with its measurement (`lasting-map.js`, about 11 kB a keyframe compressed). At start the brain loads the last save and maps as usual in a frame of its own while it looks for its place on it (`vslam.js` `setLastingBase`): every 3 s (or 0.5 m) its last scans are tried at every place within a metre of where the truck has been, at 72 headings, against a coarse field of the whole remembered map, and the best few are refined by scan matching. A place is taken when it scores well, from well-constrained geometry, clearly ahead of any other, and the next search finds the same one. The session then moves into the remembered map's frame and the two graphs become one, tied by a relocalisation link; goals are cleared. Until then the remembered map is never overwritten, so a truck started somewhere new can't spoil it. **Furniture that moved:** earlier drives' scans count half when the map is rebuilt, so today's view clears a sofa's old place and shows its new one; where places are thinned out (two visits kept per place), well-localised recent visits win over older ones. **No scars from a bad link:** after each optimisation every link's strain is checked (how far the solved poses are from what it measured, in standard deviations); above 4 the newest loop closure (or relocalisation link) not yet proven is switched off and the graph solved again without it (up to 4 rounds); links that survive are marked proven. A switched-off link stays in the graph (saved with it), so nothing is lost. **Saves:** when the truck finds its place, then every minute while the map changes, and before Clear map, a rollover or Reset simulation (the next session then looks for its place on that). The phone keeps the last 6 saves (`lasting-store.js`, IndexedDB, gzip; `lasting-keeper.js`): **Roll back** drops the newest and starts again on the one before (if the truck placed itself wrongly), **Forget** starts from nothing. Each save of the truck's also goes to the relay (at most every 10 minutes, in chunks in its stream to operators, which the relay takes out: `relay.py` `MapStore`, last 10 under `/data/maps/truck/`, `GET /api/maps`, `/api/maps/truck/<id>`), for backup and the server mapper. The cockpit's simulator keeps one per room in the browser (`sim-<room>`). Tests: `python3 tests/mapping_bench.py --page lastingmaptest.html` (a lap of the legacy room saved; a rock moved and the truck restarted across the room with no idea where it is: it must find itself to 10 cm, merge, show the rock's new place and clear its old one; a wrong loop closure put into the graph must be switched off without moving the map; keep, roll back, forget), `python3 tests/relay_maps_test.py`.
- **Live cockpit check:** `public/livetest.html` runs the real cockpit against the phone in an iframe. It reports JS errors, whether the frame loop is still advancing, and the camera frame rate actually drawn. The results go to `role=brain` WebSocket listeners.
  - The phone screen's control panel hides during a call; the ⚙ corner button brings it back.
- **Phone benchmarks** (Chrome on the NX1, `python3 tests/mapping_bench.py --adb <path-to-adb>`):
  - Mapping: 4.7 ms mean / 82 ms max SLAM per frame; the phone simulates the 130 s run in 104 s.
  - Navigation bench: 11/11 tasks, 0 collisions, 2.2 cm mean final error, worst plan 64 ms.

---

## Hardware Wiring (SCX30 + GP-M32 + XIAO ESP32-C6 + D500 + front VL53L7CX)

The installed front sensor is now **VL53L7CX**, selected by default in the firmware.
The diagram also documents optional perimeter ToFs; the mapping configuration does not assume
those sensors are fitted. See [8x8 setup](docs/point-painting.md#replacement-front-8x8-tof)
and the [installed-sensor test checklist](docs/hardware-acceptance.md).

Everything runs from the truck's 2S LiPo through the ESC's 5 V output (BEC); the phone only
powers itself. The D500 talks to the XIAO (not the phone's USB).

### 1. Physical XIAO ESP32-C6 Top-Down Pin Map
```
                       ┌───────────[ USB-C ]───────────┐
 (D500 PWM, opt.) D0 ──┤ 1                          14 ├── 5V   <── 5 V bus: ESC red + servo middle + D500 P5V
  (ESC throttle)  D1 ──┤ 2                          13 ├── GND  <── Ground bus: ESC black, servo, D500, ToFs, 8x8
 (Servo signal)   D2 ──┤ 3                          12 ├── 3V3  ──> 3.3 V sensor bus: 3× TOF400C VIN + 8x8 VIN
  (XSHUT Left)    D3 ──┤ 4                          11 ├── D10  ──> 8x8 VL53L7CX LPn (enable)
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
| **8x8 `XSHUT`** | VL53L7CX LPn (enabled after perimeter address assignment; initialized at I²C `0x35`) | **`D10`** (`GPIO18`) |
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
   8x8 centred on the hood, clear of the bumper: 53 mm up, tilted 6.9° down (floor calibration, 2026-11-23).

> **SDA on `D5`, SCL on `D4`:** that's how this truck's harness was soldered; the ESP32-C6 can
> put I²C on any pins, so the firmware follows the harness (`PIN_I2C_SDA` / `PIN_I2C_SCL`).
>
> **Previous front board:** the original board identified as VL53L3CX (`EA AA`), a single-zone
> device despite its label. It has been replaced with VL53L7CX. The old single-zone driver
> remains available for that hardware; it is not the installed 64-zone sensor.
>
> **Current front-depth path:** firmware selects `CARPRESENCE_TOF8_MODEL=7`, initializes 64 zones
> at 5 Hz and publishes timestamped T8 v1 BLE packets. Update the phone app as well to decode
> them. Confirm grid orientation and camera alignment before mapping. The D500 speed control
> on `D0` is not driven yet.

---

## Quick Start: 3D Synthetic Simulator (No Hardware Required)

1. Start the zero-dependency server:
   ```bash
   python3 server.py --port 8080
   ```
2. Open `http://localhost:8080` in your browser.
   The simulated room is the living room and kitchen the truck drives in, laid out from its splat scan (`sim-room.js`, `livingroom`): 5.3 m × 6.2 m, walls squared and centred on the room. The living area is to the north: sofa facing the TV console, ottoman, plant, armchair, bookcase, window. To the south-east is an L of kitchen counters (0.93 m) with a peninsula, and to the south-west a dining table the truck fits under, and a sideboard. Every wall and piece of furniture is a cuboid there: the same boxes are drawn, traced by the range sensors, collided with and put in the MuJoCo world. The truck starts west of the sofa, facing north. The earlier 4 m room with the annex, rocks and crawler terrain is kept as `legacy`: the mapping and navigation benches and `physicstest.html` use it, because their routes and tasks are laid out in it, and it behaves exactly as before (same wall, collision and sensor code). Test: `python3 tests/mapping_bench.py --page simroomtest.html` (explores, checks the truck never ends up inside anything and the map lies on the room's surfaces; pictures of the camera and both maps).
3. Wait 1.5 seconds (or click **Arm Now**) for the virtual GP-M32 ESC arming sequence (`ARMING` → `READY`).
4. Drive using:
   - **Xbox / PlayStation / USB Gamepad** (`Left Stick` steer (and throttle), `R2/L2` throttle, `Right Stick` orbit the 3D map, hold `R1`/`L1` zoom in/out, `R3` map/car lock, `A` Crawl Mode, `B` E-Stop, `Y` onboard/chase camera, `Select` Fused / Split; in the simulator with Split showing the chase camera, `Right Stick` / `R1`/`L1` orbit and zoom the chase camera instead and `R3` re-centres it)
   - **Keyboard** (`W/A/S/D` or Arrow keys, `Space` E-Stop, `C` switch camera, `M` toggle Crawl Mode, `V` toggle Fused / Split, `T` map 2D/3D)
   - **Mouse / Touch Virtual Joystick**
   - **Click-to-Drive on the Top-Down VSLAM Map:** Choose **Map** as the main view (or click the small map), then click anywhere on it to plan a **kinematically feasible Hybrid A\*** path (real 18 cm turning radius, forward and planned reversing, footprint clearance) and let the speed-profiled **Pure Pursuit** tracker drive the SCX30 there (or click **Explore**). The path is drawn blue for forward and amber for reverse.
5. Map views: `[2D | 3D]` and `[Follow | Free]` on the map show the *current* mode highlighted. Click **Follow** again to recenter on the truck; click **Free** again to fit the room (the floor inside the walls) to the view at its current angle. Dragging the truck off screen while following switches to Free, so a far-off view doesn't swing around the truck as it turns. The **compass** (bottom-right of the map) always points north; The cockpit opens on an expanded 3D map that follows the truck. It is map-locked while you use the mouse/keyboard and car-locked (heading-up) once you use a gamepad; each device remembers your own compass choice. Click it to switch between *Map* (north-up / fixed 3D camera) and *Car* (view turns with the truck's heading and follows it on a soft spring). Points are coloured by height on a smooth gradient (legend top-left). **Re-optimize map** searches all keyframes for loop closures and rebuilds the map.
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
- **Camera picture in the 3D map**: Fused view always enables the 1.5 m sphere projection. Split makes it optional through the projection-cone corner button. The sphere uses the calibrated lens, passes through the floor and draws fully opaque with a yellow frame. Layers → **Projection distance** (0.3–4 m) sets how far from the camera the picture floats. It is a visual reference, not measured map geometry.
- **Perimeter ToFs map close returns only** (≤ 0.2 m, `TOF_MAP_MAX_M` in `vslam.js`): they're there for low obstacles the D500 passes over, they're only trusted very close, so slightly-off mounts can't smear walls further out. Test: `python3 tests/mapping_bench.py --page camnavtest.html --window 1500,950` checks colours and the sphere projection on by default and that the left ToF warns with the truck parked 6 cm from a wall.
- **Falling over.** The phone stops all input when the truck stays tilted past 70° for 0.5 s (really over, not a steep climb). The brain stops mapping a little sooner, past 65° for 0.4 s from its own IMU. The cockpit shows "Controls paused due to a catastrophic tragedy". Driving and mapping stay paused until the truck is back on its wheels (under 35°, generous for uneven ground) for 1 s and a driver ticks "I have taken a motor vehicle safety course" and presses Resume. The throttle then has to be released once.
  - **Override:** clicking outside the notice's box takes control back straight away, upright or not: the phone's guard is reset (and won't trip again until the truck has been flat once) and the brain clears the map and maps again. Test: `--extra "override=1"` on the fall test.
  - **The map starts over.** A truck that fell has usually been picked up and set down somewhere else, so once it's upright the brain clears the map and starts a fresh one from where it stands, with its tilt estimate reset from gravity and visual tracking restarted. Camera colours are cleared with it.
  - **Colours.** Camera frames aren't used while the truck leans past 12°. In the cockpit's live colouring they're held for 0.9 s first, so the frames of a fall are still queued and are dropped when the brain reports it.
- **Hand-speed ramps.** The firmware ramps the ESC pulse only away from neutral, 0 to full in 60 ms; easing off follows immediately, and crossing neutral stops at neutral first. The phone limits steering steps to centre-to-lock in 40 ms, so a late burst of frames comes out as a quick ramp rather than a jump. Both are faster than a thumb or trigger finger.
- **Trailer** (Driving → Trailer hitched; `public/js/trailer.js`). A thin pole on the trailer, above the lidar's ~110 mm scan plane and more than 11 cm from it, gives the hitch angle every lidar turn (±0.4°); the pole and the trailer are left out of mapping, people tracking and the driving aids. Its angle with the trailer straight is learned after ~40 cm of driving forward straight, or set with "Trailer is straight now". Reversing then steers the trailer, for assisted stick driving and click-to-drive alike: the requested turn becomes the angle the trailer is held at (kept within 30°), and the truck steers to hold it, which open-loop would fold up. The planner carries the trailer's angle along every step, keeps reverse turns within what the trailer can follow and its footprint clear of the map. No reversing without a fresh angle or once jackknifed (past 40°, or the rear ToF no longer seeing the trailer): forward straightens it. The rear ToF's stop-when-close is off while hitched (the brain tells the firmware with `mt1` every 2 s). How far it may swing comes from how tight the truck really turns, learned (motion-model.js): at full lock the truck holds the trailer only at one steady angle and past it the trailer can only fold, so it's called jackknifed 5° inside that angle and reversing asks for at most the angle that needs 60 % lock (on this truck, which scrubs to a ~0.3 m radius: within ~14°, jackknifed past ~18°). The simulator has the trailer too (the same checkbox): a MuJoCo body on the hitch carrying a Sharge Flow 3 (220 g), seen by the simulated lidar and rear ToF, tracked and steered by the same code; the simulator learns its truck's steering like the brain does. Bench page for the pole and the rear ToF: `trailertof.html`. Tests: `tests/trailer_test.cjs`, `tests/trailer_planner_test.cjs`.
- **Reflex stops in the firmware**, which work whatever the lag. The rear ToF under 65 mm blocks reverse (not with the trailer hitched). A side ToF under 50 mm blocks forward while steering toward that side by more than 30 %, which catches the inner side clipping a corner the camera can't see. Both cut straight to neutral instead of through the slew limit. The simulator's firmware twin does the same.

### Measured camera colours and offline capture

The regular cockpit colours measured lidar and ToF points using the phone's camera and published
poses. Simulator mode paints in the same page. The phone runs the single SLAM/navigation process;
there is no separate desktop brain or live GPU training service.

- **Camera / Height** beside the 3D map selects point colours. Camera is the default; unpainted
  geometry uses height colours. Speculative floor painting is removed: only measured depth points
  receive colour. The optional floating camera picture is disabled by default and has no depth.
- **Capture** keeps posed images and measured points for folder/zip export (COLMAP and nerfstudio).
- See [Measured point painting and VL53L7CX setup](docs/point-painting.md) for filtering, timing,
  sensor protocol, build dependencies and limitations. The [Android debug build and 41 JVM tests](docs/android-build-verification.md)
  pass; physical sensor calibration and phone runtime still need vehicle testing.
- Run `node tests/painting_browser.cjs http://127.0.0.1:8080` with Playwright and Chrome available
  to check the single-page simulator, measured-point filtering and camera visibility.

### Camera calibration (`calibrate.html`)

This measures the driving camera's lens and how it sits on the truck, using a ChArUco board (a checkerboard with ArUco markers) drawn on the screen of the computer showing the page. It uses OpenCV.js 4.10, loaded from the OpenCV docs site, so it needs internet. It takes frames from the same JPEG stream the cockpit gets: open it from the phone (`https://<phone>:8443/calibrate.html`) or the relay while the link is running.

1. **Screen size.** Hold any bank or ID card (85.60 × 53.98 mm) on the screen and drag the red outline to match it. This gives the board's real square size. It is remembered per screen and zoom level; changing the browser zoom or resizing the window redraws the board and clears the lens views.
2. **Lens.** Move the camera, or the truck, around the board: near, far, tilted, and with the board in each corner of the picture. A view is taken automatically when the camera holds still somewhere new. The preview shows the corners collected so far. After 18 views (or **Solve now** from 8 onward) it solves focal length, image centre and distortion (k1, k2, p1, p2) and reports the error in pixels, which should be well under 1.
3. **Mount.** Put the truck on the floor or a desk, facing the screen squarely at 30–50 cm. Enter the screen's backward tilt and the lens position measured with a ruler, then press **Measure**. The median of 15 views gives the camera's pitch, roll and yaw on the truck. Yaw is only as good as how square the truck is, so if it wasn't square, tick the box to keep yaw 0.
4. **Result.** The calibration is saved in this browser for this address; the cockpit opened from the same address use it. Calibrations are per address, so for other computers use **Copy for vehicle-spec.js** and paste the result over `CAMERA_CAL` in `public/js/vehicle-spec.js`. The truck's calibration of 2026-11-23 is built in there (copied from the phone): about 50° across, the camera rolled about 1.7° and turned about 1.4° left, about level. A calibration saved in a browser still takes precedence there. `lenstest.html` checks the built-in lens: undistortion round-trips and never folds over.

The cockpit, navigation benchmark and painting quality replay render the truck's calibrated camera (`CAMERA_CAL`): measured mount angles, focal length, principal point and distortion. The installed 8×8 mount and three perimeter ToFs come from the same specification. `?simlens=ideal` on the cockpit or benchmark pages selects the old pinhole as a diagnostic control. See [measured truck simulation](docs/measured-truck-simulation.md) for validation and limits. To try calibration without the truck, open `calibrate.html?synth=1`, which uses a known synthetic lens and mount. `python3 tests/mapping_bench.py --page calibtest.html` checks the calibration maths; `--page calibrate.html --extra "synth=1&auto=1"` runs the calibration UI automatically.

For now only the colours and the splat datasets use the calibration. Clicking the camera view to drive somewhere and the visual odometry still use the estimates.
---

### VR view (vr.html)

`/vr.html` (cockpit: **VR view ↗**) shows the brain's map as a 3D point cloud, with the truck, its trail and the live camera. It works in a WebXR headset (needs https, e.g. glub.plub.club; press **Enter VR**) or as a flat view in a browser. It joins as an operator like the cockpit, with the same login. It shows whatever is publishing: the real truck's brain or a cockpit in simulator mode.

It shows the world as the cockpit's 3D map does: the splat's Gaussians (the one the cockpit shows, or on `vr.html` the one this device chose or the server's only one, at its saved placement; dashboard **Splat**), the solid truck and trailer, the camera picture opaque, and the map's dollhouse cutaway, from where your head is (**Cut walls**). Gaussians inside the truck's space aren't drawn. A headset gets 400k Gaussians, a desktop 1M (`public/js/vr-splat.js`). Opened from the cockpit, the cockpit stops drawing its own (hidden) map and splat while the headset shows VR, so the two don't share the headset's frame time; driving, mapping and the splat's placement carry on.

- **Simulator** (`sim-share.js`): while no phone is on the link, a cockpit in simulator mode publishes the simulated truck like a real one: pose, map and camera.
  - VR viewers on the same login see it and can drive it, send goals and use E-STOP. Their control frames take over the simulated ESP32 while nobody steers in the cockpit.
  - It only uploads while a VR page is asking (`sim_watch` every 2 s), so nothing goes out when nobody watches.
  - It's on by default; the switch is in the cockpit's Capture menu ("Share the simulator with VR viewers").
  - `server.py` passes these messages between operators only while no phone is connected. The relay does the same, and only between sessions of the same login. Text messages are limited to the sharing types; binary is the map and the JPEGs.

- **Fused / Split:** Fused starts with the camera on an 85%-opaque sphere and no dashboard camera thumbnail. Split shows the camera on the dashboard and makes its world projection optional through the projection-cone button. **M** or gamepad **Select** switches Fused / Split; **V** still switches tabletop / driver viewpoint.
- **Dashboard:** link status and a compass showing the truck's heading. Tap the compass to switch between tabletop and driver view. The buttons cover:
  - projection, opacity, sphere distance and distance-sized 8×8 ToF circles;
  - measured point colours (Camera by default, or Height), using the cockpit's timestamped painting pipeline;
  - the trail, the driver-view variant and its smoothing time;
  - world or driver scale, the floor, point size and resetting the view;
  - driving assist, Follow, Explore, stopping autonomy, crawl speed, honk and E-STOP.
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
- **Cutaway in the 3D map (dollhouse):** walls you see from behind, from outside the room, are lowered to a 25 cm stub, and whatever stands outside them (scan floaters, the next room) is drawn faint, so the room reads like a diorama; walls that face you from inside the room are never cut, nor are inner walls, furniture (sofa, counter, table, a fridge) or the truck, which can disappear behind furniture like anything else. This is back-face culling, as dollhouse floor-plan viewers do it. Walls: 5 cm cells holding something over 1.4 m (at least 3 Gaussians; for the map's points, voxel columns over 1.2 m, since the voxel map stops at 1.3 m), kept only where they form a straight run (75% of 1 m in one of 8 directions). Rooms: where the floor is (at least 3 Gaussians within 15 cm below to 25 cm above it; the map's known ground), floor specks under 10 cm dropped and gaps up to 1 m (under a sofa) closed, split into rooms by the walls. The room you look at is the one under the middle of the view (the orbit's centre; the truck in car view; in VR where you look on the floor). From the camera out along 1440 bearings, everything is cut until the line of sight reaches that room's floor, fading out over 10 cm into it: its near wall, and other rooms' walls in between; with the camera over that room (looking down from inside, car view) nothing is. The work runs in a worker (`diorama-worker.js`): a new cut when the camera moves by a cell or the view's middle by 25 cm, a frame or two behind. Cut points are drawn at 22%, cut Gaussians at 5% (a wall is many overlapping layers of them). In VR the same rule runs from your head. The floating camera picture isn't map geometry and isn't cut.
- **Truck in depth order (3D):** the camera picture and the photographic splat are flat images laid over the map, so they used to cover the truck from every angle. Now each is drawn in two parts around the truck: what isn't in front of it, then the truck, then what is (the truck and trailer as boxes; a piece is in front when the line of sight to it would still hit a box beyond it). A camera picture or splat further away than the truck no longer hides it. Splat Gaussians inside the truck's space (4 cm wider each side, from 8 mm over its floor to 2 cm over its roof) aren't drawn at all: a scan's imperfect floor leaves Gaussians floating where the truck stands, which clouded it. `truck-occlusion.js`; test `python3 tests/mapping_bench.py --page truckocctest.html` (the ray test, the shader's two passes and the floating floor on synthetic Gaussians, and the dollhouse cutaway in the shader and on a room with a floor, a fridge and an island). Clicking to drive goes through ghosted walls to the floor behind them. Layers → **Cut away near walls (3D)** turns the cutaway off (remembered per device). `map-cutaway.js`; test pages `public/cutawaytest.html` (the simulator exploring in car view, on and off) and `public/cutawayscenes.html` (car view and zoomed-out orbits in a room with walls up to 2.4 m: backed up to a wall, a corner, a corridor, under a table or a soffit; how much of the truck, the floor round it and the screen is hidden).
- **Scanned truck in the 3D map:** the cockpit's 3D map draws the truck and trailer as a solid, lit model built on a scan (Scaniverse, exported as a coloured point cloud `.ply`) in place of the wireframe (`truck-model.js`, WebGL2 triangles with a depth buffer, the map's own camera). It's made of simple shapes sized and placed from the scan and the parts' published sizes: the Bronco body (lower body and a narrower cabin with a raked windshield, painted the scan's blue, with dark glass, bumpers, grille, headlights and tail lights), the wheel arches cut as hexagons with thick flares on their three upper sides, the Bluefox NX1 on the roof, the LDROBOT D500 on the phone, a dark chassis and the rear ToF holder; on the trailer, a rectangular tray with the Sharge Flow 3 in it, the orange tube swept along the curve the scan shows, the mast, drawbar and axle. Each shape has one colour (the scan's own blue, white and orange, or a fixed dark or grey). The wheels are drawn separately and steer and roll like the wireframe's; the trailer follows its measured angle. The wireframe comes back over the model for a side whose ToF warns and for the body when it has hit something; while reversing with the trailer (or jackknifed) its outline shows on the floor in that colour. Layers → **Scanned truck (3D)** switches back to the wireframe (remembered per device). The 2D map and VR keep the wireframe. To rebuild after a new scan: `tools/truck_model.py` cuts the truck and trailer out of the scan and sets them in their frames (`tools/truck-points.bin`; it finds the floor, cleans the points, tells the trailer by its mast, takes the truck's frame from its axles and the trailer's from the hitch and mast, and cuts the wheels out), then `tools/truck_mesh.py` builds `public/models/truck-mesh.tms` (gzip, about 440 KB; the shapes' sizes and placements, and the tube's path, are measured numbers at the top of that file). In this scan the trailer's wheels sit about 103 mm behind the hitch, against `TRAILER.axleM` 85 mm. Test page: `public/truckmodeltest.html`.
- **Camera calibration:** the projection, the dashboard view and the colouring all use the calibrated lens (`camera-model.js`). The projection and dashboard view are meshes, each vertex on its pixel's undistorted ray, so straight lines stay straight. The projection follows the measured mount angles. A shared simulator automatically uses the simulator's own camera.
  - **Camera sphere** cycles through 0.5, 1, 1.5, 2 and 4 m. It is a reference image; colors are accumulated only at measured range points. The previous unoccluded projective point-painting option is removed. See [VR cockpit parity and validation](docs/vr-parity.md).
- **Controls:**
  - Point and pull the trigger (or pinch) to press buttons. Grip the dashboard to move it. The right stick turns or scales the world in god view and snap-turns in driver view.
  - Flat view: drag to orbit or look, wheel to zoom, and click the dashboard. Keys: V switches the view, 1/2/3 pick the driver variant, P toggles the projection and R resets. W A S D, the arrows or a gamepad drive as in the cockpit, and Space is E-STOP. Shift+click or G sends the truck to the spot under the mouse.
- **Limits:** it uses the camera calibration saved in the headset browser, or `CAMERA_CAL` in `vehicle-spec.js`. Nothing has been tried on a real headset yet.
- **Map of the real truck:** `python3 tests/mapping_bench.py --page replicamaptest.html` draws the 3D map, cutaway on, from a copy of a phone's map (`brain-link.js` VoxelReplica), the way the cockpit does on the real truck, where the simulator's tests don't reach.
- **Splat test:** `SPLAT_DIR=<store> python3 tests/mapping_bench.py --page vrsplattest.html --save-shots DIR` (a store with one placed splat, e.g. the one `splatuitest.html` leaves) checks that VR shows the splat, the solid truck and trailer at its hitch, the opaque camera picture and the cutaway; it sets a 30k Gaussian budget, as headless WebGL runs on the CPU.
- **Sharing test:** `python3 tests/mapping_bench.py --page vrsharetest.html --window 2000,900` runs the cockpit simulator and `vr.html` with no brain. It checks that VR gets the sim's pose, map and camera, that VR controllers drive it, that a laser goal and an arc goal become the cockpit's goal, that gripping raises the driver view, that driver views show only the base outline, that a thumbstick click toggles the arc and the stick changes its reach, that the model's wheels roll forward and steer right in a right turn, that E-STOP stops it, and that sharing stops when the viewer leaves. The harness listens as `role=listener`, which hears operators like a phone does but doesn't count as one.

## Flashing the XIAO ESP32-C6 Firmware

Using **PlatformIO**:
```bash
cd firmware/xiao_esp32c6_ble_rc
pio run -t upload
```
Or open `firmware/xiao_esp32c6_ble_rc/xiao_esp32c6_ble_rc.ino` in the **Arduino IDE** with board `XIAO_ESP32C6` and library `ESP32Servo`.

---

## Live Hardware Mode (Bluefox NX1 + Wi-Fi or 4G LTE)

The phone runs the truck app (`android/`, see **Phone app** above; build and install with
`android/build.sh --install`). It pairs with the XIAO over BLE by itself and serves the cockpit at
`https://<phone>:8443` on the same network, or connects out to the internet relay (`relay/`) so the
cockpit is reachable from anywhere. Open the cockpit, wait for **Live** in the header, and drive.
(The browser-only phone page, `phone.html` with WebBluetooth, has been retired.)
