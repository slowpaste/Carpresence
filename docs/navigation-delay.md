# Front-depth navigation with delayed and sparse camera input

Additional validation of the installed-sensor configuration: camera, D500 and front VL53L7CX,
with perimeter sensing disabled. These runs test the default navigation policy without changing
arrival gates, clearance cost or tilt thresholds. The phone-input path uses IMU, ranges and the
scan-learned ESC speed prior; it receives neither true speed nor a physical contact bit.

| Test | Goals | Mean final error | Peak roll / pitch | Minimum clearance proxy | Counted wall/body contacts |
| --- | --- | --- | --- | --- | --- |
| Furniture suite, seed 5, 15 Hz camera, 150 ms delay | 11/11 | 3.6 cm | 10.1 / 7.1 degrees | -7.4 cm | 0 |
| Held-out routes, seed 6, 5 Hz camera, 200 ms delay | 6/6 | 2.5 cm | 1.8 / 0.7 degrees | +5.1 cm | 0 |
| Same held-out seed, 5 Hz camera, 250 ms delay | 6/6 | 5.8 cm | 0.6 / 0.7 degrees | +4.5 cm | 0 |

All runs use MuJoCo, furniture-aware room-solids-v2, mesh ranges, noisy rolling lidar,
5 Hz front depth and the firmware emulator. All 40 scripted survey waypoints complete without
counted survey contacts. All requested goals finish within the unchanged 15 cm truth gate;
there are no failed plans or terrain retreats in these runs. Observed-height clearance cost
is the automatic value 2 and terrain recovery remains enabled by default.

## Usable images versus stale-input fallback

The 15 Hz / 150 ms case processes 6,289 images and accepts 4,603 visual-motion observations.
The 5 Hz / 200 ms case processes 1,426 images and accepts 980 motion observations; its measured
image interval is 200 ms and it reports no stale-image checks.

The 250 ms case is qualitatively different. It processes only one image and accepts no
visual-motion observations. Delivery at the stale-age boundary, including simulation/control
scheduling, leaves almost every image too old for the existing 250 ms guard. The reported
17,023 stale checks count processing attempts, not distinct captured images. Its successful
navigation is evidence for range/IMU/ESC-prior fallback, not camera-assisted performance.
Keeping both rows prevents the nominal camera-enabled flag from overstating usable vision.
The matched cases also differ in scheduling; their error difference is not a universal causal
estimate of the camera's contribution.

## Scope and provenance

These runs tested the published `606ab25` tree, including the paint-cache optimization.
Every saved public JS fingerprint matched that worktree and no source changed during a run.
Subsequent firmware recovery and live ToF-overlay updates from the other laptop were preserved;
these navigation results do not validate those newer firmware or cockpit-overlay changes.
Navigation, mapping and camera-motion modules were unchanged by that update.

This remains one modeled room, not new-environment or physical-device validation. Known-pose
initialization/teleports and the scripted mapping survey remain benchmark conveniences.
Negative conservative circle clearance in the full suite and excluded low-rock wheel contacts
mean zero counted wall/body contacts does not prove collision-free wheels or physical safety.
Desktop timing does not establish phone runtime. Actual calibration, network behavior and user
preference for painting remain acceptance gaps for the overall objective.

## Reproduction

With the existing server running, Node, Playwright and Chrome:

```sh
node tests/browser_bench.cjs "http://127.0.0.1:18081/navbench.html?physics=1&suite=furniture&inputs=phone&camera=1&cameraDelay=150&geometry=mesh&lidarReal=1&sensors=d500,tof8&seed=5&trace=1" runs/navigation-front-seed5-delay150.json
node tests/browser_bench.cjs "http://127.0.0.1:18081/navbench.html?physics=1&suite=heldout&inputs=phone&camera=1&cameraHz=5&cameraDelay=200&geometry=mesh&lidarReal=1&sensors=d500,tof8&seed=6&trace=1" runs/navigation-front-seed6-camera5-delay200-heldout.json
node tests/browser_bench.cjs "http://127.0.0.1:18081/navbench.html?physics=1&suite=heldout&inputs=phone&camera=1&cameraHz=5&cameraDelay=250&geometry=mesh&lidarReal=1&sensors=d500,tof8&seed=6&trace=1" runs/navigation-front-seed6-camera5-delay250-heldout.json
```

See [terrain response](terrain-recovery.md), [observed clearance](clearance-confidence.md),
[point painting](point-painting.md), and [cache construction](paint-cache.md).
