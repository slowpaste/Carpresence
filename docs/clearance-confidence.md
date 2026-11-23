# Observed clearance, trusted traversal and paint recovery

The mapper now distinguishes a vehicle-height column observed free from one merely lacking
occupied returns. A flat lidar scan can miss low rocks. Treating the whole column as equally
well observed encourages routes through those gaps in the map.

## Routing policy

`VoxelMap.clearanceRisk` stores the fraction of the configured vehicle-height band not yet
observed free. It requires a finite local ground estimate and counts only levels with free
log odds at or below -12. Unknown ground leaves the value at one. A free ray at lidar height
with known floor still leaves most of the body band unknown (0.75 in the regression fixture).
Measured occupancy retains its existing hard collision gates.

Hybrid A* averages this fraction at nine oriented vehicle-footprint samples and multiplies
travel cost by `1 + lowClearanceCost * risk`. This changes route preference, not collision
permission, geometry, arrival tolerance or target selection. Searches freeze the risk array
alongside their collision field. The cooperative Dijkstra guidance uses a lazily cached 3x3
column mean to approximate the orientation-dependent cost. This weighted heuristic does not
promise optimal routes; all actual primitives still pass the existing collision samples.

The default cost is two when front 8x8 depth is configured or has been received in this map,
and zero for current camera/lidar-only hardware. An explicit `driveConfig.lowClearanceCost`
overrides that policy; the benchmark accepts `lowClearanceCost=0` for matched controls. Reset
clears the received-depth count. This is an internal phone planning field, not a transmitted
confidence layer or a calibrated probability of safety. Sparse observations can still miss
an obstacle, and historical free space can become occupied.

## Traversal trust and recovery

Once scan matching has been established, a failed full scan or absence of the surround
scanner cannot establish traversed ground or carve a predicted footprint. Previously this
continued before the ten-failure declared-loss threshold and could erase a real low obstacle.
Each trail sample now records whether its footprint was trusted. Rebuilds use only trusted
samples whose anchoring keyframe has not become unreliable. A trusted traversal remains a
positive control and can clear the previously occupied footprint.

During declared tracking loss, range rays are no longer retained in keyframes for later map
reconstruction. `RangePaintStream` clears queued observations on both collection and snapshot,
consumes the lost range generation, and waits for new ranges after recovery. Existing trusted
colors remain on the client. The queue regression failed before this fix and passes afterward.

These changes do not freeze every map write at the first failed match: declared loss still
uses the existing failure threshold. Rebuild footprint carving still follows its existing
trail representation; this change does not establish full chronological handling of dynamic
obstacles or reconstruct the entire live lateral footprint.

## Synthetic evidence

This matrix predates the [IMU terrain retreat](terrain-recovery.md). That subsequent change
addresses the camera/lidar rollover without changing the clearance-cost default.

All physical navigation rows below use MuJoCo, the furniture-aware room, noisy mesh ranges,
rolling lidar, firmware emulation and `inputs=phone`: an ESC SpeedCurve prior learned from
scan fixes, IMU and selected range packets. Simulator speed/contact are not SLAM inputs.
Camera is 15 Hz with 50 ms delay except the labelled held-out row. No perimeter ToFs are used.
Each goal has known-pose initialization and a scripted survey precedes the goals; this is not
a substitute for physical localization or arbitrary-room testing.

| Current code, synthetic inputs | Passing goals | Mean final error | Counted contacts | Minimum conservative circle clearance |
| --- | --- | --- | --- | --- |
| Camera/lidar, default cost 0 | 10/11 | 18.3 cm including failure | 0 | -10.9 cm |
| Camera/lidar, explicit cost 2 | 10/11 | 17.1 cm including failure | 0 | -12.3 cm |
| Front 8x8, baseline noise, default cost 2 | 11/11 | 2.6 cm | 0 | -3.9 cm |
| Front 8x8, noise seed 4, default cost 2 | 11/11 | 3.7 cm | 0 | -9.7 cm |
| Front 8x8, seed 3, held-out routes, 150 ms delay | 6/6 | 2.5 cm | 0 | +5.6 cm |
| Front 8x8, seed 1, first three goals, cost 0 | 2/3 | 53.4 cm including failure | 0 | -12.5 cm |
| Front 8x8, seed 1, same three goals, cost 2 | 3/3 | 4.5 cm | 0 | +6.3 cm |

The current-hardware failure remains between-rocks tracking loss. Enabling the preference did
not fix it, so its default stays zero. The matched prospective-sensor control supports the
route-preference change, but browser scheduling still affects results. Negative conservative
circle clearance can coexist with no counted wall/body contacts; those metrics differ, and
some low-rock wheel interactions are excluded from that contact count. Neither proves safety.

Preserved intermediate experiments matter: cost 2 with the old unweighted guidance produced
planning timeouts; center-column risk guidance passed the short route but failed rock-gap in
the full seed-1 suite (10/11). The final local-mean guidance reached 11/11 for seeds 1 and 2
with no counted contacts and +2.0 cm minimum proxy clearance in both runs. Their actual route
policy was explicit cost 2; the final matrix above also verifies automatic activation.

The browser runner records SHA256 for all local top-level public JS/MJS files before and after
each navigation run. A changed file makes `validBaseline=false` with `SOURCE_CHANGED`. All
final rows have an empty `changedDuringRun`. This detects local asset changes during a run;
it does not fingerprint every runtime, physics or hardware dependency.

The ordinary 30-second camera/lidar/front painting replay is unchanged in retained-point
accuracy: 4,394/4,430 colors within 4 cm of an independent mesh surface, median/p95 surface
distance 0.65/2.62 cm and visible-surface RGB MAE 6.68/255. The displayed occupied map, including
unpainted quantized voxels, has 2,741/2,896 centers within 4 cm, one beyond 10 cm and none beyond
20 cm. The color toggle loses zero measured-geometry pixels. These ordinary-route scores do
not establish floor inference or user preference.

Regression coverage includes height-specific free evidence, unknown ground, occupied walls,
rolling/reset behavior, observed-route choice, immutable search snapshots, failed-match and
scanner-absent traversal, unreliable keyframes, lost-ray reconstruction, source paint queue
loss/recovery, cooperative planning, cockpit navigation, loss-write controls, map rendering,
voxel paint addresses, map publication and isolated phone range delivery. All pass on the
current source. Desktop timing is not phone performance; full Android/firmware builds and
physical calibration/network behavior remain unverified.

## Reproduction

Start the existing server on port 18081. With Node, Playwright and Chrome available:

```sh
node tests/clearance_risk_test.cjs
node tests/clearance_risk_browser.cjs http://127.0.0.1:18081
node tests/rebuild_trust_browser.cjs http://127.0.0.1:18081
node tests/range_paint_stream_test.cjs
node tests/browser_bench.cjs "http://127.0.0.1:18081/navbench.html?physics=1&suite=furniture&inputs=phone&camera=1&cameraDelay=50&geometry=mesh&lidarReal=1&sensors=d500,tof8&seed=1&tasks=south-corridor,behind-narrow,between-rocks" runs/clearance-enabled.json
```

Append `&lowClearanceCost=0` for the matched disabled control. Use `sensors=d500` for current
hardware, omit `tasks` for the full suite, and use `suite=heldout&seed=3&cameraDelay=150` for
the held-out delay test. Final evidence is in local `runs/navigation-risk-final-*.json`, with
additional explicit-cost full runs in `runs/navigation-risk-local-seed{1,2}-full.json`.

Remaining work includes current camera/lidar low-object observability and stall localization,
broader environments and timing, real phone/build/calibration evidence, and user evaluation
of the painted view. Keep the overall improvement goal open.
