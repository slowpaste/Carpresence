# IMU terrain retreat for low obstacles

The remaining camera/lidar between-rocks failure was a rollover, not just an encoder-free
stall. With the response disabled, a matched noisy camera/lidar run reaches two of the first
three goals, then stops on tracking loss 154.5 cm from the last goal. Full-rate scoring reports
89 degrees peak body roll, despite zero counted wall/body contacts. The existing phone fall
handler pauses mapping above 65 degrees for 400 ms; that handles a fall after it happens.
The new navigation response attempts to retreat earlier while the vehicle can still drive.

## Behavior

The thresholds below remain the response for unobserved terrain. A spatially
supported 8×8 low crossing now uses a separate, bounded articulation profile,
with a stricter sideways limit than fore/aft pitch; see
[crawler terrain](crawler-terrain.md). The extreme-angle stop and bounded retreat
still apply in both cases.

Only active autonomy with a goal and enabled IMU can trigger terrain retreat. The guard uses
the existing fused pitch/roll and body gyro rates, never simulator pose, contact or mesh data.
It requires finite 3-axis gyro and acceleration. Timestamped duplicate/out-of-order samples
cannot accumulate evidence, and a gap over 100 ms clears partial evidence.

For the indoor mapping profile, the guard observes rising roll above 4 degrees or pitch above
5.7 degrees and predicts 120 ms forward using the Euler rates. Predicted roll above 10.3 degrees
or pitch above 13.8 degrees, or sustained roll above 12 degrees / pitch above 16 degrees, must
persist for at least 30 ms while motion is commanded. A gyro spike while level is insufficient.
Steady moderate slopes and absent/disabled IMU inputs are negative regression controls.

One event enters the existing bounded straight retreat, at 7 cm/s for at most 1.6 seconds or
12 cm supported backward travel, then replans. Existing pose-jump interruption, localization
loss, cancellation and three-recovery limits still apply. The event cannot rearm until body
roll is below 4 degrees and pitch below 5.7 degrees for 250 ms. Estimated roll over 30 degrees
or pitch over 35 degrees stops the goal, searches and exploration with `terrain-unsafe`;
the control tick checks this before issuing recovery/search motion. A new goal does not bypass
that check. Manual commands and the separate phone/firmware rollover guards retain their
existing behavior. Steep terrain can be rejected by this indoor profile; these thresholds are
not a physical stability certificate.

The leading-edge arc is a navigation-only terrain exclusion. It is capped at 128 points,
expires after 30 seconds, follows world coordinates through grid rolling and is discarded on
map-frame correction, reset or explicit releveling. It cannot create a measured surface,
alter voxel occupancy, enter keyframe obstacle stamps or acquire RGB. Contact/stall recovery
keeps its existing bumper stamps. The cockpit distinguishes temporary terrain avoidance from
a measured collision and labels a severe-tilt stop. Old readers can ignore the optional
`lastCollisionPoint.terrain` flag.

## Evidence and limits

The initial enabled camera/lidar run reaches 3/3 goals, averaging 2.8 cm final error. It retreats
once on between-rocks, whose peak roll is 17.2 degrees and final error 1.5 cm. The subsequent
full camera/lidar run reaches 11/11 with 3.3 cm mean error, one terrain retreat, no counted
contacts, and 17.2 degrees peak roll. Other routes do not trigger terrain recovery. The matched
disabled three-goal control above reproduces the rollover with zero terrain events. All those
runs have empty `localSource.changedDuringRun`. Full-rate peaks include the one-second stopping
interval, rather than relying on the older half-second diagnostic trace.

These experiments use the same room, physics, mesh ranges, noisy rolling lidar, firmware twin,
15 Hz camera / 50 ms delay and phone ESC-speed-prior inputs as the navigation matrix. No front
or perimeter ToF is supplied in the camera/lidar rows. The first full run explicitly enables
the feature; subsequent validation exercises the default behavior with new noise/delay cases.
Known-pose task initialization and scripted survey remain test conveniences. Negative
conservative circle clearance still occurs (-9 cm in the enabled run); the response is reactive
and does not observe the hidden rock before contact. Zero counted contacts is not proof of
collision-free wheels or safe physical behavior.

Final source validation uses the default response (no `terrainRecovery` query override):

| Sensors and test case | Goals | Mean final error | Peak roll / pitch | Terrain retreats | Counted contacts |
| --- | --- | --- | --- | --- | --- |
| Camera/lidar, noise seed 1, full suite | 11/11 | 3.3 cm | 16.7 / 6.9 degrees | 3 | 0 |
| Camera/lidar, seed 3, held-out, 150 ms camera delay | 6/6 | 2.5 cm | 0.5 / 0.6 degrees | 0 | 0 |
| Camera/lidar/front 8x8, noise seed 4, full suite | 11/11 | 3.5 cm | 10.1 / 4.6 degrees | 0 | 0 |

The seed-1 retreats occur twice between rocks and once at the doorway; no single goal exceeds
the existing three-recovery limit. Minimum conservative circle clearances are -10.5, +4.5 and
-8.1 cm respectively. All three runs have no changed source during execution, and every saved
local JS fingerprint matches the final worktree. The default detector is enabled; the internal
ablation remains available. These are repeated routes in one room, not a broad safety claim.

The regression exercises real navigation transitions and geometry invariance, temporary-field
blocking, expiry/bounds, duplicate timestamps, disabled/missing/invalid IMU, level and moderate
slope controls, severe-tilt cancellation, replica outcome and cockpit text. Actual phone IMU
alignment, packet cadence, traction, ESC delay and terrain behavior still need device evidence.
This does not validate speculative floor painting or solve general monocular stall estimation.

## Reproduction

```sh
node tests/terrain_recovery_browser.cjs http://127.0.0.1:18081
node tests/browser_bench.cjs "http://127.0.0.1:18081/navbench.html?physics=1&suite=furniture&inputs=phone&camera=1&cameraDelay=50&geometry=mesh&lidarReal=1&sensors=d500&trace=1&tasks=south-corridor,behind-narrow,between-rocks" runs/terrain-enabled.json
```

Append `&terrainRecovery=0` for the disabled control, or omit `tasks` for all eleven goals.
`driveConfig.terrainRecovery=false` provides the same internal ablation. Local artifacts:
`runs/terrain-first-lidar.json`, `runs/terrain-full-lidar.json`, `runs/terrain-control-lidar.json`.
Default-policy artifacts are `runs/terrain-final-lidar-seed1.json`,
`runs/terrain-final-lidar-heldout.json` and `runs/terrain-final-front-seed4.json`.
The benchmark now reports `maxBodyRollDeg`, `maxBodyPitchDeg` and `terrainRecoveries` per goal.
