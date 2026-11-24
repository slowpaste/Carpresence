# Stop live autonomy when usable range data disappears

The phone previously inferred fitted sensors from recent packet arrivals. When packets
stopped, that sensor flag expired, but the goal could remain active with an old map and
ESC/IMU dead reckoning. Partial lidar revolutions also bypass full scan matching, and
invalid depth packets could keep the arrival timestamp recent without supplying depth.
The ten-failed-match localization stop did not cover those cases.

The live phone now requires a usable complete surround scan within the last 1,000 ms for
autonomous driving. A usable scan passes the existing lidar preparation, is not marked
partial, and has at least ten retained rays. Before the first usable scan, a goal stops
with `lidar-unavailable`. After usable front 8×8 depth has been observed in the current
phone-brain session, at least one prepared valid depth zone must arrive within 600 ms;
otherwise the result is `depth-unavailable`. ST-invalid, merged, out-of-range or stale
depth zones do not refresh that timer. A phone session that has never received usable
front depth can still use camera/lidar autonomy.

These are processed receipt times on the phone's monotonic clock, not evidence of
correct calibration, sufficient angular coverage, successful localization, or an
obstacle-free path. Thresholds allow several missing packets at the expected 10 Hz lidar
and 5 Hz depth rates. A delayed WebView tick can delay the response; this does not replace
the firmware control timeout or establish physical stopping distance. Subsequent
[lidar frame gating](lidar-frame-freshness.md) rejects repeated/out-of-order and expired
stamped scans before live mapping, rechecks queued age, and subtracts scan lag from the
usable-lidar timer. Unstamped legacy input still has arrival-time limitations.

The guard executes before follow or the autonomy controller can issue a command, including
pending searches, reverse recovery and exploration. It stops follow/exploration, cancels
the search/path, discards cached manual intent and sends neutral. The cockpit shows the
missing sensor and asks the user to restore readings and choose a new goal. Packet return
does not resume the canceled goal. A new manual command remains available. Map reset does
not erase the session's front-depth requirement or manufacture a fresh sensor reading.
A phone-brain reload starts a new sensor session; this is not persistent hardware detection.

No range endpoint, occupancy, ground height or RGB update is invented by this guard. The
general mapper and simulator planner retain their existing behavior; this guard protects
live phone command execution. It does not solve shallow-rock observation or validate the
physical vehicle.

## Verification

`tests/phone_range_loss.cjs` uses an ephemeral real relay, actual phone brain and live
cockpit, fake IMU/range packets and a fake motor receiver. It verifies:

- Rejection before usable lidar and actual positive throttle with healthy lidar only.
- Stop during continuing partial revolutions, despite ongoing IMU input.
- Stop during continuing invalid depth packets, despite healthy lidar and recent packet
  arrival. The test observes the separate usable-reading age exceeding 600 ms.
- The same missing-depth outcome after map reset and no old-goal restart when data returns.
- Stops before pending search, reverse recovery, exploration or follow can invoke a
  controller, with cached manual intent discarded and neutral output on the wire.
- Live cockpit delivery and actionable missing-sensor text.

The `--legacy` control bypasses only the new guard. It first establishes healthy lidar
driving, then fails to produce the required stop after scans become partial. It is expected
to exit nonzero. Existing isolated range delivery, camera calibration, live ToF calibration,
tracking-loss and terrain-recovery regressions also pass. Calibration fixtures now supply
healthy fake lidar so they still test calibration cancellation during active operation.

```sh
node tests/phone_range_loss.cjs
node tests/phone_range_loss.cjs --legacy # expected failure
node tests/phone_range_pipeline.cjs
node tests/phone_camera_calibration.cjs
node tests/live_tof_calibration.cjs
node tests/navigation_loss_browser.cjs http://127.0.0.1:18081
node tests/terrain_recovery_browser.cjs http://127.0.0.1:18081
```

No physical motor, firmware setup, installation or flashing was used. Device acceptance
should verify real packet cadence and neutral output during a controlled sensor interruption
before relying on this behavior while driving.
