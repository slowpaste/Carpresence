# Preserve lidar observation identity and age

Android's `LidarAssembler` publishes each revolution with a sequence number and `t`, the
last measured point's time on the phone IMU clock. The live brain previously accepted
repeated revolutions, and `prepareD500` could replace an expired or incompatible supplied
timestamp with the latest history time. Those packets could add repeated map evidence and
paint publications, and keep the usable-lidar timer alive without a new observation.

The live brain now gates decoded lidar before it replaces the pending input or refreshes
sensor availability:

- A supplied timestamp must be finite and nonnegative, have an IMU clock reference, and
  be less than 600 ms old and less than 50 ms in the future. Expired/future/invalid input
  does not advance the gate's watermark.
- Stamped revolutions must advance their measurement time strictly. Repeated and
  out-of-order scans cannot overwrite newer pending geometry. Advancing phone time remains
  valid when a producer restarts its sequence counter.
- Once stamped input has been accepted, omission of the clock cannot bypass the gate.
  The gate survives map reset; a phone-brain reload starts a new ingestion session.
- Older producers that omit the timestamp retain arrival-time/sweep-only preparation.
  Their sequence numbers use a bounded 64-entry replay window, including nonconsecutive
  repeats. A producer with neither time nor sequence cannot identify repeated frames;
  identical geometry alone is deliberately not treated as proof of a repeat.

A scan's supplied time is checked again immediately before preparation: a packet can expire
while waiting for the WebView tick. Rejected input is counted in the existing range-input
statistics. It supplies no new mapper/paint observation and cannot refresh usable-lidar
health. For accepted full scans, the autonomy timer now subtracts the measured scan lag
instead of starting its full timeout at processing time. Unstamped legacy input retains
its explicit arrival-time limitation.

The generic preparation helper retains its old fallback for other callers. The live phone
path gates supplied timestamps before invoking it. This does not verify hardware clock
calibration, validate arbitrary replay of an entire sensor clock, or change the general
mapper, simulator routes, color estimator, ToF ingestion or firmware. Current IMU/range
timing and physical stopping behavior still need device evidence.

## Verification

The pure gate test checks clock boundaries, unavailable clocks, duplicate/out-of-order
stamps, malformed/future timestamps without watermark poisoning, sequence restart with
advancing time, bounded legacy replay/wrap, clock downgrade, and unidentified legacy input.

The isolated real-relay test first obtains positive autonomous throttle with healthy fake
lidar. Replaying its last revolution then leaves map counts and paint publications unchanged,
and the existing range-loss guard sends neutral. It checks old/future/out-of-order stamps,
missing clocks after stamped input, fresh recovery without automatic goal restart, a
controlled scan that expires while queued, the watermark after map reset, and alternating
recent sequence-only legacy packets. The `--legacy` control bypasses only the new ingestion
checks and fails because one replayed revolution repeatedly increments the map count.

```sh
node tests/lidar_frame_gate_test.cjs
node tests/phone_lidar_freshness.cjs
node tests/phone_lidar_freshness.cjs --legacy # expected failure
```

Existing real-relay range-delivery and range-loss tests and the measured-painting browser
regression also pass. Tests use an isolated fake phone and fake motor receiver; they do not
connect to or drive the user's vehicle.

The combined branch preserves concurrent upstream row-orientation and automatic floor-
calibration changes. Its ten-case `tof8caltest.html` fixture, live ToF alignment, camera
calibration and measured-painting regressions pass after integration. The physical status
endpoint refused the read-only connection during this check; no live sensor-stream evidence
or firmware build/flash is claimed.
