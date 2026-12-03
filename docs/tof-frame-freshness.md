# Live depth observation identity

Both the phone mapper and cockpit gate depth frames before refreshing geometry, paint,
overlay or calibration collection. Supplied phone timestamps must advance strictly and
be within 300 ms behind / 50 ms ahead of the IMU clock. A valid clock reference is required.
The mapper rechecks age when consuming a pending frame and subtracts its measurement lag
from the usable-depth timer. Rejected packets cannot extend autonomous driving's depth age.

A bounded window of 64 raw `xiaoMs:seq` IDs rejects nonconsecutive duplicate hardware frames,
including retransmissions whose converted phone timestamp was recomputed. Rejected metadata
does not advance the watermark. Gates survive map resets; fresh all-invalid frames clear
the current zone geometry but do not count as usable depth. Raw counter restart/wrap is
accepted with a new ID and advancing phone time.

The legacy browser BLE bridge may omit the phone timestamp if the raw hardware ID is
present. It uses arrival time without motion correction and cannot prove acquisition age.
After accepting modern stamped frames, a session cannot silently downgrade to that path.
Recorded replay has not been brought to full live-gate parity.

`tests/tof_frame_gate_test.cjs` exercises validation, ordering, bounded memory, legacy input
and queued expiry. `tests/phone_tof_freshness.cjs` uses an isolated relay, actual mapper and
cockpit with synthetic IMU/lidar/depth and a fake motor receiver. Alternating old hardware
IDs cannot add map evidence or refresh the overlay; autonomy stops with neutral output
while lidar continues. Fresh depth recovers mapping without resuming the old goal. The
`--legacy` control reproduces the former duplicate-evidence failure. No vehicle is connected.
