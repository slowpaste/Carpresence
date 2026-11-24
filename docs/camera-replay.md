# Camera replay and exposure order

The live cockpit previously copied a stamped JPEG again after an intervening frame.
The point accumulator only recognized an immediately repeated ID. If another delayed
range batch matched the replay, that exposure could add color weight twice. A different
sequence ID with an earlier exposure could also move the painting stream backwards.
The phone's visual sampler similarly treated the backwards interval as a tracker reseed.

Live painting now remembers the most recent 128 stamped frame identities and rejects
duplicates before copying image pixels. Successfully processed exposure times must
strictly increase. A late older image already in the 16-frame queue is rejected there
too. An older or unmatched future image cannot displace a usable newer due image.
Unmatched future stamps never advance the processed-exposure watermark.

Map clearing, tracking recovery and alignment resets discard queued data while retaining
camera identity/order protection. A rollback of the phone's published sensor clock clears
the old camera epoch, even if the pose history was just emptied. New images then seed
the new map normally. The phone visual sampler also rejects nonconsecutive replay and
backwards exposure times, without replacing its previous KLT image or stopping IMU/ranges.
Its existing age check rejects future/stale frames before they can advance ordering.

This guarantee applies to exposure-stamped streams from the current phone app. Unstamped
recordings retain arrival-time matching; their contents cannot be identified as replays.
The 900 ms live-paint buffer and camera/range matching windows remain unchanged.

## Controlled evidence

`tests/live_camera_replay_browser.cjs` uses the production live feed, camera projection
and real measured-point accumulator. One red and one blue observation give RGB
(127.5, 0, 127.5), total weight 1.6. Bypassing only the new replay/order guards with
`--legacy` allows the red replay to increase weight to 2.4 and shift RGB to (170, 0, 85).
A distinct backwards stamp adds another observation and moves it to (182.75, 0, 72.25).
With protection enabled, both attempts leave XYZ, RGB, weight and color-tick count
identical to the pre-replay snapshot.

The ordinary 30-second measured-layout camera-VO replay also passes all three publication
phases. Its trajectory and all geometry/coverage/color scores match the preceding run
exactly; differences are timing measurements and the newly added rejection counters.
Phase 0 retains 4,200/4,239 points within 4 cm of independent surfaces, at 0.70/2.92 cm
median/p95 surface distance and RGB MAE 9.51/255. Artifact:
`runs/live-paint-quality-camera-vo-camera-order.json`, `validBaseline=true`, no source
changes during execution. This confirms the normally ordered stream is preserved.

The fixture also verifies reversed arrivals while queued, future-stamp rejection without
loss of the usable image, subsequent valid images, reset persistence, an emptied-history
phone clock restart, bounded identities/queue size and legacy unstamped operation.
`tests/phone_camera_freshness.cjs` sends actual JPEGs through an isolated relay into the
production phone brain: a replay after a newer image and a novel backwards-stamped image
leave both the visual-observation count and KLT-call count at two. Unit cases also check
that a bad future stamp cannot poison recovery and a camera toggle cannot admit an old
exposure. Exposure interpolation/JPEG compatibility and ordinary cockpit painting pass.

These are transport/evidence-integrity checks. They do not improve physical calibration,
observe missing surfaces, prove better colors on a normally ordered stream, or establish
phone runtime performance.
