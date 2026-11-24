# Real recording replay: 23 November

`runs/run-20261123-213717.zip` is a 212.817-second truck recording with 1,132
camera frames, 2,115 lidar messages and 1,093 8x8 ToF messages. Its Git blob SHA-1
is `4aaccd48219c27c5cb6a88b478b9d2c65d59b986`. ZIP integrity and blob identity
were checked before extraction. The recorder reports zero dropped items.

Offline replay previously processed its cached JPEG on every 33 ms tick, ignoring
recorded exposure timestamps. Replay now passes the recorded frame identity and
exposure time through the same VisualFrames timing checks used live. Recordings
without exposure stamps use arrival time and frame identity. Owned image bitmaps
are closed on replacement, completion and failure. Scores include camera counters.

`tests/replay_camera_browser.cjs` checks actual replay/KLT calls, stale and backwards
exposures, the legacy arrival fallback and bitmap ownership. Removing the metadata
argument as a negative control makes 18 KLT calls from three distinct exposures;
the corrected replay makes three.

## Observations, not accuracy claims

Relative to the preceding IMU message, recorded exposures are a median 341 ms old
(95th percentile 504 ms); 1,071 of 1,132 exceed 250 ms. These ages may include
camera processing delay or a timestamp-base discrepancy. This recording alone
does not establish which. The stale-frame limit has not been relaxed.

Full replay accepts only 28 exposures, with 24 reseeds. Camera enabled and disabled
produce identical final poses and lidar consistency scores: 48 keyframes, two loop
closures, 1.82 cm median cross-keyframe distance, 73% of revisited samples within
5 cm, and 8,993 occupied wall cells. This provides no evidence of useful visual
odometry on this run. It does not measure painted-point color quality or absolute
map accuracy, and does not validate physical click-to-drive.

Replay still has known differences from the live brain: recorded brain-state
calibration updates and newer range input gates are not mirrored. Its scores must
not be presented as a complete live-pipeline validation.

## Reproduction

Unpack with `tests/replay_run.py`'s `unpack` helper into
`public/replays/run-20261123-213717/`, then serve `public` locally. With Node,
Playwright and Chrome available, from the repository root:

```text
node tests/replay_camera_browser.cjs http://127.0.0.1:18081
node tests/recording_replay_browser.cjs http://127.0.0.1:18081 run-20261123-213717 runs/recording-replay.json
```

The latter uses fresh contexts for camera-on/off runs and records source hashes.
Elapsed desktop timings are not estimates of phone performance.
