# Painting with slow and delayed camera frames

The measured-layout painting replay now accepts `--camera-hz=5|10|15|30` and
`--camera-delay-ms=50|150|250`. Defaults preserve 10 Hz / 50 ms tracking input.
The chosen delay also shifts the stamped camera publication latency, whose base
is delay + 30 ms, plus deterministic 0–120 ms jitter and occasional 150 ms extra.
Both publication clients receive identical estimated poses, images and sensor events;
independent scene truth is available only to scoring.

Commands (local simulator server required):

```sh
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --heldout
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --heldout --camera-hz=5 --camera-delay-ms=150
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --heldout --camera-hz=5 --camera-delay-ms=250
```

The first two runs pass the transport/scoring invariants at all three publication
phases. The third **fails** the required visual-observation assertion; it is a
recorded failure, not a supported-delay success. Production code is unchanged.
At the 30 Hz simulation step, 250 ms delivery first becomes available at about
267 ms exposure age. The existing 250 ms freshness guard rejects every tracking
image (zero processed observations, 892 stale attempts). This guard was preserved.

Phase-zero results from current sources, all installed sensors and the held-out
30-second route:

| Metric | 10 Hz / 50 ms | 5 Hz / 150 ms | 5 Hz / 250 ms, failed |
| --- | --- | --- | --- |
| Processed visual observations | 300 | 150 | 0 |
| Accepted visual motion estimates | 251 | 122 | 0 |
| Position RMSE | 2.58 cm | 3.56 cm | 13.51 cm |
| Displayed paint within 4 cm of a true surface | 4,561 / 5,054 | 3,595 / 4,106 | 2,022 / 4,049 |
| Displayed paint RGB MAE, out of 255 | 9.84 | 9.68 | 22.56 |
| Occupied map voxels farther than 10 cm from a true surface | 68 / 4,959 | 191 / 4,939 | 1,487 / 5,376 |
| Occupied map voxels farther than 20 cm | 0 | 0 | 154 |

Slower input reduces displayed coverage and worsens geometry even when mean RGB
error remains similar. Neither passing cohort proves that all geometry is good;
the outer wall scatter is a remaining localization/mapping issue. Rejecting stale
visual input prevents using that image as new motion evidence, but cannot make
range-only dead reckoning equally accurate. Next investigate the displaced wall
returns and delayed motion fusion before changing paint smoothing or freshness limits.
The [sampled range audit](wall-range-audit.md) isolates a late group of displaced
wall returns to planar pose error during apparently low-speed motion.

Artifacts are `runs/live-paint-quality-camera-vo-heldout.json` and the corresponding
`-hz5-delay150.json` / `-hz5-delay250.json` files. All record unchanged production
and fixture source hashes during execution. `validBaseline` means source stability,
not that quality or camera-evidence assertions pass. The processed-frame lower bound
scales with the requested observation count at 5 Hz; default bounds, RGB support,
publication coverage and silhouette gates remain unchanged.

This fixture uses a scripted kinematic trajectory and a simulated measured-speed
prior multiplied by 1.12. It is not the phone ESC-prior MuJoCo navigation benchmark,
a phone runtime profile, a physical calibration check or evidence of user preference.
