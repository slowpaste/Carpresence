# Displaced wall returns: pose versus projection

The painting timing replay can now score sampled measured range endpoints with
`--range-audit`. For each fresh mapping call it samples one in sixteen hit endpoints
per sensor source after ray classification. It scores the endpoint at the estimated
pose, then substitutes only true planar position and yaw in a separate scoring query.
Estimated height, attitude and the measured ray remain identical. These queries never
alter estimator input, map geometry, sensor filtering or painting.

```sh
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --heldout --range-audit
```

The current 30-second 10 Hz / 50 ms run samples 7,777 hit endpoints. Its estimated
trajectory and complete phase-zero surface scores match the uninstrumented replay
exactly, and source hashes remain unchanged during the run. Scoring evidence:

| Sampled cohort | Samples | Beyond 10 cm, estimated pose | Beyond 10 cm, true planar pose | Mean error, estimated / true planar |
| --- | --- | --- | --- | --- |
| D500 wall | 5,258 | 19 | 0 | 1.56 / 1.03 cm |
| D500 rock | 1,597 | 0 | 0 | 1.28 / 0.76 cm |
| Front 8x8 wall | 134 | 2 | 0 | 2.66 / 0.79 cm |
| Front 8x8 floor | 327 | 0 | 0 | 0.38 / 0.38 cm |

Seventeen of the nineteen bad sampled D500 wall returns occur in the final five
seconds on complete scans with no scan-fit attempt. Their error disappears with
only planar pose substituted. Partial-revolution handling is therefore not the
cause of this particular cluster. This does not prove every retained-map outlier
has the same cause, or that raw sensor projection is perfect.

The trace shows the body moving about 2.8–3.0 cm per second at the end while the
reported speed is only about 0.6 cm/s. The kinematic simulator integrates motion,
resolves obstacle penetration, then damps reported speed by 0.2 on collision.
Its final displacement can consequently exceed the motion indicated by its speed.
The mapping scheduler skips scan fitting below its speed/turn thresholds unless
confident visual motion contradicts them. It can retain a previous successful-fit
flag during this low-speed displacement and insert new returns at a drifting pose.

The follow-up evaluates periodic low-rate scan-fit probes during apparent rest, with controls
for a genuinely parked vehicle, partial scans, match loss and CPU cost. Such probes
must not introduce parked-map jitter or make tracking-loss recovery less conservative.
Do not change production thresholds solely to fit this kinematic collision behavior;
validate any candidate with the phone-input MuJoCo navigation suites too.
The [idle scan-probe follow-up](idle-scan-probes.md) compares unconditional and
correction-gated variants, including genuine parked controls. The gated variant is
now production after the matched navigation baseline and loss/control checks.

Artifact: `runs/live-paint-quality-camera-vo-heldout-range-audit.json`. The diagnostic
uses the installed sensor model and independent scorer geometry, but retains the
scripted kinematic route and simulated measured-speed prior described in
[painting timing](painting-timing.md). It does not establish physical behavior.
