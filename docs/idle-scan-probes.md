# Gated scan fitting during apparent rest

The [wall range audit](wall-range-audit.md) identifies displaced wall returns while
the speed prior is near zero and the scan-fitting scheduler stays idle. Production
now probes complete lidar scans every 0.5 seconds when ordinary motion conditions
do not request a fit. Partial scans remain excluded. Existing score, inlier,
information fusion and loss handling remain in place.

The production gate applies an idle correction only when the fitted translation
exceeds 3 cm or yaw exceeds 0.0261 radians (about 1.5 degrees). These dead bands correspond
to two coarse XY search steps and three angular steps; they are not a statistical
confidence claim or the resolution limit of the refined fit. Ordinary moving fits
are unchanged. A small successful fit confirms tracking without nudging the parked
pose. Test controls can restore the old scheduler (`--legacy-idle-scan-fit`) or apply
every accepted idle correction (`--idle-scan-fit`). `--idle-scan-fit-gated` explicitly
selects the current production policy. None of these test flags is a user-facing option.

Commands:

```sh
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --heldout --range-audit --idle-scan-fit
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --heldout --range-audit --idle-scan-fit-gated
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --parked --legacy-idle-scan-fit
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --parked --idle-scan-fit
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --parked --idle-scan-fit-gated
```

Add `--camera-vo` to the baseline and gated parked controls to exercise stationary
visual processing too. Each accepted camera-enabled parked run processes 300 visual
observations, all classified stationary. All fixtures run for 30 simulated seconds.

| Held-out route, phase zero | Previous scheduler | Unconditional probes | Gated probes |
| --- | --- | --- | --- |
| Position RMSE | 2.58 cm | 1.53 cm | 1.99 cm |
| Retained paint surface p95 error | 6.48 cm | 3.70 cm | 4.60 cm |
| Displayed paint within 4 cm | 4,561 / 5,054 | 4,785 / 4,941 | 4,707 / 5,032 |
| Displayed RGB MAE, out of 255 | 9.84 | 8.46 | 9.04 |
| Occupied voxels farther than 10 cm | 68 | 23 | 10 |
| Sampled bad D500 wall endpoints | 19 | 3 | 3 |

Unconditional probes regress the parked range-only control: maximum position drift
increases from zero to 1.31 cm, and retained-paint RGB MAE increases from 6.98 to
9.34. This variant should not be promoted on the moving-route result alone.
Gated probes preserve the parked pose and painting scores exactly, with and without
camera tracking. The gated parked run attempts 54 fits with no tracking-loss frames;
the baseline attempts none. Range-update CPU mean/p95 is 0.31/0.50 ms for the parked
baseline and 0.46/1.70 ms for gated probes in the desktop range-only run. This measures
the whole mapping call in one browser fixture, not phone cost or headset performance.

Artifacts have the `runs/live-paint-quality` prefix with the listed flags as suffixes.
Each records production, injected module and fixture hashes. These painting controls
use the kinematic scripted trajectory and simulated measured-speed prior, not the
phone ESC-prior MuJoCo navigation model. Broader environments, timing, genuine parked
noise and physical runtime checks remain open.

## Phone-input navigation checks

`tests/browser_bench.cjs` accepts `--idle-scan-fit-gated` or
`--legacy-idle-scan-fit` after its URL, output path and timeout arguments. Explicit
test overrides record the injected module hash in `experimental`; they do not change
the running simulator's source files. Historical artifacts below retain that label
because they were collected before promotion.

With the fitted sensors, MuJoCo mesh geometry, realistic D500, camera at 15 Hz /
150 ms delay and phone ESC-prior inputs, seed 5 reaches all six held-out goals,
contact-free. Mean final error is 2.6 cm versus the earlier production 4.9 cm;
minimum geometric clearance is 5.2 cm versus 8.8 cm, so the result is not a uniform
improvement. Task time is 96.3 s versus 95.4 s. Artifact:
`runs/idle-scan-gated-navigation-heldout.json`, `validBaseline=true`, no production
source changes during execution. The same modeled room, scripted mapping lap and
known-pose task initialization limitations still apply.

The seed-4 furniture suite with one mapping lap reaches 11/11 goals without
counted contacts, at 4.2 cm mean final error and 228.0 s task time. However,
minimum conservative geometric clearance is **-0.2 cm**. This triggered the matched
baseline below; it is not by itself proof of physical contact. Artifact:
`runs/idle-scan-gated-navigation-full.json`, source-stable
and explicitly marked with the injected module hash. The older production
seed-4 artifact used two mapping laps; its 2.9 cm mean / 0.9 cm minimum clearance
is not a matched comparison to this one-lap run.

The matched one-lap production baseline (`runs/idle-scan-production-navigation-full-one-lap.json`)
also reaches 11/11 contact-free, with 3.9 cm mean error and 239.2 s task time. It has
the same -0.2 cm minimum, at the same between-rocks position, 1.0 cm pose error and
10.1-degree maximum body roll. Thus this tight-clearance episode is not introduced
by idle probes. The conservative planar circle/rock bounds differ from MuJoCo's
body-contact model; the acceptance plan requires feasible arrivals and no sustained
contact, and separately records clearance, attitude and scoring-model limits. The
negative proxy is retained as a concern rather than erased or reclassified as contact.

The gated implementation is now production, byte-identical to the module validated
by the painting, camera-on/off parked controls and both navigation suites:
SHA-256 `44f1841ad6b746d41cbff5e19acd3f0491888523b22eb42a1985cb3f226b4d64`.
`tests/idle_scan_probe_browser.cjs` additionally verifies bounded idle cadence, no
sub-threshold parked correction, unchanged moving-fit cadence, and partial/depth-only
exclusion. Existing unusable-scan, tracking-loss stop, map-write freeze, painting and
click-to-drive control regressions pass. The Android debug APK build packages this
exact validated module. No device installation or physical driving was performed.
