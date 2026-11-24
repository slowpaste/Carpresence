# Ground wrongly becoming navigation obstacles

The real truck recording `run-20261123-213717.zip` contains front-depth endpoints
projecting well below the vehicle's local support plane. The old mapper called
every sufficiently low return floor, without a lower consistency limit, and
used it to lower the ground height in that column. Later real floor could then
lie inside the obstacle band relative to that lowered ground estimate.

A second, independently reproducible bug promoted occupied 4 cm voxels into the
navigation obstacle band using their centers, although rendering used measured
sub-voxel heights. A single measured 21 mm return above known ground blocked
navigation because its voxel center was 40 mm high. It now stays outside the
unchanged 25–165 mm obstacle band.

These are demonstrated software failures consistent with the reported symptoms.
The recording has no external floor/pose truth, so it cannot establish that every
removed occupied cell was a false positive. The VL53L7CX's configured 60° square
field matches [ST's datasheet](https://www.st.com/resource/en/datasheet/vl53l7cx.pdf);
the changes do not alter its FoV, mount calibration or measured distances.

## Ground may slope

- A front-depth hit more than 25 mm below the body's **local support plane** is
  quarantined. The reference follows estimated pitch and roll, not a constant
  world height. Rejected points neither establish ground nor carve free space,
  trigger the immediate obstacle guard, enter keyframes or receive paint.
- For a previously unobserved front-depth column, an inclined local ground
  reference requires measured support: at least 12 zones within 8 mm of the
  support plane, spanning two rows, four columns and 40 × 80 mm in XY. Body tilt
  by itself is insufficient; the vehicle could be climbing a rock.
- Existing measured ground takes precedence. Accepted floor measurements keep
  their spatially varying heights. No flattening or invented floor points is used.
- Each occupied voxel now stores the measured vertical interval as well as its
  rendering centroid. Navigation uses overlap of that interval with the obstacle
  band. This keeps floor and overhead returns out, while preserving a thin raised
  edge even when many floor samples pull the centroid down in the same voxel.
- Free observations retire an old height interval; collision stamps still block,
  and intervals follow map shifts, clearing and keyframe rebuilds.

This is a local ground model, not a general terrain classifier. Tests cover a
vehicle already aligned with uphill, downhill and cross-slope ground. Recognizing
and choosing a safe entry before a ramp changes the vehicle's attitude, ramp
crests, steps/drop-offs, rough terrain and sparse depth remain open. Uncertain
lower ground is not certified traversable. Physical ramp navigation is unproven.

## Evidence

`tests/floor_recording_audit.cjs` replays the complete real run with camera disabled
and the same replay source for old/new controls. It instruments ground updates
during current range insertion separately from background rebuilds:

| Recorded replay observation | Before | Current |
| --- | ---: | ---: |
| Ground updates over 25 mm below local support plane | 5,847 | 0 |
| Lowest accepted support-plane residual | -268 mm | -25 mm |
| Quarantined below-support returns | 0 | 6,083 |
| Final occupied navigation columns | 1,898 | 1,752 |
| Final measured ground columns | 2,113 | 1,884 |
| Cross-keyframe median / p90 distance | 1.82 / 11.7 cm | 1.38 / 12.2 cm |

The last two metrics show coverage and consistency tradeoffs; they are not ground
truth accuracy. Scoring, source hashes and a map PNG are saved with each replay.
Artifacts: `runs/floor-recording-baseline.json` and
`runs/floor-confidence-recording.json`.

`tests/voxel_height_band_test.cjs` verifies measured-height boundaries, 3 cm thin
obstacles mixed with repeated floor returns, overhead exclusion, retirement after
free observations, bumper stamps, rolling-grid shifts and reset.
`tests/tof_support_plane_browser.cjs` independently constructs floor intersections
at level, ±9.7° pitch, ±6.9° roll and combined slopes. All 32 returns per case remain
floor without occupied navigation columns; measured ground varies by up to 15.5 cm
across the combined slope cases. It also checks a deep rejected return, a 3 cm
obstacle and an isolated raised return while tilted. Those obstacle controls keep
the immediate front guard active.

The first unqualified body-tangent experiment regressed the furniture suite to
10/11 (doorway unreachable). Requiring broad measured support resolves that
failure: the final seed-4 furniture run reaches 11/11 with zero counted body
contacts, 3.1 cm mean final error and 234.2 s task time. This matches the prior
gated-idle run's 11/11 arrival count, but minimum conservative geometric clearance
worsens from -0.2 to -2.3 cm. That concern is retained; passing contact counts does
not erase it. The four-task prefix also passes with the old voxel-band module,
separating the support-reference fix from the interval representation.

The final seed-5 held-out suite reaches 6/6 with zero counted contacts, 2.1 cm
mean final error, 7.5 cm minimum conservative clearance and 100.8 s task time
(previous gated-idle run: 6/6, 2.6 cm, 5.2 cm, 96.3 s). Both final suites use one
mapping lap, fitted sensors, phone inputs, MuJoCo mesh geometry, realistic D500
and camera at 15 Hz / 150 ms. Both have `validBaseline=true` and no source changes
during execution. Artifacts: `runs/floor-confidence-navigation-full.json` and
`runs/floor-confidence-navigation-heldout.json`. Known-pose initialization and the
modeled room remain limits; none of these are physical vehicle trials.

The source-stable painting replay retains 4,930 displayed points at phase zero,
4,626 within 4 cm of independent scene geometry, versus 5,032 / 4,707 previously.
Retained surface p95 improves from 4.60 to 4.35 cm; displayed RGB MAE worsens from
9.04 to 9.19 / 255 and trajectory RMSE from 1.99 to 2.19 cm. This is not a uniform
painting improvement. Artifacts: `runs/live-paint-quality-camera-vo-heldout-range-audit.json`
and the prior `...-idle-scan-fit-gated.json`.

Navigation interaction, range publication, immediate front protection, tracking
loss, write-freeze, terrain retreat and clearance-evidence regressions pass.
The clean Android debug build succeeds; packaged `mapping.js` and `vslam.js` match
the tested source bytes. No app installation or physical driving was performed.

The interval array adds 8,192,000 bytes per default 320×320×40 dense map. A rebuild
can retain a second map. Memory is bounded, but actual phone runtime still needs
measurement; desktop benchmark timings are not phone performance evidence.

## Reproduction and retest

With the recording unpacked and the local simulator server running:

```text
node tests/voxel_height_band_test.cjs
node tests/tof_support_plane_browser.cjs http://127.0.0.1:18081
node tests/floor_recording_audit.cjs http://127.0.0.1:18081 runs/ground-current.json
node tests/floor_recording_audit.cjs http://127.0.0.1:18081 runs/ground-old.json --baseline-ref PREVIOUS_COMMIT
```

The comparison accepts an explicit Git revision and routes only its mapper/core
modules; it records their hashes. `tests/browser_bench.cjs` also accepts
`--legacy-height-band-ref PREVIOUS_COMMIT` for the voxel-band ablation.

For a real vehicle retest, use a phone build containing these changes and begin
with a fresh map. Previously learned incorrect ground heights are not repaired
merely by changing the operator browser. Physical validation and terrain-entry
tests remain necessary before declaring click-to-drive broadly capable.
