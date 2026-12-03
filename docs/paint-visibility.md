# Measured colors and the floor backdrop

The 3D map's dim floor layer is a navigation hint from estimated ground height. It previously
wrote into the same depth buffer as measured surfaces. A color point just below that estimate
could disappear behind the hint even though its XYZ and RGB were retained correctly.

The renderer now retains the floor backdrop's pixels, clears its depth contribution, then
depth-orders measured color points and occupied voxels. It moves no points, changes no RGB,
creates no inferred floor and leaves occupancy/planning inputs unchanged. Measured occupied
geometry still occludes farther points. Both color and height views use the same measured
depth ordering. Free-floor hints remain visible but do not count as measured-depth silhouettes.

## Matched synthetic rendering

The new benchmark audit attributes final raster pixels to actual measured color-point writes,
after nearer occupied voxels have had a chance to overwrite them. It does not count a point
merely because its bounding box reached the viewport. CPU triangle/mesh classification is
scorer-only. Camera images, poses, raw ranges and painter inputs are identical between each
new/legacy pair. The legacy control intercepts only the new floor-depth reset.

| 30-second camera-VO replay | Visible direct color points before / after | Floor subset before / after | Direct color pixels before / after |
| --- | --- | --- | --- |
| Lidar + front 8x8, ordinary route | 1,826 / 2,199 | 1,011 / 1,379 | 6,271 / 10,594 |
| Lidar + front 8x8, held-out route | 2,046 / 2,361 | 818 / 1,121 | 6,427 / 8,995 |
| Camera/lidar only, ordinary route | 518 / 518 | 0 / 0 | 1,626 / 1,626 |

Visible floor-point support increases 36.4% / 37.0% in the front-depth replays. The
camera/lidar-only test maps no front/perimeter depth and has no measured floor colors to
reveal; its painted PNG remains byte-identical. No benefit is claimed there. All three pairs
retain identical observations/poses, geometry, eligible paint counts and RGB scores across all
three publication phases and both publication modes. Encoding/render timings can vary.

Ordinary front-depth storage still contains 4,430 paint points, of which 3,740 meet the
display weight threshold. Surface RGB MAE remains 6.68/255, with 4,394 points within 4 cm of an
independent modeled surface. All 2,896 occupied map voxels retain their geometry;
color toggling loses zero measured-depth pixels. The held-out replay's RGB MAE remains 8.38/255.
Final visible-point RGB MAE changes 9.27 to 9.80 on the ordinary route and 9.53 to 9.62
on the held-out route because the visible cohort now includes more floor points. Within the
floor subset it changes 12.91 to 12.77 and 14.43 to 13.32 respectively. The number of visible
points farther than 4 cm from a modeled surface stays 15 / 15 and 269 / 269; revealing points
does not fix existing pose/geometry errors. References excluded by occlusion/offscreen/unknown
checks are counted separately. These are changing cohorts, not paired RGB estimates.

This is a visibility improvement, not a better geometric reconstruction or color estimator.
Unmeasured floor stays gray; sparse sensing and large surface outliers remain limitations.

The direct-point audit excludes occupied-voxel color annotations and vector overlays. It
classifies visible measured points against independent scene meshes, not against a new
production floor classifier. The test-only pixel proxy runs outside timed renders and restores
the original typed array/callbacks, including on exceptions. A separate attribution test
verifies final occlusion, pixel identity and cleanup.

## Coverage-aware color experiments

The benchmark now separates all retained points from weight-eligible points (`w >= 0.4`) and
from points that survive final raster occlusion. Earlier retained-point scores remain valid
for their stated cohort; they did not establish actual displayed color coverage.

Two experiments remain test-only:

- Sampling at 320 instead of 240 pixels changes ordinary retained RGB MAE from 6.682 to 6.671,
  with 33 additional retained points. This is too small to justify a production resolution
  change or a phone-performance claim.
- Local image variation reduces observation weights near uncertain color boundaries. Ordinary
  all-retained RGB MAE changes 6.682 to 6.621, but eligible display support falls 3,740 to 3,265
  (12.7%). Eligible-cohort RGB MAE appears to improve 7.26 to 4.25 largely by selecting fewer
  points. Held-out support likewise falls 4,594 to 4,050 while retained RGB MAE changes only
  8.384 to 8.345. This fails the useful-coverage requirement and is disabled in production.

The confidence module sees only ordinary image samples, never truth. It cannot generate
points; it is served only through Playwright interception. Latest-observation RGB diagnostics
also show that replacing temporal accumulation wholesale is not justified: latest versus
accumulated ordinary errors are 6.65 / 6.68, and held-out errors 8.56 / 8.38.

### Separate image confidence for RGB only

A further test-only variant keeps image-variation confidence out of geometric support and
maintains a separate bounded color weight. It preserves all 3,740 / 4,594 eligible points and
2,199 / 2,361 final visible points on ordinary / held-out phase-zero replays. Ordinary retained
RGB MAE changes 6.682 to 6.594 and visible MAE 9.804 to 9.694. Held-out retained MAE barely changes
8.384 to 8.380, while visible MAE worsens 9.623 to 9.643 and visible floor MAE 13.322 to 13.382.
All three publication phases preserve eligible counts and geometry median/p95 scores. The
held-out result does not justify production complexity; the variant remains disabled.

`tests/colour-only-confidence.cjs` injects the candidate only through the benchmark's capture
module route. The scorer wrapper forwards optional accumulator arguments and records actual
confidence observations / mean quality. Assertions require over 1,000 observations and mean
quality below 0.95 in stream runs, preventing a silently inactive experiment. An initial wrapper
dropped the optional argument and produced exact baseline scores; those preliminary runs were
replaced and are not evidence for the variant. Final ordinary / held-out phase-zero runs receive
17,553 / 14,415 confidence observations, mean quality 0.924 / 0.884. Production hashes match the
controls and no source changes occur during either final replay. Numeric controls also exercise
independent RGB weighting, geometric support, bounded history, compaction and reset.

Reproduce with `--colour-only-confidence` on each front-only replay command below; it is mutually
exclusive with `--image-confidence`. Output names end in `-colour-only-confidence.json`.

## Verification and reproduction

The floor regression first fails on the old renderer: a point hidden by a floor hint 1 cm
above it should remain visible. It passes after the fix; an intercepted legacy-depth control
reproduces the hiding. Lower-hint and nearer occupied-object controls, visible backdrop and
measured-depth ownership are checked. Existing silhouette, voxel-address, painting, cockpit
click/cancel/E-STOP, terrain-recovery and loss-quarantine browser checks pass.

Painting runs now record local JS hashes, served capture/render-module hashes and test-input
hashes. Production or test changes during execution make `validBaseline=false` and fail the
run after preserving its result. Unknown CLI flags fail before browser launch; sensor metadata
and mapped sensor counts distinguish current hardware from front depth. Final paired
runs report no source changes during execution. Hashes describe software inputs, not every
runtime dependency or physical calibration.

```sh
node tests/floor_backdrop_browser.cjs http://127.0.0.1:18081
node tests/floor_backdrop_browser.cjs http://127.0.0.1:18081 --legacy-floor-occlusion
node tests/render_paint_audit_test.cjs
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --front-only --screenshots
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --front-only --screenshots --legacy-floor-backdrop
```

Repeat both replay commands with `--heldout`, or replace `--front-only` with `--lidar-only`.
Results use separate `runs/live-paint-quality-camera-vo-*-legacy-floor-backdrop.json` names.
Use `--sample-width=320` or `--image-confidence` to reproduce rejected color experiments.

Ten desktop painted renders have medians near 3.0 / 3.1 ms before/after in the ordinary front
case; warm-up outliers make those samples insufficient for a runtime claim. Actual phone
performance, broader scenes, hardware calibration/network/build verification and user
preference remain open. Earlier physical-navigation evidence is described in
[terrain recovery](terrain-recovery.md); this change touches only 3D rendering and the scorer.
