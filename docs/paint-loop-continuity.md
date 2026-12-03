# Keep paint across already-consistent loop observations

The mapper distinguishes a correction from an already-consistent loop. `_optimizeAndRebuild`
increments `mapRevision` when solving the pose graph. A `LOOP_OK` record can increase
`loopClosureCount` without moving poses or rebuilding geometry. Previously both the source
range-paint queue and live painter invalidated on every loop-count change, unnecessarily
throwing away measured colors and queued images/ranges.

Revision-aware source/client paths now preserve paint for forward loop-count changes at an
unchanged revision. Real revision changes, epochs, source keyframe-array replacement, tracking
loss and rollover retain their existing invalidation/quarantine behavior. Backwards loop
counters are treated as possible resets even at an unchanged revision. Missing revision
metadata retains legacy loop-count invalidation; adding/removing revision support establishes
a fresh baseline rather than assuming coordinate compatibility.

This fixes unnecessary clears. Actual coordinate corrections still discard world-anchored
live colors and require fresh observations. Preserving paint through nonrigid map corrections
would require stable measurement anchors; this change does not approximate that transform.

## Evidence

The focused regression uses the real loop-record method with `LOOP_OK` and verifies unchanged
source poses/revision, exact retained float32 XYZ/RGB, queued-image/range continuity and the
next paint update. A real optimize/rebuild then increments the revision: colors and queued
ranges clear, the previous generation is not replayed, and a genuinely fresh range resumes.
Legacy producers, backwards counters and revision-metadata transitions are separate controls.
The legacy guard interception reproduces lost paint and queued observations.

The normal 30-second front-depth camera-VO replay has **no loop records**. Its paired new and
legacy-control results are identical, so it cannot demonstrate a natural-loop improvement.
A separate controlled fixture injects one self-referenced `TEST_UNCHANGED` notification at
15 seconds. It changes only the loop-record counter, not pose edges, motion, geometry or range
observations, and uses no scorer truth. It is not a detected physical revisit. Both paired
runs have identical source pose traces to the uninterrupted replay.

| Controlled notification, phase 0 | Old clear-on-count guard | Revision-aware guard |
| --- | --- | --- |
| Retained points | 2,175 | 4,430 |
| Retained points within 4 cm of an independent surface | 2,152 | 4,394 |
| Weight-eligible points | 1,884 | 3,740 |
| Final visible direct color points | 1,147 | 2,199 |
| Visible direct points within 4 cm | 1,136 | 2,184 |
| Retained / visible RGB MAE, out of 255 | 6.19 / 8.63 | 6.68 / 9.80 |

The new path preserves the uninterrupted replay's geometry, retained/eligible RGB scores and
coverage exactly across all three publication phases. The old path loses roughly half its
history. Its lower RGB averages reflect different surviving cohorts, not an improved estimator.
No points or colors are invented, and natural loop frequency / user preference are unmeasured.
Both final fixture runs report no source changes during execution and their public JS hashes
match the tested worktree. Served-module hashes identify the intercepted guards.

Range transport, exposure matching, tracking-loss freezing/recovery, the single cockpit's
measured-painting checks and isolated phone range/paint delivery also pass.

## Reproduction

```sh
node tests/paint_loop_consistency_browser.cjs http://127.0.0.1:18081
node tests/paint_loop_consistency_browser.cjs http://127.0.0.1:18081 --legacy
node tests/range_paint_stream_test.cjs
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --front-only --screenshots --consistent-loop
node tests/live_painting_quality_bench.cjs http://127.0.0.1:18081 --camera-vo --front-only --screenshots --consistent-loop --legacy-loop-clear
```

The focused `--legacy` regression is expected to fail; it is a negative control. Omitting
`--consistent-loop` gives the ordinary route, and `--legacy-loop-clear` intercepts the two new
guards only. Outputs retain separate `-consistent-loop[-legacy-loop-clear]` filenames.
See [painting](point-painting.md), [visibility](paint-visibility.md), and [overall plan](mapping-plan.md).
