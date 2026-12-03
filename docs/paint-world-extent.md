# Measured paint beyond the initial world origin

The color accumulator used 11-bit local X/Y and 8-bit height digits at 2 cm resolution.
Those digits cover approximately +/-20.48 m horizontally and +/-2.56 m vertically. Out-of-range
points were silently discarded. Local simulator captures use nearby keyframe anchors, but live
painting uses a fixed world anchor: the sliding map could move beyond that box while colors
and exported points stopped accumulating.

The accumulator keeps its existing numeric key for ordinary cells and uses a distinct string
key outside that packed range. Extended coordinates cannot carry into another cell or anchor.
The numeric path is limited to JavaScript's exact integer range; invalid anchors and unsafe or
nonfinite coordinate indices are rejected. XYZ/RGB sums, observation weighting, 2 cm cells and
world coordinates are preserved. Compaction and reset handle both key types through the same
store. The painter's camera-relative maximum range remains 2.5 m; distance from the starting
world origin no longer imposes this unrelated storage cutoff.

The mapping window and vertical voxel configuration retain their existing behavior. This does
not extend navigation sensing range or demonstrate a physical drive over these distances.
Distinct recorded cells still consume memory; this is a coordinate-retention fix, not a
qualification of unlimited capture duration or memory use.

## Evidence

The real LiveColourFeed -> SplatCapture path is tested with identical camera-relative geometry
translated to (0,0), (+25,0), (-25,0), (0,+25), (0,-25) and (+32,-32) metres, with matching empty
map-window origins. Before the fix only the origin case retains its measured point; the other
five store/export/render no point. After the fix all six retain and render one point, with
identical RGB and float32 positions matching the expected world point within 3 micrometres.
The binary PLY stores those same world-space float32 positions. These are translated software
fixtures, not a continuous vehicle trajectory or hardware trial.

Independent cell tests cover positive/negative packed boundaries, height overflow, anchor
separation, repeated-cell accumulation, mixed-key compaction and reset, and invalid/unrepresentable
coordinates. The quality scorer uses the key returned by the actual insertion rather than
reconstructing the former packed layout; independent surface/color references are unchanged.

Ordinary and held-out 30-second front-depth camera-VO replays retain identical geometry,
retained/eligible RGB scores and coverage across all three publication phases and both modes.
Phase-zero retained counts remain 4,430 / 5,483, RGB MAE 6.68 / 8.38, eligible counts 3,740 /
4,594 and final visible direct-color counts 2,199 / 2,361. Both runs report unchanged source
during execution and their JS fingerprints match the tested worktree. Cache/pose invalidation,
height-specific retirement, loop continuity and the test-only color-weight variant also pass.

```sh
node tests/paint_cell_keys_test.cjs
node tests/live_paint_extent_browser.cjs http://127.0.0.1:18081
node tests/map_render_browser.cjs http://127.0.0.1:18081/brain.html
node tests/paint_retirement_browser.cjs http://127.0.0.1:18081
```

See [painting](point-painting.md), [cache construction](paint-cache.md) and
[loop continuity](paint-loop-continuity.md) for related behavior and limits.
