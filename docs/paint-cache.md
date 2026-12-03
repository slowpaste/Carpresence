# Color cache construction cost

The measured point painter rebuilt its float32 world-point cache with `points.set([x,y,z,r,g,b],n)`
for every eligible point. This allocated a temporary JavaScript array for each point on a cache
refresh. Direct typed-buffer assignments now preserve the same calculations and order while
avoiding those per-point arrays. Point selection, weights, XYZ/RGB, anchors, rendering and
navigation policies are unchanged.

## Matched desktop profile

`node tests/paint_cache_bench.cjs http://127.0.0.1:18081` injects the previous array-based writer
and the current writer into separate capture modules. Identical input stores use 32 anchors,
nonzero anchor rotations and varied XYZ/RGB/weights; 20% of points are below display threshold.
It compares every float32 value exactly, warms both variants for six rounds, then alternates
measurement order over 30 forced cache rebuilds. Each variant retains its normal cache key
and anchor transform logic. Reported module hashes use LF-normalized source.

| Stored / eligible points | Previous median / p95 | Direct-write median / p95 |
| --- | --- | --- |
| 5,000 / 4,000 | 0.10 / 0.30 ms | 0.10 / 0.50 ms |
| 50,000 / 40,000 | 1.10 / 1.30 ms | 0.40 / 0.50 ms |
| 200,000 / 160,000 | 4.10 / 6.00 ms | 1.40 / 1.60 ms |

The large fixture's median cache construction cost falls about 66%. The ordinary-size fixture
is at timer resolution and shows no established speedup. These timings cover cache construction,
not complete rendering, camera sampling, garbage collection, driving latency or actual phone
performance. Source/module/test hashes accompany the local profile result.

## Mapping and rendering checks

Both 30-second front-depth camera-VO routes were repeated after the change. Across three
publication phases and both publication modes, retained geometry, surface RGB scores,
weight-eligible coverage, occupied geometry and final visible-point scores match their preceding
production controls exactly. Source pose traces match; neither replay reports source changes
while running. The held-out height and painted PNGs are byte-identical to preserved controls.
Ordinary screenshots were not preserved before replacement, so byte identity is not claimed
for that pair.

Renderer regressions also pass for color/pose cache invalidation, dropped anchors, floor-backdrop
visibility, occupied-object occlusion, height-specific voxel color lookup and rolling-grid
invalidation. The cache fixture proves exact output at up to 200,000 stored points; it is not an
end-to-end long-session memory or sustained phone-runtime qualification. Total capture history
and rendering many visible points remain separate costs.

## Reset memory

A separate reset test found that clearing a 200,000-point capture left 20,528,640 bytes
(20.5 MB) of accumulator/world-cache buffers owned by the capture, despite zero stored points.
Its old keyframe-array reference also remained until another update. Clearing now drops the
world-point cache and old keyframe-array reference, and shrinks a grown accumulator to its
initial 4,096-slot buffers. The accumulator object stays stable for existing callers.

Three repeated 200,000-point cycles return owned buffers to 245,760 bytes (0.246 MB) after each
clear. All 200,000 active points remain displayable before clear, sampled XYZ/RGB survive
buffer growth, and fresh extended-coordinate insertion works afterwards. Real image updates
resume correctly after both explicit clear and replacement of the source keyframe array;
there is no redundant extra reset on the next image.

```sh
node tests/paint_reset_memory_browser.cjs http://127.0.0.1:18081
```

The test records exact capture-owned typed-buffer sizes and Chrome heap diagnostics after
forced collection. Those diagnostics are not process RSS or a promise that the OS immediately
reclaims memory; external references and asynchronous work can retain their own objects.
Desktop reset timing is near the timer's resolution and is not a phone-performance claim.
This fix releases history that was already explicitly cleared. It does not cap active capture
history or discard valid observations to meet a budget. Long-session active-history memory,
actual phone performance and user preference remain separate acceptance items.

Renderer cache invalidation, height-specific retirement, loop continuity, packed/fallback cell
identity, the test-only independent color-weight variant and single-cockpit painting checks
pass after this change.

## Memory after retiring old surfaces

Unused capacity could also remain during an active session. In a mixed packed/fallback-key
fixture, retiring 198,984 of 200,000 observations leaves 1,016 valid points. Previously those
survivors still owned 15,753,024 bytes of typed buffers/cache after rebuilding the world cache.
The accumulator now shrinks when occupancy falls to one quarter of capacity, keeping at least
4,096 slots and at least twice the survivor count before power-of-two rounding. This provides
headroom for new observations without repeatedly resizing near the threshold.

The same fixture now owns 270,144 bytes after retirement. Every surviving float32 XYZ/RGB
value matches the pre-resize result exactly. Adding 6,000 distinct observations then grows to
8,192 slots with all old survivors intact; no-op retention keeps the same buffers. Retiring
all points returns to the initial capacity. Only already-unused storage is reclaimed; the
retirement predicate and measured-surface evidence are unchanged.

```sh
node tests/paint_retirement_memory_test.cjs
```

The test records source/test hashes and exact owned-buffer sizes. These are allocation
measurements, not process RSS or phone timing. Existing real free-ray/height-specific
retirement, packed/fallback keys, reset/repaint and color-weight controls pass. Active capture
history remains uncapped when all its observations remain valid; there is no new point-dropping
budget or long-session memory qualification.
