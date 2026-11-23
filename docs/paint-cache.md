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
