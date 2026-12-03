# Local floor-plane experiment

The installed front 8×8 sensor can see shallow rock edges that fall below the current
25 mm obstacle band. A local plane fit is worth evaluating, but this experiment does
**not** support enabling it for navigation or using it to infer extra floor paint.

`tests/depth_plane_diagnostic.cjs` replays recorded estimated depth endpoints. Only
estimated XYZ, zone addresses and estimated pose enter the experimental fit. It uses
bottom-half returns within 0.8 m and 60 mm of estimated vehicle ground height, then
exhaustive plane consensus with 6 mm residual, at least 12 / 60% supporting returns,
bounded slope, and spatial/zone coverage. A plane may be rejected. Exact recorded body
rotation/height and the independent simulator mesh label evaluation points afterwards;
they never enter the fit. All measured endpoints are scored, including ones outside
the fitting region, so extrapolation failures count.

The scorer verifies served/local mesh sources, compatible fixture version, input SHA256
and unchanged source. When a recording contains source fingerprints, those must also
match the mesh being replayed. Historical recordings without them are explicitly marked
`recordedSourceVerified=false`. The mapped-ground comparison on accepted-fit frames uses
exactly the same points as the local-plane comparison; an additional full-recording
baseline exposes rejected frames. Rejection is not counted as successful classification.

## Fresh current-source evidence

The phone-input camera/lidar/front run used seed 1, 15 Hz images, 50 ms camera delay,
mesh geometry and the first three furniture goals. All three arrived, mean final error
2.4 cm, with zero counted wall/body contacts. Minimum conservative circle clearance was
-9.4 cm; between-rocks reached 9.7° roll / 2.5° pitch. Arrival and zero counted contacts
therefore do not demonstrate avoidance of low rocks or safe physical operation.

The 207 recorded depth frames produced 204 accepted fits. The common cohort contains
5,973 floor returns and 237 rock returns whose independently reconstructed true height
is at most 25 mm. The latter is a shallow-return cohort, not an object identity or a
complete obstacle-recall metric. Classification also retains the existing 165 mm upper
navigation-band cutoff.

| Method / lower threshold | Shallow rock returns detected | Floor returns falsely flagged | Frames with falsely flagged floor |
| --- | ---: | ---: | ---: |
| Mapped ground / 25 mm | 0 / 237 | 2 / 5,973 | 2 / 204 |
| Local plane / 25 mm | 1 / 237 | 12 / 5,973 | 6 / 204 |
| Mapped ground / 15 mm | 13 / 237 | 15 / 5,973 | 9 / 204 |
| Local plane / 15 mm | 33 / 237 | 15 / 5,973 | 7 / 204 |

The older failure recording looked more favorable: at 15 mm, the common cohort improved
from 16/70 to 35/70 shallow returns detected and 20 to 6 falsely flagged floor returns.
That result did not transfer cleanly to this fresh trajectory. Neither run measures
whether detections arrive early enough or in the vehicle's swept path. These are repeated,
correlated returns in one modeled room, not independent trials or navigation ablations.

Synthetic controls retain a level noisy floor and a tilted noisy floor without false
obstacles and detect three raised side samples. A whole 40 mm raised surface is also
accepted as a plane with zero obstacle residual. Plane consensus alone cannot certify
traversability. Desktop Node fit timing was about 0.67 ms median / 1.91 ms p95, with no
phone performance evidence.

Production thresholds, ground updates, navigation and painting remain unchanged. Before
considering a local-plane feature, it needs independent support for floor identity and
bounded extrapolation, temporal/path relevance, adverse floor/terrain controls, and a
matched navigation ablation showing earlier avoidance without false blockage. The next
implementation should be justified against those outcomes rather than threshold recall
alone. Physical camera/ToF calibration and noise remain unverified.

## Reproduction

Use the existing simulator server and Node/Playwright/Chrome:

```sh
node tests/browser_bench.cjs "http://127.0.0.1:18081/navbench.html?physics=1&suite=furniture&inputs=phone&camera=1&cameraHz=15&cameraDelay=50&geometry=mesh&lidarReal=1&sensors=d500,tof8&seed=1&depthTrace=1&trace=1&tasks=south-corridor,behind-narrow,between-rocks" runs/depth-plane-current-route.json
node tests/depth_plane_diagnostic.cjs http://127.0.0.1:18081 runs/depth-plane-current-route.json runs/depth-plane-current.json
```

The output includes per-frame plane support, shallow-return counts, all four threshold
comparisons, source fingerprints, controls and timing. Local artifacts are ignored by Git.
