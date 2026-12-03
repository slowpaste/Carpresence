# Crawler transitions and navigation

The default simulator now has physical rugs and timber transitions instead of the
old cosmetic rug over Gaussian floor bumps. Sensor mounts, 35 mm tyre diameter,
99 mm wheelbase, mass and suspension still come from `vehicle-spec.js`.

| Surface | Position | Geometry |
| --- | --- | --- |
| Living-room rug | x −1.15…1.15, y −0.95…0.95 m | 12 mm, sharp edge |
| Thick annex rug | x −1.75…−0.55, y 2.40…2.95 m | 18 mm, sharp edge |
| Doorway threshold | x −1.45…−0.45, y 1.95…2.05 m | 20 mm, 10 mm bevels |
| Annex ramp | x −1.75…−1.05, y 3.25…4.25 m | 60 mm rise, 400 mm ascent/descent, 200 mm plateau |

`sim-terrain.js` supplies identical convex prism vertices to the camera, triangle
range scene, CPU ray fallback and MuJoCo. Analytic ground queries use the same
profile. Sharp faces are not smoothed into ramps by the 25 mm heightfield grid.
Use `terrain=legacy` on navbench to reproduce the previous bumps/cosmetic rug.
The new truth fixture version is `native-single-sample-v3-crawler-transitions-v1`.

## Wheel contact

The existing MuJoCo model already used four complete cylinder tyres, spin joints,
steering knuckles, sprung solid axles and a torque-limited locked 4WD driveline.
It has no floor-only front-wheel contact restriction. The new prisms give those
cylinders actual vertical edges to grip. There is no scripted body lift, teleport,
contact-dependent navigation command, enlarged wheel or artificial climbing force.
The contact test records front tyre/vertical edge contacts and actual crossings.
Rug friction is an estimated rigid-surface approximation; pile deformation, tread
lug hooking, tyre flex and the actual truck's friction remain unmeasured.

## Measured surfaces versus traversability

The 25–165 mm voxel obstacle band and all measured points remain intact. A separate
navigation permission uses only calibrated front 8×8 ranges, estimated pose and IMU:

* A spatially broad low patch needs at least 10 zones, two rows, four columns,
  90 mm width and 35 mm longitudinal extent. A lone blue/noisy dot grants nothing.
* The nominal small-edge envelope is 30 mm with 15 mm vertical uncertainty. It is
  compared with the current body support plane, independently of stored groundZ.
* A connected gentle grade must fit measured zones with at most 25% slope and
  12 mm residual at the 80th percentile. Its near end must join the front support
  region. This is local traversability evidence, not a certified ramp detector.
* A vertical face with no measured low top behind it remains guarded even when
  its lower returns were absorbed into the mapper's floor estimate. Higher mapped
  geometry, people and IMU terrain exclusions retain their obstacle costs.
* Permissions cover only measured neighbourhoods, expire after 10 seconds and are
  capped at 1,024 cells. Expected tyre articulation needs evidence under 1.2 seconds
  old. Reset, relevel and pose-graph frame correction clear the permission cache.
* Manual driving is unaffected. Missing/disabled front depth grants no permission
  and existing range-availability stops still apply.

The supported crossing profile treats sideways and fore/aft tilt differently:
roll above 22.9° or pitch above 28.1° persisting for 120 ms requests the existing
bounded retreat. Unobserved terrain keeps the earlier predictive response.
The independent extreme-angle stop remains 30° roll / 35° pitch. These are control
settings, not measured stability limits for the physical vehicle.

Measured approach support survives a brief loss of the near floor while the front
axle climbs: at most three seconds and 300 mm of travel. Tall returns and vertical
faces still block navigation immediately; they do not erase the recent evidence of
ground under the tyres and reinstate the unknown-terrain tilt trigger mid-climb.
During a small edge crossing, traversability
adds the approach support plane as low-step evidence instead of treating the tilted
chassis as a new ground plane. This hold is limited to 35 mm of elevation change;
the existing body-plane and measured-grade permissions remain available throughout.
When the body articulates, the path follower can straighten the wheels temporarily
if the full forward footprint corridor has normal clearance. Obstacle avoidance
retains priority. There is no extra speed cap or artificial climbing force.

For elevation above 35 mm, height drift is anchored to coherent measured ground
under the truck, with 20 mm hysteresis on descent. Near origin level the existing
zero-height bias correction is retained so small bumps cannot create a feedback
loop between the ground estimate and integrated body height. The lidar pose reference excludes
low points that do not occupy its scan-height interval. During a measured crossing
with body tilt over 5°, planar matching is suspended briefly: camera/IMU/control
motion continues, with a three-second limit before normal failure counting resumes.
This avoids confidently matching different slices of a ramp as the same flat scan.

## Reproduction

```sh
node tests/crawler_terrain_browser.cjs http://127.0.0.1:18081
node tests/crawler_traversability_browser.cjs http://127.0.0.1:18081
node tests/crawler_threshold_noise.cjs http://127.0.0.1:18081
node tests/crawler_navigation.cjs http://127.0.0.1:18081
node tests/crawler_approaches.cjs http://127.0.0.1:18081
node tests/crawler_cockpit_browser.cjs http://127.0.0.1:18081
node tests/crawler_articulation_browser.cjs http://127.0.0.1:18081
```

The navigation suite independently initializes five known starting poses and drives
through the firmware twin with phone motion priors, 15 Hz camera / 50 ms latency,
noisy 8×8 depth, rolling lidar and MuJoCo. Three seeds are 1, 7 and 29. Actual vehicle
pose is used for initialization and scoring only. It asserts arrivals, physical
crossings, ramp height and both pitch directions, bounded roll, no counted wall/rock
contacts, and unchanged source fingerprints during each run. Tyre contact with a
traversable edge is expected; zero counted contacts is not zero tyre/belly contact.

The separate analytic experiment covers 30 height/noise/prior-ground-error cases.
The specified 20/30 mm steps must have zero blocked frames out of 60 with the
tested noise and prior-ground biases; this is not a general guarantee for all
sensor noise or irregular obstacles. The 60 mm vertical-face controls must stay blocked for all 60 frames.
Neither experiment establishes real-world traction or external pose accuracy.

## Threshold articulation follow-up (2026-11-24)

The original five fixtures all start lined up with the edge. The follow-up adds
approaches at 55° and 125° plus a close straight-on start. All 18 crossings passed
with no terrain retreats for seeds 1, 7 and 29, using both the phone ESC prior and
the cockpit's exact simulator velocity/contact input. The actual interactive app
loop is tested separately through `SimSensorStream`, without manual override.
The previous code reproduced the oblique retreat/replan failure.

The full five-fixture regression currently exposes ramp-descent pose drift: the
controller can announce arrival with its actual centre still on the ramp. A paired
seed-1 run of the previous committed controller also reproduced this (17.1 cm
actual goal error); the follow-up run had 13.6 cm error. The stricter physical
crossing assertion remains failing. The earlier 15/15 result above should not be
read as repeatable validation of ramp descent. This follow-up fixes the tested
threshold behavior and does not establish accurate ramp localization.

## Initial transition results (2026-11-24, before articulation follow-up)

| Noise seed | Arrivals | Mean goal error | Peak roll / pitch | Terrain retreats | Wall/rock contact time |
| --- | --- | --- | --- | --- | --- |
| 1 | 5/5 | 2.4 cm | 10.9° / 16.1° | 0 | 0 s |
| 7 | 5/5 | 3.5 cm | 4.7° / 16.1° | 0 | 0 s |
| 29 | 5/5 | 2.7 cm | 4.7° / 16.2° | 0 | 0 s |

These use the benchmark's deliberately 12% high ESC-speed prior, not ground-truth
velocity or contact feedback. Actual ascent/descent and complete crossings are
asserted separately from the controller's arrival flag. Source fingerprints in
all three saved runs match the checked implementation. Artifacts are ignored
local files `runs/crawler-final-{1,7,29}.json`.

The wheel/edge test crosses all four physical fixture types. Mesh and CPU ray
heights agree with analytic surface heights to within 1 mm. The 18 mm rug produces
seven front-wheel/vertical-face contact samples; the threshold produces fifteen.
Transient belly contact is recorded separately and is not hidden by arrival scoring.
The analytic 60 mm face stays blocked for all 360 frames across its six noise/bias
combinations. Loss, no-depth, lone-hit, tall-map, steep-grade, expired evidence,
bounded coasting, roll retreat and extreme-angle stop controls are separate tests.

The previous furniture routes are checked against the legacy terrain fixture, so
new geometry is not mistaken for a controller regression. No physical vehicle run
or real material/tyre fit has been validated by these synthetic results.
