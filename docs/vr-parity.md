# VR cockpit parity

VR now uses the same measured-point painting process as the regular cockpit:
`VrLink` feeds `LiveColourFeed` and `SplatCapture` with stamped JPEGs, published pose
history and bounded sequenced range batches. It applies the source's camera calibration,
matches exposure times on the sensor clock, rejects replay/backwards exposures, pauses
painting on tracking loss/tipping, and clears uncertain colors on coordinate correction.
The former per-voxel camera accumulator and unoccluded projective point shader are removed.

`vr-cloud.js` presents measured voxels and direct colored returns. Color lookup uses the
same 5×5×4 cm voxel addresses and nearest-sample rule as the cockpit, including independent
height layers. Estimated free floor remains a dim backdrop with depth writes disabled, so
it cannot hide colored measured floor. Each measured/background layer is capped at
300,000 points. Color/geometry refresh is limited to four times per second; headset pose
and rendering continue independently. This is a workload bound, not a headset timing claim.

Fused starts with Camera colors, an 85%-opaque sphere at 1.5 m and no camera thumbnail.
Split adds the dashboard camera and starts with projection off; the projection-cone
button toggles it, retaining the choice when returning from Fused. The sphere follows
the calibrated exposure pose and lens. The 8×8 layer uses the shared near-large/far-small
circles, omits numbers, and expires after 600 ms. It composites onto the display texture,
leaving raw JPEGs used for painting unchanged. Stale or untrusted poses hide the world
projection while Split can continue showing a fresh camera image.

Tabletop and smoothed/locked/raw driver viewpoints, grips, head movement, arc/straight
pointers, snap turning, scale and view height remain available. M selects Fused/Split;
V switches tabletop/driver without changing the Fused/Split or crawl selections. Gamepad
Select selects Fused/Split. The dashboard adds Follow and an assist switch. Manual control
cancels Follow as well as goal driving. Goals, Explore, Stop and E-STOP use the same phone
commands as the cockpit, and navigation stop reasons appear on the dashboard.

The real vehicle keeps assisted driving on the phone. Shared-simulator VR input now runs
the same AssistDriver with fresh perimeter returns, including gentle side steering and
driver override. Simulator publishing now includes camera calibration, stamped JPEGs,
sensor-clock poses, sequenced measured returns and source epochs. It omits the redundant
legacy full cloud and still stops uploading when nobody watches. No second mapper is added.

## Verification

- `tests/vr_parity_browser.cjs`: real cockpit-to-VR simulator sharing, measured Camera
  colors, Fused/Split controls, sphere defaults, actual texture differences with ToF on/off
  and expiry, separate vertical color layers, measured floor, driver pose, keyboard
  shortcut isolation, Follow delivery/cancellation and no shader/browser errors.
- `tests/vr_live_data_browser.cjs`: a fake phone sends actual stamped JPEGs through an
  isolated relay. Exposure interpolation recovers x=0.02 m despite different image/state
  arrival times; a measured return is painted. Source calibration, duplicate/backwards
  images, ToF identity/invalid-zone clearing, tracking-loss pause, map correction and
  phone-clock restart are exercised.
- `tests/vr_driver_browser.cjs`: side pushes reach ±151/1000 in the controlled proximity
  case, counter-steer wins, full lock remains ±1000, expired readings remove the push,
  real-phone assistance remains a drive intent, and Follow cancellation/E-STOP work.
- `tests/vr_share_browser.cjs`: synthetic XR controllers exercise real simulator driving,
  rolling/steering wheels, laser/arc goals, grip height, pointer changes, E-STOP and
  stopping publication when the viewer closes. The asynchronous planner is awaited.
  The former frame-count check assumed 30 camera frames in a nine-second software-GPU
  run; it now checks at least three decoded frames. This fixture establishes delivery,
  not camera frame rate. The accepted run received four during its initial observation.

Screenshots: `runs/vr-parity-map.png` and `runs/vr-parity-driver-split.png`.
The browser fallback and synthetic controller paths are tested; an actual immersive
headset, its comfort/performance and physical vehicle operation still require device testing.

## Dense cloud update cost

VR now retains dynamic position/color/size attributes between updates instead of replacing
large JavaScript arrays and GPU geometries at each rebuild. The draw range contains only
live points; a major shrink or reset reclaims oversized buffers. Point selection, voxel
association, colors, sizes and the 300,000 measured-point cap are unchanged.

`tests/vr_cloud_buffers_browser.cjs` checks attribute reuse, empty-map draw ranges,
capacity reclamation and exact regrowth. It optionally accepts a prior `vr-cloud.js` file
for an alternating paired profile and exact comparison of every live attribute and count.
The accepted desktop Chrome run compares the preceding published implementation with the
new buffers at 5,000, 50,000 and 200,000 occupied voxels plus matching colored returns:

| Occupied voxels | Rendered points | Previous median / p95 | Retained median / p95 |
| --- | --- | --- | --- |
| 5,000 | 10,000 | 0.7 / 1.9 ms | 0.6 / 1.0 ms |
| 50,000 | 100,000 | 8.8 / 11.8 ms | 6.0 / 13.9 ms |
| 200,000 | 300,000 | 43.5 / 65.8 ms | 29.2 / 36.0 ms |

The middle cohort's tail is worse in this sample; no universal latency improvement is
claimed. These timings measure CPU rebuild work with a synthetic dense cloud, not GPU
frame rate or headset/phone performance. All live attributes match the previous output
exactly. After the largest cohort, clearing the map reduces measured capacity from
300,000 to 1,024 and draws zero points. Artifact: `runs/vr-cloud-buffers.json`, with both
source hashes. The full VR parity regression and Android APK asset/build check pass.
