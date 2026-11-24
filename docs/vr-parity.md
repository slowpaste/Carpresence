# VR cockpit parity

VR opens with **VR view** in the main cockpit. **Back to cockpit** restores the
regular view without reconnecting or replacing the map. `/vr.html` redirects to
`/?view=vr`; a separate tab or simulator publisher is no longer required.

The renderer shares the cockpit's VSLAM, `SplatCapture`, `LiveColourFeed`, driving
aids, E-STOP, crawl speed and control connection. It keeps only bounded display
frame copies and interpolated pose history. Live stamped JPEGs retain exposure-time
pose matching; WebRTC frames use arrival-time matching. Camera calibration, ToF
freshness, tracking-loss and rollover gates still apply. Map/frame corrections
clear VR display history together with the cockpit's colors.

VR always shows the fused sphere projection, initially 85% opaque at 1.5 m, without
a camera thumbnail or Fused/Split controls. The dashboard includes Clear map,
Continue after fall, E-STOP, crawl, driving assistance, Follow, Explore, Stop,
honk, ToF circles, color/height layers, trail, point size and view controls.
Recovery waits for the phone to report the truck upright, then sends the same
`rollover_ack` as the cockpit. The phone still requires released throttle.

Tabletop and smoothed/locked/raw driver viewpoints, grips, arc/straight pointers,
snap turning, scale and view height remain available. V switches tabletop/driver;
R resets the viewpoint; M changes crawl speed; Space toggles E-STOP. In a headset,
its animation loop advances the main cockpit's simulation/navigation/control step;
the desktop animation callback yields ownership. XR input enters the same driving
pipeline, including autonomy cancellation and side proximity assistance. There is
one control-packet writer. Returning to the cockpit clears VR input and pauses the
VR renderer. Optional remote simulator sharing is independent and off by default.

`vr-cloud.js` retains bounded measured-point buffers and direct painted returns,
including independent height layers. Estimated free floor is dim with depth writes
disabled. Geometry/color updates are limited to four per second; headset pose and
rendering remain independent. These are workload bounds, not headset timing claims.

## Verification

- `tests/vr_parity_browser.cjs`: one page and no extra socket; shared map, colors and
  aids; fused projection; simulator driving through the XR animation pump; common
  crawl/Follow/Stop/E-STOP; clear map; fall acknowledgement; pause/re-entry and the
  legacy URL redirect. Screenshot: `runs/vr-integrated-parity.png`.
- `tests/vr_live_data_browser.cjs`: an isolated fake phone sends actual stamped
  JPEGs and states through the main cockpit. Tests exposure pose interpolation,
  measured paint, calibration, ToF replay/invalid-zone clearing, tracking loss,
  map correction and phone-clock restart.
- `tests/vr_share_browser.cjs`: synthetic XR controllers exercise the integrated
  simulator, rolling/steering wheels, laser/arc goals, grip height, pointer changes
  and E-STOP. The fixture uses one cockpit frame and awaits asynchronous planning.
- `tests/vr_driver_browser.cjs` continues covering the legacy remote-driver adapter;
  the integrated product uses the main cockpit's driving pipeline instead.

An actual immersive headset, comfort/performance and physical vehicle operation
still require device testing.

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
