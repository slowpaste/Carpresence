# Simulation of the installed truck

The 2026-11-23 measurements in `public/js/vehicle-spec.js` now drive the cockpit,
navigation benchmark and painting quality replay:

- VL53L7CX: x = 79 mm forward of the wheelbase midpoint, height = 53 mm,
  6.9° down, 60° square FoV. These are the base mount; zero alignment trims use them.
- Camera: the November 23 calibration copied from the phone, including focal lengths,
  principal point, radial/tangential distortion and measured pitch/roll/yaw. Position
  x = 29 mm, y = -2 mm, z = 70 mm; the ruler-based position still has measurement uncertainty.
- Three perimeter ToFs: left, right and rear, at their recorded 38 mm heights and
  mount positions/yaws. There is no simulated fourth front TOF400C.
- D500: existing recorded mount and scan height. Its 110 mm optical height remains
  an estimate in the specification.

The cockpit enables the installed front depth sensor by default. Both benchmark pages
select the same calibrated lens; `?simlens=ideal` remains an explicit diagnostic control.
World instances created directly still default to the ideal lens for older fixtures;
callers must select `cameraModel = 'real'` and `simCameraCal('real')` together.
Benchmark output records the selected camera model/calibration. Historical scores from
the former mount and lens are not validation of this layout.

Rendering uses a wider pinhole image resampled through the measured lens. The painting
scorer uses the corresponding distorted projection. Its separate truth render decodes
packed depth before interpolation, preserving millimetre carries and object/floor labels.
This changes synthetic optics, not the physical camera's noise, exposure or rolling shutter.

Saved phone ToF trims now record their base mount. The known unversioned truck fit
(-6.9° / +9 mm) is rebased from the old 44 mm / level mount to zero trims instead of
applying the physical adjustment twice. Other unmarked trims are preserved, including zero
trims already reset by the operator; their old base cannot be inferred. Current marked trims
survive reload without rebasing again. This is not a new physical calibration.

`tests/measured_truck_sim.cjs` checks the default loadout and measured mounts, and compares
distorted truth pixels with independent triangle-scene rays at three poses. The initial
run checks 3,249 interior pixels, with no floor/object label disagreement and 0.76 mm
95th-percentile optical-depth error. Silhouette pixels are excluded. Sensor cadence,
cockpit painting, live calibration and automatic calibration integration tests also pass.
These are software checks, not evidence of real driving performance.

The first current-layout phone-input navigation replay (MuJoCo, mesh ranges, realistic
D500, all fitted sensors, camera 15 Hz / 50 ms, seed 1) reaches south-corridor and
behind-narrow, at 0.9 cm and 3.6 cm final errors. Between-rocks stops as unreachable
after its measured clearance blocks the route; it does not complete that goal. No
counted body/wall contacts occur, but the minimum geometric clearance proxy is -4.6 cm.
This three-task check does not establish broad navigation reliability or main-branch
readiness. Local artifact: `runs/measured-truck-navigation.json`, with camera calibration
and unchanged-source hashes recorded. No navigation thresholds were retuned to pass it.

The 30-second camera-VO painting replay with all fitted sensors passes at all three
publication phases. At phase 0 it retains 4,239 points, 4,200 within 4 cm of an independent
surface; median/p95 distance is 0.70/2.92 cm and surface RGB MAE is 9.51/255. Its complete
occupied map has 2,639/2,766 centres within 4 cm, one beyond 10 cm and none beyond 20 cm.
These cohorts and this changed lens differ from the historical front-only replay. Artifact:
`runs/live-paint-quality-camera-vo.json`, `validBaseline=true`, no source changed during
the accepted run. An earlier run was discarded because calibration-store code changed
while it ran. The live depth replay/expiry integration and floor solver fixtures also pass.
