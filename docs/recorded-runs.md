# Recorded runs (shared test data)

Runs from the truck's run log (`RunRecorder.kt`) committed under `runs/` for testing. Replay with
`python3 tests/replay_run.py runs/<run>.zip`. Times below are seconds from the start of the run;
positions are the brain's recorded pose in metres. Both runs use the measured setup: 8x8 at
53 mm / 6.9° down with zero trims, the 2026-11-23 camera calibration, three perimeter ToFs.

## run-20261123-213717 (213 s)

General driving after the measured-setup change: D500, 8x8 (~5 Hz), camera, IMU, telemetry,
control and brain poses.

## run-20261123-224844 (154 s): click-to-navigate won't cross door thresholds

**Correction to the commit message of `b1288cf`:** the truck itself crosses the thresholds
fine. Every crossing the operator drove by hand went over without trouble. The problem is
click-to-navigate: it refuses to even try to drive over the thresholds. The "stall" and pitch
moments listed there are not evidence of the truck struggling.

What the recorded brain state shows under click-to-navigate (`goal`, `plannedPath`,
`maneuverState`, `navigationResult`):

- **The one open-floor goal works:** t 2.3 → arrived at t 17.6 (1.79, −0.15).
- **Goals that get no path at all** (`plannedPath` stays empty, `BLOCKED` until the operator
  cancels): t 23.8 (goal 1.47, −2.13) and t 26.5 (1.78, −1.51) from (1.94, −0.56), cancelled
  at t 33.2; t 84.7 (−0.07, 0.15) from (0.18, −1.81); t 135.6 (−0.17, 0.02) from (−0.89, −1.08),
  cancelled at t 138.9.
- **Goals that get a path but keep stopping themselves:** the path is dropped (`BLOCKED`),
  re-planned (`PRESTEER`) and driven again every few centimetres to tens of centimetres:
  - t 39.0–58.1, goal (0.56, −1.77): 6 BLOCKED/replan cycles between (1.92, −1.00) and
    (1.82, −1.64), then cancelled.
  - t 63.3–95.4, goal (−0.24, −1.66) then (−1.05, −1.66): reverses out, makes progress along
    y ≈ −1.85, then **starts onto the threshold and backs off it**: at t 92.9 near
    (−0.16, −1.71) the front climbs (body pitch 0.3° → 4.5°, roll 3.6°) at throttle 0.9, and
    within 0.3 s the brain goes `BLOCKED` (t 93.2, pitch 5.4°), replans, and its new plan
    starts with `REVERSE` (t 94.1), driving back off the threshold until the operator cancels at
    t 95.4. The operator then drives over the same spot by hand at t 96.9–97.6 (pitch 4.4°)
    without trouble. **This is the clearest moment in the run**: the climb itself (or what
    the sensors see during it) makes the brain block the move.
  - t 99.6–131.0, goal (−0.64, 0.25) from (−0.35, −1.65): 5 BLOCKED/replan cycles over about
    0.5 m. At t 115.4–118.6 it drives at throttle ~0.8 with the body level (pitch within
    ±0.4°) but moves only ~6 cm, from (−0.83, −1.38) to (−0.90, −1.28); then
    `COLLISION_REVERSE` (the run's one collision), backs up 10 cm, then `BLOCKED` until the
    operator cancels at t 131.0. Level pitch means the wheels did not start up anything:
    pushing against the threshold's lip or something beside it, not yet checked in the
    camera frames.

Between those, the operator drove by hand (`autonomyActive` false), including over the
thresholds (t ≈ 96.9–97.6, and t ≈ 133 where the body pitches −5.2° coming down).

Not checked yet: which sensor or map cells the planner treats as blocked at each `BLOCKED`.
Candidates are the threshold itself being mapped as an obstacle (lidar or 8x8 returns off the
raised edge), the clearance or slope check, or the front-depth stop.
