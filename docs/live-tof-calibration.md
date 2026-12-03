# Live depth alignment and calibration resets

The live 8x8 alignment panel and zone overlay are available with the installed VL53L7CX.
Collection requires stationary measurements; applying calibration stops old drive intent
before resetting the phone's map.

## Invalid depth is different from an absent tick

`projectToFZones([])` now clears the displayed zones immediately. Previously, an explicit
all-invalid measurement used the same hold behavior as a missing inter-frame tick. A live
replica does not advance the mapper's processing clock, so repeated invalid frames could keep
old valid zones visible. The wall-clock live freshness check could not help because invalid
frames refreshed its receive time.

`projectToFZones(null)` retains the existing 300 ms processing-time hold between measurements.
The live cockpit also retains its wall-clock freshness gate when frames stop arriving. No
range point, occupancy, camera color, calibration parameter or navigation geometry is invented
or moved by the change; the returned ray list for an empty measurement remains empty.

## Stop old intent before changing calibration

Both valid camera and ToF calibration commands now stop Follow, clear autonomous goals, send
neutral, and discard cached manual drive intent before applying parameters and resetting the
map. Previously, the ToF path reset the map without neutralizing cached manual input, and
neither calibration path stopped Follow. That could carry intent into a new map frame.
Invalid calibration retains the existing rejection behavior. Later incoming drive commands
remain ordinary new input; applying calibration does not create a persistent driving lock.

## Stationary floor-calibration collection

The automatic floor fit now checks reported motion before collecting and on every accepted
frame, rather than relying only on depth variation and final tilt. Flat floor ranges can
remain constant while the vehicle moves. Live checks use the authoritative phone snapshot,
not command fields that the cockpit replica may overwrite between publications.

Active autonomy/Follow, estimated speed above 15 mm/s, throttle above 0.05, assisted speed
above 15 mm/s, or fresh ESC output more than 15 µs from neutral refuse/abort collection.
Missing/nonfinite speed, throttle or attitude and phone state older than 500 ms also prevent a fit.
The body must stay below the existing 6° tilt limit and within 0.5° of its starting attitude.
The solver uses the mean attitude of accepted samples. These checks are software evidence
of stationarity, not a replacement for physically placing the vehicle still on flat floor.

Collection waits 300 ms and accepts only advancing acquisition times after that settling
interval. Repeated hardware frame IDs, old/out-of-order frames and incompatible clocks do
not count toward the fifteen-frame target. The frame/clock window accounts for the phone's
slower state publications. A changed map frame, alignment or view mode cancels the run;
incomplete/rejected runs retain the previous calibration. Mode changes cancel immediately.
Calibration does not lock driving controls: new motion aborts collection. The displayed
pitch is the actual slider-quantized value sent to the phone.

`tests/tof_floor_calibration_session.cjs` runs the real cockpit and phone brain against an
isolated relay with synthetic floor ranges, IMU, lidar and ESC telemetry. It verifies refusal
before collection, motion and attitude changes during collection, stale state, map reset,
mode switch, repeated-frame timeout, unchanged calibration after rejection, and successful
recovery/application of known 3.5° pitch / 9 mm height trim. Its `--legacy` control bypasses
only the motion check and reproduces collection with non-neutral ESC output. No physical
vehicle is connected. The older ten-case solver fixture remains separate from this UI and
transport test.

```sh
node tests/tof_floor_calibration_session.cjs
node tests/tof_floor_calibration_session.cjs --legacy # expected failure
```

## Slider and reset integration evidence

`node tests/live_tof_calibration.cjs` starts an ephemeral relay, separate phone/cockpit browser
contexts and a fake phone socket. No physical vehicle is connected. It exercises the actual
live panel and keyboard slider handler, delivery of valid and all-invalid 64-zone packets,
parameter synchronization, saved calibration and restoration after phone-page reload.

The test observes phone state at its `mapCleared` publication, before later cockpit heartbeats
can replace neutral intent. It verifies neutral has already been sent, old drive intent is
cleared, both calibration types cancel Follow, and invalid ToF calibration changes neither
Follow nor the map frame. Separate missing-tick controls verify the bounded hold and expiry.

`--legacy` intercepts only the new empty-zone condition and calibration-stop calls. It
reproduces `invalidClears=false` and `stopped=false` and fails the assertions. The normal path
reports both true. Existing separate-storage camera calibration and phone range/paint delivery
integration checks also pass after the corrections.

These tests validate software delivery and reset behavior. Full projection alignment,
mount calibration accuracy, hardware performance and perceived painting quality still
require the vehicle trial. Firmware setup is unchanged by this follow-up.
