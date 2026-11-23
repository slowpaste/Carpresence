# Live depth alignment and calibration resets

The live 8x8 alignment panel and zone overlay are available with the installed VL53L7CX.
Two follow-up corrections make that workflow consistent with the phone's mapping frame.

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

## Isolated integration evidence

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

These tests validate software delivery and reset behavior. Actual grid orientation, intrinsic
and mount calibration accuracy, hardware performance and perceived painting quality still
require the vehicle trial. Firmware setup is unchanged by this follow-up.
