# Installed VL53L7CX: branch acceptance

Use `codex/live-splat-mapping` for the first vehicle trial. Keep `master` available as the
rollback until this checklist passes. The simulator supports trying the branch; it does not
verify the installed sensor, firmware build, phone performance or physical calibration.

1. Build the Android app and ESP32 firmware from this branch. The default sensor model is
   VL53L7CX (`CARPRESENCE_TOF8_MODEL=7`); install STM32duino VL53L7CX. Build instructions:
   `android/build.sh` and `firmware/build.sh` (or the equivalent Android Studio/Arduino CLI
   commands on your OS). Deploy phone and cockpit assets together; the map publisher uses MAP2.
2. With the vehicle stationary, confirm fresh `tof8x8` packets with 64 distances and statuses.
   Move a hand across the field of view: left/right and top/bottom must match the displayed
   grid. Check invalid/no-return zones are rejected rather than drawn as nearby surfaces.
3. Set the truck still on flat, open floor (run the app's **Calibrate level** first, on the same
   floor) and press **Calibrate** in the cockpit's **8x8 ToF alignment** panel: it measures the
   8x8's pitch and height from the floor and sets them. Set yaw by hand against an object edge in
   the camera overlay, then verify a second distance. Reconnect and confirm it persists.
4. Record a short manual loop past a wall, a box and textured floor. Stop, turn, and revisit
   the starting view. Colors should remain on measured surfaces, object colors should not
   streak over the floor, and stale depth should not keep painting after disconnect/loss.
   Unmeasured ground remains gray. Check phone responsiveness and sustained frame delivery.
5. Try a short click-to-drive goal in clear space, cancellation and E-STOP. Then test a
   normal obstacle detour. A low obstacle can remain unseen; simulator tilt recovery is
   reactive and does not establish collision-free physical driving.

Keep the run recording and note the tested commit, phone model, firmware build and calibration.
If builds, sensor delivery, alignment, painting, reconnects and basic driving behave correctly,
that is the evidence needed to decide whether to promote the branch. No physical trial has
been validated by the development-session simulator results.

Software integration checks for the live panel, invalid zones and calibration resets are
described in [live depth alignment](live-tof-calibration.md).

See [point painting](point-painting.md#replacement-front-8x8-tof),
[render visibility](paint-visibility.md), and [terrain recovery](terrain-recovery.md).
