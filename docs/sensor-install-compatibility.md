# Compatibility with the installed 8×8 sensor

The November 23 review preserves the other laptop's firmware and calibration updates.
No firmware setup, flashing or physical driving was performed.

- Firmware selects VL53L7CX, 60° FoV, 64 zones at 5 Hz. Its physically checked row and
  column flips happen once before transmission. Android and JavaScript preserve this
  canonical top-left-first order; neither flips the zones again.
- All three layers agree on T8 v1: 202 bytes, sequence at byte 3, unsigned little-endian
  XIAO milliseconds at 4, centidegree FoV at 8, 64 little-endian distances at 10, and
  64 statuses at 138. Android subscribes only when the negotiated MTU fits the packet.
  Mapping accepts status 5 and 60–2500 mm, matching firmware's selected returns.
- The simulator uses the measured camera calibration, 53 mm / 6.9° downward front mount,
  and left/right/rear perimeter sensors. The replaced D8 front sensor is not synthesized
  as another single-distance input. Saved calibration migration avoids applying the known
  old -6.9° / +9 mm adjustment twice, while preserving current operator trims.
- Warm-reset address recovery and driver retries remain in firmware. The review found
  a separate phone timing problem: an ESP32 reboot followed by a quick BLE reconnection
  could retain the old clock offset and make new depth frames appear stale indefinitely.
  BLE connection now resets that clock before subscribing. The XIAO's 32-bit millis
  rollover is unwrapped; interleaved old-epoch notifications cannot cause a second wrap.
  Depth replay/age gates remain enabled.

The credential-free Android workspace builds the updated APK and passes all 43 JVM
tests, including ToF decoding and the new reconnect/rollover cases. Log:
`runs/android-compatibility-build.log`. The APK was not installed; these Android fixes
and the bundled cockpit changes require an updated phone app build, not new firmware.
Simulator cadence/mount/optics, saved trim migration, depth identity/freshness and the
real phone/cockpit floor-calibration session checks pass. Physical alignment and runtime
performance remain for the user's vehicle trial.

The full measured-layout navigation replay uses MuJoCo, mesh ranges, realistic D500,
all fitted sensors, phone inputs, camera at 15 Hz / 150 ms delay, and seed 4. It reaches
11/11 goals, all contact-free, with zero counted collisions/contact time, 2.9 cm mean final
error and 229.5 s total task time. Minimum geometric clearance is only 0.9 cm; maximum
body roll/pitch are 10° / 5.7°. Artifact: `runs/measured-truck-full-seed4.json`,
`validBaseline=true`, `localSource.changedDuringRun=[]`.

This replay used the preceding source revision before this camera/clock patch. Navigation
and mapping algorithms are unchanged by this patch. It is one modeled room with a scripted
survey and known-pose task initialization, not evidence of broad physical reliability.
