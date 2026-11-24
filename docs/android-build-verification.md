# Android debug build verification

The normal debug APK and all Android JVM unit tests now build successfully from a clean tracked
source snapshot with the two portability fixes in this follow-up. No APK was installed and no
vehicle or firmware command was sent.

| Build input / result | Value |
| --- | --- |
| Host | Windows, full JDK 21.0.13.1 |
| Gradle / Android plugin / Kotlin | 8.11.1 / 8.7.3 / 2.0.21 |
| Android platform / Build Tools | API 35 / 34.0.0 (the plugin default) |
| Tasks | `assembleDebug testDebugUnitTest` |
| JVM tests | 41 passed, 0 failed/errors/skipped |
| Debug APK | 13,130,964 bytes |
| Packaged public assets | 85, all byte-identical to the source snapshot |
| APK SHA256 | `92f1ef20b9093b0561b5a86e379e19a74062defbe55c364056e2ce95d71aaf55` |

The source snapshot starts at published `61924b7`, with the FrameStampTest and RunRecorder
changes included here. Personal `truck-key.properties` was excluded; generated BuildConfig
relay URL/user/token fields are empty. A local self-signed HTTPS test certificate was generated
as `android/build.sh` normally does. The debug signing/certificate inputs make the APK hash an
identity for this build, not a promise of byte-identical rebuilds on another machine.

## Portability fixes

`FrameStampTest` previously referenced AWT/ImageIO types directly. Those host-desktop APIs are
not on the Android test compile classpath, so the full test build failed even though the
isolated JVM check had passed. A fixed valid 80x50 JPEG now replaces desktop image generation;
the test reflectively invokes the host JDK decoder and still asserts that the stamped JPEG
decodes at the correct dimensions. The ordinary marker, payload-preservation and clock-fallback
assertions remain. A full JDK host runtime is still required for that decoder check.

The full suite then exposed ZIP entries built with the host filesystem separator in
`RunRecorder.zip`. Entries now use invariant forward slashes. The existing test verifies the
recorded event stream, metadata and nested frame paths in the actual ZIP. Android already uses
forward slashes, so its path layout is preserved while Windows-hosted verification works.

## Reproduction and limits

Prepare JDK/SDK and the local HTTPS certificate as described in `android/build.sh`. With the
Android platform and plugin-default Build Tools installed:

```sh
cd android
./gradlew --no-daemon --max-workers=4 --console=plain assembleDebug testDebugUnitTest
```

Use `gradlew.bat` on Windows. The verification used a separate source archive/build directory,
not personal relay credentials or the working tree's ignored configuration. Local provenance,
per-suite counts and asset hashes are recorded in `runs/android-build-verification.json`.
SDK packages were verified against Google's repository metadata before use.

This verifies debug compilation, packaging and JVM tests. It does not verify installation,
Android permission/lifecycle behavior, CameraX/BLE hardware timing, physical calibration,
firmware behavior, phone performance, release variants or preference for the painted view.
Those remain part of the [vehicle trial](hardware-acceptance.md).
