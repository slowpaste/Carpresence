#!/usr/bin/env bash
# Build the truck app and (with --install) put it on the USB-connected phone.
# Toolchain (installed per-user, no root): JDK 21, Android SDK 35, Gradle wrapper 8.11.1.
set -euo pipefail
cd "$(dirname "$0")"
export JAVA_HOME="${JAVA_HOME:-$(ls -d ~/.local/share/jdk/jdk-21* 2>/dev/null | head -1)}"
export ANDROID_HOME="${ANDROID_HOME:-$HOME/.local/share/android-sdk}"
ADB="$ANDROID_HOME/platform-tools/adb"
[ -f local.properties ] || echo "sdk.dir=$ANDROID_HOME" > local.properties
./gradlew -q assembleDebug
APK=app/build/outputs/apk/debug/app-debug.apk
echo "built $APK"
if [ "${1:-}" = "--install" ]; then
  "$ADB" install -r -g "$APK"
  "$ADB" shell am start -n com.carpresence.truck/.MainActivity
fi
