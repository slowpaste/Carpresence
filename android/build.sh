#!/usr/bin/env bash
# Build the truck app and (with --install) put it on the USB-connected phone.
# Toolchain (installed per-user, no root): JDK 21, Android SDK 35, Gradle wrapper 8.11.1.
set -euo pipefail
cd "$(dirname "$0")"
export JAVA_HOME="${JAVA_HOME:-$(ls -d ~/.local/share/jdk/jdk-21* 2>/dev/null | head -1)}"
export ANDROID_HOME="${ANDROID_HOME:-$HOME/.local/share/android-sdk}"
ADB="$ANDROID_HOME/platform-tools/adb"
[ -f local.properties ] || echo "sdk.dir=$ANDROID_HOME" > local.properties
# Self-signed TLS certificate for https://<phone>:8443 (browsers only allow the webcam on a
# secure origin). Generated once per checkout; not committed.
CERT=app/src/main/res/raw/tls.p12
if [ ! -f "$CERT" ]; then
  mkdir -p "$(dirname "$CERT")"
  "$JAVA_HOME/bin/keytool" -genkeypair -alias teleplisence -keyalg RSA -keysize 2048 -validity 3650 \
    -dname "CN=teleplisence-truck" -ext "SAN=dns:teleplisence-truck,dns:localhost,ip:127.0.0.1" \
    -storetype PKCS12 -keystore "$CERT" -storepass teleplisence -keypass teleplisence >/dev/null
  echo "generated $CERT"
fi
./gradlew -q assembleDebug
APK=app/build/outputs/apk/debug/app-debug.apk
echo "built $APK"
if [ "${1:-}" = "--install" ]; then
  # Same phone on USB and Wi-Fi (adb tcpip) counts as two devices: prefer USB, else the Wi-Fi one.
  # Override with ANDROID_SERIAL=<serial or ip:port>.
  if [ -z "${ANDROID_SERIAL:-}" ]; then
    DEVS=$("$ADB" devices | awk 'NR>1 && $2=="device" {print $1}')
    if [ "$(echo "$DEVS" | grep -c .)" -gt 1 ]; then
      export ANDROID_SERIAL=$(echo "$DEVS" | grep -v ':' | head -1)
      [ -n "$ANDROID_SERIAL" ] || export ANDROID_SERIAL=$(echo "$DEVS" | head -1)
    fi
  fi
  "$ADB" install -r -g "$APK"
  "$ADB" shell am start -n com.teleplisence.truck/.MainActivity
fi
