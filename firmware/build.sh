#!/usr/bin/env bash
# Build (and with --upload, flash) the XIAO ESP32-C6 firmware with arduino-cli.
#   firmware/build.sh             compile
#   firmware/build.sh --upload    compile + flash (port auto-detected, or PORT=/dev/ttyACM0)
#   firmware/build.sh --monitor   open the 115200 serial monitor (status line once a second)
# One-time setup (per user, no root):
#   arduino-cli config add board_manager.additional_urls https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
#   arduino-cli core update-index && arduino-cli core install esp32:esp32@3.3.13
#   arduino-cli lib install ESP32Servo VL53L1X
#   arduino-cli lib install "STM32duino VL53L3CX" "STM32duino VL53L7CX"
# Serial access on Fedora: a udev rule tagging Espressif boards (USB vendor 303a) with uaccess.
set -euo pipefail
cd "$(dirname "$0")/xiao_esp32c6_ble_rc"
FQBN="esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc"   # Serial = the USB port
PORT="${PORT:-$(ls /dev/ttyACM* 2>/dev/null | head -1 || true)}"
case "${1:-}" in
  --monitor) exec arduino-cli monitor -p "$PORT" -c baudrate=115200 ;;
esac
arduino-cli compile --fqbn "$FQBN" --build-property "compiler.cpp.extra_flags=-DCARPRESENCE_TOF8_MODEL=${TOF8_MODEL:-7}" .
if [ "${1:-}" = "--upload" ]; then
  [ -n "$PORT" ] || { echo "no /dev/ttyACM* found: is the XIAO plugged in?"; exit 1; }
  arduino-cli upload --fqbn "$FQBN" -p "$PORT" .
fi
