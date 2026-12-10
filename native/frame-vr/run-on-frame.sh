#!/bin/sh
# Builds frame-vr on the Steam Frame and runs it there (it takes over the headset's view; someone
# has to wear the headset, or SteamVR keeps it in standby and stops the session).
#   native/frame-vr/run-on-frame.sh [seconds] [frame-vr options...]
# Signed in once on the headset (frame-vr login <https://host> <user>), it shows the relay's placed
# splat and the truck live. seconds: stop it after that long and print its log (0 or none: keep
# running; stop with ssh $FRAME systemctl --user kill -s INT frame-vr). Its log: journalctl --user -u frame-vr
set -eu
FRAME=${FRAME:-steamos@192.168.88.141}
HERE=$(cd "$(dirname "$0")" && pwd)
SECS=${1:-0}; [ $# -gt 0 ] && shift
rsync -a --delete --exclude target "$HERE"/ "$FRAME":frame-vr/
ssh "$FRAME" "cd frame-vr && ~/.cargo/bin/cargo build --release -q &&
  systemctl --user reset-failed frame-vr 2>/dev/null; systemctl --user stop frame-vr 2>/dev/null;
  systemd-run --user --unit=frame-vr --collect -E DISPLAY=:0 -E XDG_RUNTIME_DIR=/run/user/1000 \
    -E DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus \$HOME/frame-vr/target/release/frame-vr $*"
if [ "$SECS" -gt 0 ]; then
  sleep "$SECS"
  ssh "$FRAME" "systemctl --user kill -s INT frame-vr; sleep 3; journalctl --user -u frame-vr --since '-$((SECS + 10)) s' --no-pager -o cat | grep -v Gamescope"
fi
