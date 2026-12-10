#!/bin/sh
# Builds frame-vr on the Steam Frame and runs it there (it takes over the headset's view).
#   native/frame-vr/run-on-frame.sh [seconds] [frame-vr options...]
# The splat: splats/<id>.gsp + .json from this repo (the newest), copied to ~/frame-vr-data.
# seconds: stop it after that long (0 or none: keep running; stop with
#   ssh steamos@$FRAME systemctl --user kill -s INT frame-vr). Its log: journalctl --user -u frame-vr
set -eu
FRAME=${FRAME:-steamos@192.168.88.141}
HERE=$(cd "$(dirname "$0")" && pwd)
SECS=${1:-0}; [ $# -gt 0 ] && shift
JSON=$(ls -t "$HERE"/../../splats/*.json | head -1); ID=$(basename "$JSON" .json)
rsync -a --delete --exclude target "$HERE"/ "$FRAME":frame-vr/
ssh "$FRAME" mkdir -p frame-vr-data
rsync -a "$HERE/../../splats/$ID.gsp" "$JSON" "$FRAME":frame-vr-data/
ssh "$FRAME" "cd frame-vr && ~/.cargo/bin/cargo build --release -q &&
  systemctl --user reset-failed frame-vr 2>/dev/null; systemctl --user stop frame-vr 2>/dev/null;
  systemd-run --user --unit=frame-vr --collect -E DISPLAY=:0 -E XDG_RUNTIME_DIR=/run/user/1000 \
    -E DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus \
    \$HOME/frame-vr/target/release/frame-vr \$HOME/frame-vr-data/$ID.gsp \$HOME/frame-vr-data/$ID.json $*"
if [ "$SECS" -gt 0 ]; then
  sleep "$SECS"
  ssh "$FRAME" "systemctl --user kill -s INT frame-vr; sleep 3; journalctl --user -u frame-vr --since '-$((SECS + 10)) s' --no-pager -o cat | grep -v Gamescope"
fi
