#!/bin/bash
# Simulated drives for the server mapper, made without anyone at the wheel: the cockpit's simulator
# with Explore on (public/explorefeed.html), headless Firefox against a local dev server, then the
# stream is copied to the NAS and mapped by the live mapper in test mode (job 008), apart from the
# live mapper's own maps.
#
#   mapper/tools/explore_drives.sh [minutes per drive] [drives]      (default 5 3)
#
# Output: /volume1/docker/rtabmap/work/out/live-gen/sim-gen/map.png on the NAS once job 008 is done.
set -euo pipefail
MIN=${1:-5}; DRIVES=${2:-3}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
NAS=hillprice@192.168.88.201; NASW=/volume1/docker/rtabmap/work
TMP=$(mktemp -d "${TMPDIR:-/tmp}/explore-drives.XXXXXX")
PORT=$(( 8100 + RANDOM % 800 ))
mkdir -p "$TMP/prof"
STREAM_DIR="$TMP/stream" python3 "$ROOT/server.py" --host 127.0.0.1 --port $PORT > "$TMP/server.log" 2>&1 & SRV=$!
sleep 2
firefox --headless --no-remote --profile "$TMP/prof" --window-size 1300,900 \
  "http://127.0.0.1:$PORT/explorefeed.html?min=$MIN&drives=$DRIVES&report=1" > "$TMP/firefox.log" 2>&1 & FF=$!
trap 'kill $FF $SRV 2>/dev/null || true' EXIT
echo "driving: $DRIVES x $MIN min (stream in $TMP/stream)"
# The page's report arrives as the last session once every drive is done
until grep -qs '"report"' "$TMP"/stream/sim-local/*/events-*.jsonl; do
  sleep 10
  kill -0 $FF 2>/dev/null || { echo "firefox exited early"; exit 1; }
done
grep -h '"report"' "$TMP"/stream/sim-local/*/events-*.jsonl | sed 's/.*"report"://; s/}}$//'
kill $FF $SRV 2>/dev/null || true
# Copy every drive (not the report session) and map it
ssh -o BatchMode=yes $NAS "rm -rf $NASW/gen; mkdir -p $NASW/gen/sim-gen"
for d in "$TMP"/stream/sim-local/*/; do
  grep -qs '"report"' "$d"events-*.jsonl && continue
  scp -O -q -r "$d" $NAS:$NASW/gen/sim-gen/
done
scp -O -q "$ROOT/mapper/jobs/008-explore-gen.sh" $NAS:$NASW/jobs/
ssh -o BatchMode=yes $NAS "rm -f $NASW/jobs/008-explore-gen.sh.done $NASW/jobs/008-explore-gen.sh.log"
echo "queued on the NAS: job 008 (log $NASW/jobs/008-explore-gen.sh.log)"
rm -rf "$TMP"
