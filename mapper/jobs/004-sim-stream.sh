#!/bin/bash
# The simulator's feed (as the relay stores it) through the same conversion and mapping
source /opt/ros/jazzy/setup.bash
M=/work/mapper; OUT=/work/out/simstream; rm -rf "$OUT"; mkdir -p "$OUT"; export LOGS=$OUT/logs
for d in /work/streamtest/*/; do
  name=$(basename "$d")
  python3 "$M/tools/run_to_bag.py" "$d" "/work/bags/stream-$name" || continue
  bash "$M/tools/map_session.sh" "/work/bags/stream-$name" "$OUT/$name.db" "$M/config/lidar2d.yaml" 2
  (cd "$OUT" && rtabmap-export --poses --output_dir "$OUT" "$OUT/$name.db" 2>&1 | grep -E "exported|failed|rror")
done
