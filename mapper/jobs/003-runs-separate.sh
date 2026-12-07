#!/bin/bash
# Each recording into its own lidar-only database (they are of different places), logs kept,
# then optimized poses per database for render_db.py / compare_paths.py.
source /opt/ros/jazzy/setup.bash
M=/work/mapper; OUT=/work/out/separate; rm -rf "$OUT"; mkdir -p "$OUT"
export LOGS=$OUT/logs
for z in $(ls /work/runs/*.zip | sort); do
  name=$(basename "$z" .zip)
  [ -d "/work/bags/$name" ] || python3 "$M/tools/run_to_bag.py" "$z" "/work/bags/$name" --frames
  echo "######## $name"
  bash "$M/tools/map_session.sh" "/work/bags/$name" "$OUT/$name.db" "$M/config/lidar2d.yaml" 2
  (cd "$OUT" && rtabmap-export --poses --output_dir "$OUT" "$OUT/$name.db" 2>&1 | grep -E "exported|failed|rror")
done
ls -la "$OUT"
