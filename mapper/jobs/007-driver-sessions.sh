#!/bin/bash
# The simulator sessions driven in a real browser (copied from the relay's stream), baseline settings
source /opt/ros/jazzy/setup.bash
M=/work/mapper; OUT=/work/out/driver; rm -rf "$OUT"; mkdir -p "$OUT"; export LOGS=$OUT/logs
for s in 20261207-064517 20261207-065406 20261207-070054; do
  python3 $M/tools/run_to_bag.py /work/streamcopy/sim-driver/$s /work/bags/driver-$s >/dev/null || continue
  echo "######## $s"
  bash $M/tools/map_session.sh /work/bags/driver-$s "$OUT/$s.db" $M/config/lidar2d.yaml 2 | grep -a "odometry\|!!"
  (cd "$OUT" && rtabmap-export --poses --output_dir "$OUT" "$OUT/$s.db" 2>&1 | grep -aE "exported|failed")
done
