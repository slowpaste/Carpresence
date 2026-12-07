#!/bin/bash
# Current vs v3 odometry settings on the simulator stream and two real recordings
source /opt/ros/jazzy/setup.bash
M=/work/mapper; OUT=/work/out/compare; rm -rf "$OUT"; mkdir -p "$OUT"
[ -d /work/bags/stream-20261207-012021 ] || python3 $M/tools/run_to_bag.py /work/streamtest/20261207-012021 /work/bags/stream-20261207-012021
for cfg in lidar2d lidar2d-v3; do
  export LOGS=$OUT/logs-$cfg
  for bag in stream-20261207-012021 run-20261123-213717 run-20261122-025325; do
    echo "######## $cfg $bag"
    bash $M/tools/map_session.sh /work/bags/$bag "$OUT/$cfg-$bag.db" $M/config/$cfg.yaml 2 | grep -a "odometry\|!!"
    (cd "$OUT" && rtabmap-export --poses --output_dir "$OUT" "$OUT/$cfg-$bag.db" 2>&1 | grep -aE "exported|failed")
  done
done
