#!/bin/bash
# live.py on a copy of a simulator stream session, tagged so it stays apart from the live mapper
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=77
rm -rf /work/live-test /work/out/live-test /work/maps/live-test-*.db /work/streamtest-live
mkdir -p /work/streamtest-live/sim-test && cp -r /work/streamtest/20261207-012021 /work/streamtest-live/sim-test/
STREAM_DIR=/work/streamtest-live LIVE_TAG=-test LIVE_EXIT_IDLE=1 timeout 900 python3 /work/mapper/live/live.py
echo "exit $?"
cat /work/live-test/state.json; ls -la /work/out/live-test/sim-test/ /work/maps/ ; cat /work/out/live-test/sim-test/map.json
