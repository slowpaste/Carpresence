#!/bin/bash
# Headless explore drives (explorefeed.html) through live.py in test mode
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=78
rm -rf /work/live-gen /work/out/live-gen /work/maps/live-gen-*.db
STREAM_DIR=/work/gen LIVE_TAG=-gen LIVE_EXIT_IDLE=1 timeout 1800 python3 /work/mapper/live/live.py
for f in /work/live-gen/logs/*odom.log; do echo "$f: $(grep -ac 'Registration failed' $f) failed"; done
cat /work/out/live-gen/sim-gen/map.json
