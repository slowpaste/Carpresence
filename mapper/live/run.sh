#!/bin/bash
# The live mapper's loop (truck-mapper-live container): runs live.py, starts it again when it exits
# (it exits by itself when its files change, so updating means copying new files in).
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=0
mkdir -p /work/live
while true; do
  # Anything left from a previous run in this container is stale
  pkill -9 -f '^/opt/ros/jazzy/lib/' 2>/dev/null
  python3 /work/mapper/live/live.py >> /work/live/live.log 2>&1
  echo "$(date -Is) live.py exited ($?)" >> /work/live/live.log
  sleep 3
done
