#!/bin/bash
# Plays one bag through ICP odometry + RTAB-Map as one session of the database DB.
#   map_session.sh <bag dir> <db> [config.yaml] [rate]
# The node programs are started directly (not through `ros2 run`, whose launcher process doesn't
# pass signals on: stopping it left the nodes running and feeding the next session), and each
# session gets its own ROS domain, so nothing from one session can reach another.
set +u
BAG=$1; DB=$2; CFG=${3:-/work/mapper/config/lidar2d.yaml}; RATE=${4:-2}
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=$(( ($$ % 100) + 1 ))
L=/opt/ros/jazzy/lib
mkdir -p "$(dirname "$DB")"
LOGS=${LOGS:-/work/out/logs}; mkdir -p "$LOGS"; NAME=$(basename "$BAG")

# Jobs run one at a time, so any node still alive in this container is a leftover
pkill -9 -f "^$L/" 2>/dev/null && sleep 1

pids=()
stop() { # SIGINT (rtabmap saves the database on it), then SIGKILL whatever is left
  for p in "$@"; do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 40); do alive=0; for p in "$@"; do kill -0 "$p" 2>/dev/null && alive=1; done; [ $alive = 0 ] && return; sleep 1; done
  for p in "$@"; do kill -9 "$p" 2>/dev/null; done
}
trap 'stop "${pids[@]}"' EXIT

# Lidar on the cab roof, scan plane ~110 mm up (vehicle-spec.js); no yaw offset after the conversion
"$L/tf2_ros/static_transform_publisher" --x 0 --y 0 --z 0.11 --frame-id base_link --child-frame-id laser \
  --ros-args -p use_sim_time:=true > "$LOGS/$NAME-tf.log" 2>&1 &
pids+=($!)
"$L/rtabmap_odom/icp_odometry" --ros-args --params-file "$CFG" -r scan:=/scan -r odom:=/odom \
  > "$LOGS/$NAME-odom.log" 2>&1 &
ODOM=$!; pids+=($ODOM)
"$L/rtabmap_slam/rtabmap" --ros-args --params-file "$CFG" -p database_path:="$DB" \
  -r scan:=/scan -r odom:=/odom > "$LOGS/$NAME-rtabmap.log" 2>&1 &
RTAB=$!; pids+=($RTAB)
sleep 6
echo "== playing $BAG at ${RATE}x (ROS domain $ROS_DOMAIN_ID)"
ros2 bag play "$BAG" --clock 100 --rate "$RATE" --read-ahead-queue-size 2000 > "$LOGS/$NAME-play.log" 2>&1
sleep 5
kill -0 $RTAB 2>/dev/null || echo "!! rtabmap exited during the session (see $LOGS/$NAME-rtabmap.log)"
kill -0 $ODOM 2>/dev/null || echo "!! icp_odometry exited during the session (see $LOGS/$NAME-odom.log)"
echo "== odometry: $(grep -ac 'Registration failed' "$LOGS/$NAME-odom.log") failed registrations, $(grep -aci 'lost' "$LOGS/$NAME-odom.log") lost messages"
echo "== rtabmap: $(grep -ac 'extrapolation' "$LOGS/$NAME-rtabmap.log") tf extrapolation warnings"
stop $RTAB
kill -0 $RTAB 2>/dev/null && echo "!! rtabmap did not stop" || echo "== session saved to $DB"
