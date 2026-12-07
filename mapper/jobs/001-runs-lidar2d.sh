#!/bin/bash
# Prototype 1: every recording in /work/runs, oldest first, as successive sessions of one
# lidar-only RTAB-Map database. Then: per-session and merged map images, and the database summary.
set +u
M=/work/mapper
DB=/work/maps/lidar2d.db
OUT=/work/out/lidar2d
rm -f "$DB"; rm -rf "$OUT"; mkdir -p "$OUT" /work/bags
source /opt/ros/jazzy/setup.bash
for z in $(ls /work/runs/*.zip | sort); do
  name=$(basename "$z" .zip)
  [ -d "/work/bags/$name" ] || python3 "$M/tools/run_to_bag.py" "$z" "/work/bags/$name" --frames
  echo "######## session: $name"
  bash "$M/tools/map_session.sh" "/work/bags/$name" "$DB" "$M/config/lidar2d.yaml" 2
done
echo "######## database summary"
rtabmap-info "$DB" 2>&1 | head -60
echo "######## export"
rtabmap-export --scan --output_dir "$OUT" "$DB" 2>&1 | tail -5
for ply in "$OUT"/*.ply; do [ -e "$ply" ] && python3 "$M/tools/render_ply.py" "$ply" "${ply%.ply}.png"; done
ls -la "$OUT"
