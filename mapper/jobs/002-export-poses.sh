#!/bin/bash
# Optimized poses of every session in the lidar-only database, for compare_paths.py
source /opt/ros/jazzy/setup.bash
OUT=/work/out/lidar2d; mkdir -p "$OUT"
cd "$OUT" && rtabmap-export --poses --output_dir "$OUT" /work/maps/lidar2d.db 2>&1 | tail -5
ls -la "$OUT"
