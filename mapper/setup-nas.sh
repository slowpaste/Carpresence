#!/bin/sh
# Run on the NAS:  sudo sh /volume1/docker/rtabmap/setup-nas.sh
# Builds the mapper image and starts both containers. Afterwards jobs (work/jobs/) and the live
# mapper's code (work/mapper/live/) are updated by copying files, without sudo.
set -eu
D=/usr/local/bin/docker
cd /volume1/docker/rtabmap
[ "$(id -u)" = 0 ] || { echo 'Run with sudo: sudo sh /volume1/docker/rtabmap/setup-nas.sh'; exit 1; }
mkdir -p work/jobs work/home work/runs work/bags work/maps work/out work/live
chown -R 1026:100 work

# The relay's sensor stream (relay.py StreamStore writes /data/stream as its user, uid 10001):
# found from the running relay container, created if missing, mounted read-only into the live mapper
DATA=$($D inspect -f '{{range .Mounts}}{{if eq .Destination "/data"}}{{.Source}}{{end}}{{end}}' teleplisence-relay)
[ -n "$DATA" ] && [ -d "$DATA" ] || { echo 'Could not find the relay data volume (is teleplisence-relay running?)'; exit 1; }
mkdir -p "$DATA/stream"
chown 10001 "$DATA/stream"
chmod 755 "$DATA/stream"
cat > compose.override.yaml <<EOF
# Written by setup-nas.sh: the relay's sensor stream, read-only, for the live mapper
services:
  live:
    volumes:
      - $DATA/stream:/stream:ro
EOF
echo "stream folder: $DATA/stream"

$D compose build
$D compose up -d
sleep 3
$D ps --filter name=truck-mapper --format '{{.Names}} {{.Image}} {{.Status}}'
