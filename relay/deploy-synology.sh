#!/bin/sh
# Run on the NAS as root:  sudo sh /volume1/docker/carpresence/deploy.sh
# Replaces the tape-room container (glub.plub.club) with the Carpresence relay on the same port.
# Tape-room's image, folder and account database are kept; to bring it back:
#   sudo docker stop carpresence-relay && cd /volume1/docker/tape-room && sudo docker compose -f docker-compose.synology.yml up -d
set -e
D=/usr/local/bin/docker
cd /volume1/docker/carpresence

if $D ps -a --format '{{.Names}}' | grep -qx tape-room; then
  echo "== stopping and removing the tape-room container (image glub-plub-club:62 and its data stay)"
  $D stop tape-room && $D rm tape-room
fi

echo "== building and starting carpresence-relay"
$D compose up -d --build

echo "== waiting for it to answer"
i=0; until wget -qO- http://127.0.0.1:8137/healthz >/dev/null 2>&1; do i=$((i+1)); [ $i -gt 30 ] && { $D logs carpresence-relay; exit 1; }; sleep 1; done
echo "   ok"

if ! $D exec carpresence-relay python /app/relay.py user list | grep -qx driver; then
  echo "== create the login 'driver' (at least 10 characters)"
  $D exec -it carpresence-relay python /app/relay.py user add driver
fi
echo "== done: https://glub.plub.club"
