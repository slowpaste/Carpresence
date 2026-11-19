#!/bin/sh
# Run on the NAS as root:  sudo sh /volume1/docker/carpresence/deploy.sh
# Replaces the tape-room container (glub.plub.club) with the Carpresence relay on the same port.
# Tape-room's image, folder and account database are kept; to bring it back:
#   sudo docker stop carpresence-relay && cd /volume1/docker/tape-room && sudo docker compose -f docker-compose.synology.yml up -d
set -e
exec 2>&1
D=/usr/local/bin/docker
cd /volume1/docker/carpresence

echo "== containers now:"
$D ps -a --format '   {{.Names}}  {{.Image}}  {{.Status}}  {{.Ports}}'

# Whatever holds port 8137 (tape-room / glub-plub-club, whichever compose file started it)
for c in tape-room glub-plub-club $($D ps --filter publish=8137 --format '{{.Names}}'); do
  [ "$c" = carpresence-relay ] && continue
  if $D ps -a --format '{{.Names}}' | grep -qx "$c"; then
    echo "== stopping and removing container $c (its image and data folder stay)"
    $D stop "$c" >/dev/null && $D rm "$c" >/dev/null
  fi
done

echo "== building and starting carpresence-relay"
$D compose up -d --build

echo "== waiting for it to answer"
# The relay answers /api/status with "login required" (the old app answers /healthz too, so not that)
i=0; until wget --content-on-error -qO- http://127.0.0.1:8137/api/status 2>&1 | grep -q "login required"; do i=$((i+1)); [ $i -gt 30 ] && { $D logs carpresence-relay; exit 1; }; sleep 1; done
echo "   ok"
$D ps --filter name=carpresence-relay --format '   {{.Names}}  {{.Status}}  {{.Ports}}' 

if ! $D exec carpresence-relay python /app/relay.py user list | grep -qx driver; then
  echo "== create the login 'driver' (at least 10 characters)"
  $D exec -it carpresence-relay python /app/relay.py user add driver
fi
echo "== done: https://glub.plub.club"
