#!/bin/sh
# Run on the NAS as root:  sudo sh /volume1/docker/teleplisence/deploy.sh
# Replaces the tape-room container (glub.plub.club) with the Teleplisence relay on the same port.
# Tape-room's image, folder and account database are kept; to bring it back:
#   sudo docker stop teleplisence-relay && cd /volume1/docker/tape-room && sudo docker compose -f docker-compose.synology.yml up -d
set -e
exec 2>&1
D=/usr/local/bin/docker
cd /volume1/docker/teleplisence

echo "== containers now:"
$D ps -a --format '   {{.Names}}  {{.Image}}  {{.Status}}  {{.Ports}}'

# Whatever holds port 8137 (tape-room / glub-plub-club, whichever compose file started it)
for c in tape-room glub-plub-club $($D ps --filter publish=8137 --format '{{.Names}}'); do
  [ "$c" = teleplisence-relay ] && continue
  if $D ps -a --format '{{.Names}}' | grep -qx "$c"; then
    echo "== stopping and removing container $c (its image and data folder stay)"
    $D stop "$c" >/dev/null && $D rm "$c" >/dev/null
  fi
done

# Renamed from Carpresence: carry the logins and session key over from the old data volume once
OLDVOL=carpresence_carpresence-data
NEWVOL=teleplisence_teleplisence-data
if $D volume inspect "$OLDVOL" >/dev/null 2>&1 && ! $D volume inspect "$NEWVOL" >/dev/null 2>&1; then
  echo "== copying logins from $OLDVOL to $NEWVOL (the old volume is kept)"
  $D volume create "$NEWVOL" >/dev/null
  $D run --rm -v "$OLDVOL":/from:ro -v "$NEWVOL":/to python:3.12-slim sh -c 'cp -a /from/. /to/ && chown --reference=/from /to && chmod --reference=/from /to && ls -ln /to'
fi

echo "== building and starting teleplisence-relay"
$D compose up -d --build

echo "== waiting for it to answer"
# The relay answers /api/status with 401 (wget never prints a 401 body, so check the status line)
i=0; until wget -S -O /dev/null http://127.0.0.1:8137/api/status 2>&1 | grep -q "HTTP/1.1 401"; do i=$((i+1)); [ $i -gt 30 ] && { $D logs teleplisence-relay; exit 1; }; sleep 1; done
echo "   ok"
$D ps --filter name=teleplisence-relay --format '   {{.Names}}  {{.Status}}  {{.Ports}}' 

if ! $D exec teleplisence-relay python /app/relay.py user list | grep -qx driver; then
  echo "== create the login 'driver' (at least 10 characters)"
  $D exec -it teleplisence-relay python /app/relay.py user add driver
fi
echo "== done: https://glub.plub.club"
