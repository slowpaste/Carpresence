#!/bin/bash
# Job runner: runs each /work/jobs/*.sh once, in name order, as the container's (unprivileged) user.
# Output goes to <job>.log and the exit code to <job>.done. The container sees only /work, so a job
# can't touch anything else on the NAS. Re-run a job by deleting its .done file.
mkdir -p /work/jobs /work/home
echo "mapper runner up (uid $(id -u))"
while true; do
  for job in /work/jobs/*.sh; do
    [ -e "$job" ] || continue
    [ -e "$job.done" ] && continue
    echo "$(date -Is) running $job"
    ( cd /work && timeout 6h bash "$job" ) > "$job.log" 2>&1
    echo $? > "$job.done"
    echo "$(date -Is) finished $job ($(cat "$job.done"))"
  done
  sleep 5
done
