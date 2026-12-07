# Server mapper (RTAB-Map on the NAS)

Lasting maps built from the truck's sensor stream on the server, so long drives and repeat visits
build on each other instead of each drive's map degrading on the phone. Lidar-only for now.

**Data path**
- The truck (later: the phone's feed) or the cockpit simulator (`public/js/map-feed.js`, on by default,
  Options → Driving → Simulator → *Send to server mapper*) sends raw lidar turns and IMU in the phone's
  message format as `map_feed` batches.
- The relay stores them (`StreamStore` in `relay/relay.py`) under `/data/stream/<source>/<session>/events-NNNN.jsonl`
  in the run-recorder line format. Sources: `truck`, or `sim-<user>` for each logged-in user's simulator; simulator
  data is kept 7 days. `server.py` stores the same way locally (`stream/`).
- The **live mapper** (`live/live.py`, container `truck-mapper-live`, no network, stream mounted read-only)
  follows the stream, replays it into `icp_odometry` + `rtabmap` (catching up at 3×), keeps one database per
  source (`work/maps/live-<source>.db`) and writes `work/out/live/<source>/map.png` + `map.json`.
  - Tipped over (more than 40° off upright from the IMU): scans are held back; upright again for 1.5 s,
    odometry restarts and RTAB-Map starts a new piece of the same map. Odometry also restarts after 5 lost turns.
  - It restarts itself when its code or config changes: updating it is a copy into `work/mapper/`.
  - One-off scripts in `work/live/requests/*.sh` run once inside it (the only container that sees the stream).

**Offline** (container `truck-mapper`, runs `work/jobs/*.sh` once each):
`tools/run_to_bag.py` (recording zip or stream session → mcap bag), `tools/map_session.sh` (bag → database),
`tools/render_db.py` (database → PNG), `tools/compare_paths.py` (RTAB-Map's path against the brain's).

**Test drives without the truck:** `tools/explore_drives.sh [minutes] [drives]` runs the cockpit simulator
headless with Explore (`public/explorefeed.html`) against a local server and maps the drives on the NAS (job 008).

**Setup:** copy `Dockerfile`, `runner.sh`, `compose.yaml`, `setup-nas.sh` to `/volume1/docker/rtabmap`, the rest
to `work/mapper/`, then `sudo sh setup-nas.sh` (finds the relay's data volume and mounts its stream read-only).

**Known limit:** lidar alone can't recognise a place seen in an earlier session, so separate sessions stay
separate pieces of the database; camera frames in the feed are the next step.
