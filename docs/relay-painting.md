# Relay painting implementation

The operator's color map can be computed asynchronously from timestamped phone
images, measured ranges, poses, map updates and calibration. Navigation stays on
the phone. This is presentation processing, not a second SLAM brain.

## Implemented worker foundation

`relay/paint-worker.cjs` runs the production measured painter in an isolated
headless Chromium process. It shares `LiveColourFeed`, `SplatCapture`, calibrated
projection and measured-depth visibility checks with the cockpit. It creates a
display replica and never calls `processFrame`, plans paths or sends controls.
The worker serves only repository `public` assets over a private loopback HTTP
port. Its parent supplies observations through stdin; results return on stdout.
It receives no relay credentials or vehicle command connection.

Inputs are NDJSON requests `{id, events, snapshot}`. Events contain `now` in one
arrival clock, plus `kind: "text", message` or `kind: "binary", data` (base64
JPEG/MAP1/MAP2), or `kind: "tick"`. Binary events can supply `recordedStamp` only
when replaying original recording JPEGs; live input reads the phone's JPEG stamp.
Use ordered arrival times. A response acknowledges `id`, reports counters and
optionally contains a base64 PCP1 packet. The parent must bound its queue and
in-flight requests; an individual batch is limited to 256 events / 8 MiB. The
worker exits on malformed batches or failed decoding, allowing its supervisor
to discard that session and recover. It does not silently reuse failed images.

`RelayPainter` caps accumulated cells at 150,000 by retiring the oldest admitted
cells after each tick. Transient insertion work is bounded by the existing
frame/scan queues. This trades coverage for bounded presentation memory in very
large environments. It never retires phone map geometry. History retains at most
80 poses, 64 scan batches and 16 copied images; decoded ImageBitmaps are released.

PCP1 is a complete snapshot with a stream identity, sequence, map frame and map
revision. Each point uses 16 bytes (float32 XYZ, byte RGB, reserved byte). Snapshots
above 100,000 points are uniformly sampled. A complete snapshot recovers after
packet loss without a delta-resynchronization handshake. The decoder rejects
malformed lengths, oversized counts, non-finite coordinates and unsupported flags.

This is **not yet connected to the live relay or cockpit/VR readers**, and is not
enabled by deployment configuration. It requires Node, Playwright and Chromium;
the current Python-only relay image is unchanged. Test invocation on a machine
with those dependencies:

```text
node tests/paint_packet_test.cjs
node tests/relay_painter_browser.cjs http://127.0.0.1:18081
node tests/relay_paint_recording.cjs http://127.0.0.1:18081 run-20261123-213717
```

The recording test requires the ZIP unpacked under `public/replays`, as described
in [recording replay](recording-replay-timing.md). It launches the actual worker
subprocess and compares it against a separate cockpit-painter run, including the
packed coordinate/RGB SHA-256. Source hashes and browser version are captured in
`runs/relay-paint-recording.json`.

## Evidence and limits

- A synthetic image arriving 400 ms late produces exactly the same painted
  coordinates and RGB as immediate arrival. Giving it an incorrect exposure time
  yields no painted point because no depth matches. A revision clears old paint.
- The real 212.817-second run matches 1,079 exposures, colors 76,905 returns
  (11,924 from front ToF), and peaks at 14,155 accumulated cells. Worker and cockpit
  counts and packed point/RGB digest match exactly. This proves processing parity,
  not external color or geometry accuracy.
- No binary map snapshots were recorded in this run. The real-data test therefore
  lacks the live map's occupancy/cleared-surface visibility constraints. This
  remains a gap in end-to-end validation; do not infer paint quality from parity.
- Two actual coordinate revisions, at 195.698 s and 209.615 s, clear accumulated
  paint. Only 181 accumulated cells remain at the end. Clearing prevents paint
  appearing at old coordinates, but substantially hurts display continuity.
- The navigation camera freshness guard is independent. This worker does not
  relax it, repair camera timestamps, or establish phone/server performance.

## Remaining integration and acceptance work

1. Add a supervised, bounded worker queue to the relay using one dedicated phone
   subscription, not one painting process per viewer. Isolate output and failures
   from the command forwarding path. End sessions on phone disconnect/replacement.
2. Deliver snapshots to cockpit and VR with map-frame/revision/sequence checks,
   clear/reset semantics and a local-paint fallback. Reject old worker sessions.
   Keep simulator and local-network operation functional without the worker.
3. Package the optional runtime and test actual relay forwarding, slow workers,
   slow viewers, worker failure/restart, reconnection and control latency. Measure
   bandwidth and CPU before choosing publication frequency or adding deltas.
4. Preserve color through real coordinate corrections by transporting corrected
   observation anchors or retaining enough data to repaint. Keeping colors at
   their old coordinates is not an acceptable fix.
5. Test against known synthetic surface/color truth, including occlusion and delay,
   and review real renders. Physical navigation and user preference remain open.
