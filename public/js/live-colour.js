/**
 * Camera colours (and splat capture) in the cockpit when SLAM runs on the truck: the brain on the
 * phone publishes its pose and latest lidar returns (brain_state, ~10 Hz) and the map (~1 Hz); the
 * phone sends the camera as JPEG frames. Both arrive here unevenly, so each frame is coloured a
 * moment later. Stamped JPEGs and brain states share the phone's sensor clock, so interpolation
 * uses exposure time and remains correct when frame/state packets have different network delays.
 * Old phones/recordings fall back to arrival-time interpolation (FRAME_POSE_LAG_MS).
 *
 * The cockpit's SLAM is a display replica then: its keyframes are rebuilt from every map message,
 * so colours are anchored to the world frame instead (one fixed anchor). They don't follow loop
 * closures; discard them when a loop correction is reported and accumulate fresh colours.
 *
 * Falling over: frames are held DELAY_MS before colouring, so when the brain reports a fall
 * (brain_event rollover) the frames of the tip are still queued and are dropped. Nothing is
 * coloured while the brain is paused (brain_state rollover) or the truck leans past MAX_TILT_DEG,
 * and the pose history restarts afterwards (the truck has usually been moved).
 */

const FRAME_POSE_LAG_MS = 40; // a frame's brain_state lands about this long after the frame
const DELAY_MS = 900; // wait this long: the pose after the frame has arrived, and a fall
// (reported ~0.3-0.7 s after the tip starts) can still drop it
const HIST_N = 80;
const FRAMES_N = 16;
const MAX_TILT_DEG = 12;
const WORLD_ANCHOR = [{ pose: { x: 0, y: 0, theta: 0 } }];

export class LiveColourFeed {
  constructor(capture) {
    this.capture = capture;
    this.hist = []; // {t, x, y, z, theta, pitch, roll}
    this.scans = []; // lidar returns (world, stride 5) waiting for the next coloured frame
    this.frames = []; // {t, canvas}
    this._pool = [];
    this._lastScanKey = '';
    this._paintSeen = new Set();
    this._frameId = 0;
    this._frameSeen = new Set();
    this._lastPaintedExposureMs = -Infinity;
    this._lastStateSensorMs = null;
    this._revisionKnown = null;
    this.stats = {
      frames: 0,
      coloured: 0,
      scans: 0,
      dropped: 0,
      skipped: 0,
      tipped: 0,
      exposureMatched: 0,
      unmatched: 0,
      repeated: 0,
      outOfOrder: 0,
    };
    this.paused = false;
  }

  reset() {
    this.hist.length = 0;
    this.scans.length = 0;
    this._lastScanKey = '';
    this._paintSeen.clear();
    for (const f of this.frames) this._pool.push(f.canvas);
    this.frames.length = 0;
  }

  /** Discard queued exposures/ranges after a fall or reported tracking loss. */
  onRollover() {
    this.stats.dropped += this.frames.length;
    this.reset();
  }

  /** brain_state data as it arrives. */
  onState(nowMs, d) {
    if (!d?.pose) return;
    const sensorMs = Number.isFinite(d.sensorTimeMs) ? d.sensorTimeMs : null;
    if (sensorMs !== null && this._lastStateSensorMs !== null && this._lastStateSensorMs > sensorMs + 100) {
      this.capture.clear();
      this.reset(); // phone restarted: do not mix sensor clock epochs
      this._frameSeen.clear();
      this._lastPaintedExposureMs = -Infinity;
    }
    if (sensorMs !== null) this._lastStateSensorMs = sensorMs;
    if (typeof d.mapFrame === 'string' && d.mapFrame !== this._mapFrame) {
      const firstState = this._mapFrame === undefined && this.hist.length === 0;
      this._mapFrame = d.mapFrame;
      this.capture.clear();
      // A new connection can receive images before its first pose. Keep those queued
      // images; pose interpolation will still reject exposures before known history.
      if (!firstState) this.reset();
    }
    const hasRevision = Number.isFinite(d.mapRevision);
    const modeChanged = this._revisionKnown !== null && this._revisionKnown !== hasRevision;
    const revisionChanged = hasRevision && Number.isFinite(this._revision) && this._revision !== d.mapRevision;
    const loopChanged = Number.isFinite(d.loopClosureCount) && Number.isFinite(this._loops) && this._loops !== d.loopClosureCount;
    // A consistent loop adds a record without moving the map. Preserve paint only
    // when both states use the explicit revision; older senders retain count fallback.
    if (modeChanged || revisionChanged || (loopChanged && (!hasRevision || d.loopClosureCount < this._loops))) {
      this.capture.clear();
      this.reset();
    }
    if (Number.isFinite(d.loopClosureCount)) this._loops = d.loopClosureCount;
    this._revisionKnown = hasRevision;
    this._revision = hasRevision ? d.mapRevision : null;
    // Discard queued exposures/ranges when SLAM itself has stopped trusting insertion.
    // Existing trusted colours remain; resumption needs a fresh pose/image history.
    if (d.rollover || d.mapLost) {
      if (!this.paused) {
        this.paused = true;
        this.onRollover();
      }
      return;
    }
    if (this.paused) {
      this.paused = false;
      this.reset();
    } // Fresh history after recovery; the old poses may no longer align.
    const a = d.attitude || {};
    const prev = this.hist[this.hist.length - 1];
    let th = d.pose.theta;
    if (prev) th = prev.theta + Math.atan2(Math.sin(th - prev.theta), Math.cos(th - prev.theta));
    this.hist.push({
      t: nowMs,
      sensorMs,
      x: d.pose.x,
      y: d.pose.y,
      z: d.pose.z || 0,
      theta: th,
      pitch: a.pitch || 0,
      roll: a.roll || 0,
      tilt: Number.isFinite(d.tiltDeg) ? d.tiltDeg : 0,
    });
    if (this.hist.length > HIST_N) this.hist.shift();
    if (Array.isArray(d.paintScans)) {
      for (const batch of d.paintScans.slice(0, 12)) {
        if (
          !Number.isInteger(batch?.seq) ||
          this._paintSeen.has(batch.seq) ||
          !Array.isArray(batch.points) ||
          batch.points.length < 5 ||
          batch.points.length > 10240 ||
          batch.points.length % 5 ||
          !batch.points.every(Number.isFinite) ||
          !Number.isFinite(batch.ageMs) ||
          batch.ageMs < 0 ||
          batch.ageMs > 250
        )
          continue;
        this._paintSeen.add(batch.seq);
        while (this._paintSeen.size > 128) this._paintSeen.delete(this._paintSeen.values().next().value);
        this.scans.push({
          t: nowMs - batch.ageMs,
          sensorMs: Number.isFinite(batch.sensorTimeMs) ? batch.sensorTimeMs : null,
          points: batch.points,
          batch: true,
        });
        this.stats.scans++;
      }
      while (this.scans.length > 64) this.scans.shift();
      return; // An empty new-format batch must not replay the last range cloud.
    }
    // Legacy: the same scan repeats until the lidar delivers a new one.
    const s = d.lastScanWorld;
    if (Array.isArray(s) && s.length >= 5) {
      const key = `${s.length}:${s[0]}:${s[1]}:${s[s.length - 5]}`;
      if (key !== this._lastScanKey) {
        this._lastScanKey = key;
        this.scans.push({ t: nowMs, sensorMs, points: s });
        this.stats.scans++;
        if (this.scans.length > 24) this.scans.shift();
      }
    }
  }

  _takeScans(target, clock, nextTarget = null) {
    if (!this.scans.some((s) => s.batch)) {
      const nearest = this.scans.reduce(
        (best, s) =>
          Number.isFinite(s[clock]) && (!best || Math.abs(s[clock] - target) < Math.abs(best[clock] - target))
            ? s
            : best,
        null,
      );
      const scan = nearest && Math.abs(nearest[clock] - target) <= 150 ? nearest.points : null;
      this.scans = this.scans.filter((s) => Number.isFinite(s[clock]) && s[clock] > target + 150);
      return scan;
    }
    const points = [],
      keep = [];
    for (const scan of this.scans) {
      const time = scan[clock];
      if (!Number.isFinite(time) || time < target - 75) continue;
      const closerToNext = Number.isFinite(nextTarget) && Math.abs(time - nextTarget) < Math.abs(time - target);
      if (Math.abs(time - target) <= 75 && !closerToNext && points.length + scan.points.length <= 30000)
        points.push(...scan.points);
      else keep.push(scan);
    }
    this.scans = keep;
    return points.length ? points : null;
  }

  /** A decoded camera frame (ImageBitmap) as it arrives; copied, so the caller may close it. */
  onFrame(nowMs, bmp, stamp = null) {
    if (this.paused) return;
    const w = bmp.width,
      h = bmp.height;
    if (!w || !h) return;
    const id = stamp ? `${stamp.seq}:${stamp.sensorMs}` : ++this._frameId;
    if (stamp && this._frameSeen.has(id)) {
      this.stats.repeated++;
      return;
    }
    if (stamp?.exposure && stamp.sensorMs <= this._lastPaintedExposureMs) {
      this.stats.outOfOrder++;
      return;
    }
    if (stamp) {
      this._frameSeen.add(id);
      while (this._frameSeen.size > 128) this._frameSeen.delete(this._frameSeen.values().next().value);
    }
    let c = this._pool.pop();
    if (!c) c = document.createElement('canvas');
    if (c.width !== w || c.height !== h) {
      c.width = w;
      c.height = h;
    }
    c.getContext('2d').drawImage(bmp, 0, 0);
    this.frames.push({ t: nowMs, id, stamp, canvas: c });
    this.stats.frames++;
    while (this.frames.length > FRAMES_N) {
      this._pool.push(this.frames.shift().canvas);
      this.stats.dropped++;
    }
  }

  _poseAt(t, clock = 't') {
    const h = this.hist.filter((s) => Number.isFinite(s[clock]));
    if (h.length < 2 || t > h[h.length - 1][clock] || t < h[0][clock]) return null; // never extrapolate
    let i = h.length - 1;
    while (i > 0 && h[i - 1][clock] > t) i--;
    const a = h[i - 1],
      b = h[i],
      f = (t - a[clock]) / Math.max(1e-3, b[clock] - a[clock]);
    const L = (k) => a[k] + (b[k] - a[k]) * f;
    return { x: L('x'), y: L('y'), z: L('z'), theta: L('theta'), pitch: L('pitch'), roll: L('roll') };
  }

  /** Every cockpit frame: colours the frames whose pose is known by now. */
  tick(nowMs, vslam) {
    while (this.frames.length && nowMs - this.frames[0].t >= DELAY_MS) {
      const f = this.frames.shift();
      const clock = f.stamp?.exposure ? 'sensorMs' : 't';
      const target = clock === 'sensorMs' ? f.stamp.sensorMs : f.t + FRAME_POSE_LAG_MS;
      if (clock === 'sensorMs' && target <= this._lastPaintedExposureMs) {
        this.stats.outOfOrder++;
        this._pool.push(f.canvas);
        continue;
      }
      // Behind (a slow cockpit frame): only the newest due frame is worth colouring
      // An older/future unmatched exposure must not displace a usable newer image.
      const nextDue = this.frames[0];
      const newerUsable = clock !== 'sensorMs' || (nextDue?.stamp?.exposure
        && nextDue.stamp.sensorMs > target && this._poseAt(nextDue.stamp.sensorMs, clock));
      if (nextDue && nowMs - nextDue.t >= DELAY_MS && newerUsable) {
        this._pool.push(f.canvas);
        this.stats.skipped++;
        continue;
      }
      const p = this._poseAt(target, clock);
      // Leaning (tipping, two wheels up) around the frame's time: skip it
      const tipped = this.hist.some((h) => Math.abs(h[clock] - target) < 250 && h.tilt > MAX_TILT_DEG);
      if (tipped) this.stats.tipped++;
      if (p && !tipped && vslam.logOdds) {
        // The replica with this frame's pose, the queued scans and a fixed world anchor
        const v = Object.create(vslam);
        v.pose = { x: p.x, y: p.y, z: p.z, theta: p.theta, v: 0 };
        v.attitude = { pitch: p.pitch, roll: p.roll };
        v.keyframes = WORLD_ANCHOR;
        const next = this.frames[0];
        const nextTarget =
          clock === 'sensorMs'
            ? next?.stamp?.exposure
              ? next.stamp.sensorMs
              : null
            : next
              ? next.t + FRAME_POSE_LAG_MS
              : null;
        const scan = this._takeScans(target, clock, nextTarget);
        v.lastScanWorld = scan || [];
        try {
          this.capture.update(f.canvas, v, { t: f.t / 1000, scanFresh: Boolean(scan), frameId: f.id });
          if (clock === 'sensorMs') this._lastPaintedExposureMs = target;
          this.stats.coloured++;
          if (clock === 'sensorMs') this.stats.exposureMatched++;
        } catch (err) {
          this.capture.lastError = String(err?.message || err);
        }
      } else this.stats.unmatched++;
      this._pool.push(f.canvas);
    }
  }
}
