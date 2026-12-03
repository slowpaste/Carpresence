// Preserve measured range observations between lower-rate phone state publications.
// This transports geometry only; camera/depth visibility still decides which points get colour.
export class RangePaintStream {
  constructor({ maxAgeMs = 250, maxPoints = 2048, maxFrames = 12 } = {}) {
    this.maxAgeMs = maxAgeMs;
    this.maxPoints = maxPoints;
    this.maxFrames = maxFrames;
    this.sequence = 0;
    this.stats = { collected: 0, published: 0, points: 0, expired: 0, overflow: 0, invalidated: 0 };
    this.clear();
  }
  clear() {
    if (this.frames) this.stats.invalidated += this.frames.length;
    this.frames = [];
    this.keyframes = null;
    this.lastFrame = -1;
    this.loops = null;
    this.revision = null;
    this.epoch = null;
  }
  synchronize(slam, epoch) {
    const loops = slam.loopClosures?.length || 0;
    const revision = Number.isFinite(slam.mapRevision) ? slam.mapRevision : null;
    if (
      this.keyframes !== slam.keyframes ||
      (this.loops !== loops && (revision === null || loops < this.loops)) ||
      this.revision !== revision ||
      this.epoch !== epoch
    ) {
      const initialized = this.keyframes !== null;
      this.stats.invalidated += this.frames.length;
      this.frames = [];
      this.keyframes = slam.keyframes;
      this.loops = loops;
      this.revision = revision;
      this.epoch = epoch;
      // A correction may have occurred after this tick mapped its lastScanWorld.
      // Discard that pre-correction cloud; the next range generation is safe to collect.
      this.lastFrame = initialized ? slam.rangeFrameId : -1;
    }
    // LOOP_OK adds a constraint without moving coordinates. Revision-aware senders
    // retain their observations; older senders still invalidate on loop count.
    this.loops = loops;
  }
  trim(nowMs) {
    while (this.frames.length && nowMs - this.frames[0].at > this.maxAgeMs) {
      this.frames.shift();
      this.stats.expired++;
    }
    let count = this.frames.reduce((n, f) => n + f.points.length / 5, 0);
    while (this.frames.length > this.maxFrames || count > this.maxPoints) {
      count -= this.frames.shift().points.length / 5;
      this.stats.overflow++;
    }
  }
  quarantineLost(slam) {
    if (!slam.mapLost) return false;
    this.stats.invalidated += this.frames.length;
    this.frames = [];
    // Consume this generation too: recovery must wait for genuinely fresh ranges.
    this.lastFrame = slam.rangeFrameId;
    return true;
  }
  collect(slam, nowMs, sensorTimeMs, epoch) {
    this.synchronize(slam, epoch);
    if (this.quarantineLost(slam)) return;
    this.trim(nowMs);
    if (!(slam.rangeFrameId > 0) || slam.rangeFrameId === this.lastFrame) return;
    this.lastFrame = slam.rangeFrameId;
    const source = slam.lastScanWorld || [],
      points = [];
    for (let i = 0; i + 4 < source.length && points.length < this.maxPoints * 5; i += 5) {
      if (![0, 1, 2].includes(source[i + 4]) || !source.slice(i, i + 5).every(Number.isFinite)) continue;
      for (let k = 0; k < 5; k++) points.push(Math.round(source[i + k] * 1000) / 1000);
    }
    if (!points.length) return;
    this.frames.push({
      seq: ++this.sequence,
      at: nowMs,
      sensorTimeMs: Number.isFinite(sensorTimeMs) ? sensorTimeMs : null,
      points,
    });
    this.stats.collected++;
    this.trim(nowMs);
  }
  snapshot(slam, nowMs, epoch) {
    this.synchronize(slam, epoch);
    if (this.quarantineLost(slam)) return [];
    this.trim(nowMs);
    const frames = this.frames
      .splice(0)
      .map((f) => ({
        seq: f.seq,
        sensorTimeMs: f.sensorTimeMs,
        ageMs: Math.max(0, Math.round(nowMs - f.at)),
        points: f.points,
      }));
    this.stats.published += frames.length;
    this.stats.points += frames.reduce((n, f) => n + f.points.length / 5, 0);
    return frames;
  }
}
