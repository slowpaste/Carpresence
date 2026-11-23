/**
 * People in the D500 scan, for mapping and navigation (any time, not only in follow mode).
 *
 * Every leg-shaped cluster (leg-follow.js findLegs) is tracked from turn to turn in world
 * coordinates. A track that has moved more than MOVE_M from where it settled, and stood (FREE_N
 * times) where the map had already seen open floor, is a person's leg. (Wall ends and furniture
 * edges also seem to shift as the truck sees them from new angles, but they stay on mapped walls.)
 * It stays one while it is seen: table and chair legs never move, so they stay in the map. A new
 * track that appears beside a moving one (the other leg, one coming out from behind) is a person
 * at once.
 *
 * The points of people's legs are flagged on their rays (`ray.dynamic`): SLAM then doesn't write
 * them into the map as walls or match against them, but still clears the floor up to them. Where a
 * leg was mapped before it turned out to be a person's (`forget`) is erased (vslam.setPeople). People
 * become temporary obstacles for the planner (vslam.setPeople) for KEEP_S after they were seen.
 * The driving aids (proximity.js) see every return anyway.
 *
 * Limit: someone who stands still from the moment they come into view looks like furniture and is
 * mapped; once they walk off, later scans clear that spot as usual.
 */

import { findLegs } from './leg-follow.js';

const LIDAR_X = -0.029;       // D500 centre ahead of the pose point (vehicle-spec.js d500Centre)
const GATE_M = 0.35;          // a leg this near a track's prediction is the same leg
const MOVE_M = 0.22;          // moved this far from where it settled: a person
const SETTLE_N = 4;           // where it settled: the mean of its first observations
const BESIDE_M = 0.6;         // a new leg this near a person's leg is that person's
const DROP_S = 1.0;           // a track unseen this long is dropped
const MARK_R_M = 0.10;        // scan points this near a person's leg are theirs too (edges)
const FREE_N = 2;             // times seen on floor the map knew was open, to count as a person

export class PeopleTracker {
  constructor() {
    this.tracks = [];
    this.nextId = 1;
    this.people = [];   // world: [{x, y, id}] of moving legs seen in the last turn or so
    this.log = [];      // tracks that turned out to be people (for replays): {t, x, y, n, d, beside}
  }

  reset() { this.tracks = []; this.people = []; }

  /**
   * One lidar turn (rays in the lidar frame, as vslam takes them) at the truck's pose.
   * Flags people's points (`ray.dynamic = true`) and returns {people, marked, forget}.
   * seenFree(x, y): true if the map had seen open floor there (vslam.isSeenFree), before this turn.
   */
  update(rays, pose, nowS, seenFree = null) {
    const free = seenFree || (() => true);
    if (!rays?.length) return { people: this.people, marked: 0, forget: [] };
    const c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    const toWorld = (lx, ly) => [pose.x + (lx + LIDAR_X) * c - ly * s, pose.y + (lx + LIDAR_X) * s + ly * c];
    const legs = findLegs(rays).map((l) => { const [x, y] = toWorld(l.x, l.y); return { x, y, rays: l.rays, track: null }; });

    // Associate: nearest prediction first
    const pairs = [];
    for (const t of this.tracks) {
      const dt = Math.min(0.5, nowS - t.lastS);
      const px = t.x + t.vx * dt, py = t.y + t.vy * dt;
      const gate = GATE_M + Math.hypot(t.vx, t.vy) * dt;
      legs.forEach((l, k) => { const d = Math.hypot(l.x - px, l.y - py); if (d < gate) pairs.push([d, t, k]); });
    }
    pairs.sort((a, b) => a[0] - b[0]);
    const usedT = new Set(), usedL = new Set();
    const forget = []; // where legs that just turned out to be a person's were mapped before
    for (const [, t, k] of pairs) {
      if (usedT.has(t) || usedL.has(k)) continue;
      usedT.add(t); usedL.add(k);
      const l = legs[k], dt = Math.max(1e-3, nowS - t.lastS);
      if (dt < 0.6) { t.vx += ((l.x - t.x) / dt - t.vx) * 0.4; t.vy += ((l.y - t.y) / dt - t.vy) * 0.4; }
      t.x = l.x; t.y = l.y; t.lastS = nowS; t.n++;
      if (!t.moved && free(l.x, l.y)) t.free++;
      if (!t.moved && t.seen.length < 40) t.seen.push([l.x, l.y]);
      if (t.n <= SETTLE_N) { t.sx += l.x; t.sy += l.y; }
      else if (!t.moved) {
        const ax = t.sx / SETTLE_N, ay = t.sy / SETTLE_N;
        const d = Math.hypot(l.x - ax, l.y - ay);
        if (d > MOVE_M && t.free >= FREE_N) { t.moved = true; forget.push(...t.seen); t.seen = []; if (this.log.length < 400) this.log.push({ t: +nowS.toFixed(2), x: +l.x.toFixed(2), y: +l.y.toFixed(2), n: t.n, d: +d.toFixed(2) }); }
      }
      l.track = t;
    }
    // New tracks; beside a person's leg: a person at once
    const movers = this.tracks.filter((t) => t.moved && nowS - t.lastS < DROP_S);
    legs.forEach((l, k) => {
      if (usedL.has(k)) return;
      const beside = movers.some((t) => Math.hypot(t.x - l.x, t.y - l.y) < BESIDE_M) && free(l.x, l.y);
      const t = { id: this.nextId++, x: l.x, y: l.y, vx: 0, vy: 0, sx: l.x, sy: l.y, n: 1, free: 0, firstS: nowS, lastS: nowS, moved: beside, seen: beside ? [] : [[l.x, l.y]] };
      this.tracks.push(t);
      l.track = t;
    });
    this.tracks = this.tracks.filter((t) => nowS - t.lastS < DROP_S);

    // Flag people's points: their clusters, plus any hit right beside them
    let marked = 0;
    const centres = [];
    for (const l of legs) {
      if (!l.track?.moved) continue;
      for (const r of l.rays) { if (!r.dynamic) { r.dynamic = true; marked++; } }
      centres.push(l);
    }
    if (centres.length) {
      for (const r of rays) {
        if (!r.hit || r.dynamic) continue;
        const [x, y] = toWorld(r.distM * Math.cos(r.relAngle), r.distM * Math.sin(r.relAngle));
        if (centres.some((l) => Math.hypot(l.x - x, l.y - y) < MARK_R_M)) { r.dynamic = true; marked++; }
      }
    }
    this.people = this.tracks.filter((t) => t.moved && nowS - t.lastS < 0.3).map((t) => ({ x: t.x, y: t.y, id: t.id }));
    return { people: this.people, marked, forget };
  }
}
