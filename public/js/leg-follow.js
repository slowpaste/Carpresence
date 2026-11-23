/**
 * Follow mode: finds a person's legs in the D500's 2D scan and keeps the truck a little behind
 * them, by re-planning a path (vslam.planPathTo) to a spot FOLLOW_DIST_M short of the person, so
 * the planner and the driving aids still keep it off walls and obstacles.
 *
 *  - Legs: runs of scan points (sorted by angle) that are leg-sized (3–25 cm across) and stand in
 *    front of what is around them (a range jump on both sides), so wall corners and furniture
 *    edges aren't taken for legs.
 *  - People: two legs 8–60 cm apart (their midpoint); a lone leg also counts while tracking
 *    (the other one is often hidden behind it).
 *  - Tracking: started on the person nearest straight ahead; afterwards only what is near the
 *    predicted position (constant velocity) is accepted, so the truck stays with its person when
 *    others walk past. Lost after LOST_S without a match: the truck stops and follow mode ends.
 *
 * Shared by the cockpit simulator (app.js) and the brain (brain.js, cmd 'follow').
 */

export const FOLLOW_DIST_M = 0.7;     // how far behind the person the truck keeps
const START_RANGE_M = 2.5;            // a person to start on: this near ...
const START_BEARING = 1.3;            // ... and within ±75° of straight ahead
const LOOK_S = 4;                     // looking for someone to follow before giving up
const LOST_S = 2.5;                   // tracking: no match (and nothing where they were) this long → lost
const HOLD_MAX_S = 8;                 // ... but while something is still where they stood (legs that don't
                                      // stand out against a wall or furniture beside them) the track is
                                      // held, without moving, up to this long since their legs were seen
const NEAR_R_M = 0.25;                // "still there": scan points this near the predicted position
const FOLLOW_MAX_MPS = 0.6;           // fastest it follows (Full mode; crawl caps lower)
const GAP_GAIN = 0.9;                 // m/s of extra speed per metre the gap is longer than FOLLOW_DIST_M
const GATE_M = 0.45;                  // a match must be this near the predicted position (+ motion)
const REPLAN_M = 0.2;                 // re-plan when the follow spot moved this far ...
const REPLAN_S = 1.2;                 // ... or this long after the last plan
const LIDAR_X = -0.029;               // D500 centre ahead of the pose point (vehicle-spec.js d500Centre)

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

/** Leg-shaped clusters in one scan: [{x, y, r (range), b (bearing), w (width), n, rays (its scan points)}] in the lidar frame. */
export function findLegs(rays) {
  const pts = [];
  for (const r of rays || []) {
    if (!r.hit || !(r.distM > 0.12) || r.distM > 4.5) continue;
    pts.push({ a: r.relAngle, d: r.distM, ray: r });
  }
  if (pts.length < 6) return [];
  pts.sort((p, q) => p.a - q.a);
  for (const p of pts) { p.x = p.d * Math.cos(p.a); p.y = p.d * Math.sin(p.a); }
  // Typical angular step, for telling a gap (no return) from a neighbour
  const steps = [];
  for (let i = 1; i < pts.length; i++) steps.push(pts[i].a - pts[i - 1].a);
  steps.sort((p, q) => p - q);
  const step = Math.max(0.004, steps[Math.floor(steps.length / 2)] || 0.017);
  // Segments: break on a big jump between neighbours or a gap in angle
  const segs = [];
  let cur = [pts[0]];
  for (let i = 1; i < pts.length; i++) {
    const p = pts[i], q = pts[i - 1];
    if (Math.hypot(p.x - q.x, p.y - q.y) > Math.max(0.06, 0.035 * p.d) || p.a - q.a > step * 3.5) { segs.push(cur); cur = []; }
    cur.push(p);
  }
  segs.push(cur);
  // The first and last segments meet across ±π
  if (segs.length > 1) {
    const f = segs[0][0], l = segs[segs.length - 1][segs[segs.length - 1].length - 1];
    if (Math.hypot(f.x - l.x, f.y - l.y) < Math.max(0.06, 0.035 * f.d) && f.a + 2 * Math.PI - l.a < step * 3.5) segs[0] = segs.pop().concat(segs[0]);
  }
  const legs = [];
  for (let k = 0; k < segs.length; k++) {
    const s = segs[k];
    if (s.length < 2 || s.length > 40) continue;
    const a = s[0], b = s[s.length - 1];
    const w = Math.hypot(b.x - a.x, b.y - a.y);
    if (w < 0.03 || w > 0.25) continue;
    let mx = 0, my = 0, md = 0;
    for (const p of s) { mx += p.x; my += p.y; md += p.d; }
    mx /= s.length; my /= s.length; md /= s.length;
    // In front of its surroundings: the neighbours on both sides are farther away (or missing)
    const before = segs[(k - 1 + segs.length) % segs.length], after = segs[(k + 1) % segs.length];
    const nb = before && before !== s ? before[before.length - 1] : null;
    const na = after && after !== s ? after[0] : null;
    const clear = (n, edge) => !n || Math.abs(wrap(n.a - edge.a)) > step * 3.5 || n.d > edge.d + 0.12;
    if (!clear(nb, a) || !clear(na, b)) continue;
    // Centre: pushed back from the visible surface by about a leg's radius
    const rr = md + 0.045, bb = Math.atan2(my, mx);
    legs.push({ x: rr * Math.cos(bb), y: rr * Math.sin(bb), r: rr, b: bb, w, n: s.length, rays: s.map((p) => p.ray) });
  }
  return legs;
}

/** People from legs: pairs 8–60 cm apart (nearest partner first), then the leftover single legs. */
export function findPeople(legs) {
  const used = new Set(), people = [];
  const pairs = [];
  for (let i = 0; i < legs.length; i++) for (let j = i + 1; j < legs.length; j++) {
    const d = Math.hypot(legs[i].x - legs[j].x, legs[i].y - legs[j].y);
    if (d >= 0.08 && d <= 0.6) pairs.push([d, i, j]);
  }
  pairs.sort((p, q) => p[0] - q[0]);
  for (const [, i, j] of pairs) {
    if (used.has(i) || used.has(j)) continue;
    used.add(i); used.add(j);
    people.push({ x: (legs[i].x + legs[j].x) / 2, y: (legs[i].y + legs[j].y) / 2, legs: [legs[i], legs[j]], pair: true });
  }
  legs.forEach((l, i) => { if (!used.has(i)) people.push({ x: l.x, y: l.y, legs: [l], pair: false }); });
  return people;
}

export class LegFollower {
  constructor() {
    this.active = false;
    this.state = 'off'; // off | looking | following | holding | lost
    this.person = null; // world frame: {x, y, vx, vy}
    this.legs = [];     // world frame, last scan: [{x, y}]
    this.lastSeenS = 0;
    this.lastLegS = 0;
    this.startS = 0;
    this.lastPlan = null;
    this.message = '';
  }

  start(nowS) {
    this.active = true;
    this.state = 'looking';
    this.person = null;
    this.startS = nowS;
    this.lastSeenS = nowS;
    this.lastLegS = nowS;
    this.lastPlan = null;
    this.message = 'looking for legs ahead';
  }

  stop(vslam, why = 'off') {
    if (this.active && vslam) { vslam.clearGoal(); vslam.followSpeed = null; vslam.followPerson = null; }
    this.active = false;
    this.state = why === 'lost' ? 'lost' : 'off';
    this.stoppedAt = typeof performance !== 'undefined' ? performance.now() / 1000 : 0;
    this.message = why === 'lost' ? 'lost them: stopped' : '';
    this.lastPlan = null;
  }

  /** Lidar frame → world, from the truck pose. */
  _toWorld(p, pose) {
    const c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    const lx = p.x + LIDAR_X;
    return { x: pose.x + lx * c - p.y * s, y: pose.y + lx * s + p.y * c };
  }

  /**
   * One step with a fresh scan (rays null: no new scan, only the timers and the plan move on).
   * Drives `vslam` (planPathTo / clearGoal) while active. Returns a summary for the UI.
   */
  step(vslam, rays, nowS) {
    if (!this.active) return this.summary();
    const pose = vslam.pose;
    if (rays) {
      const legs = findLegs(rays);
      const people = findPeople(legs);
      this.legs = legs.map((l) => this._toWorld(l, pose));
      if (!this.person) {
        // Start on the person nearest straight ahead (pairs preferred)
        let best = null, bestScore = Infinity;
        for (const p of people) {
          const r = Math.hypot(p.x, p.y), b = Math.atan2(p.y, p.x);
          if (r > START_RANGE_M || Math.abs(b) > START_BEARING) continue;
          const score = r + Math.abs(b) * 0.6 + (p.pair ? 0 : 0.6);
          if (score < bestScore) { bestScore = score; best = p; }
        }
        if (best) {
          const w = this._toWorld(best, pose);
          this.person = { x: w.x, y: w.y, vx: 0, vy: 0, t: nowS };
          this.lastSeenS = nowS;
          this.lastLegS = nowS;
          this.state = 'following';
          this.message = 'following';
        } else if (nowS - this.startS > LOOK_S) {
          this.stop(vslam, 'lost');
          this.message = 'nobody to follow ahead';
          return this.summary();
        }
      } else {
        // Predict, then take the nearest candidate inside the gate (a pair beats a lone leg)
        const P = this.person, dt = Math.min(0.5, nowS - P.t);
        const px = P.x + P.vx * dt, py = P.y + P.vy * dt;
        const gate = GATE_M + Math.hypot(P.vx, P.vy) * dt;
        let best = null, bestD = Infinity;
        for (const p of people) {
          const w = this._toWorld(p, pose);
          const d = Math.hypot(w.x - px, w.y - py) + (p.pair ? 0 : 0.12);
          if (d < gate && d < bestD) { bestD = d; best = { ...w, pair: p.pair }; }
        }
        if (best) {
          const k = best.pair ? 0.6 : 0.35;
          const nx = px + (best.x - px) * k, ny = py + (best.y - py) * k;
          if (dt > 1e-3) {
            const kv = 0.3;
            P.vx += ((nx - P.x) / dt - P.vx) * kv;
            P.vy += ((ny - P.y) / dt - P.vy) * kv;
            const sp = Math.hypot(P.vx, P.vy);
            if (sp > 1.5) { P.vx *= 1.5 / sp; P.vy *= 1.5 / sp; }
          }
          P.x = nx; P.y = ny; P.t = nowS;
          this.lastSeenS = nowS;
          this.lastLegS = nowS;
          this.held = false;
        } else if (this._pointsNear(rays, pose, P.x, P.y) >= 3 && nowS - this.lastLegS < HOLD_MAX_S) {
          // Something is still where they stood: hold the track there (their legs don't stand out
          // against what's beside them), slow its predicted motion to a stop
          P.t = nowS;
          P.vx *= 0.5; P.vy *= 0.5;
          this.lastSeenS = nowS;
          this.held = true;
        } else {
          P.x = px; P.y = py; P.t = nowS;
          P.vx *= 0.8; P.vy *= 0.8; // coast a little, then slow down
          this.held = false;
        }
      }
    }
    if (this.person && nowS - this.lastSeenS > LOST_S) {
      this.stop(vslam, 'lost');
      return this.summary();
    }
    if (this.person) this._drive(vslam, nowS);
    return this.summary();
  }

  /** Scan points within NEAR_R_M of a world position. */
  _pointsNear(rays, pose, x, y) {
    if (!rays) return 0;
    const c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    let n = 0;
    for (const r of rays) {
      if (!r.hit) continue;
      const lx = r.distM * Math.cos(r.relAngle) + LIDAR_X, ly = r.distM * Math.sin(r.relAngle);
      if (Math.hypot(pose.x + lx * c - ly * s - x, pose.y + lx * s + ly * c - y) < NEAR_R_M) n++;
    }
    return n;
  }

  _drive(vslam, nowS) {
    const pose = vslam.pose, P = this.person;
    // The person followed isn't an obstacle for the planner (people.js): this keeps its own distance
    vslam.followPerson = { x: P.x, y: P.y };
    const dx = P.x - pose.x, dy = P.y - pose.y, dist = Math.hypot(dx, dy);
    // Speed: theirs (along the line to them) plus a pull on the gap; the planner's path and
    // clearance still steer and slow it, but it no longer brakes to a stop at each re-planned spot
    const along = dist > 1e-3 ? (P.vx * dx + P.vy * dy) / dist : 0;
    const vWant = Math.max(0, Math.min(FOLLOW_MAX_MPS, along + GAP_GAIN * (dist - FOLLOW_DIST_M)));
    vslam.followSpeed = { v: vWant, lead: Math.max(0, along) * 0.8, t: nowS };
    // (within 0.2 m of the spot: a move that small would only be shuffling back and forth)
    if (dist < FOLLOW_DIST_M + 0.2 && along < 0.15) {
      // Close enough and they're not walking off: hold here until they move
      vslam.followSpeed = null;
      if (vslam.goal) vslam.clearGoal();
      this.state = 'holding';
      this.message = `waiting (${dist.toFixed(1)} m away)`;
      this.lastPlan = null;
      return;
    }
    this.state = 'following';
    this.message = this.held ? `following (${dist.toFixed(1)} m ahead, beside something)` : `following (${dist.toFixed(1)} m ahead)`;
    const gx = P.x - (dx / dist) * FOLLOW_DIST_M, gy = P.y - (dy / dist) * FOLLOW_DIST_M;
    const L = this.lastPlan;
    if (!L || Math.hypot(gx - L.x, gy - L.y) > REPLAN_M || (nowS - L.t > REPLAN_S && !vslam.autonomyActive)) {
      vslam.autoExplore = false;
      vslam.planPathTo(gx, gy, { reason: 'follow', budgetMs: 40 });
      this.lastPlan = { x: gx, y: gy, t: nowS };
    }
  }

  /** Worth showing: active, or lost in the last few seconds. */
  get showing() { return this.active || (this.state === 'lost' && performance.now() / 1000 - (this.stoppedAt || 0) < 6); }

  summary() {
    return {
      active: this.active, state: this.state, message: this.message,
      person: this.person ? { x: +this.person.x.toFixed(3), y: +this.person.y.toFixed(3) } : null,
      legs: this.legs.slice(0, 12).map((l) => [+l.x.toFixed(3), +l.y.toFixed(3)]),
    };
  }
}
