// Hybrid A* with a trailer hitched (navigation.js opts.trailer): reverse turns stay within what the
// trailer controller can hold, the trailer's angle stays clear of a jackknife and its footprint
// clear of obstacles along the whole path, and no reversing when told not to.
const assert = require('node:assert/strict');
(async () => {
  const { ClearanceField, planHybridAStar } = await import('../public/js/navigation.js');
  const T = await import('../public/js/trailer.js');
  const { advanceMidpoint } = await import('../public/js/vehicle-kinematics.js');
  const DEG = Math.PI / 180, kRev = T.maxReverseCurvature();
  const dim = 128, res = 0.025, x0 = -1.6, y0 = -1.6;
  const cell = (x, y) => Math.floor((y - y0) / res) * dim + Math.floor((x - x0) / res);
  const fieldWith = (posts) => new ClearanceField(dim, res).build((i) => {
    const cx = x0 + ((i % dim) + 0.5) * res, cy = y0 + (Math.floor(i / dim) + 0.5) * res;
    if (i % dim === 0 || i % dim === dim - 1 || i < dim || i >= dim * (dim - 1)) return true;
    return posts.some(([px, py, r]) => Math.hypot(cx - px, cy - py) <= r);
  }, x0, y0);

  // Re-integrate a plan's arcs, carrying φ the way the planner models it, and check it
  const check = (field, plan, phi0) => {
    let phi = phi0, worstPhi = Math.abs(phi0), worstRoom = Infinity, reverse = 0;
    for (const seg of plan.segments) {
      for (let i = 1; i < seg.pts.length; i++) {
        const a = seg.pts[i - 1], b = seg.pts[i];
        const travel = seg.dir * Math.hypot(b.x - a.x, b.y - a.y);
        if (seg.dir < 0) { reverse += Math.abs(travel); assert(Math.abs(b.k) <= kRev + 1e-6, `reverse curvature ${b.k} > ${kRev}`); }
        phi = T.propagatePhi(phi, b.k, travel);
        worstPhi = Math.max(worstPhi, Math.abs(phi));
        for (const c of T.trailerCircles(b.x, b.y, b.th, phi)) worstRoom = Math.min(worstRoom, field.at(c.x, c.y) - c.r);
      }
    }
    return { worstPhi, worstRoom, reverse };
  };

  // 1. Goal straight behind in open space: reverses, gently enough for the trailer
  let field = fieldWith([]);
  let plan = planHybridAStar(field, { x: 0, y: 0, theta: 0 }, { x: -0.7, y: 0.25 }, { trailer: { phi: 0 }, budgetMs: 2000, maxExpansions: 200000 });
  assert(plan, 'plans with a trailer');
  let c = check(field, plan, 0);
  assert(c.reverse > 0.3, 'reverses toward a goal behind');
  assert(c.worstPhi < T.TRAILER.maxRefRad + 6 * DEG, `trailer angle stays sane: ${c.worstPhi / DEG}`);
  assert(c.worstRoom >= 0.019, `trailer clear of walls: ${c.worstRoom}`);

  // 2. Told not to reverse (no angle, or jackknifed): only forward segments
  plan = planHybridAStar(field, { x: 0, y: 0, theta: 0 }, { x: -0.7, y: 0.25 }, { trailer: { phi: 0, noReverse: true }, budgetMs: 3000, maxExpansions: 200000 });
  assert(!plan || plan.segments.every((s) => s.dir > 0), 'no reverse segments with noReverse');

  // 3. Posts behind and beside: whatever path it finds keeps the trailer's sweep clear
  field = fieldWith([[-0.45, -0.18, 0.06], [-0.55, 0.32, 0.06], [-0.2, 0.3, 0.05], [0.3, -0.25, 0.05]]);
  plan = planHybridAStar(field, { x: 0, y: 0, theta: 0 }, { x: -0.8, y: 0.05 }, { trailer: { phi: 10 * DEG }, budgetMs: 3000, maxExpansions: 300000 });
  assert(plan, 'finds a way between the posts');
  c = check(field, plan, 10 * DEG);
  assert(c.worstRoom >= 0.019, `trailer clear of the posts: ${c.worstRoom}`);

  // 5. Already angled past the reversing limit (after a tight turn) and no reversing allowed: a
  // sharp turn forward is still planned. Forward, the trailer settles at its steady angle (~24° at
  // full lock on this short trailer); only reversing can fold it, so the limit is for reversing.
  // A wall 0.42 m ahead and the goal to the left: only a full-lock forward turn gets there, which
  // swings the trailer well past the reversing limit (the planner refused it before)
  const walled = new ClearanceField(dim, res).build((i) => {
    const cx = x0 + ((i % dim) + 0.5) * res;
    if (i % dim === 0 || i % dim === dim - 1 || i < dim || i >= dim * (dim - 1)) return true;
    return cx >= 0.42 && cx <= 0.5;
  }, x0, y0);
  plan = planHybridAStar(walled, { x: 0, y: 0, theta: 0 }, { x: 0.05, y: 0.45 }, { trailer: { phi: 0, noReverse: true }, budgetMs: 4000, maxExpansions: 400000 });
  assert(plan && plan.segments.every((s) => s.dir > 0), 'a sharp forward turn with the trailer, no reversing');
  c = check(walled, plan, 0);
  assert(c.worstPhi > T.TRAILER.maxRefRad + 5 * DEG, `the turn takes the trailer past the reversing limit: ${c.worstPhi / DEG}`);
  assert(c.worstRoom >= 0.019, `trailer clear of the wall: ${c.worstRoom}`);

  // 4. Without a trailer the planner is unchanged (same answer with opts.trailer absent / null)
  const a = planHybridAStar(fieldWith([]), { x: 0, y: 0, theta: 0 }, { x: 0.6, y: 0.3 }, {});
  const b = planHybridAStar(fieldWith([]), { x: 0, y: 0, theta: 0 }, { x: 0.6, y: 0.3 }, { trailer: null });
  assert(a && b && Math.abs(a.cost - b.cost) < 1e-9);

  console.log('PASS trailer planning: reverse curvature limit, trailer angle, footprint clearance, noReverse, sharp forward turns while angled', { reverse: +c.reverse.toFixed(2) });
})().catch((e) => { console.error(e); process.exitCode = 1; });
