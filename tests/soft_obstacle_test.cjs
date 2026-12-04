// Confidence-weighted obstacles (navigation.js opts.softGrid): a faintly-seen cell barely bends the
// path, a well-seen patch is driven around when there's room, and crossed when nothing else gets
// there. Walls (the clearance field) stay walls.
const assert = require('node:assert/strict');
(async () => {
  const { ClearanceField, planHybridAStar } = await import('../public/js/navigation.js');
  const dim = 128, res = 0.025, x0 = -1.6, y0 = -1.6;
  const border = (i) => i % dim === 0 || i % dim === dim - 1 || i < dim || i >= dim * (dim - 1);
  const fieldOf = (wall) => new ClearanceField(dim, res).build((i) => border(i) || wall(x0 + ((i % dim) + 0.5) * res, y0 + (Math.floor(i / dim) + 0.5) * res), x0, y0);
  // A soft patch: weight w within r of (px, py), already spread as the map does it
  const softOf = (px, py, r, w) => { const g = new Float32Array(dim * dim); for (let i = 0; i < g.length; i++) { const x = x0 + ((i % dim) + 0.5) * res, y = y0 + (Math.floor(i / dim) + 0.5) * res; if (Math.hypot(x - px, y - py) <= r) g[i] = w; } return g; };
  const offLine = (plan) => Math.max(...plan.segments.flatMap((s) => s.pts.map((p) => Math.abs(p.y))));
  const opts = { budgetMs: 3000, maxExpansions: 300000 };
  const open = fieldOf(() => false);
  const start = { x: -0.8, y: 0, theta: 0 }, goal = { x: 0.8, y: 0 };

  const straight = planHybridAStar(open, start, goal, opts);
  assert(straight && offLine(straight) < 0.03, 'open floor: straight');
  const faint = planHybridAStar(open, start, goal, { ...opts, softGrid: softOf(0, 0, 0.2, 0.08) });
  assert(faint && offLine(faint) < 0.06, `a faint dot in the way: still about straight (${offLine(faint).toFixed(3)} m off)`);
  const sure = planHybridAStar(open, start, goal, { ...opts, softGrid: softOf(0, 0, 0.3, 0.95) });
  assert(sure && offLine(sure) > 0.2, `a well-seen patch in the way: driven around (${offLine(sure).toFixed(3)} m off)`);
  // Corridor walls leave no way round the patch: it's crossed rather than giving up
  const corridor = fieldOf((x, y) => Math.abs(y) > 0.28 && Math.abs(x) < 0.5);
  const forced = planHybridAStar(corridor, start, goal, { ...opts, softGrid: softOf(0, 0, 0.3, 0.95) });
  assert(forced, 'only way through a soft patch: still a plan');
  // A real wall across the corridor: no plan, whatever the soft grid says
  const blocked = fieldOf((x, y) => (Math.abs(y) > 0.28 && Math.abs(x) < 0.5) || Math.abs(x) < 0.04);
  assert(!planHybridAStar(blocked, start, goal, { ...opts, softGrid: new Float32Array(dim * dim) }), 'walls stay walls');
  console.log('PASS soft obstacles', { faintOff: +offLine(faint).toFixed(3), sureOff: +offLine(sure).toFixed(3) });
})().catch((e) => { console.error(e); process.exitCode = 1; });
