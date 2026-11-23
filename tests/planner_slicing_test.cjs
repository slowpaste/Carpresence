const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
(async () => {
  const { ClearanceField, planHybridAStar, planHybridAStarSteps } = await import(
    pathToFileURL(path.resolve(__dirname, '../public/js/navigation.js'))
  );
  const field = new ClearanceField(100, 0.05).build(
    (i) => {
      const x = i % 100,
        y = Math.floor(i / 100);
      return (x - 50) ** 2 + (y - 50) ** 2 < 64;
    },
    -2.5,
    -2.5,
  );
  const start = { x: -1.7, y: 0, theta: 0 },
    goal = { x: 1.7, y: 0 };
  const expected = planHybridAStar(field, start, goal, { budgetMs: 2000 });
  assert(expected, 'positive control must find a footprint-checked route');
  let clock = 0,
    slices = 0;
  const out = {},
    search = planHybridAStarSteps(field, start, goal, {
      budgetMs: 2000,
      sliceMs: 0.01,
      now: () => (clock += 0.01),
      out,
    });
  let result;
  do {
    result = search.next();
    if (!result.done) {
      slices++;
      clock += 10000;
    } // suspended time must not consume CPU budget
  } while (!result.done && slices < 10000);
  assert.deepEqual(result.value, expected, 'slicing preserves the same search and steering arcs');
  assert(slices > 10 && !out.timedOut);
  const limitedOut = {},
    limited = planHybridAStarSteps(field, start, goal, {
      budgetMs: 1,
      sliceMs: 0.1,
      now: () => (clock += 0.2),
      out: limitedOut,
    });
  do {
    result = limited.next();
    clock += 10000;
  } while (!result.done);
  assert.equal(result.value, null);
  assert(limitedOut.timedOut);
  assert.equal(limitedOut.expansions, 0, 'heuristic construction also respects the compute budget');
  const cancelled = planHybridAStarSteps(field, start, goal, { sliceMs: 0.00001 });
  assert.equal(cancelled.next().done, false);
  cancelled.return();
  assert.equal(cancelled.next().done, true);
  console.log(
    'PASS resumable planner: identical route, suspended-time exclusion, heuristic budget and cancellation',
    JSON.stringify({ slices, computeMs: out.computeMs }),
  );
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
