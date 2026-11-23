const { chromium } = require('playwright');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
(async () => {
  const browser = await chromium.launch({ channel: 'chrome', headless: true });
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const result = await page.evaluate(
      async (m) => {
        const { MonocularIMUVSLAM } = await import('/js/vslam.js');
        const { ClearanceField } = await import('/js/navigation.js');
        const occ = new Set(m.occupied),
          field = new ClearanceField(m.dim, m.res).build((i) => occ.has(i), ...m.origin);
        const make = () => {
          const s = new MonocularIMUVSLAM();
          Object.assign(s.pose, m.pose);
          Object.assign(s.vehicle, m.vehicle);
          s.pose.v = 0;
          s._refreshNavField = () => field;
          return s;
        };
        const s = make();
        s.planPathTo(m.target.x, m.target.y);
        let ticks = 0,
          nonzero = 0,
          maxMs = 0;
        while (s.autonomyActive && ticks < 1000) {
          const t = performance.now(),
            cmd = s.computeAutonomyCommand(0.033);
          maxMs = Math.max(maxMs, performance.now() - t);
          nonzero += Number(cmd.throttle !== 0);
          ticks++;
        }
        const cancel = make();
        cancel.planPathTo(m.target.x, m.target.y);
        cancel.computeAutonomyCommand(0.033);
        const wasPending = Boolean(cancel._navSearch?.iterator);
        cancel.clearGoal();
        for (let i = 0; i < 30; i++) cancel.computeAutonomyCommand(0.033);
        const moving = make();
        moving.pose.v = 0.1;
        moving.planPathTo(m.target.x, m.target.y);
        const brake = moving.computeAutonomyCommand(0.033);
        const recovery = make();
        recovery.goal = { ...m.target };
        recovery.autonomyActive = true;
        recovery.maneuverState = 'COLLISION_REVERSE';
        recovery.maneuverTimer = 0;
        for (let i = 0; i < 5; i++) recovery.computeAutonomyCommand(0.033);
        const changed = new MonocularIMUVSLAM(),
          free = new ClearanceField(320, 0.05).build(() => false, -8, -8);
        Object.assign(changed.pose, { x: -5, y: -5, theta: 0, v: 0 });
        changed._refreshNavField = () => free;
        changed.planPathTo(5, 5);
        changed.computeAutonomyCommand(0.033);
        const mapChangePending = Boolean(changed._navSearch?.iterator);
        free.dist.fill(0);
        let staleThrottle = 0;
        for (let i = 0; i < 300 && changed.autonomyActive; i++)
          staleThrottle += Math.abs(changed.computeAutonomyCommand(0.033).throttle);
        const revised = new MonocularIMUVSLAM();
        free.dist.fill(99);
        Object.assign(revised.pose, { x: -5, y: -5, theta: 0, v: 0 });
        revised._refreshNavField = () => free;
        revised.planPathTo(5, 5);
        revised.computeAutonomyCommand(0.033);
        const revisionPending = Boolean(revised._navSearch?.iterator);
        revised.mapRevision++;
        let revisionThrottle = 0;
        for (let i = 0; i < 300 && !revised.navPlan && revised.autonomyActive; i++)
          revisionThrottle += Math.abs(revised.computeAutonomyCommand(0.033).throttle);
        return {
          ticks,
          nonzero,
          maxMs,
          outcome: s.navigationResult,
          pendingAfterStop: !!s._navSearch,
          cancelled: wasPending && !cancel._navSearch && !cancel.navPlan && !cancel.autonomyActive,
          brakeFirst: brake.throttle === 0 && moving._navSearch?.iterator === null,
          recoveryRequests: recovery.navStats.replanReasons.collision,
          revisionSafe:
            revisionPending &&
            revised.navStats.replanReasons['search map changed'] === 1 &&
            Boolean(revised.navPlan) &&
            revisionThrottle === 0,
          mapChangeSafe:
            mapChangePending &&
            !changed.navPlan &&
            !changed._navSearch &&
            changed.navigationResult === 'rejected' &&
            staleThrottle === 0,
        };
      },
      JSON.parse(fs.readFileSync(path.join(__dirname, 'fixtures/navigation-clearance-pocket.json'), 'utf8')),
    );
    assert.equal(result.outcome, 'unreachable');
    assert.equal(result.nonzero, 0);
    assert(result.ticks > 10 && result.ticks < 1000);
    assert(result.cancelled && result.brakeFirst && !result.pendingAfterStop);
    assert.equal(result.recoveryRequests, 1, 'recovery must not replace its pending search every tick');
    assert(result.mapChangeSafe, 'new obstacles must invalidate a plan before motion');
    assert(result.revisionSafe, 'a corrected map must restart from the current pose before motion');
    console.log(
      'PASS real blocked-map search: multi-tick hold, bounded failure, cancellation and braking',
      JSON.stringify(result),
    );
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
