const {chromium} = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({channel: 'chrome', headless: true});
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const r = await page.evaluate(async () => {
      const {MonocularIMUVSLAM} = await import('/js/vslam.js');
      const {brainStateSnapshot, applyBrainState} = await import('/js/brain-link.js');
      return ['FORWARD', 'REVERSE', 'COLLISION_REVERSE', 'BLOCKED', 'EXPLORE_RETRY'].map(state => {
        const s = new MonocularIMUVSLAM();
        s.autonomyActive = true; s.goal = {x: 1, y: 0}; s.autoExplore = true;
        s.mapLost = true; s.maneuverState = state; s.lastCmdThrottle = .5;
        s._navSearch = {next() {throw Error('search must be cancelled before running');}};
        s._explorePending = true; s.navPlan = {invalid: true};
        const cmd = s.computeAutonomyCommand(.033);
        const replica = new MonocularIMUVSLAM(); applyBrainState(replica, brainStateSnapshot(s));
        s.mapLost = false;
        const after = s.computeAutonomyCommand(.033);
        return {state, cmd, after, throttle: s.lastCmdThrottle, result: s.navigationResult,
          active: s.autonomyActive, explore: s.autoExplore, search: s._navSearch,
          plan: s.navPlan, pending: s._explorePending, remote: replica.navigationResult};
      });
    });
    for (const s of r) {
      assert.equal(s.cmd.active, false); assert.equal(s.cmd.throttle, 0);
      assert.equal(s.cmd.goalReached, false); assert.equal(s.cmd.maneuverState, 'LOCALIZATION_LOST');
      assert.equal(s.active, false); assert.equal(s.explore, false); assert.equal(s.throttle, 0);
      assert.equal(s.search, null); assert.equal(s.plan, null); assert.equal(s.pending, false);
      assert.equal(s.after.active, false); assert.equal(s.after.throttle, 0);
      assert.equal(s.result, 'localization-lost'); assert.equal(s.remote, 'localization-lost');
    }
    console.log('PASS tracking loss brakes goals, recovery, searches and exploration; no automatic restart');
  } finally { await browser.close(); }
})().catch(e => {console.error(e); process.exitCode = 1;});
