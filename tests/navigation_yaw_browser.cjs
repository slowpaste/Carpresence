const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({channel: 'chrome', headless: true});
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const r = await page.evaluate(async () => {
      const {MonocularIMUVSLAM} = await import('/js/vslam.js');
      const {advanceMidpoint} = await import('/js/vehicle-kinematics.js');
      const {steeringForCurvature} = await import('/js/navigation.js');
      const run = (k, dir, maxYaw) => {
        const s = new MonocularIMUVSLAM();
        s.reset({x: 0, y: 0, theta: 0});
        s._navField = {at: () => 2};
        if (maxYaw !== undefined) s.driveConfig.maxAutoYawRate = maxYaw;
        const pts = Array.from({length: 81}, (_, i) => {
          const [x, y, th] = advanceMidpoint(0, 0, 0, dir*i*.01, dir*i*.01*k);
          return {x, y, th, k};
        });
        s.goal = {...pts.at(-1)}; s.autonomyActive = true;
        s._setNavPlan({segments: [{dir, pts}]});
        s.maneuverState = dir > 0 ? 'FORWARD' : 'REVERSE';
        s._steerEst = s.lastCmdSteering = steeringForCurvature(k, s.vehicle);
        let speed = null;
        const cmd = s._navCmd.bind(s);
        s._navCmd = (steering, throttle, state, details) => {
          speed = details?.vRef; return cmd(steering, throttle, state, details);
        };
        const output = s.computeAutonomyCommand(.01);
        return {speed, throttle: output.throttle, state: output.maneuverState};
      };
      return {straight: run(0, 1), straightControl: run(0, 1, 100),
        left: run(5, 1), right: run(-5, 1), reverse: run(5, -1),
        control: run(5, 1, 100), configured: run(5, 1, .4), slowTurn: run(5, 1, .1)};
    });
    assert.equal(r.straight.speed, r.straightControl.speed, 'straight cruise unchanged');
    assert(r.straight.speed > .2);
    for (const key of ['left', 'right', 'reverse']) {
      assert(r[key].speed > .08 && r[key].speed <= .65/5 + 1e-6, key);
    }
    assert(r.control.speed > r.left.speed*1.4);
    assert(r.configured.speed <= .4/5 + 1e-6);
    assert(r.slowTurn.speed <= .1/5 + 1e-6, 'minimum crawl must not override yaw limit');
    assert(r.reverse.throttle < 0);
    console.log('PASS turn yaw speed cap, both gears, straight cruise and configured limit', r);
  } finally { await browser.close(); }
})().catch(e => {console.error(e); process.exitCode = 1;});
