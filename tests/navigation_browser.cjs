const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage({ viewport: { width: 1400, height: 1000 } });
    const errors = [];
    page.on('pageerror', (e) => errors.push(e.message));
    await page.goto(process.argv[2] || 'http://127.0.0.1:18081/');
    await page.waitForFunction(() => window.__SCX30_APP__?.capture);
    const fixture = await page.evaluate(async () => {
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { ClearanceField, steeringForCurvature } = await import('/js/navigation.js');
      const { brainStateSnapshot, applyBrainState } = await import('/js/brain-link.js');
      const finish = (poseX, targetX, field = null, tries = 4) => {
        const s = new MonocularIMUVSLAM();
        s.goal = { x: 0.6, y: 0 };
        s.navTarget = { x: targetX, y: 0 };
        s.pose.x = poseX;
        s.pose.y = 0;
        s.pose.theta = 0;
        s.pose.v = 0;
        s.autonomyActive = true;
        s._navArriveTries = tries;
        if (field) s._refreshNavField = () => field;
        s._setNavPlan({ segments: [{ dir: 1, pts: [{ x: poseX, y: 0, th: 0, k: 0 }], length: 0 }] });
        s.maneuverState = 'SETTLE';
        s._navTimer = 0.3;
        const cmd = s.computeAutonomyCommand(0.01);
        const replica = new MonocularIMUVSLAM();
        applyBrainState(replica, brainStateSnapshot(s));
        return {
          cmd,
          reached: s.goalReached,
          outcome: s.navigationResult,
          replica: replica.navigationResult,
          target: replica.navTarget,
          active: s.autonomyActive,
          reconsidered: s.navStats.replanReasons['goal clearance improved'] || 0,
        };
      };
      const s = new MonocularIMUVSLAM();
      s.setMap3DMode(true);
      Object.assign(s.mapView, { cx: 0, cy: 0, orbitYaw: 0, orbitPitch: 0.6, spanM: 3 });
      const cam = s._get3DCameraParams(800, 600),
        p = s._project3D(0, 0, 0.5, cam);
      s.voxelMap.forEachOccupied = (a, b, c, d, cb) => cb(0, 0, 0.5, 4, false);
      const wall = s.pickNavigationGoal(p.px, p.py, 800, 600);
      s.colorCloud = { forEachColoured() {} };
      const wallPainted = s.pickNavigationGoal(p.px, p.py, 800, 600);
      s.voxelMap.forEachOccupied = () => {};
      const floorPx = s.worldToCanvas(0.6, 0.4, 800, 600),
        floor = s.pickNavigationGoal(floorPx.px, floorPx.py, 800, 600);
      s.mapView.orbitPitch = 0.15;
      const sky = s.pickNavigationGoal(400, 0, 800, 600);
      s.planPathTo(NaN, 0);
      const blocked = new MonocularIMUVSLAM();
      blocked._refreshNavField = () => ({ at: () => 0, res: 0.05 });
      blocked.planPathTo(0.5, 0);
      const rays = new MonocularIMUVSLAM(),
        kf = rays.keyframes[0],
        output = new Float32Array(8);
      rays._kfRecordRay(kf, 0, 0, 0.1, 0.5, 0, 0.1, 5);
      rays._kfRecordRay(kf, 0, 0, 0.1, 0.6, 0, 0.1, 37);
      const scanPlaneOnly = kf.rayCount === 2 && rays._kfPointsWorld(kf, output, 0) === 1;
      const reset = new MonocularIMUVSLAM();
      reset.navTarget = { x: 1, y: 1 };
      reset.navigationResult = 'stopped-short';
      reset.reset();
      const steering = new MonocularIMUVSLAM();
      steering.autonomyActive = true;
      steering.goal = { x: 0.5, y: 0 };
      steering.pose.v = 0;
      steering._setNavPlan({
        segments: [
          { dir: 1, pts: [{ x: steering.pose.x, y: steering.pose.y, th: steering.pose.theta, k: 2.5 }], length: 0 },
        ],
      });
      const firstCmd = steering.computeAutonomyCommand(0.01);
      const overlay = new MonocularIMUVSLAM();
      overlay._clockS = 0;
      overlay.projectToFZones([{ row: 3, col: 3, distM: 0.5 }], 0, 0);
      overlay._clockS = 0.1;
      const overlayMapping = overlay.projectToFZones(null, 0, 0);
      const overlayHeld = overlay.projectedTofZones.length === 1 && overlayMapping.length === 0;
      overlay._clockS = 0.4;
      overlay.projectToFZones(null, 0, 0);
      const overlayExpires = overlayHeld && overlay.projectedTofZones.length === 0;
      const parking = new MonocularIMUVSLAM(),
        k = -5.0;
      parking.reset({ x: 0, y: 0, theta: 0 });
      parking.autonomyActive = true;
      const arcPoint = (distance) => ({
        x: Math.sin(k * distance) / k + parking.vehicle.referenceOffsetM * (Math.cos(k * distance) - 1),
        y: (1 - Math.cos(k * distance)) / k + parking.vehicle.referenceOffsetM * Math.sin(k * distance),
        th: k * distance,
        k,
      });
      const end = arcPoint(0.04);
      parking.goal = { x: end.x, y: end.y };
      parking._setNavPlan({ segments: [{ dir: 1, pts: [arcPoint(0), arcPoint(0.02), end], length: 0.04 }] });
      parking.maneuverState = 'FORWARD';
      parking._steerEst = parking.lastCmdSteering = steeringForCurvature(k, parking.vehicle);
      const parkingCmd = parking.computeAutonomyCommand(0.01);
      const failed = new MonocularIMUVSLAM();
      failed.reset({ x: 0, y: 0, theta: 0 });
      const farField = new ClearanceField(40, 0.05).build(() => false, 5, 5);
      failed._refreshNavField = () => farField;
      failed.navPlan = { stale: true };
      failed.plannedPath = [
        { x: 0, y: 0 },
        { x: 1, y: 0 },
      ];
      failed.planPathTo(5.5, 5.5);
      let droveWithoutPath = false;
      for (let i = 0; i < 20; i++) droveWithoutPath ||= failed.computeAutonomyCommand(0.1).throttle !== 0;
      return {
        short: finish(0.4, 0.6),
        arrived: finish(0.58, 0.6),
        adjusted: finish(0.28, 0.3),
        clearedClick: finish(
          0.28,
          0.3,
          new ClearanceField(60, 0.05).build(() => false, -1, -1),
          0,
        ),
        blockedClick: finish(0.28, 0.3, { at: (x) => (x <= 0.300001 ? 1 : 0), res: 0.05 }, 0),
        wall,
        wallPainted,
        floor,
        sky,
        presteer: firstCmd.maneuverState === 'PRESTEER' && firstCmd.throttle === 0 && Math.abs(firstCmd.steering) > 0.1,
        blocked: !blocked.autonomyActive && blocked.navigationResult === 'rejected',
        scanPlaneOnly,
        shortArc: Math.abs(parkingCmd.kappa - k) < 1e-5,
        overlayExpires,
        failedPlanStops:
          !droveWithoutPath &&
          failed.navPlan === null &&
          failed.navigationResult === 'unreachable' &&
          !failed.goalReached,
        reset: reset.navTarget === null && reset.navigationResult === null,
        invalid: !s.autonomyActive && !s.goalReached && s.navigationResult === 'rejected',
      };
    });
    assert.equal(fixture.short.reached, false);
    assert.equal(fixture.short.outcome, 'stopped-short');
    assert.equal(fixture.short.replica, 'stopped-short');
    assert.equal(fixture.short.cmd.throttle, 0);
    assert.equal(fixture.arrived.outcome, 'arrived');
    assert.equal(fixture.adjusted.outcome, 'arrived-adjusted');
    assert.deepEqual(fixture.adjusted.target, { x: 0.3, y: 0 });
    assert.equal(fixture.clearedClick.reconsidered, 1);
    assert.equal(fixture.clearedClick.reached, false);
    assert.equal(fixture.clearedClick.active, true);
    assert.equal(fixture.clearedClick.cmd.throttle, 0);
    assert.deepEqual(fixture.clearedClick.target, { x: 0.6, y: 0 });
    assert.equal(fixture.blockedClick.reconsidered, 0);
    assert.equal(fixture.blockedClick.outcome, 'arrived-adjusted');
    assert.equal(fixture.wall, null);
    assert.equal(fixture.wallPainted, null);
    assert.equal(fixture.sky, null);
    assert(Math.hypot(fixture.floor.x - 0.6, fixture.floor.y - 0.4) < 1e-6);
    assert(
      fixture.invalid &&
        fixture.blocked &&
        fixture.presteer &&
        fixture.scanPlaneOnly &&
        fixture.reset &&
        fixture.shortArc &&
        fixture.failedPlanStops &&
        fixture.overlayExpires,
      JSON.stringify(fixture),
    );
    await page.locator('#btn-map-2d').click();
    await page.evaluate(() => {
      const { vslam: s } = window.__SCX30_APP__;
      s.clearGoal();
      Object.assign(s.mapView, {
        mode: 'manual',
        cx: s.pose.x,
        cy: s.pose.y,
        spanM: 3,
        spanTarget: null,
        rot2D: 0,
        userRot2D: 0,
        rotVel: 0,
        orient: 'map',
      });
    });
    const click = async () => {
      const p = await page.evaluate(() => {
        const { vslam: s } = window.__SCX30_APP__,
          c = document.getElementById('map-canvas'),
          r = c.getBoundingClientRect();
        const goal = { x: s.pose.x + 0.35 * Math.cos(s.pose.theta), y: s.pose.y + 0.35 * Math.sin(s.pose.theta) };
        const p = s.worldToCanvas(goal.x, goal.y, c.width, c.height);
        return { x: r.left + (p.px / c.width) * r.width, y: r.top + (p.py / c.height) * r.height, goal };
      });
      await page.mouse.click(p.x, p.y);
      return p.goal;
    };
    const goal = await click();
    const chosen = await page.evaluate(() => window.__SCX30_APP__.vslam.goal);
    assert(
      chosen && Math.hypot(chosen.x - goal.x, chosen.y - goal.y) < 0.02,
      `real map pointer handler must select the clicked point: ${JSON.stringify({ chosen, goal, errors })}`,
    );
    const start = await page.evaluate(() => ({ ...window.__SCX30_APP__.simWorld.vehicle }));
    await page.waitForFunction(
      ({ x, y }) =>
        Math.hypot(window.__SCX30_APP__.simWorld.vehicle.x - x, window.__SCX30_APP__.simWorld.vehicle.y - y) > 0.05,
      start,
      { timeout: 10000 },
    );
    const changed = await click();
    const replaced = await page.evaluate(() => window.__SCX30_APP__.vslam.goal);
    assert(
      replaced &&
        Math.hypot(replaced.x - changed.x, replaced.y - changed.y) < 0.02 &&
        Math.hypot(replaced.x - chosen.x, replaced.y - chosen.y) > 0.03,
      'new click must replace a goal while driving',
    );
    await page.locator('#btn-clear-goal').click();
    assert(
      await page.evaluate(() => !window.__SCX30_APP__.vslam.autonomyActive && !window.__SCX30_APP__.vslam.navPlan),
    );
    await page.locator('#btn-estop').click();
    await click();
    await page.locator('#btn-auto-explore').click();
    await page.locator('#btn-follow').click();
    assert(
      await page.evaluate(() => window.__SCX30_APP__.state.estop && !window.__SCX30_APP__.vslam.autonomyActive),
      'map click must preserve E-STOP',
    );
    await page.waitForFunction(() => document.getElementById('map-stats').textContent.includes('Release E-STOP'));
    await page.locator('#btn-estop').click();
    const box = await page.locator('#map-canvas').boundingBox();
    await page.mouse.move(box.x + box.width * 0.6, box.y + box.height * 0.6);
    await page.mouse.down();
    await page.mouse.move(box.x + box.width * 0.7, box.y + box.height * 0.65, { steps: 4 });
    await page.mouse.up();
    assert(await page.evaluate(() => !window.__SCX30_APP__.vslam.goal), 'panning must not drive');
    assert.deepEqual(errors, []);
    console.log(
      'PASS navigation outcomes, phone replica, obstacle/sky picking, real cockpit click, cancellation, E-STOP and drag',
    );
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
