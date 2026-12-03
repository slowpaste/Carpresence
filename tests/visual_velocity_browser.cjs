const assert = require('node:assert/strict');
const { chromium } = require('playwright');
(async () => {
  const browser = await chromium.launch({ channel: 'chrome', headless: true });
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const result = await page.evaluate(async () => {
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { setCameraCalOverride, simCameraCal } = await import('/js/camera-model.js');
      const { brainStateSnapshot, applyBrainState } = await import('/js/brain-link.js');
      setCameraCalOverride(simCameraCal());
      const run = (velocities, local = false) => {
        const s = new MonocularIMUVSLAM();
        s.sensorConfig.nx1Camera = s.sensorConfig.nx1Imu = true;
        s.sensorConfig.nx1Compass = false;
        Object.assign(s.pose, {x: 0, y: 0, theta: 0});
        s.pose.v = .2;
        const camera = s._cameraAt({ pitch: 0, roll: 0 });
        const pairs = velocities.map((velocity, i) => {
          const fwd = camera.C[0] + (local ? .5 : [.3,.55,.85][i % 3]);
          const left = local ? .05 : (i % 2 ? -.12 : .12);
          const prev = s._projectLocal3DToPixel(fwd, left, 0, camera);
          const curr = s._projectLocal3DToPixel(fwd - velocity * .1, left, 0, camera);
          return { x: curr.u, y: curr.v, prevX: prev.u, prevY: prev.v, dx: curr.u-prev.u, dy: curr.v-prev.v };
        });
        s._updateVIO(pairs, { gyro: {z: 0}, accel: {x: 0} }, {v: .2, omega: 0}, 1/30,
          {dt: .1, yaw: 0, attitude: {pitch: 0, roll: 0}, previousAttitude: {pitch: 0, roll: 0}});
        return { v: s.pose.v, x: s.pose.x, motion: s.visualMotion, inliers: s.inlierFlowCount };
      };
      const source = new MonocularIMUVSLAM(), replica = new MonocularIMUVSLAM();
      source._clockS = 2;
      source.lastVisualMotion = { accepted: false, reason: 'local-support', atS: 1.8 };
      source.visualMotionCounts = {accepted: 12, 'local-support': 4};
      const snapshot = brainStateSnapshot(source);
      applyBrainState(replica, snapshot);
      return {
        snapshot: snapshot.visualMotion, counts: replica.visualMotionCounts,
        clean: run(Array(12).fill(.35)),
        local: run(Array(12).fill(.35), true),
        mixed: run([-.3,-.2,-.1,0,.1,.2,.6,.7,.8,.9,1,1.1]),
        spike: run(Array(12).fill(1.5)),
        reverse: run(Array(12).fill(-.15)),
      };
    });
    assert(result.clean.motion.accepted && result.clean.v > .2 && result.clean.v < .35);
    assert.equal(result.snapshot.ageMs, 200);
    assert.deepEqual(result.counts, {accepted: 12, 'local-support': 4});
    assert(result.reverse.motion.accepted && result.reverse.v < .2, 'valid reverse motion can correct a wrong prior');
    for (const k of ['local','mixed','spike']) {
      assert(!result[k].motion.accepted && result[k].inliers === 0, k);
      assert(Math.abs(result[k].v-.2) < 1e-10 && Math.abs(result[k].x-.2/30) < 1e-10, k+' must preserve IMU/prior prediction');
    }
    console.log('PASS visual fusion: distributed motion corrects velocity, rejected object/mixed/spike observations preserve prediction', JSON.stringify(result));
  } finally { await browser.close(); }
})().catch(e => { console.error(e); process.exitCode = 1; });
