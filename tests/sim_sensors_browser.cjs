const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage();
    const errors = [];
    page.on('pageerror', (e) => errors.push(e.message));
    await page.goto(process.argv[2] || 'http://127.0.0.1:18081/');
    await page.waitForFunction(() => window.__SCX30_APP__?.simSensors);
    await page.locator('label:has(#sw-tof8x8)').click();
    const first = await page.evaluate(() => ({
      t: performance.now(),
      stats: { ...window.__SCX30_APP__.simSensors.stats },
    }));
    await page.waitForFunction((n) => window.__SCX30_APP__.simSensors.stats.lidar >= n + 20, first.stats.lidar, {
      timeout: 10000,
    });
    const result = await page.evaluate(async () => {
      const app = window.__SCX30_APP__,
        s = app.simSensors;
      const live = {
        t: performance.now(),
        stats: { ...s.stats },
        geometry: app.simWorld.sensorGeometry,
        points: app.capture.points.n,
      };
      const { SyntheticSCX30World } = await import('/js/sim-world.js');
      const world = new SyntheticSCX30World();
      const w = world.addWalker(
        [
          [-1.6, 0],
          [-1.6, 0.1],
        ],
        { speed: 0 },
      );
      const leg = w.legs[0];
      const hit = world._traceSensorMesh([leg.x - 0.2, leg.y, 0.1], [1, 0, 0], 1);
      return { ...live, legHit: hit?.kind === 'leg' && Math.abs(hit.distance - 0.145) < 1e-6 };
    });
    const seconds = (result.t - first.t) / 1000;
    for (const [key, hz] of [
      ['lidar', 10],
      ['depth', 5],
      ['perimeter', 20],
    ])
      assert(
        Math.abs(result.stats[key] - first.stats[key] - seconds * hz) < 3,
        JSON.stringify({ seconds, first, result }),
      );
    assert.equal(result.geometry, 'mesh');
    assert(result.points > 0 && result.legHit);
    assert.deepEqual(errors, []);
    console.log(
      'PASS interactive sensor rates, mesh ranges, painting and walking-leg returns',
      JSON.stringify({ seconds, stats: result.stats, points: result.points }),
    );
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
