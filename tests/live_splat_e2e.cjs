// Exercises real simulator capture -> HTTP uploads -> configured Brush -> browser reload.
// Start server.py --brush PATH first. Requires Playwright + Chrome.
const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const base = process.argv[2] || 'http://127.0.0.1:18081';
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage({ viewport: { width: 2000, height: 1000 } });
    const errors = [];
    page.on('pageerror', (e) => errors.push(e.message));
    await page.goto(base + '/desktoptest.html?explore=25');
    await page.waitForFunction(
      () => document.getElementById('truck').contentWindow?.__SCX30_APP__,
      {},
      { timeout: 30000 },
    );
    const truck = page.frames().find((f) => f.parentFrame() === page.mainFrame() && f.url().endsWith('/'));
    await truck.locator('label:has(#sw-tof8x8)').click();
    await page.waitForFunction(
      () => document.getElementById('brain').contentWindow?.__DESKTOP__?.capture.recording,
      {},
      { timeout: 60000 },
    );
    const frame = page.frames().find((f) => f.url().includes('/desktop.html'));
    await frame.locator('#btn-live-splat').click();
    await frame.waitForFunction(() => window.__DESKTOP__.live.active);
    await frame.waitForFunction(
      () => window.__DESKTOP__.capture.keyframes.filter((k) => k.blob).length >= 3,
      {},
      { timeout: 60000 },
    );
    let status;
    const deadline = Date.now() + 180000;
    while (Date.now() < deadline) {
      status = await fetch(base + '/api/splat/status').then((r) => r.json());
      if (status.error) throw Error(status.error);
      if (status.batches >= 5 && status.splats > 0) break;
      await new Promise((r) => setTimeout(r, 1000));
    }
    assert(status.splats > 0, JSON.stringify(status));
    assert(status.batches >= 5, 'expected at least five successful Brush batches');
    assert.equal(status.enabled, true);
    await frame.locator('#map-layer').selectOption('painted');
    await frame.locator('#map-layer').selectOption('trained');
    await page.waitForTimeout(2000);
    const viewer = await browser.newPage({ viewport: { width: 1100, height: 800 } });
    viewer.on('pageerror', (e) => errors.push(e.message));
    await viewer.goto(base + '/splats.html');
    await viewer.waitForFunction(
      () => /version [1-9]/.test(document.getElementById('status').textContent),
      {},
      { timeout: 20000 },
    );
    await viewer.screenshot({ path: 'runs/live-splat-view.png' });
    const capture = await frame.evaluate(() => ({
      summary: window.__DESKTOP__.capture.summary(),
      snapshot: window.__DESKTOP__.capture.liveSnapshot().transforms.frames.length,
      tof: window.__BRAIN__.vslam.tof8Stats,
    }));
    assert(capture.tof?.received > 0 && capture.tof.valid > 0, JSON.stringify(capture));
    assert(capture.summary.tofHits > 0, '8x8 depth points must actually receive camera colours');
    await frame.locator('#btn-live-splat').click();
    assert.deepEqual(errors, []);
    console.log('PASS real live splat pipeline', JSON.stringify({ status, capture }));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
