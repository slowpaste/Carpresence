// Exposure matching under independent image/state network jitter; real JPEG decoding compatibility.
const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({ channel: 'chrome', headless: true });
  try {
    const page = await browser.newPage();
    await page.goto(process.argv[2] || 'http://127.0.0.1:18081/brain.html');
    const result = await page.evaluate(async () => {
      const { readFrameStamp, stampJpeg } = await import('/js/frame-stamp.js');
      const { LiveColourFeed } = await import('/js/live-colour.js');
      const c = document.createElement('canvas');
      c.width = 80;
      c.height = 50;
      c.getContext('2d').fillRect(0, 0, 80, 50);
      const bytes = new Uint8Array(await (await new Promise((r) => c.toBlob(r, 'image/jpeg'))).arrayBuffer());
      const input = { seq: 42, sensorMs: 1000, epochMs: 1699999999920, exposure: true };
      const stamped = stampJpeg(bytes, input),
        stamp = readFrameStamp(stamped);
      const bmp = await createImageBitmap(new Blob([stamped], { type: 'image/jpeg' }));
      const checks = {
        stamp: JSON.stringify(stamp) === JSON.stringify(input),
        jpeg: bmp.width === 80 && bmp.height === 50,
        legacy: readFrameStamp(bytes) === null,
        truncated: readFrameStamp(stamped.subarray(0, 33)) === null,
      };
      const bad = stamped.slice();
      new DataView(bad.buffer).setFloat64(14, NaN, true);
      checks.corrupt = readFrameStamp(bad) === null;
      const calls = [];
      let cleared = 0;
      const feed = new LiveColourFeed({
        update: (frame, v, opts) => calls.push({ pose: v.pose, scan: v.lastScanWorld, opts }),
        clear: () => cleared++,
      });
      const state = (sensorMs, x, scan) => ({
        sensorTimeMs: sensorMs,
        pose: { x, y: 0, theta: 0 },
        attitude: { pitch: 0, roll: 0 },
        loopClosureCount: 0,
        lastScanWorld: [scan, 0, 0.1, 2, 0],
      });
      // State arrives 600ms late, image 300ms late. Arrival-time interpolation would be wrong.
      feed.onState(1500, state(900, 0, 1));
      feed.onFrame(1300, bmp, stamp);
      feed.onState(1740, state(1100, 0.04, 2));
      feed.onState(1800, state(1200, 0.06, 3));
      feed.tick(2250, { logOdds: new Float32Array(1) });
      checks.exposurePose = calls.length === 1 && Math.abs(calls[0].pose.x - 0.02) < 1e-9;
      checks.matchedScan = calls[0]?.scan[0] === 1 && calls[0]?.scan.length === 5;
      checks.count = feed.stats.exposureMatched === 1;
      // Never extrapolate an exposure beyond available state history.
      feed.onFrame(2500, bmp, { ...stamp, seq: 43, sensorMs: 5000 });
      feed.tick(3500, { logOdds: new Float32Array(1) });
      checks.noExtrapolation = calls.length === 1 && feed.stats.unmatched === 1;
      feed.onState(3600, state(100, 0, 4));
      checks.clockRestart = cleared === 1 && feed.hist.length === 1;
      feed.onState(3700, { ...state(200, 0, 5), mapFrame: 'map-a' });
      feed.onState(3800, { ...state(300, 0, 6), mapFrame: 'map-b' });
      checks.worldFrameReset = cleared === 3 && feed.hist.length === 1;
      bmp.close();
      return { checks, stampedBytes: stamped.length - bytes.length, pose: calls[0]?.pose };
    });
    assert(Object.values(result.checks).every(Boolean), JSON.stringify(result));
    console.log('PASS exposure timing + JPEG compatibility', JSON.stringify(result));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
