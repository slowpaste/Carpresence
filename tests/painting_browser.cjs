// Single-cockpit simulation and measured-painting regressions. Requires Playwright + Chrome.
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
    const page = await browser.newPage({ viewport: { width: 1400, height: 1000 } }),
      errors = [];
    page.on('pageerror', (e) => errors.push(e.message));
    await page.goto(base);
    await page.waitForFunction(() => window.__SCX30_APP__?.capture);
    await page.locator('label:has(#sw-tof8x8)').click();
    await page.locator('#btn-auto-explore').click();
    await page.waitForFunction(() => window.__SCX30_APP__.capture.points.n > 100, {}, { timeout: 45000 });
    const live = await page.evaluate(() => ({
      summary: window.__SCX30_APP__.capture.summary(),
      colour: document.getElementById('chk-cam-colour').checked,
      projection: document.getElementById('sel-cam-project').value,
      desktopControl: !!document.getElementById('chk-sim-truck'),
    }));
    assert.equal(live.summary.floorCells, 0);
    assert(live.summary.tofHits > 0, JSON.stringify(live));
    assert(live.colour && live.projection === 'off' && !live.desktopControl, JSON.stringify(live));
    const checks = await page.evaluate(async () => {
      const { PaintDepth } = await import('/js/paint-depth.js');
      const depth = new PaintDepth(20, 20);
      depth.add(10, 10, 1);
      const result = {
        foreground: depth.visible(10, 10, 1),
        background: !depth.visible(10, 10, 2),
        unknown: !depth.visible(0, 0, 1),
      };
      const { SplatCapture, cameraPose } = await import('/js/splat-capture.js');
      const canvas = document.createElement('canvas');
      canvas.width = 240;
      canvas.height = 150;
      const ctx = canvas.getContext('2d');
      ctx.fillStyle = '#ff0000';
      ctx.fillRect(0, 0, 240, 150);
      const pose = { x: 0, y: 0, z: 0, theta: 0 },
        attitude = { pitch: 0, roll: 0 },
        cam = cameraPose(pose, attitude);
      const point = (dist) => cam.C.map((x, k) => x + cam.fwd[k] * dist);
      const v = {
        pose,
        attitude,
        keyframes: [{ pose }],
        gridOriginX: 0,
        gridOriginY: 0,
        logOdds: new Float32Array(512 * 512).fill(-1),
        voxelMap: { groundAt: () => 0 },
        lastScanWorld: [],
      };
      const capture = new SplatCapture();
      // A closer measured object occludes another return; an inferred camera obstacle is excluded.
      v.lastScanWorld = [...point(1), 2, 0, ...point(2), 2, 2, ...point(0.7), 2, 3];
      capture.update(canvas, v, { t: 0, frameId: 1 });
      result.onlyMeasured = capture.points.n === 1 && capture.summary().floorCells === 0;
      result.positionPreserved =
        Math.hypot(
          ...capture
            ._pointList()
            .slice(0, 3)
            .map((x, k) => x - point(1)[k]),
        ) < 1e-5;
      const n = capture.stats.colourTicks;
      capture.update(canvas, v, { t: 0.2, frameId: 1 });
      result.repeatedFrame = capture.stats.colourTicks === n;
      capture.update(canvas, v, { t: 0.3, frameId: 2, frameAgeMs: 500 });
      result.staleFrame = capture.stats.colourTicks === n;
      v.lastScanWorld = [];
      capture.update(canvas, v, { t: 1, frameId: 3, scanFresh: false });
      result.expiredReturns = capture._pending.length === 0 && capture.points.n === 1;
      const { LiveColourFeed } = await import('/js/live-colour.js');
      const calls = [];
      let clears = 0;
      const feed = new LiveColourFeed({
        update: (c, s, o) => calls.push({ scan: s.lastScanWorld, options: o }),
        clear: () => clears++,
      });
      const state = (x, scan) => ({
        pose: { x, y: 0, theta: 0 },
        attitude: { pitch: 0, roll: 0 },
        loopClosureCount: 0,
        lastScanWorld: [scan, 0, 0.1, 2, 0],
      });
      feed.onState(900, state(0, 1));
      feed.onFrame(1000, canvas);
      feed.onState(1040, state(0.02, 2));
      feed.onState(1100, state(0.03, 3));
      feed.onState(1900, state(0.05, 4));
      feed.tick(1900, v);
      result.nearestScan = calls.length === 1 && calls[0].scan[0] === 2 && calls[0].scan.length === 5;
      feed.onState(2000, { ...state(0.1, 5), loopClosureCount: 1 });
      result.loopReset = clears === 1;
      const { decodeTof8Packet, validTofZones, validTofCalibration } = await import('/js/tof8x8.js');
      const p = new Uint8Array(202),
        dv = new DataView(p.buffer);
      p.set([0x54, 0x38, 1, 7]);
      dv.setUint16(8, 6000, true);
      for (let i = 0; i < 64; i++) {
        dv.setUint16(10 + i * 2, 700, true);
        p[138 + i] = 5;
      }
      p[138 + 3] = 9;
      result.tof = decodeTof8Packet(p).fovDeg === 60 && validTofZones(decodeTof8Packet(p)).length === 63;
      result.calibration =
        validTofCalibration({ yawDeg: 0, pitchDeg: 0, offsetMm: 0, fovDeg: 60 }) &&
        !validTofCalibration({ yawDeg: Infinity, pitchDeg: 0, offsetMm: 0, fovDeg: 60 });
      return result;
    });
    assert(Object.values(checks).every(Boolean), JSON.stringify(checks));
    assert.deepEqual(errors, []);
    await page.close();
    // Exercise the same headless page that Android owns, with an operator command over the relay.
    const phone = await browser.newPage();
    await phone.goto(base + '/brain.html');
    await phone.waitForFunction(() => window.__BRAIN__);
    await phone.evaluate(async () => {
      await new Promise((resolve, reject) => {
        const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
        ws.onopen = () =>
          ws.send(
            JSON.stringify({
              type: 'brain_cmd',
              cmd: 'tofCalibration',
              cal: { yawDeg: 2, pitchDeg: -1, offsetMm: 3, fovDeg: 60, autoFov: false },
            }),
          );
        const timer = setTimeout(() => {
          ws.close();
          reject(Error('calibration acknowledgement timed out'));
        }, 5000);
        ws.onmessage = (e) => {
          if (typeof e.data !== 'string') return;
          const m = JSON.parse(e.data);
          if (m.type === 'brain_event' && m.event === 'mapCleared') {
            clearTimeout(timer);
            ws.close();
            resolve();
          }
        };
      });
    });
    const cal = await phone.evaluate(() => window.__BRAIN__.vslam.tofCalibration);
    assert.equal(cal.yawDeg, 2);
    assert.equal(cal.fovDeg, 60);
    console.log('PASS single cockpit + phone painting', JSON.stringify({ live, checks, cal }));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
