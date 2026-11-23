// Known image translation isolates tracker drift from pose and scene geometry.
const assert = require('node:assert/strict');
const { chromium } = require('playwright');
(async () => {
  const browser = await chromium.launch({ channel: 'chrome', headless: true });
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const results = await page.evaluate(async () => {
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const results = [];
      for (const [dx, dy] of [[0.3, 0.17], [-0.27, 0.23], [0, 0]]) {
        const slam = new MonocularIMUVSLAM(), origins = new Map();
        let errors = [];
        for (let frame = 0; frame < 12; frame++) {
          const rgba = new Uint8ClampedArray(slam.w * slam.h * 4);
          for (let y = 0; y < slam.h; y++) for (let x = 0; x < slam.w; x++) {
            const u = x - frame * dx, v = y - frame * dy;
            const c = 128 + 35 * Math.sin(u * .33) * Math.cos(v * .29)
              + 24 * Math.sin(u * .17 + v * .23) + 18 * Math.cos(u * .41 - v * .19);
            const i = (y * slam.w + x) * 4;
            rgba[i] = rgba[i + 1] = rgba[i + 2] = c; rgba[i + 3] = 255;
          }
          slam._extractGrayAndGradients(rgba);
          slam._trackAndDetectFeatures();
          for (const f of slam.features) {
            if (!origins.has(f.id)) origins.set(f.id, { x: f.x, y: f.y, frame });
            const start = origins.get(f.id), age = frame - start.frame;
            if (frame === 11 && age >= 8) errors.push(Math.hypot(f.x - start.x - age * dx, f.y - start.y - age * dy));
          }
          slam.prevGray ||= new Float32Array(slam.w * slam.h);
          slam.prevGray.set(slam.currGray); slam.prevIx.set(slam.currIx); slam.prevIy.set(slam.currIy);
        }
        results.push({ dx, dy, survivors: errors.length, meanError: errors.reduce((s, e) => s + e, 0) / errors.length, maxError: Math.max(...errors) });
      }
      return results;
    });
    console.log(JSON.stringify(results, null, 2));
    for (const r of results) {
      assert(r.survivors >= 20, 'enough long-lived tracks');
      assert(r.meanError < .25, 'subpixel translation must not accumulate rounding drift');
      assert(r.maxError < .6, 'bounded drift on individual tracks');
    }
  } finally { await browser.close(); }
})().catch(e => { console.error(e); process.exitCode = 1; });
