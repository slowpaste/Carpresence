// Colour toggles must preserve the 3D geometry used to understand driveable space.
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
    await page.goto(process.argv[2] || 'http://127.0.0.1:18081/brain.html');
    const result = await page.evaluate(async () => {
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const slam = new MonocularIMUVSLAM();
      slam.reset({ x: 0, y: 0, theta: 0 });
      const canvas = document.createElement('canvas');
      canvas.width = 800;
      canvas.height = 600;
      const ctx = canvas.getContext('2d');
      slam.voxelMap.forEachOccupied = (x0, y0, x1, y1, cb) => {
        cb(0.025, 0.025, 0.125, 4, false);
        cb(0.025, 0.025, 0.725, 4, false);
      };
      slam.colorCloud = { forEachColoured: (x0, y0, x1, y1, cb) => cb(0.025, 0.025, 0.125, 240, 40, 20, false) };
      const sample = (on) => {
        slam._render3DOrbitMap(ctx, 800, 600, { layers: { camColour: on, scan: false } });
        const camera = slam._get3DCameraParams(800, 600),
          p = slam._project3D(0.025, 0.025, 0.725, camera);
        const index = Math.round(p.py) * 800 + Math.round(p.px);
        return {
          topVisible: slam._splat.zbuf[index] < 1e8,
          pixels: slam._splat.zbuf.reduce((n, z) => n + (z < 1e8), 0),
        };
      };
      const renders = { height: sample(false), painted: sample(true) };
      const { SplatCapture } = await import('/js/splat-capture.js');
      const capture = new SplatCapture(),
        anchor = { pose: { x: 0, y: 0, theta: 0 } };
      capture._anchors = [anchor];
      capture._kfArr = [anchor];
      capture.points.add(0, 0.025, 0.025, 0.125, 240, 40, 20, 1);
      const first = capture._worldPoints(0.4),
        stamp = capture.renderStamp;
      const reused = capture._worldPoints(0.4) === first;
      capture.points.add(0, 0.025, 0.025, 0.125, 20, 40, 240, 1);
      const recoloured = capture.renderStamp !== stamp && capture._worldPoints(0.4)[5] > first[5];
      anchor.pose.x = 0.5;
      const moved = Math.abs(capture._worldPoints(0.4)[0] - 0.525) < 1e-6;
      capture._kfArr = [];
      const pruned = capture._worldPoints(0.4).length === 0;
      return { ...renders, cache: { reused, recoloured, moved, pruned } };
    });
    assert(result.height.topVisible, 'baseline upper voxel must be visible');
    assert(result.painted.topVisible, 'painting a low return must not hide the wall above it');
    assert(result.painted.pixels >= result.height.pixels, 'painting must preserve the measured silhouette');
    assert(Object.values(result.cache).every(Boolean), 'paint caches must track colour and pose corrections');
    console.log('PASS colour/geometry renderer', JSON.stringify(result));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
