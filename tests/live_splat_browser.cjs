// Run with Playwright installed: node tests/live_splat_browser.cjs http://127.0.0.1:18081
const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage({ viewport: { width: 1280, height: 900 } }),
      errors = [];
    page.on('pageerror', (e) => errors.push(e.message));
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/desktop.html?sim=1');
    const result = await page.evaluate(async () => {
      const { PaintDepth, sampleColour } = await import('/js/paint-depth.js');
      const depth = new PaintDepth(20, 20);
      depth.add(10, 10, 1);
      const checks = {
        foreground: depth.visible(10, 10, 1),
        backgroundRejected: !depth.visible(10, 10, 2),
        unknownPreserved: depth.visible(0, 0, 2),
      };
      const colour = sampleColour(
        { w: 2, h: 2, data: new Uint8Array([255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255]) },
        0.5,
        0.5,
      );
      checks.bilinear = colour.every((v) => v === 127.5);
      const { decodeTof8Packet, validTofZones, prepareTof8 } = await import('/js/tof8x8.js');
      const packet = new Uint8Array(202),
        dv = new DataView(packet.buffer);
      packet.set([0x54, 0x38, 1, 42]);
      dv.setUint32(4, 0x12345678, true);
      dv.setUint16(8, 6000, true);
      for (let i = 0; i < 64; i++) {
        dv.setUint16(10 + i * 2, 700 + i, true);
        packet[138 + i] = 5;
      }
      packet[138 + 9] = 9; // merged target must not paint background onto a foreground edge
      const data = decodeTof8Packet(packet),
        zones = validTofZones(data);
      checks.tofDecode =
        data.seq === 42 && data.xiaoMs === 0x12345678 && data.fovDeg === 60 && data.distancesMm[63] === 763;
      checks.tofInvalid =
        zones.length === 63 &&
        !zones.some((z) => z.row === 1 && z.col === 1) &&
        decodeTof8Packet(packet.subarray(0, 201)) === null;
      const { MotionHistory } = await import('/js/lidar-prep.js');
      const history = new MotionHistory();
      history.push(10, 0, 1);
      history.push(10.1, 0, 1);
      const corrected = prepareTof8({ ...data, t: 10 }, history);
      checks.tofMotion =
        Math.abs(corrected.motion.x + 0.1) < 1e-6 && prepareTof8({ ...data, t: 9 }, history).length === 0;
      const { SplatCapture } = await import('/js/splat-capture.js');
      const fresh = new SplatCapture();
      fresh._paintFloor = () => {};
      const source = document.createElement('canvas');
      source.width = 80;
      source.height = 50;
      const stub = {
        keyframes: [{ pose: { x: 0, y: 0, theta: 0 } }],
        pose: { x: 0, y: 0, z: 0, theta: 0 },
        attitude: { pitch: 0, roll: 0 },
        lastScanWorld: [],
      };
      fresh.update(source, stub, { t: 0, frameId: 1 });
      fresh.update(source, stub, { t: 1, frameId: 1 });
      fresh.update(source, stub, { t: 2, frameId: 2, frameAgeMs: 500 });
      checks.noStaleRepaint = fresh.stats.colourTicks === 1;
      fresh.update(source, stub, { t: 3, frameId: 3 });
      checks.freshRepaint = fresh.stats.colourTicks === 2;
      const { SplatView, cloudToSplats } = await import('/js/splat-view.js');
      const c = document.getElementById('splat-map');
      c.style.display = 'block';
      const view = new SplatView(c);
      view.setData(cloudToSplats([0, 0, 0.1, 255, 0, 0, 0.1, 0, 0.1, 0, 255, 0], []), true);
      view.draw();
      const gl = view.gl,
        pixels = new Uint8Array(c.width * c.height * 4);
      gl.readPixels(0, 0, c.width, c.height, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
      checks.webgl = gl.getError() === gl.NO_ERROR;
      let bright = 0;
      for (let i = 0; i < pixels.length; i += 4) if (pixels[i] > 30 || pixels[i + 1] > 30) bright++;
      checks.drawn = bright > 20;
      const cap = window.__DESKTOP__.capture;
      const g = cap.generation;
      cap.clear();
      checks.reset = cap.generation === g + 1;
      return { checks, bright };
    });
    assert(Object.values(result.checks).every(Boolean), JSON.stringify(result));
    assert.deepEqual(errors, []);
    console.log('PASS browser depth, colour, Gaussian shader, snapshot render, reset', result);
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
