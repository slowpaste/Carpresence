// Real JPEGs through an isolated fake-phone relay into the production brain page.
const { chromium } = require('playwright');
const { once } = require('node:events');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
const assert = require('node:assert/strict');
const { startServer } = require('./isolated_server.cjs');
const delay = (ms) => new Promise((r) => setTimeout(r, ms));
(async () => {
  const server = await startServer();
  let browser, phone, operator, timer;
  try {
    const { stampJpeg } = await import(pathToFileURL(path.resolve(__dirname, '../public/js/frame-stamp.js')));
    phone = new WebSocket(server.url.replace('http', 'ws') + '/ws?role=phone');
    await once(phone, 'open');
    operator = new WebSocket(server.url.replace('http', 'ws') + '/ws?role=operator');
    await once(operator, 'open');
    browser = await chromium.launch({ channel: 'chrome', headless: true });
    const page = await browser.newPage();
    const errors = [];
    page.on('pageerror', (e) => errors.push(e.message));
    await page.goto(server.url + '/brain.html');
    await page.waitForFunction(() => window.__BRAIN__?.st.ws?.readyState === 1);
    const jpeg = Uint8Array.from(
      await page.evaluate(async () => {
        const c = document.createElement('canvas');
        c.width = 160;
        c.height = 120;
        const ctx = c.getContext('2d');
        ctx.fillStyle = 'white';
        ctx.fillRect(0, 0, 160, 120);
        ctx.fillStyle = 'black';
        for (let y = 8; y < 120; y += 16) for (let x = 8; x < 160; x += 16) ctx.fillRect(x, y, 7, 7);
        return Array.from(
          new Uint8Array(await new Promise((r) => c.toBlob(r, 'image/jpeg')).then((b) => b.arrayBuffer())),
        );
      }),
    );
    const started = performance.now(),
      time = () => 1000 + (performance.now() - started) / 1000;
    const imu = () =>
      phone.send(
        JSON.stringify({
          type: 'imu',
          data: { t: time(), gyro: { x: 0, y: 0, z: 0.1 }, accel: { x: 0, y: 0, z: 9.81 } },
        }),
      );
    imu();
    timer = setInterval(imu, 10);
    await delay(80);
    await page.evaluate(() => {
      const s = window.__BRAIN__.vslam,
        track = s._trackAndDetectFeatures.bind(s);
      window.__kltCalls = 0;
      s._trackAndDetectFeatures = () => {
        window.__kltCalls++;
        return track();
      };
    });
    const firstTime = time() * 1000;
    const bytes = stampJpeg(jpeg, { seq: 1, sensorMs: firstTime, epochMs: Date.now() });
    phone.send(bytes);
    await page.waitForFunction(() => window.__BRAIN__.vslam.visualFrames.stats.frames === 1);
    const before = await page.evaluate(() => ({
      theta: window.__BRAIN__.vslam.pose.theta,
      stats: { ...window.__BRAIN__.vslam.visualFrames.stats },
    }));
    for (let i = 0; i < 2; i++) {
      phone.send(bytes);
      await delay(45);
    }
    const repeated = await page.evaluate(() => ({
      theta: window.__BRAIN__.vslam.pose.theta,
      frames: window.__BRAIN__.vslam.visualFrames.stats.frames,
      decoded: window.__BRAIN__.st.frameSeq,
      repeated: window.__BRAIN__.vslam.visualFrames.stats.repeated,
      kltCalls: window.__kltCalls,
      motionDecisions: Object.values(window.__BRAIN__.vslam.visualMotionCounts).reduce((a,b) => a+b, 0),
    }));
    assert.equal(repeated.frames, 1);
    assert.equal(repeated.kltCalls, 1, 'duplicate JPEGs must not run KLT again');
    assert.equal(repeated.motionDecisions, 1, 'control-only ticks must not multiply visual confidence decisions');
    assert(repeated.decoded > 1 && repeated.repeated > 1);
    assert(repeated.theta - before.theta > 0.005, 'IMU prediction must continue between images');
    const secondTime = time() * 1000;
    phone.send(stampJpeg(jpeg, { seq: 2, sensorMs: secondTime, epochMs: Date.now() }));
    await page.waitForFunction(() => window.__BRAIN__.vslam.visualFrames.stats.frames === 2);
    const interval = await page.evaluate(() => window.__BRAIN__.vslam.visualFrames.stats.intervalMs);
    assert(Math.abs(interval - (secondTime - firstTime)) < 0.001, 'use JPEG exposure interval, not the 33 ms tick');
    phone.send(bytes); // Replay frame 1 after frame 2, while it is still within the age bound.
    await delay(50);
    phone.send(stampJpeg(jpeg,{seq:99,sensorMs:secondTime-20,epochMs:Date.now()}));
    await page.waitForFunction(()=>window.__BRAIN__.vslam.visualFrames.stats.outOfOrder>0);
    await delay(50);
    const ordered=await page.evaluate(()=>({frames:window.__BRAIN__.vslam.visualFrames.stats.frames,klt:window.__kltCalls}));
    assert.equal(ordered.frames,2,'replayed/backwards JPEGs must not become visual observations');
    assert.equal(ordered.klt,2,'replayed/backwards JPEGs must not reseed KLT');
    phone.send(stampJpeg(jpeg, { seq: 3, sensorMs: time() * 1000 - 600, epochMs: Date.now() - 600 }));
    await page.waitForFunction(() => window.__BRAIN__.vslam.visualFrames.stats.stale > 0);
    assert.equal(await page.evaluate(() => window.__BRAIN__.vslam.visualFrames.stats.frames), 2);
    phone.send(jpeg);
    await page.waitForFunction(() => window.__BRAIN__.vslam.visualFrames.stats.frames === 3);
    operator.send(JSON.stringify({ type: 'brain_cmd', cmd: 'reset' }));
    await page.waitForFunction(
      () => window.__BRAIN__.vslam.visualFrames.stats.frames === 0 && !window.__BRAIN__.st.frame,
    );
    await delay(100);
    assert.equal(await page.evaluate(() => window.__BRAIN__.vslam.visualFrames.stats.frames), 0);
    assert.deepEqual(await page.evaluate(() => window.__BRAIN__.vslam.visualMotionCounts), {});
    assert.equal(await page.evaluate(() => window.__BRAIN__.vslam.lastVisualMotion), null);
    assert.deepEqual(errors, []);
    console.log(
      'PASS phone JPEG freshness, exposure cadence, continuous IMU, stale rejection, legacy frames and reset',
      JSON.stringify({ repeated, intervalMs: interval }),
    );
  } finally {
    clearInterval(timer);
    phone?.close();
    operator?.close();
    await browser?.close();
    await server.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
