// Separate browser contexts simulate phone/operator storage. All traffic stays on an isolated relay.
const { chromium } = require('playwright');
const { once } = require('node:events');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
const assert = require('node:assert/strict');
const { startServer } = require('./isolated_server.cjs');
(async () => {
  const server = await startServer();
  let browser, operator, phone;
  let sensorTimer;
  try {
    const { decodeControlPacket } = await import(pathToFileURL(path.resolve(__dirname, '../public/js/protocol.js')));
    const cal = {
      source: 'isolated test calibration',
      w: 640,
      h: 400,
      K: { fx: 500, fy: 510, cx: 321, cy: 198 },
      dist: { k1: -0.08, k2: 0.01, k3: 0, p1: 0.001, p2: -0.002 },
      mount: { x: 0.07, y: 0.015, z: 0.18, pitchUpRad: -0.14, rollRad: 0.05, yawRad: 0.08 },
    };
    const states = [],
      events = [],
      controls = [];
    operator = new WebSocket(server.url.replace('http', 'ws') + '/ws?role=operator');
    await once(operator, 'open');
    operator.addEventListener('message', (e) => {
      if (typeof e.data !== 'string') return;
      const m = JSON.parse(e.data);
      if (m.type === 'brain_state') states.push(m.data);
      if (m.type === 'brain_event') events.push(m);
    });
    phone = new WebSocket(server.url.replace('http', 'ws') + '/ws?role=phone');
    await once(phone, 'open');
    phone.addEventListener('message', (e) => {
      if (typeof e.data !== 'string') return;
      const m = JSON.parse(e.data);
      if (m.type === 'control') controls.push(decodeControlPacket(Uint8Array.from(m.packet)));
    });
    browser = await chromium.launch({
      channel: 'chrome',
      headless: true,
      args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
    });
    const phoneContext = await browser.newContext(),
      operatorContext = await browser.newContext();
    await operatorContext.addInitScript((c) => {
      localStorage.setItem('teleplisence.cameraCal.v1', JSON.stringify(c));
      localStorage.setItem(
        'teleplisence.screenScale.v1',
        JSON.stringify({ pxPerMm: 4, sig: `${screen.width}x${screen.height}@${devicePixelRatio}` }),
      );
    }, cal);
    // Applying an already solved calibration must not require an OpenCV download.
    await operatorContext.route(/opencv\.js/, (route) => route.abort());
    const brain = await phoneContext.newPage(),
      cockpit = await operatorContext.newPage(),
      calibration = await operatorContext.newPage();
    const errors = [];
    for (const p of [brain, cockpit, calibration]) p.on('pageerror', (e) => errors.push(e.message));
    await brain.goto(server.url + '/brain.html');
    await brain.waitForFunction(() => window.__BRAIN__?.st.ws?.readyState === 1);
    // Calibration cancellation must be tested during range-supported autonomy,
    // rather than an already stopped missing-sensor goal.
    sensorTimer = setInterval(() => {
      const t = 1000 + performance.now() / 1000;
      phone.send(JSON.stringify({ type: 'imu', data: { t, gyro: { x: 0, y: 0, z: 0 }, accel: { x: 0, y: 0, z: 9.81 } } }));
      phone.send(JSON.stringify({ type: 'lidar', t, dur: .1,
        a: Array.from({ length: 450 }, (_, i) => i * 80), d: Array(450).fill(1000), i: Array(450).fill(220) }));
    }, 100);
    await brain.waitForFunction(() => window.__BRAIN__.st.lidarUsableMs !== null);
    await cockpit.goto(server.url + '/');
    await cockpit.locator('#btn-mode-live').click();
    await cockpit.waitForFunction(() => window.__SCX30_APP__?.state.phoneCameraCalibration);
    const initial = await brain.evaluate(() => window.__BRAIN__.st.mapFrame);
    assert.notEqual(
      await cockpit.evaluate(async () => (await import('/js/camera-model.js')).cameraCal().K.fx),
      cal.K.fx,
      'phone calibration must govern live painting even with a different browser calibration',
    );
    await calibration.goto(server.url + '/calibrate.html');
    await calibration.locator('.step[data-step="result"]').click();
    await calibration.waitForFunction(() => !document.getElementById('res-apply-phone').disabled);
    operator.send(JSON.stringify({ type: 'brain_cmd', cmd: 'goto', x: 0.4, y: 0 }));
    await brain.waitForFunction(() => window.__BRAIN__.vslam.autonomyActive && window.__BRAIN__.vslam.lastCmdThrottle > .02);
    const beforeControls = controls.length;
    await calibration.locator('#res-apply-phone').click();
    await brain.waitForFunction(
      (old) => window.__BRAIN__.st.mapFrame !== old && !window.__BRAIN__.vslam.autonomyActive,
      initial,
    );
    await calibration.waitForFunction(() =>
      document.getElementById('status').textContent.includes('Phone calibration saved'),
    );
    await cockpit.waitForFunction((fx) => window.__SCX30_APP__.state.phoneCameraCalibration?.K.fx === fx, cal.K.fx);
    assert.equal(await cockpit.evaluate(async () => (await import('/js/camera-model.js')).cameraCal().K.fx), cal.K.fx);
    assert(
      controls.slice(beforeControls).some((p) => p?.throttle === 0),
      'applying calibration sends neutral immediately',
    );
    assert.deepEqual(await brain.evaluate(() => JSON.parse(localStorage.getItem('teleplisence.cameraCal.v1'))), cal);
    const applied = await brain.evaluate(() => window.__BRAIN__.st.mapFrame);
    operator.send(
      JSON.stringify({ type: 'brain_cmd', cmd: 'cameraCalibration', cal: { ...cal, K: { ...cal.K, fy: 0 } } }),
    );
    await new Promise((resolve, reject) => {
      const deadline = setTimeout(() => reject(Error('missing invalid-calibration acknowledgement')), 3000);
      const check = () => {
        if (events.some((e) => e.event === 'cameraCalibration' && e.ok === false)) {
          clearTimeout(deadline);
          resolve();
        } else setTimeout(check, 20);
      };
      check();
    });
    assert.equal(
      await brain.evaluate(() => window.__BRAIN__.st.mapFrame),
      applied,
      'invalid data cannot reset or replace calibration',
    );
    await brain.reload();
    await brain.waitForFunction(() => window.__BRAIN__?.st.ws?.readyState === 1);
    assert.equal(await brain.evaluate(() => window.__BRAIN__.vslam.fx), 125, 'phone restart must restore calibration');
    assert.deepEqual(errors, []);
    console.log(
      'PASS camera calibration: real Apply control, separate storage, stop/reset, live painting synchronization, invalid rejection and restart',
      JSON.stringify({
        statePublications: states.length,
        fx: 125,
        acknowledgements: events.filter((e) => e.event === 'cameraCalibration').map((e) => e.ok),
      }),
    );
  } finally {
    clearInterval(sensorTimer);
    operator?.close();
    phone?.close();
    await browser?.close();
    await server.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
