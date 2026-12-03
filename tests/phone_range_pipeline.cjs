// Isolated fake phone -> real relay -> brain WebView JS -> operator publications.
// Only an ephemeral localhost server and fake phone are connected; no camera permission is used.
const { chromium } = require('playwright');
const assert = require('node:assert/strict');
const { once } = require('node:events');
const { startServer } = require('./isolated_server.cjs');
const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
(async () => {
  const server = await startServer();
  let browser, phone, operator;
  const timers = [];
  try {
    const states = [],
      errors = [],
      wire = [];
    operator = new WebSocket(server.url.replace('http', 'ws') + '/ws?role=operator');
    await once(operator, 'open');
    operator.addEventListener('message', (e) => {
      if (typeof e.data !== 'string') return;
      const m = JSON.parse(e.data);
      if (m.type === 'brain_state') {
        states.push(m.data);
        wire.push(e.data.length);
      }
    });
    phone = new WebSocket(server.url.replace('http', 'ws') + '/ws?role=phone');
    await once(phone, 'open');
    browser = await chromium.launch({ channel: 'chrome', headless: true });
    const page = await browser.newPage();
    page.on('pageerror', (e) => errors.push(e.message));
    await page.goto(server.url + '/brain.html');
    await page.waitForFunction(() => window.__BRAIN__?.st.ws?.readyState === 1);
    const delivered = { lidar: 0, perimeter: 0, depth: 0 };
    const started = performance.now();
    const time = () => 1000 + (performance.now() - started) / 1000;
    const send = (m) => phone.send(JSON.stringify(m));
    const imu = () =>
      send({
        type: 'imu',
        data: { t: time(), gyro: { x: 0, y: 0, z: 0 }, accel: { x: 0, y: 0, z: 9.81 }, compassHeadingRad: null },
      });
    imu();
    timers.push(setInterval(imu, 16));
    timers.push(
      setInterval(() => {
        delivered.perimeter++;
        send({
          type: 'ble_telemetry',
          data: { escPwmUs: 1500, servoPwmUs: 1500, leftCm: 12, rightCm: 14, rearCm: 16, frontCm: 255 },
        });
      }, 50),
    );
    timers.push(
      setInterval(() => {
        delivered.lidar++;
        send({
          type: 'lidar',
          t: time(),
          dur: 0.1,
          a: Array.from({ length: 450 }, (_, i) => i * 80),
          d: Array(450).fill(1000),
          i: Array(450).fill(220),
        });
      }, 100),
    );
    timers.push(
      setInterval(() => {
        delivered.depth++;
        send({
          type: 'tof8x8',
          data: {
            seq: delivered.depth % 256,
            xiaoMs: Math.round((time() - 1000) * 1000),
            t: time(),
            fovDeg: 60,
            distancesMm: Array(64).fill(500),
            status: Array(64).fill(5),
          },
        });
      }, 200),
    );
    await delay(3100);
    for (const timer of timers) clearInterval(timer);
    await delay(250);
    const latest = states.at(-1),
      scans = states.flatMap((s) => s.paintScans || []),
      sequences = scans.map((s) => s.seq);
    assert(latest?.rangeStats && states.length > 10, 'real brain must publish instrumented state');
    assert.deepEqual(latest.rangeInputStats.received, delivered);
    // Input slots deliberately keep the newest packet when delivery outpaces the
    // WebView tick. Account for that loss explicitly, including on a busy test host.
    for (const key of ['lidar', 'perimeter', 'depth'])
      assert.equal(
        latest.rangeStats[key] + latest.rangeInputStats.overwritten[key] + latest.rangeInputStats.rejected[key],
        delivered[key],
        JSON.stringify({ delivered, mapped: latest.rangeStats, input: latest.rangeInputStats }),
      );
    assert(
      Object.values(latest.rangeInputStats.rejected).every((n) => n === 0),
      JSON.stringify(latest.rangeInputStats),
    );
    assert.equal(sequences.length, new Set(sequences).size, 'no published observation repeats');
    assert.equal(scans.length, latest.paintStreamStats.collected, 'all collected observations reach publications');
    const sources = new Set();
    for (const scan of scans) {
      assert(scan.ageMs <= 250 && Number.isFinite(scan.sensorTimeMs));
      for (let i = 4; i < scan.points.length; i += 5) sources.add(scan.points[i]);
    }
    assert.deepEqual([...sources].sort(), [0, 1, 2]);
    assert(Math.max(...wire) < 300000, 'publication has a bounded payload');
    operator.send(JSON.stringify({ type: 'brain_cmd', cmd: 'stitch' }));
    await page.waitForFunction((epoch) => window.__BRAIN__.st.mapFrame !== epoch, latest.mapFrame);
    await delay(200);
    assert(
      states.at(-1).mapFrame !== latest.mapFrame && states.at(-1).paintScans.length === 0,
      'stitch must not replay a pre-correction cloud',
    );
    operator.send(JSON.stringify({ type: 'brain_cmd', cmd: 'reset' }));
    await page.waitForFunction(() => window.__BRAIN__.vslam.rangeStats.frames === 0);
    await delay(200);
    assert.equal(states.at(-1).paintScans.length, 0, 'reset must not repaint the last measurement');
    imu();
    send({
      type: 'tof8x8',
      data: {
        seq: 99,
        xiaoMs: 99999,
        t: time(),
        fovDeg: 60,
        distancesMm: Array(64).fill(500),
        status: Array(64).fill(5),
      },
    });
    await page.waitForFunction(() => window.__BRAIN__.vslam.rangeStats.depth === 1);
    await delay(200);
    const afterReset = states.filter((s) => s.mapFrame === states.at(-1).mapFrame).flatMap((s) => s.paintScans);
    assert.equal(afterReset.length, 1);
    assert(afterReset[0].seq > Math.max(...sequences), 'fresh observations resume with a new sequence');
    // Deliberate overload: a burst must expose overwritten packets, not silently
    // claim that every packet was mapped or replay stale observations afterwards.
    for (let i = 0; i < 100; i++)
      send({ type: 'ble_telemetry', data: { escPwmUs: 1500, servoPwmUs: 1500, leftCm: 12, rightCm: 14, rearCm: 16 } });
    await page.waitForFunction(() => window.__BRAIN__.st.rangeInput.received.perimeter === 100);
    await delay(250);
    const burst = states.at(-1);
    assert.equal(burst.rangeStats.perimeter + burst.rangeInputStats.overwritten.perimeter, 100);
    assert(burst.rangeInputStats.overwritten.perimeter > 0);
    assert.equal(burst.rangeInputStats.rejected.perimeter, 0);
    assert.deepEqual(errors, []);
    console.log(
      'PASS isolated phone range pipeline',
      JSON.stringify({
        delivered,
        mapped: latest.rangeStats,
        input: latest.rangeInputStats,
        paint: latest.paintStreamStats,
        publications: states.length,
        maxStateBytes: Math.max(...wire),
        resetResume: true,
        burst: { mapped: burst.rangeStats.perimeter, overwritten: burst.rangeInputStats.overwritten.perimeter },
      }),
    );
  } finally {
    for (const timer of timers) clearInterval(timer);
    phone?.close();
    operator?.close();
    await browser?.close();
    await server.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
