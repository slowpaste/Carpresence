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
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const result = await page.evaluate(async () => {
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { SyntheticSCX30World } = await import('/js/sim-world.js');
      const { SimSensorStream } = await import('/js/sim-sensors.js');
      const { RangePaintStream } = await import('/js/range-paint-stream.js');
      const { LiveColourFeed } = await import('/js/live-colour.js');
      const sim = new SyntheticSCX30World(),
        slam = new MonocularIMUVSLAM(),
        stream = new SimSensorStream(sim),
        paint = new RangePaintStream();
      sim.sensorGeometry = 'mesh';
      slam.sensorConfig.nx1Camera = false;
      slam.sensorConfig.frontTof8x8 = true;
      const canvas = document.createElement('canvas');
      canvas.width = 160;
      canvas.height = 100;
      const published = [];
      let expected = 0;
      for (let i = 0; i < 120; i++) {
        const t = i / 60,
          step = sim.step(1500, 1500, 1 / 60, { crawlMode: true }),
          sensors = stream.sample(t, slam.sensorConfig),
          last = slam.rangeFrameId;
        slam.processFrame(canvas, step.imu, { v: 0, omega: 0 }, 1 / 60, sensors);
        stream.observe(t, 0, slam.pose.v);
        if (slam.rangeFrameId !== last && slam.lastScanWorld.length) expected++;
        paint.collect(slam, t * 1000, 100000 + t * 1000, 'map');
        if (i % 6 === 5) published.push(...paint.snapshot(slam, t * 1000, 'map'));
      }
      published.push(...paint.snapshot(slam, 2000, 'map'));
      const ingestion = {
        delivered: { ...stream.stats },
        mapped: { ...slam.rangeStats },
        expected,
        published: published.length,
        unique: new Set(published.map((s) => s.seq)).size,
      };
      // Independent frame/state delays. Every eligible range observation has a known sequence.
      const calls = [];
      let clears = 0;
      const feed = new LiveColourFeed({
        update: (frame, s, opts) => calls.push({ pose: s.pose, points: s.lastScanWorld, opts }),
        clear: () => clears++,
      });
      const image = document.createElement('canvas');
      image.width = 80;
      image.height = 50;
      const events = [];
      let seq = 0;
      const observations = [];
      for (let i = 0; i < 12; i++) {
        const sensorTimeMs = 900 + i * 100;
        const scans = [-70, -40, -10].map((offset) => {
          const batch = {
            seq: ++seq,
            sensorTimeMs: sensorTimeMs + offset,
            ageMs: -offset,
            points: [seq, 0, 0.1, 2, seq % 3],
          };
          observations.push(batch);
          return batch;
        });
        events.push({
          at: 500 + i * 100,
          kind: 'state',
          data: {
            sensorTimeMs,
            pose: { x: i * 0.01, y: 0, theta: 0 },
            attitude: { pitch: 0, roll: 0 },
            loopClosureCount: 0,
            mapFrame: 'a',
            mapRevision: 0,
            paintScans: [...scans, scans[0]],
            lastScanWorld: [999, 0, 0.1, 2, 0],
          },
        });
        if (i < 10)
          events.push({ at: 250 + i * 100, kind: 'frame', stamp: { seq: i, sensorMs: 950 + i * 100, exposure: true } });
      }
      events.sort((a, b) => a.at - b.at);
      let event = 0;
      for (let t = 0; t <= 3500; t += 10) {
        while (event < events.length && events[event].at <= t) {
          const e = events[event++];
          if (e.kind === 'state') feed.onState(e.at, e.data);
          else feed.onFrame(e.at, image, e.stamp);
        }
        feed.tick(t, { logOdds: new Float32Array(1) });
      }
      const painted = calls.flatMap((c) => c.points.filter((_, i) => i % 5 === 0));
      const eligible = observations
        .filter((s) =>
          Array.from({ length: 10 }, (_, i) => 950 + i * 100).some((t) => Math.abs(t - s.sensorTimeMs) <= 75),
        )
        .map((s) => s.seq);
      const poses = calls.every(
        (c) => Math.abs(c.pose.x - (Number(c.opts.frameId.split(':')[1]) - 900) * 0.0001) < 1e-9,
      );
      const before = feed.stats.scans;
      feed.onState(3600, {
        sensorTimeMs: 2100,
        pose: { x: 0, y: 0, theta: 0 },
        attitude: { pitch: 0, roll: 0 },
        loopClosureCount: 0,
        paintScans: [],
        lastScanWorld: [999, 0, 0.1, 2, 0],
      });
      const noLegacyReplay = feed.stats.scans === before,
        previousClears = clears;
      feed.onState(3700, {
        sensorTimeMs: 2200,
        pose: { x: 0, y: 0, theta: 0 },
        attitude: { pitch: 0, roll: 0 },
        loopClosureCount: 0,
        mapFrame: 'a',
        mapRevision: 1,
        paintScans: [],
      });
      return {
        ingestion,
        colour: {
          eligible,
          painted,
          poses,
          frames: calls.length,
          noLegacyReplay,
          revisionReset: clears === previousClears + 1 && feed.hist.length === 1 && feed.scans.length === 0,
        },
      };
    });
    for (const key of ['lidar', 'depth', 'perimeter'])
      assert.equal(result.ingestion.mapped[key], result.ingestion.delivered[key], JSON.stringify(result.ingestion));
    assert.equal(result.ingestion.published, result.ingestion.expected);
    assert.equal(result.ingestion.unique, result.ingestion.published);
    assert.deepEqual(
      result.colour.painted.slice().sort((a, b) => a - b),
      result.colour.eligible,
    );
    assert.equal(new Set(result.colour.painted).size, result.colour.painted.length);
    assert(result.colour.poses && result.colour.noLegacyReplay && result.colour.revisionReset);
    console.log('PASS fresh sensor ingestion, publication and exposure matching', JSON.stringify(result));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
