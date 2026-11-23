const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
(async () => {
  const { SimSensorStream } = await import(pathToFileURL(path.resolve(__dirname, '../public/js/sim-sensors.js')));
  const world = {
    vehicle: { x: 0, y: 0, z: 0, theta: 0, pitch: 0, roll: 0 },
    sampleD500Lidar360: (n, first = 0, last = n) =>
      Array.from({ length: last - first }, (_, k) => ({
        relAngle: ((k + first) / n) * 2 * Math.PI - Math.PI,
        distM: 2,
        hit: true,
        mountZ: 0.1,
        worldZ: 0.1,
      })),
    samplePerimeterToF3: () => Object.fromEntries(['left', 'right', 'rear'].map((k) => [k, { distM: 1, hit: true }])),
    sampleToFGrid8x8: () => Array.from({ length: 64 }, (_, i) => ({ row: i >> 3, col: i % 8, distM: 1 })),
  };
  const config = { d500Lidar360: true, tof400c3x: true, frontTof8x8: true };
  const stream = new SimSensorStream(world, { noise: false });
  let freshL = 0,
    freshD = 0,
    freshP = 0;
  for (let i = 0; i < 120; i++) {
    const t = i / 60,
      s = stream.sample(t, config);
    freshL += Boolean(s.d500Scan);
    freshD += Boolean(s.tofZones);
    freshP += Boolean(s.perimeterToF);
    stream.observe(t, 0, 0);
    assert(!stream.sample(t, config).fresh, 'same instant must not produce duplicate measurements');
  }
  assert.deepEqual([freshL, freshD, freshP], [20, 10, 40]);
  assert(stream.poses.length <= 33 && stream.motion.s.length < 130, 'histories stay bounded');
  assert.equal(stream.stats.partial, 0, 'complete uniform scan remains complete');
  const before = { ...stream.stats };
  stream.sample(2.4, config); // Skips missed slots; does not invent a burst of old samples.
  assert.equal(stream.stats.lidar - before.lidar, 1);
  stream.reset();
  assert.equal(stream.motion.s.length, 0);
  assert.equal(stream.poses.length, 0);
  assert(!stream.sample(0, { ...config, d500Lidar360: false, frontTof8x8: false, tof400c3x: false }).fresh);
  assert(stream.perimeter, 'physical reflex sensors remain available with mapping disabled');
  const a = new SimSensorStream(world),
    b = new SimSensorStream(world);
  assert.deepEqual(a.sample(0, config), b.sample(0, config), 'independent streams have reproducible local noise');
  console.log(
    'PASS sensor cadence, repeated frames, dropped intervals, disabled sensors, bounded histories and reproducible noise',
  );
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
