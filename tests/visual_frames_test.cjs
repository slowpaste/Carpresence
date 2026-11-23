const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
(async () => {
  const { VisualFrames } = await import(pathToFileURL(path.resolve(__dirname, '../public/js/visual-frames.js')));
  const frames = new VisualFrames(),
    observed = [];
  for (let i = 0; i < 60; i++) {
    const seq = Math.floor(i / 4),
      exposure = 100 + seq / 15;
    const f = frames.take(true, true, { t: 100 + i / 60, gyro: { z: 0.6 } }, 1 / 60, 0.1, {
      id: seq,
      clock: 'sensor',
      timeMs: exposure * 1000,
      ageMs: (i / 60 - seq / 15) * 1000,
    });
    if (f.fresh) observed.push(f);
  }
  assert.equal(observed.length, 15);
  assert.equal(frames.stats.repeated, 45);
  assert(observed[0].reset);
  for (const f of observed.slice(1)) {
    assert(!f.reset);
    assert(Math.abs(f.dt - 1 / 15) < 1e-10);
    assert(Math.abs(f.yaw - 0.5 / 15) < 1e-10);
  }
  assert(!frames.take(false, true, { t: 101, gyro: { z: 0.6 } }, 1 / 60, 0.1).fresh);
  assert(
    !frames.take(true, true, { t: 101.02, gyro: { z: 0.6 } }, 1 / 60, 0.1, {
      id: 16,
      timeMs: 100700,
      clock: 'sensor',
      ageMs: 320,
    }).fresh,
  );
  const resumed = frames.take(true, true, { t: 101.4, gyro: { z: 0.6 } }, 1 / 60, 0.1, {
    id: 17,
    timeMs: 101400,
    clock: 'sensor',
    ageMs: 0,
  });
  assert(resumed.reset, 'long gaps seed a new track set');
  const restarted = frames.take(true, true, { t: 1, gyro: { z: 0 } }, 1 / 60, 0, {
    id: 0,
    timeMs: 1000,
    clock: 'sensor',
    ageMs: 0,
  });
  assert(restarted.reset, 'sensor clock restart cannot inherit old feature motion');
  frames.take(true, false, { t: 1.02, gyro: { z: 0 } }, 1 / 60, 0);
  assert(
    frames.take(true, true, { t: 1.04, gyro: { z: 0 } }, 1 / 60, 0, { id: 0, timeMs: 1040, clock: 'sensor', ageMs: 0 })
      .reset,
  );
  console.log(
    'PASS visual observations: 15 Hz on 60 Hz control, duplicate suppression, exposure intervals, integrated yaw, stale/missing frames and reseeding',
  );
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
