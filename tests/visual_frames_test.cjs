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
  const delayed = new VisualFrames(),
    samples = [];
  for (let i = 0; i <= 10; i++) {
    const t = 10 + i * 0.02,
      available = i === 5 || i === 10;
    const f = delayed.take(
      available,
      true,
      { t, gyro: { z: 0 } },
      0.02,
      0,
      available ? { id: i, clock: 'sensor', timeMs: (t - 0.05) * 1000, ageMs: 50 } : null,
      { pitch: i * 0.01, roll: -i * 0.004 },
    );
    if (f.fresh) samples.push(f);
  }
  assert(Math.abs(samples[0].attitude.pitch - 0.025) < 1e-10);
  assert(Math.abs(samples[1].previousAttitude.pitch - 0.025) < 1e-10);
  assert(Math.abs(samples[1].attitude.pitch - 0.075) < 1e-10);
  assert(Math.abs(samples[1].attitude.roll + 0.03) < 1e-10);
  const ordered = new VisualFrames();
  const take = (id, timeMs, imuT = 20.15, ageMs = 0) => ordered.take(true, true,
    {t:imuT,gyro:{z:0}}, .02, 0, {id,timeMs,clock:'sensor',ageMs});
  assert(take(1,20000).fresh);
  assert(take(2,20100).fresh);
  assert(!take(1,20000).fresh, 'nonconsecutive replay must not reseed KLT');
  assert(!take(3,20050).fresh, 'different IDs cannot move exposure time backwards');
  assert(!take(4,20900,20.15,-750).fresh, 'future stamp must not advance the watermark');
  assert(take(5,20150).fresh, 'valid images resume after a bad future stamp');
  ordered.take(true,false,{t:20.16,gyro:{z:0}},.02,0);
  assert(!take(6,20100,20.17).fresh, 'camera toggle cannot legitimize an older exposure');
  assert(take(1,1000,1).fresh, 'IMU clock restart permits a new exposure epoch');
  assert.equal(ordered.stats.outOfOrder,3);
  console.log(
    'PASS visual observations: 15 Hz on 60 Hz control, duplicate suppression, exposure intervals, integrated yaw, stale/missing frames and reseeding',
  );
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
