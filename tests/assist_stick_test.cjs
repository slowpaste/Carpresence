// Assisted driving without "Hold speed": the stick's throttle goes through untouched in the open
// (same feel as unassisted), and is only cut for obstacles: near a wall it is down to a creep
// (no hard stop: full stick can still nose up to it, gently).
const assert = require('node:assert/strict');
(async () => {
  const { AssistDriver, intentFromStick, ASSIST } = await import('../public/js/assist.js');
  const { speedForThrottle } = await import('../public/js/navigation.js');
  const crawl = true;

  // 1. Open space: throttle = stick, every tick, whatever the (noisy, lagging) speed reads
  let a = new AssistDriver();
  for (const s of [0.1, 0.3, 0.6, 1]) {
    for (let i = 0; i < 30; i++) {
      const o = a.step(intentFromStick(0, s, crawl), { vMeas: (Math.random() - 0.5) * 0.3, dt: 0.033, points: [] });
      assert.equal(o.throttle, s, `stick ${s} passes through`);
      assert(!o.limited);
    }
  }
  const r = a.step(intentFromStick(0, -0.5, crawl), { dt: 0.033, points: [] });
  assert.equal(r.throttle, -0.5, 'reverse too');

  // 2. Wall ahead: drive at it at full stick with a lagging truck (ESC curve, 0.15 s response,
  //    0.12 s command delay, pose 10 Hz) and check it is down to a creep by the time it gets
  //    close (no hard stop), without flicker while far
  const runWall = (hold, push = 1) => {
    a = new AssistDriver();
    const dt = 0.033, wall = 0.9, delay = Math.round(0.12 / dt);
    let x = 0, v = 0, q = [], flick = 0, lastThr = null, poseX = 0, poseT = 0, minGap = Infinity, vClose = null, vTop = 0;
    for (let t = 0; t < 8; t += dt) {
      if (t - poseT >= 0.1) { poseX = x; poseT = t; }
      const pts = []; for (let y = -0.2; y <= 0.2; y += 0.02) pts.push([wall - poseX, y]);
      const o = a.step(intentFromStick(0, push, crawl, undefined, hold), { pose: { x: poseX, y: 0, theta: 0 }, vMeas: v, points: pts, crawl, dt });
      if (wall - x > 0.5 && lastThr !== null && Math.abs(o.throttle - lastThr) > 0.25) flick++;
      lastThr = o.throttle;
      q.push(o.throttle);
      const thr = q.length > delay ? q.shift() : 0;
      const vT = thr === 0 ? 0 : speedForThrottle(thr, crawl);
      v += (vT - v) * (1 - Math.exp(-dt / 0.15)) - (thr === 0 ? Math.sign(v) * Math.min(Math.abs(v), 0.8 * dt) : 0);
      x += v * dt;
      minGap = Math.min(minGap, wall - x - 0.085);   // body front ≈ 8.5 cm ahead of the origin
      vTop = Math.max(vTop, v);
      if (vClose === null && wall - x - 0.085 < 0.02) vClose = v;
    }
    return { flick, minGap: +minGap.toFixed(3), vClose: vClose === null ? 0 : +vClose.toFixed(3), vTop: +vTop.toFixed(3) };
  };
  const stick = runWall(false), hold = runWall(true), light = runWall(false, 0.2);
  assert(stick.vTop > 0.15, `full speed while far: ${stick.vTop}`);
  assert(stick.vClose <= ASSIST.creep * 1.6, `stick mode is down to a creep near the wall: ${stick.vClose}`);
  assert.equal(stick.flick, 0, 'no throttle flicker while the wall is far');
  assert(hold.vClose <= ASSIST.creep * 1.6, `hold mode too: ${hold.vClose}`);
  // A light touch gets proportionally less of the creep (and a released stick, none)
  assert(light.vClose <= ASSIST.creep * 0.6, `a light push creeps slower: ${light.vClose}`);

  // 3. A learned ESC curve that isn't straight (dips, unlearned gaps): a slow squeeze still comes
  //    out exactly as squeezed, in Crawl and Full (the linear speed estimate never caps it)
  const { SpeedCurve } = await import('../public/js/speed-curve.js');
  const { DEFAULT_VEHICLE } = await import('../public/js/navigation.js');
  const bumpy = SpeedCurve.fromJSON({ v: 1, binUs: 20, samples: 6000, r: [],
    f: [[0, 0], [0.0036, 2], [0.007, 16], [0.008, 6], [0.019, 36], [0.023, 40], [0.04, 40], [0.065, 40], [0.128, 40], [0.163, 40], [0.222, 40], [0.185, 40], [0, 0], [0, 0], [0, 0], [0.27, 0.07], [0.25, 2.8], [0.22, 0.07], [0.30, 0.8], [0.30, 0.2], [0, 0], [0, 0], [0, 0], [0, 0], [0.387, 22]] });
  const veh = { ...DEFAULT_VEHICLE, speedCurve: bumpy };
  for (const cr of [true, false]) {
    const d = new AssistDriver(veh);
    for (let i = 30; i <= 600; i++) {
      const t = i / 600, o = d.step(intentFromStick(0, t, cr, veh), { vMeas: 0.1, points: [[1.0, 0.3], [1.0, -0.3]], crawl: cr, dt: 1 / 30 });
      assert(Math.abs(o.throttle - t) < 1e-9, `${cr ? 'crawl' : 'full'}: trigger ${t.toFixed(3)} came out ${o.throttle}`);
    }
  }

  // 4. Throttle response: both mappings rise smoothly and reach full; 'even' spreads the speed
  //    (crawl: the middle of the travel gives a real share of the top speed, not 2 %)
  const { shapeThrottle } = await import('../public/js/navigation.js');
  const { mapThrottleToUs } = await import('../public/js/protocol.js');
  for (const cr of [true, false]) for (const mode of ['even', 'linear']) {
    let prev = 1500;
    for (let i = 1; i <= 1000; i++) {
      const us = mapThrottleToUs(Math.round(shapeThrottle(i / 1000, cr, veh, mode) * 1000), cr);
      assert(us >= prev && us - prev <= 4, `${mode} ${cr ? 'crawl' : 'full'}: smooth at ${i / 10}% (${prev} → ${us} µs)`);
      prev = us;
    }
    assert.equal(prev, cr ? 1725 : 2000, `${mode}: full travel reaches the top`);
    assert.equal(shapeThrottle(-1, cr, veh, mode), -1);
  }
  const mid = bumpy.speed(mapThrottleToUs(Math.round(shapeThrottle(0.5, true, veh, 'even') * 1000), true)) / bumpy.speed(1725);
  assert(mid > 0.2 && mid < 0.45, `crawl, even: half the travel gives ${Math.round(mid * 100)}% of the top speed`);

  console.log('PASS assisted stick mode: throttle passes through in the open, capped only for obstacles, down to a creep near them', { stick, hold });
})().catch((e) => { console.error(e); process.exitCode = 1; });
