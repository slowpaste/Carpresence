// Traversability memory: driving over something makes it less feared next time (a fall clears the
// map, so anything remembered was got over), eased less the harder it was, scaled by
// how the pass went; jolts the inputs explain don't count; new things get no discount.
const assert = require('node:assert/strict');
(async () => {
  const { PassScorer, TraverseMemory, bodyQuery, ImuShake } = await import('../public/js/traverse.js');
  const { speedForThrottle, DEFAULT_VEHICLE } = await import('../public/js/navigation.js');
  const { AssistDriver, intentFromStick } = await import('../public/js/assist.js');
  const veh = DEFAULT_VEHICLE, crawl = true, dt = 0.033, calm = { vert: 0.3, roll: 0.1, pitch: 0.1, lon: 0 };

  // 1. Scoring
  const drive = (n, f) => { const s = new PassScorer(); let r; let v = 0; for (let i = 0; i < n; i++) r = s.step({ dt, ...f(i, v, (x) => (v = x)) }); return r; };
  const thr = 0.6, vGood = speedForThrottle(thr, crawl, veh);
  const smooth = drive(90, () => ({ cmd: { steering: 0, throttle: thr }, v: vGood, crawl, veh, shake: calm, att: { pitch: 0.05, roll: 0 } }));
  assert(smooth.q > 0.9, `smooth, effortless driving scores high: ${JSON.stringify(smooth)}`);
  const stall = drive(90, () => ({ cmd: { steering: 0, throttle: thr }, v: 0.01, crawl, veh, shake: calm, att: {} }));
  assert(stall.q < -0.3, `a stall scores against: ${JSON.stringify(stall)}`);
  const hard = drive(90, () => ({ cmd: { steering: 0, throttle: thr }, v: vGood * 0.6, crawl, veh, shake: calm, att: {} }));
  assert(hard.q > stall.q && hard.q < smooth.q - 0.3, `slow going (resistance) is in between: ${hard.q}`);
  const bump = drive(90, (i) => ({ cmd: { steering: 0, throttle: thr }, v: vGood, crawl, veh, shake: i === 89 ? { vert: 5, roll: 0.1, pitch: 0.1, lon: 0 } : calm, att: {} }));
  assert(bump.q < 0, `a hard vertical knock scores against: ${JSON.stringify(bump)}`);
  const tilt = drive(90, () => ({ cmd: { steering: 0, throttle: thr }, v: vGood, crawl, veh, shake: calm, att: { pitch: 0.5, roll: 0 } }));
  assert(tilt.q < smooth.q - 0.5, `tilting near the limit scores lower: ${tilt.q}`);

  // Jolty input: a throttle stab from standstill. The forward lurch it causes is explained by the
  // input (predicted through the response model) and doesn't count; the same lurch with a steady
  // input does.
  const lurch = (stab) => {
    const s = new PassScorer(), twin = new PassScorer(); let worst = 1;
    for (let i = 0; i < 60; i++) {
      const cmd = { steering: 0, throttle: stab ? (i < 20 ? 0 : 1) : 0.5 };
      twin.step({ dt, cmd, v: twin.vExp, crawl, veh, shake: calm, att: {} });
      const felt = stab ? twin.aExpHf : (i === 20 || i === 21 ? 4 : 0);   // a knock-sized lurch with nothing to explain it
      const v = stab ? twin.vExp : speedForThrottle(0.5, crawl, veh);       // the truck responds as predicted
      const r = s.step({ dt, cmd, v, crawl, veh, shake: { vert: 0.3, roll: 0.1, pitch: Math.abs(felt) > 0.5 ? 0.4 : 0.1, lon: felt }, att: {} });
      if (i >= 20) worst = Math.min(worst, r.q);
    }
    return worst;
  };
  const stabbed = lurch(true), unexplained = lurch(false);
  assert(stabbed > 0.8, `a throttle stab's own lurch barely counts: ${stabbed}`);
  assert(stabbed > unexplained + 0.1, `less than the same lurch unexplained: ${stabbed} vs ${unexplained}`);

  // 2. Memory: a low obstacle seen ahead, then driven over
  const at = 0.5;                                     // world x of the bump, across y −0.03..0.03
  const bumpPts = []; for (let y = -0.03; y <= 0.0301; y += 0.015) bumpPts.push([at, y]);   // within the 7.2 cm track
  const run = (score, { seen = true, heading = 0, mem = new TraverseMemory(), t0 = 0 } = {}) => {
    let t = t0;
    for (let x = 0; x <= 1.0; x += 0.004, t += 0.04) {
      if (seen && x < at - 0.05) mem.observe(bumpPts, t);   // the lidar sees it on the way in
      mem.pass({ x, y: 0, theta: heading }, 1, 0.004, score, t, { speed: 0.1 });
    }
    return { mem, t };
  };
  const good = { q: 0.9, w: 1 };
  let { mem, t } = run(good);
  const fwd = mem.confidence(at, 0, 0, t + 1), back = mem.confidence(at, 0, Math.PI, t + 1);
  assert(fwd.c > 0.5, `driven over cleanly: confident it's traversable: ${fwd.c}`);
  assert(back.c < fwd.c && back.c > 0, `less sure the other way: ${back.c}`);
  assert(Math.abs(fwd.vPass - 0.1) < 0.02, `remembers the speed that worked: ${fwd.vPass}`);
  const weak = run({ q: 0.9, w: 0.4 }).mem.confidence(at, 0, 0, t + 1);
  assert(weak.c < fwd.c && weak.c > 0, `a less trustworthy pass (jerky input) counts less: ${weak.c}`);
  const two = run(good, { mem: run(good).mem, t0: t }); const twice = two.mem.confidence(at, 0, 0, two.t + 1);
  assert(twice.c > fwd.c, `two passes: more confident: ${twice.c} > ${fwd.c}`);
  const bad = run({ q: -0.8, w: 1 }).mem.confidence(at, 0, 0, t + 1);
  assert(bad.c > 0.3 && bad.diff > 0.8, `a rough pass: still got over it, but hard: c ${bad.c} diff ${bad.diff}`);
  assert(fwd.diff < 0.1, `a clean pass: easy: ${fwd.diff}`);
  const mixed = run({ q: -0.8, w: 1 }, { mem: run(good).mem, t0: t }).mem.confidence(at, 0, 0, 2 * t + 1);
  assert(mixed.c > fwd.c && mixed.diff > 0.3 && mixed.diff < 0.7, `a clean and a rough pass: surer, middling difficulty: c ${mixed.c} diff ${mixed.diff}`);
  // Driven through while empty, then something appears there: no discount for it
  const empty = run(good, { seen: false }).mem; empty.observe(bumpPts, t + 1);
  assert.equal(empty.confidence(at, 0, 0, t + 1.5).c, 0, 'a new thing where nothing was seen during the passes gets nothing');
  // The same bump seen again: still vouched for; something bigger reaching cells that were empty
  // during the passes, or beside the path: nothing
  const again = run(good).mem; for (let i = 0; i < 6; i++) again.observe(bumpPts, t + 1 + i * 0.1);
  assert(Math.abs(again.confidence(at, 0, 0, t + 1.6).c - fwd.c) < 0.05, 'seeing the same thing again keeps the confidence');
  const bigger = run(good).mem; bigger.observe([[at + 0.2, 0.12], [at, 0.14]], t + 1);
  assert.equal(bigger.confidence(at + 0.2, 0.12, 0, t + 1.2).c, 0, 'a part where nothing was during the passes: nothing');
  assert.equal(bigger.confidence(at, 0.14, 0, t + 1.2).c, 0, 'beside the driven path: nothing');
  // Fades back over hours
  assert(run(good).mem.confidence(at, 0, 0, t + 6 * 3600).c < fwd.c * 0.3, 'fades over hours');

  // 3. Assist: approaching that bump again
  const approach = (memory) => {
    const a = new AssistDriver(); let o;
    const pose = { x: at - 0.15, y: 0, theta: 0 };   // nose ~4 cm from it
    const pts = bumpPts.map(([x, y]) => [x - pose.x, y]);
    for (let i = 0; i < 40; i++) o = a.step(intentFromStick(0, 1, crawl), { pose, vMeas: 0.1, points: pts, crawl, dt, traverse: memory ? (dir) => bodyQuery(memory, pose, dir, t + 1) : null });
    return o;
  };
  const unknown = approach(null), proven = approach(mem), feared = approach(run({ q: -0.8, w: 1 }).mem), fresh = approach(empty);
  assert(proven.vAllowed > unknown.vAllowed * 1.3, `proven traversable: slows less: ${proven.vAllowed} vs ${unknown.vAllowed}`);
  assert(proven.vAllowed <= Math.max(0.1 * 1.15, 0.06) + 0.02, `but no faster than what worked: ${proven.vAllowed}`);
  assert(feared.vAllowed > unknown.vAllowed && feared.vAllowed < proven.vAllowed, `got over it roughly: eased, but less: ${feared.vAllowed} between ${unknown.vAllowed} and ${proven.vAllowed}`);
  assert(Math.abs(fresh.vAllowed - unknown.vAllowed) < 1e-9, `a new thing: same as unknown: ${fresh.vAllowed}`);
  assert(proven.trav > 0.5 && feared.trav > 0.3, 'reported');

  // 4. ImuShake: gravity and slow tilt drop out, a knock shows
  const sh = new ImuShake();
  for (let i = 0; i < 200; i++) sh.push({ t: i * 0.01, accel: { x: 0.5 * Math.sin(i / 100), y: 0, z: 9.81 }, gyro: { x: 0, y: 0, z: 0 } });
  const quiet = sh.take();
  sh.push({ t: 2.0, accel: { x: 0, y: 0, z: 14 }, gyro: { x: 0.8, y: 0, z: 0 } });
  const knock = sh.take();
  assert(quiet.vert < 0.2 && quiet.roll < 0.05, `steady: no shake ${JSON.stringify(quiet)}`);
  assert(knock.vert > 3 && knock.roll > 0.5, `a knock shows ${JSON.stringify(knock)}`);

  console.log('PASS traversability: pass scoring (effort, unexplained jolts, tilt), memory per direction, new things undiscounted, assist eases (less when hard)', { smooth: smooth.q, hard: hard.q, stall: stall.q, stabbed, unexplained, fwd: +fwd.c.toFixed(2), back: +back.c.toFixed(2), unknown: unknown.vAllowed, proven: proven.vAllowed, rough: feared.vAllowed });
})().catch((e) => { console.error(e); process.exitCode = 1; });
