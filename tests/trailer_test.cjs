// Trailer kinematics, reversing controller and pole tracking (public/js/trailer.js).
// The rig is simulated geometrically (hitch point dragging the trailer axle at a fixed distance),
// independent of the phiRate formula, with the servo lag and link delay of the real truck.
const assert = require('node:assert/strict');
(async () => {
  const T = await import('../public/js/trailer.js');
  const { TRAILER, HITCH_BEHIND_AXLE: hb } = T;
  const DEG = Math.PI / 180, L = TRAILER.axleM, W = 0.099, KMAX = TRAILER.turnLimit;   // the real truck turns no tighter (it scrubs)
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  // 1. steadyAngle inverts steadyCurvature
  for (const d of [-45, -20, -5, 0, 5, 20, 45]) assert(Math.abs(T.steadyAngle(T.steadyCurvature(d * DEG)) - d * DEG) < 1e-6);

  // Geometric rig: rear axle (x, y, θ); trailer axle dragged behind the hitch
  const rig = (phi) => {
    const r = { x: 0, y: 0, th: 0 };
    const hx = -hb, hy = 0, psi = -phi;
    r.tx = hx - L * Math.cos(psi); r.ty = hy - L * Math.sin(psi);
    return r;
  };
  const step = (r, k, ds) => {
    r.x += ds * Math.cos(r.th + k * ds / 2); r.y += ds * Math.sin(r.th + k * ds / 2); r.th += k * ds;
    const hx = r.x - hb * Math.cos(r.th), hy = r.y - hb * Math.sin(r.th);
    // The trailer axle moves only along the drawbar: project to keep |hitch − axle| = L
    const dx = hx - r.tx, dy = hy - r.ty, d = Math.hypot(dx, dy);
    r.tx = hx - (dx / d) * L; r.ty = hy - (dy / d) * L;
  };
  const phiOf = (r) => {
    const hx = r.x - hb * Math.cos(r.th), hy = r.y - hb * Math.sin(r.th);
    return wrap(r.th - Math.atan2(hy - r.ty, hx - r.tx));
  };

  // 2. phiRate matches the geometry, forward and reverse
  for (const [k, dir] of [[3, 1], [-4, 1], [0, 1], [2, -1], [-3, -1]]) {
    const r = rig(10 * DEG);
    let phi = 10 * DEG;
    for (let i = 0; i < 300; i++) { step(r, k, dir * 1e-4); phi += T.phiRate(phi, k) * dir * 1e-4; }
    assert(Math.abs(phi - phiOf(r)) < 2e-3, `phiRate k=${k} dir=${dir}: ${phi / DEG} vs ${phiOf(r) / DEG}`);
  }
  // Forward it settles at the steady angle; open-loop reversing folds up
  {
    const r = rig(0); for (let i = 0; i < 4000; i++) step(r, 3, 1e-4);
    assert(Math.abs(phiOf(r) - T.steadyAngle(3)) < 1 * DEG);
    const q = rig(2 * DEG); for (let i = 0; i < 3000; i++) step(q, 0, -1e-4);
    assert(Math.abs(phiOf(q)) > 15 * DEG, 'open-loop reversing should jackknife');
  }

  // 3. Closed-loop reversing with servo lag, link delay and the steering limit
  const reverse = (phi0, refK, { v = TRAILER.reverseSpeed, dist = 0.8, noise = 0.4 * DEG, seed = 1 } = {}) => {
    const r = rig(phi0);
    let kServo = 0; const dt = 0.01, tau = 0.08, delayN = 4; // 40 ms link
    const queue = Array(delayN).fill(0);
    let s = 0, worst = 0, measured = phi0, lastMeas = 0;
    let rnd = seed; const rand = () => ((rnd = (rnd * 16807) % 2147483647) / 2147483647 - 0.5) * 2;
    const out = [];
    while (s < dist) {
      const t = s / v;
      if (t - lastMeas >= 0.1) { measured = phiOf(r) + noise * rand(); lastMeas = t; } // 10 Hz lidar
      const kWant = Math.max(-KMAX, Math.min(KMAX, T.reverseSteerCurvature(measured, typeof refK === 'function' ? refK(s) : refK)));
      queue.push(kWant);
      kServo += (queue.shift() - kServo) * (1 - Math.exp(-dt / tau));
      step(r, kServo, -v * dt);
      s += v * dt;
      worst = Math.max(worst, Math.abs(phiOf(r)));
      out.push(phiOf(r));
    }
    return { phi: phiOf(r), worst, out };
  };
  // The widest ask (maxRefRad, 2° inside full lock's steady angle) holds, with 1° angle noise, and
  // centring the stick then straightens it in reverse, never reaching the point of no return
  const kWide = T.steadyCurvature(TRAILER.maxRefRad);
  let res;
  for (const seed of [1, 2, 3, 4, 5, 6, 7, 8]) {
    res = reverse(0, kWide, { dist: 0.8, seed, noise: 1 * DEG });
    assert(Math.abs(res.phi - TRAILER.maxRefRad) < 2.5 * DEG, `holds the widest ask: ${res.phi / DEG} vs ${TRAILER.maxRefRad / DEG}`);
    res = reverse(0, (s) => (s < 0.7 ? kWide : 0), { dist: 1.6, seed, noise: 1 * DEG });
    assert(Math.abs(res.phi) < 3 * DEG, `straightens from it: ${res.phi / DEG}`);
    assert(res.worst < TRAILER.jackknifeRad, `never past the point of no return: ${res.worst / DEG}`);
  }
  // A stubborn trailer (its solid axle scrubs: on the truck it held 11° with the wheels near
  // straight while asked for 21°): the model-only controller settles short; ReverseHold's integral,
  // which builds only while the trailer is stuck, gets there. On a trailer that follows the model
  // it never builds, so the widest ask still doesn't fold it.
  {
    const run = (plantL, useI, kReq, seed) => {
      const plant = { ...TRAILER, effL: plantL }, ctl = new T.ReverseHold();
      let phi = 0, kServo = 0, meas = 0, lastMeas = -1, s = 0, lastS = 0, worst = 0, rnd = seed;
      const rand = () => ((rnd = (rnd * 16807) % 2147483647) / 2147483647 - 0.5) * 2;
      const dt = 0.01, v = 0.1, q = Array(4).fill(0);
      while (s < 1.5) {
        if (s / v - lastMeas >= 0.1) { meas = phi + 1 * DEG * rand(); lastMeas = s / v; }
        const k = useI ? ctl.step(meas, kReq, s - lastS) : T.reverseSteerCurvature(meas, kReq); lastS = s;
        q.push(Math.max(-KMAX, Math.min(KMAX, k)));
        kServo += (q.shift() - kServo) * (1 - Math.exp(-dt / 0.08));
        phi += T.phiRate(phi, kServo, plant) * (-v * dt); s += v * dt; worst = Math.max(worst, Math.abs(phi));
      }
      return { phi, worst };
    };
    const want = TRAILER.maxRefRad;
    for (const seed of [1, 2, 3]) {
      const p = run(0.4, false, kWide, seed), pi = run(0.4, true, kWide, seed), ideal = run(TRAILER.axleM, true, kWide, seed);
      assert(p.phi < want - 6 * DEG, `model-only settles short on a stubborn trailer: ${p.phi / DEG}`);
      assert(Math.abs(pi.phi - want) < 2 * DEG, `the integral gets it there: ${pi.phi / DEG} vs ${want / DEG}`);
      assert(Math.abs(ideal.phi - want) < 2 * DEG && ideal.worst < TRAILER.jackknifeRad, `an ideal trailer still holds, never folds: ${ideal.phi / DEG}, worst ${ideal.worst / DEG}`);
    }
  }
  // Straight back from a wide angle with the wheels straight (the worst start): straightens
  res = reverse(TRAILER.jackknifeRad - 4 * DEG, 0, { dist: 1.2 });
  assert(Math.abs(res.phi) < 2 * DEG, `straightens: ${res.phi / DEG}`);
  // Past the angle full lock can only hold: it folds whatever the steering (why it's the limit)
  res = reverse(T.steadyAngle(TRAILER.turnLimit) + 3 * DEG, 0, { dist: 0.5 });
  assert(Math.abs(res.phi) > T.steadyAngle(TRAILER.turnLimit) + 5 * DEG, `unrecoverable past the steady full-lock angle: ${res.phi / DEG}`);
  // Holding a turn: settles at the steady angle of the request
  const kTurn = 0.6 * T.maxReverseCurvature();
  res = reverse(0, kTurn);
  assert(Math.abs(res.phi - T.steadyAngle(kTurn)) < 2 * DEG, `holds a turn: ${res.phi / DEG} vs ${T.steadyAngle(kTurn) / DEG}`);
  // Full-stick request is limited to maxRefRad, inside the jackknife angle
  res = reverse(0, -50);
  assert(Math.abs(Math.abs(res.phi) - TRAILER.maxRefRad) < 2 * DEG && res.worst < TRAILER.jackknifeRad, `full stick: ${res.phi / DEG}`);
  // Stick swung side to side
  res = reverse(0, (s) => (Math.floor(s / 0.25) % 2 ? 1 : -1) * 0.8 * T.maxReverseCurvature(), { dist: 1.2 });
  assert(res.worst < TRAILER.jackknifeRad, `swinging the stick: worst ${res.worst / DEG}`);
  // Faster than the cap still holds
  res = reverse(15 * DEG, 0, { v: 0.2 });
  assert(Math.abs(res.phi) < 3 * DEG && res.worst < 30 * DEG, `at 0.2 m/s: ${res.phi / DEG}`);

  // propagatePhi: forward follows the kinematics, reverse settles to the steady angle
  assert(Math.abs(T.propagatePhi(0, 3, 0.4) - T.steadyAngle(3)) < 1 * DEG);
  assert(Math.abs(T.propagatePhi(20 * DEG, 0, -0.4)) < 1 * DEG);

  // 4. Footprint: box distance and circles
  assert(T.trailerBoxDistance(TRAILER.hitchX - 0.08, 0, 0) < 0, 'centre of the trailer is inside');
  assert(T.trailerBoxDistance(TRAILER.hitchX - 0.08, 0.2, 0) > 0.1);
  // Swung 30° left, a point to the truck's left behind it is inside; the mirror point is not
  const mid = (TRAILER.box.from + TRAILER.box.to) / 2;
  const px = TRAILER.hitchX - mid * Math.cos(30 * DEG), py = mid * Math.sin(30 * DEG);
  assert(T.trailerBoxDistance(px, py, 30 * DEG) < 0 && T.trailerBoxDistance(px, -py, 30 * DEG) > 0);
  const cs = T.trailerCircles(0, 0, 0, 30 * DEG);
  assert(cs.every((c) => c.y > 0 && c.x < TRAILER.hitchX));

  // 5. Pole tracking from synthetic lidar turns: a 10 mm pole 120 mm from the hitch, on a corner
  const LIDAR_X = -0.029;
  const turn = (phi, { zero = -15 * DEG, wall = 0.6 } = {}) => {
    const R = 0.12, b = zero + phi;
    const pole = { x: TRAILER.hitchX - R * Math.cos(b), y: R * Math.sin(b), r: 0.005 };
    const rays = [];
    for (let i = 0; i < 500; i++) {
      const a = -Math.PI + (i / 500) * 2 * Math.PI; // includes the ±180° seam
      const ux = Math.cos(a), uy = Math.sin(a);
      // Ray from the lidar against the pole (circle) and a wall
      const ox = LIDAR_X - pole.x, oy = -pole.y;
      const B = ox * ux + oy * uy, C = ox * ox + oy * oy - pole.r * pole.r, D = B * B - C;
      let d = D >= 0 ? -B - Math.sqrt(D) : Infinity;
      if (!(d > 0)) d = wall;
      rays.push({ relAngle: a, distM: d, hit: true });
    }
    return rays;
  };
  const tr = new T.TrailerTracker();
  let t = 0;
  tr.update(turn(0), t);
  assert(tr.pole && tr.phi === null, 'sees the pole before the zero is known');
  assert(tr.setStraight(t), 'zero from "straight now"');
  for (const d of [0, 10, 20, -20, -35, 35, 0]) {
    for (let i = 0; i < 4; i++) { t += 0.1; tr.update(turn(d * DEG), t); }
    assert(Math.abs(tr.phi - d * DEG) < 0.5 * DEG, `tracks ${d}°: ${tr.phi / DEG}`);
  }
  assert(Math.abs(tr.radius - 0.12) < 0.01, `pole distance learned: ${tr.radius}`);
  // The pole's points are left out of mapping; the wall isn't
  const rays = turn(10 * DEG);
  t += 0.1;
  const drop = tr.update(rays, t);
  assert(drop.size >= 2 && drop.size < 20, `masks the pole: ${drop.size}`);
  // A pole straight behind the lidar (on the ±180° seam) is one pole, not two
  const t2 = new T.TrailerTracker();
  t2.update(turn(15 * DEG, { zero: 0 }), 0); t2.setStraight(0);
  t2.update(turn(15 * DEG, { zero: 0 }), 0.1);
  assert(Math.abs(t2.phi) < 0.5 * DEG);

  // Misreads: with travel reported, a jump the truck couldn't have swung the trailer through is held
  // off (standing still: not at all); a second pole-like thing at another distance from the hitch
  // isn't followed; a jump seen steadily (~1.3 s) is taken
  const t4 = new T.TrailerTracker();
  let t4s = 0;
  t4.addTravel(0); t4.update(turn(0), t4s); t4.setStraight(t4s);
  for (let i = 0; i < 20; i++) {
    t4s += 0.1; t4.addTravel(0);
    t4.update(turn(i % 2 ? 9 * DEG : 0), t4s);   // flickers between two readings, standing still
    assert(Math.abs(t4.phi) < 0.5 * DEG, `standing still, a 9° flicker is held off: ${t4.phi / DEG}`);
  }
  for (let i = 0; i < 4; i++) { t4s += 0.1; t4.addTravel(0.03); t4.update(turn((i + 1) * 5 * DEG), t4s); }
  assert(Math.abs(t4.phi - 20 * DEG) < 0.5 * DEG, `driving, it follows a real swing: ${t4.phi / DEG}`);
  for (let i = 0; i < 15; i++) { t4s += 0.1; t4.addTravel(0); t4.update(turn(-30 * DEG), t4s); }
  assert(Math.abs(t4.phi + 30 * DEG) < 0.5 * DEG, `a jump seen steadily (~1.3 s) is taken: ${t4.phi / DEG}`);
  assert(t4.debug && Array.isArray(t4.debug.cands), 'reports its candidates');

  // Zero learning: forward and straight for 35 cm
  const t3 = new T.TrailerTracker();
  let tt = 0, learned = false;
  for (let i = 0; i < 60 && !learned; i++) { tt += 0.1; t3.update(turn(0), tt); learned = t3.learnStraight(0.01, 0, tt); }
  assert(learned && Math.abs(t3.zero + 15 * DEG) < 0.5 * DEG, `learns the zero: ${t3.zero / DEG}`);

  // 5b. Learning how it really swings (its solid axle scrubs): a trailer behaving like a 20 cm one,
  // driven through turns both ways and backed a little, angle read with 1° noise every 0.1 s
  for (const trueL of [0.2, TRAILER.axleM]) {
    const sim = { ...TRAILER, effL: trueL }, learn = new T.TrailerResponse();
    let phi = 0, seen = 0, seed = 7;
    const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647 - 0.5);
    for (let i = 0; i < 6000; i++) {
      const t = i * 0.02, v = (i % 1500) < 1300 ? 0.25 : -0.12;          // mostly forward, some reversing
      const k = v > 0 ? 2.5 * Math.sin(t * 0.6) : 0.5 * Math.sin(t);        // turns left and right
      const ds = v * 0.02;
      phi = v > 0 ? T.propagatePhi(phi, k, ds, sim) : phi + T.phiRate(phi, k, sim) * ds;
      if (i % 5 === 0) seen = phi + rnd() * 2 * DEG;                        // 10 Hz sightings, ±1°
      learn.step(seen, ds, k);
    }
    assert(learn.L !== null && Math.abs(learn.L - trueL) / trueL < 0.25, `learns how the trailer swings: ${learn.L} vs ${trueL}`);
  }
  // Using it: the angle settles more slowly, and the reversing limits follow
  const slow = { ...TRAILER, effL: 0.2 };
  assert(Math.abs(T.propagatePhi(20 * DEG, 0, 0.1, slow)) > Math.abs(T.propagatePhi(20 * DEG, 0, 0.1)), 'a scrubbing trailer straightens more slowly');

  // 5c. The trailer's own back end, as the lidar saw it on the truck (body-frame x, y at the angle
  // then): assist kept stopping for these. They must fall inside the outline the scan masks
  for (const [x, y, phiDeg] of [[-0.18, -0.118, -42.9], [-0.212, -0.114, -39.4], [-0.239, -0.071, -24.8],
    [-0.166, -0.133, -56.6], [-0.111, -0.163, -75.7], [-0.234, -0.042, -13.6], [-0.233, -0.123, -42.4]]) {
    assert(T.trailerBoxDistance(x, y, phiDeg * DEG) < 0.01, `own return masked: ${x},${y} at ${phiDeg}°: ${T.trailerBoxDistance(x, y, phiDeg * DEG)}`);
  }

  // 6. Jackknife watch: the ToF counts only after it has seen the trailer
  const jw = new T.JackknifeWatch();
  jw.onToF(null); assert(!jw.state(0, true).jackknife, 'nothing fitted: no ToF alarm');
  jw.onToF(0.05); jw.onToF(0.15);
  assert(jw.state(0, true).byToF && !jw.state(0, true).jackknife, 'the rear sensor losing it is a warning, not a jackknife');
  jw.onToF(0.06);
  assert(!jw.state(10 * DEG, true).jackknife && jw.state(45 * DEG, true).byAngle);

  // 7. Assisted driving with the trailer
  const { AssistDriver, intentFromStick } = await import('../public/js/assist.js');
  const curvatureForSteeringT = (await import('../public/js/navigation.js')).curvatureForSteering;
  const as = new AssistDriver();
  const back = intentFromStick(0, -0.8, true), fwd = intentFromStick(0, 0.8, true);
  // Past the controllable angle, or no angle: a warning, and the stick has the wheels (slower without an angle)
  const steerBack = intentFromStick(0.7, -0.8, true);
  let o; for (let i = 0; i < 30; i++) o = as.step(steerBack, { trailer: { phi: 30 * DEG, fresh: true, jackknife: true }, dt: 0.033 });
  assert(o.throttle < 0 && o.trailerHold === 'jackknife', 'reversing still allowed past the limit, with the warning');
  assert(Math.abs(o.steering - 0.7) < 0.05, `the stick steers directly: ${o.steering}`);
  o = as.step(fwd, { trailer: { phi: 45 * DEG, fresh: true, jackknife: true } });
  assert(o.throttle > 0, 'forward allowed to straighten it');
  for (let i = 0; i < 30; i++) o = as.step(back, { trailer: { phi: 0, fresh: false, jackknife: false }, dt: 0.033 });
  assert(o.throttle < 0 && o.trailerHold === 'no-angle', 'no angle: reversing allowed with the warning');
  assert(o.vAllowed <= TRAILER.reverseSpeed * 0.6 + 1e-9, 'and slower');
  // Full stick stays assisted (assist off is its own button): the controller still steers
  const hard = intentFromStick(1, -0.8, true);
  for (let i = 0; i < 30; i++) o = as.step(hard, { trailer: { phi: 5 * DEG, fresh: true, jackknife: false }, dt: 0.033 });
  assert(!o.trailerHold && o.throttle < 0 && Math.abs(o.steering - 1) > 0.02, `full stick is still assisted: ${o.trailerHold} ${o.steering}`);
  // The stick's whole travel, eased out: at the trailer angle each stick position asks for
  // (half stick 75% of the widest, full stick the widest), assist just holds it there (steering =
  // that angle's steady curve)
  for (const st of [0.2, 0.5, 1]) {
    const want = -TRAILER.maxRefRad * (1 - (1 - st) ** 2);     // steering right: trailer to the right (−)
    o = as.step(intentFromStick(st, -0.8, true), { trailer: { phi: want, fresh: true, jackknife: false }, dt: 0.033 });
    const kHeld = curvatureForSteeringT(o.steering), kWant = T.steadyCurvature(want);
    assert(!o.trailerHold && Math.abs(kHeld - kWant) < 0.08, `stick ${st} asks for ${(want / DEG).toFixed(1)}°: k ${kHeld.toFixed(2)} vs ${kWant.toFixed(2)}`);
  }
  // Folding, a post the trailer will swing into counts (plain kinematics), one it swings away from doesn't
  {
    const k = curvatureForSteeringT(0.95);
    const into = [];
    for (let a = 0; a < 6.28; a += 0.4) into.push([-0.3 + 0.015 * Math.cos(a), -Math.sign(k) * 0.1 + 0.015 * Math.sin(a)]);
    const { freeDistance: fd } = await import('../public/js/proximity.js');
    const freeFold = fd(into, k, -1, 0.3, 0.02, 0.01, { phi: 0, open: true });
    const freeHeld = fd(into, k, -1, 0.3, 0.02, 0.01, { phi: 0, kRef: k });
    assert(freeFold < 0.1 && freeHeld > 0.25, `the folding trailer's own sweep is checked: fold ${freeFold}, held ${freeHeld}`);
  }
  // Trailer swung left (+), stick straight back: steer so the trailer comes back (truck curvature +)
  o = as.step(back, { trailer: { phi: 15 * DEG, fresh: true, jackknife: false } });
  const { curvatureForSteering } = await import('../public/js/navigation.js');
  assert(o.throttle < 0 && curvatureForSteering(o.steering) > 0, `steers to straighten: k=${curvatureForSteering(o.steering)}`);
  // A wall right behind the trailer (but clear of the truck): within a few ticks it is down to the
  // creep (no hard stop; a light push gets less), without the trailer that point is clear
  const behind = [[TRAILER.hitchX - TRAILER.box.to - 0.02, 0]];
  { const a1 = new AssistDriver(), a2 = new AssistDriver(), a3 = new AssistDriver(); let o1, o2, o3;
    for (let i = 0; i < 20; i++) {
      o1 = a1.step(back, { trailer: { phi: 0, fresh: true, jackknife: false }, points: behind, dt: 0.033 });
      o2 = a2.step(intentFromStick(0, -0.15, true), { trailer: { phi: 0, fresh: true, jackknife: false }, points: behind, dt: 0.033 });
      o3 = a3.step(back, { points: behind, dt: 0.033 });
    }
    assert(o1.vAllowed <= 0.0301 && o1.vAllowed > 0.02, `down to the creep for what's behind the trailer: ${o1.vAllowed}`);
    assert(o2.vAllowed < 0.01, `a light push creeps less: ${o2.vAllowed}`);
    assert(o3.vAllowed > 0.05, 'without the trailer that point is still clear of the truck');
  }

  console.log('PASS trailer kinematics, closed-loop reversing with lag, footprint, pole tracking, zero learning, jackknife, assisted driving');
})().catch((e) => { console.error(e); process.exitCode = 1; });
