// Lag prediction against a simulated truck on a laggy link: the score it keeps (prediction vs
// what really happened) shows it beating the unpredicted picture, and with assist on the phone,
// replaying what the brain really sent + its assisted steering beats replaying the raw stick.
const assert = require('node:assert/strict');
(async () => {
  const { LagPredictor, PredictionScore } = await import('../public/js/predict.js');
  const { DEFAULT_TAUS } = await import('../public/js/motion-model.js');
  const { advanceMidpoint } = await import('../public/js/vehicle-kinematics.js');

  // The truck: executes commands `upMs` after they're given (first-order speed/steer response);
  // the cockpit sees its pose `ageMs` late, 10 Hz. `assist(cmd)`: what the phone turns a stick
  // command into (identity without assist); `report`: the cockpit is told what was really sent.
  const run = ({ assist = (c) => c, report = false, transform = (c) => c, seed = 3 } = {}) => {
    const pred = new LagPredictor(), score = new PredictionScore(60000);
    const upMs = 150, ageMs = 120, dtMs = 20, T = DEFAULT_TAUS;
    const truck = { x: 0, y: 0, th: 0, v: 0, k: 0 };
    const exec = [];              // [{t (ms the truck acts on it), v, k}] what the truck executes
    const poses = [];             // [{t, x, y, theta, v}] real poses
    let rnd = seed; const rand = () => ((rnd = (rnd * 16807) % 2147483647) / 2147483647);
    let stick = { v: 0.2, k: 0 }, nextChange = 0, seen = null, nextPose = 0;
    for (let t = 0; t < 30000; t += dtMs) {
      if (t >= nextChange) { stick = { v: rand() < 0.15 ? 0 : (rand() < 0.3 ? -1 : 1) * (0.1 + 0.2 * rand()), k: (rand() - 0.5) * 6 }; nextChange = t + 400 + 1200 * rand(); }
      exec.push({ t: t + upMs, ...assist(stick, truck) });
      // the truck acts on what reached it
      let c = { v: 0, k: 0 }; for (let i = exec.length - 1; i >= 0; i--) if (exec[i].t <= t) { c = exec[i]; break; }
      const faster = Math.abs(c.v) > Math.abs(truck.v) && c.v * truck.v >= 0, dt = dtMs / 1000;
      truck.v += (c.v - truck.v) * (1 - Math.exp(-dt / (faster ? T.up : T.down)));
      truck.k += (c.k - truck.k) * (1 - Math.exp(-dt / T.steer));
      [truck.x, truck.y, truck.th] = advanceMidpoint(truck.x, truck.y, truck.th, truck.v * dt, truck.v * truck.k * dt);
      poses.push({ t, x: truck.x, y: truck.y, theta: truck.th, v: truck.v });
      if (t >= nextPose + ageMs) { const p = poses.find((q) => q.t >= nextPose); seen = { ...p }; nextPose += 100; }
      if (!seen) continue;
      // brain report: commands sent up to the pose's time, taking effect on arrival (+0: the
      // truck here acts on them directly)
      const actual = report ? exec.filter((e) => e.t - upMs <= seen.t && e.t > seen.t - 400) : null;
      const cur = transform(stick, exec);
      pred.record(cur.v, cur.k, t);
      const p = pred.predict(seen, t - seen.t, upMs, cur, { nowMs: t, actual });
      score.update(t, seen.t, seen, p.ghost, upMs);
    }
    return score.summary();
  };

  const plain = run();
  assert(plain.n > 100, `scored: ${plain.n}`);
  assert(plain.errCm < plain.baseCm * 0.5, `prediction beats the delayed picture: ${plain.errCm} vs ${plain.baseCm} cm`);

  // Assist on the phone that steers its own way (like the trailer controller) and holds speed
  // back: the raw stick replay is poor; the sent commands + assisted steering track it
  const phone = (c) => ({ v: Math.sign(c.v) * Math.min(Math.abs(c.v), 0.12), k: c.v < 0 ? -0.6 * c.k : c.k });
  const rawStick = run({ assist: phone });
  const informed = run({ assist: phone, report: true, transform: phone });
  assert(informed.errCm < rawStick.errCm * 0.6, `assisted: replaying what was sent beats the raw stick: ${informed.errCm} vs ${rawStick.errCm} cm`);
  assert(informed.errCm < informed.baseCm * 0.5, `and beats the delayed picture: ${informed.errCm} vs ${informed.baseCm}`);
  console.log('PASS lag prediction: scored against reality; beats the delayed picture; assisted replay of sent commands', { plain, rawStick, informed });
})().catch((e) => { console.error(e); process.exitCode = 1; });
