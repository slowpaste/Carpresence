// Keyboard steering (gamepad.js): the keys move the wheels and they stay put when stopped; moving,
// they self-centre faster the faster the truck goes, so at full speed the key must be held.
const assert = require('node:assert/strict');
globalThis.window = { addEventListener() {}, removeEventListener() {} };
(async () => {
  const { keyboardSteerStep, KB_STEER, GamepadController } = await import('../public/js/gamepad.js');
  const dt = 1 / 60;
  const run = (s, dir, speed, secs) => { for (let i = 0; i < Math.round(secs / dt); i++) s = keyboardSteerStep(s, dir, speed, dt); return s; };

  // Held: builds up, reaches full lock in ~0.5 s and never past it
  assert(run(0, 1, 0, 0.1) > 0.15 && run(0, 1, 0, 0.1) < 0.25, 'gradual');
  assert.equal(run(0, 1, 0, 0.6), 1, 'full lock');
  assert.equal(run(0, -1, 1, 2), -1, 'full lock at full speed too');

  // Stopped: left where it was
  assert.equal(run(0.4, 0, 0, 5), 0.4, 'holds when stopped');
  assert.equal(run(0.4, 0, 0.03, 5), 0.4, 'speed jitter while parked counts as stopped');
  // Slow: drifts back slowly; fast: quickly
  const slow = run(1, 0, 0.2, 0.5), fast = run(1, 0, 1, 0.5);
  assert(slow > 0.6 && slow < 0.8, `slow drift ${slow}`);
  assert.equal(fast, 0, 'centred within 0.5 s at full speed');
  assert.equal(run(0.01, 0, 1, 0.1), 0, 'centres exactly, no overshoot');

  // Against the turn: back through centre faster than building up
  assert(run(1, -1, 0, 0.3) < 0, 'counter-steer passes centre within 0.3 s (holding the turn: 0.5 s)');

  // Slow, tapping 0.1 s every 0.5 s keeps it near lock; at full speed the same taps don't
  const taps = (speed) => { let s = 1; for (let k = 0; k < 10; k++) { s = run(s, 1, speed, 0.1); s = run(s, 0, speed, 0.4); } return s; };
  assert(taps(0.15) > 0.85, `taps hold it slow (${taps(0.15)})`);
  assert(taps(1) < 0.3, `taps don't hold it fast (${taps(1)})`);

  // Controller: released keys leave the wheels turned without overriding autonomy
  const g = new GamepadController();
  g.keys.add('KeyD');
  let o; for (let i = 0; i < 40; i++) o = g.poll({ gamepads: false, dt, speedFrac: 0 });
  assert.equal(o.steering, 1); assert.equal(o.source, 'KEYBOARD'); assert(o.manualOverride);
  g.keys.delete('KeyD');
  o = g.poll({ gamepads: false, dt, speedFrac: 0 });
  assert.equal(o.steering, 1, 'stays turned'); assert.equal(o.manualOverride, false);
  g.centreKeyboardSteer();
  assert.equal(g.poll({ gamepads: false, dt }).steering, 0);
  assert.ok(KB_STEER.rate > 0);
  console.log('keyboard steer: ok');
})().catch((e) => { console.error(e); process.exit(1); });
