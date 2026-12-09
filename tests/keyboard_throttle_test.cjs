// Keyboard throttle with momentum (gamepad.js keyboardThrottleStep): builds up while held, coasts
// down when released, and the opposite key brakes to a stop, pauses there, then drives the other way.
const assert = require('node:assert/strict');
globalThis.window = { addEventListener() {}, removeEventListener() {} };
(async () => {
  const { keyboardThrottleStep, GamepadController } = await import('../public/js/gamepad.js');
  const dt = 1 / 60;
  const run = (s, want, secs) => { for (let i = 0; i < Math.round(secs / dt); i++) s = keyboardThrottleStep(s, want, dt); return s; };
  let s = { throttle: 0, hold: 0 };
  s = run(s, 1, 0.3);
  assert(s.throttle > 0.2 && s.throttle < 0.4, `builds up gradually: ${s.throttle}`);
  s = run(s, 1, 2);
  assert.equal(s.throttle, 1, 'full forward when held');
  s = run(s, 0, 0.5);
  assert(s.throttle > 0.7 && s.throttle < 0.9, `coasts, slowing gradually: ${s.throttle}`);
  // The opposite key brakes to a stop, pauses there, then reverses without letting go
  s = run(s, -1, 0.3);
  assert(s.throttle > 0 && s.throttle < 0.4, `brakes faster than it coasts: ${s.throttle}`);
  s = run(s, -1, 0.15);
  assert(s.throttle === 0 && s.hold > 0, `stopped, pausing (${s.throttle}, ${s.hold})`);
  s = run(s, -1, 0.2);
  assert.equal(s.throttle, 0, 'still paused at the stop');
  s = run(s, -1, 0.6);
  assert(s.throttle < -0.3, `then reverses, still held (${s.throttle})`);
  // And the same from reverse to forward
  s = run(s, -1, 2);
  s = run(s, 1, 0.5); assert.equal(s.throttle, 0, 'reverse to forward: brake, pause');
  s = run(s, 1, 0.8); assert(s.throttle > 0.3, `then forward (${s.throttle})`);
  // Let go during the pause: stays stopped
  s = run(s, -1, 0.5); s = run(s, -1, 0.1); s = run(s, 0, 0.5);
  assert.equal(s.throttle, 0, 'let go at the stop: stays there');
  // Released: coasts all the way to a stop
  s = run(s, 0, 5); assert.equal(s.throttle, 0, 'coasts to a stop');

  // Controller: still the driver while coasting; Space drops it at once
  const g = new GamepadController();
  g.keys.add('ArrowUp');
  let o; for (let i = 0; i < 60; i++) o = g.poll({ gamepads: false, dt });
  assert(o.throttle > 0.8 && o.source === 'KEYBOARD');
  g.keys.delete('ArrowUp');
  o = g.poll({ gamepads: false, dt });
  assert(o.throttle > 0.8 && o.manualOverride, 'coasting is still manual driving');
  g._onKeyDown({ code: 'Space', repeat: false, target: {}, preventDefault() {} }); g._onKeyUp({ code: 'Space' });
  o = g.poll({ gamepads: false, dt });
  assert.equal(o.throttle, 0, 'E-stop drops the keyboard speed');
  console.log('PASS keyboard throttle with momentum, simulated brake and reversing while held');
})().catch((e) => { console.error(e); process.exit(1); });
