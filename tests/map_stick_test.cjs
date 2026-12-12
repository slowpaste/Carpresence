// The on-screen stick with the map locked (map-stick.js): the stick points the way to go on the
// screen, whatever way the truck faces; behind it, it backs up that way, with hysteresis.
const assert = require('node:assert/strict');
(async () => {
  const { mapRelativeStick } = await import('../public/js/map-stick.js');
  const { curvatureForSteering } = await import('../public/js/navigation.js');
  const N = Math.PI / 2; // north-up 2D map: heading π/2 is screen up
  const close = (a, b, msg) => assert(Math.abs(a - b) < 1e-9, `${msg}: ${a} vs ${b}`);

  // Facing the way pushed: straight ahead, full throttle
  let r = mapRelativeStick(0, 1, 0, N, null);
  close(r.steering, 0, 'straight'); close(r.throttle, 1, 'full'); assert.equal(r.gear, 1);
  // Truck faces east, stick up (north): forward, turning left (curvature +, CCW)
  r = mapRelativeStick(0, 1, 0, 0, null);
  assert.equal(r.gear, 1); assert(r.throttle > 0.3, 'keeps rolling to turn');
  assert(curvatureForSteering(r.steering) > 0, 'turns left towards north');
  // Truck faces north, stick right (east): turns right
  r = mapRelativeStick(1, 0, 0, N, null);
  assert(curvatureForSteering(r.steering) < 0, 'turns right towards east');
  // Way behind: backs up straight
  r = mapRelativeStick(0, -1, 0, N, null);
  assert.equal(r.gear, -1); close(r.throttle, -1, 'full reverse'); close(r.steering, 0, 'straight back');
  // Reversing, way behind-left (south-west) with the truck facing north: the tail swings
  // towards it, so the heading turns clockwise (θ̇ = v·k < 0 → k > 0 with v < 0)
  r = mapRelativeStick(-0.3, -1, 0, N, -1);
  assert.equal(r.gear, -1); assert(curvatureForSteering(r.steering) > 0, 'tail swings left');
  // Hysteresis: at 100° off, forward stays forward and reverse stays reverse
  const at100 = [Math.cos(N + 100 * Math.PI / 180), Math.sin(N + 100 * Math.PI / 180)];
  assert.equal(mapRelativeStick(at100[0], at100[1], 0, N, 1).gear, 1);
  assert.equal(mapRelativeStick(at100[0], at100[1], 0, N, -1).gear, -1);
  // The view's rotation: turned 90° (east up the screen), stick up means east
  r = mapRelativeStick(0, 1, -Math.PI / 2, 0, null);
  close(r.steering, 0, 'rotated view, straight'); assert.equal(r.gear, 1);
  // Dead zone
  r = mapRelativeStick(0.03, 0.02, 0, 0, 1);
  assert.deepEqual(r, { steering: 0, throttle: 0, gear: null });
  console.log('PASS map-relative stick: heading from the screen, turn direction, reverse, hysteresis, view rotation');
})().catch((e) => { console.error(e); process.exitCode = 1; });
