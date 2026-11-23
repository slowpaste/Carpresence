// Diagnostic isolation: exact body pose, actual firmware emulator and MuJoCo dynamics.
// This isolates short-arc tracking; it is not an end-to-end navigation accuracy claim.
const { chromium } = require('playwright');
const fs = require('node:fs');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const result = await page.evaluate(async () => {
      const { SyntheticSCX30World } = await import('/js/sim-world.js');
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { ESP32C6Emulator, encodeControlPacket } = await import('/js/protocol.js');
      const { ClearanceField } = await import('/js/navigation.js');
      const sim = new SyntheticSCX30World();
      if (!(await sim.initPhysics())) throw Error('MuJoCo required');
      const cases = [];
      for (const sign of [-1, 1])
        for (const direction of [-1, 1]) {
          sim.reset();
          Object.assign(sim.vehicle, { x: -0.6, y: 3.7, theta: 2.5, v: 0, omega: 0, steerAngle: 0 });
          const s = new MonocularIMUVSLAM(),
            esp = new ESP32C6Emulator({ bootArmDelayMs: 0 });
          esp.reset(0);
          const field = new ClearanceField(320, 0.05).build(() => false, -8, -8);
          s._navField = field;
          s._refreshNavField = () => field;
          let now = 0,
            seq = 0;
          for (let i = 0; i < 60; i++) sim.step(1500, 1500, 1 / 60, { crawlMode: true });
          let pose = { x: sim.vehicle.x, y: sim.vehicle.y, th: sim.vehicle.theta };
          const segments = [];
          for (const [dir, len, k] of [
            [direction, 0.04, sign * 5.2792544],
            [-direction, 0.12, -sign * 5.2792544],
          ]) {
            const pts = [{ ...pose, k }],
              start = { ...pose };
            for (let d = 0.02; d < len + 1e-6; d += 0.02) {
              const th = start.th + k * dir * d;
              pts.push({
                x: start.x + (Math.sin(th) - Math.sin(start.th)) / k,
                y: start.y - (Math.cos(th) - Math.cos(start.th)) / k,
                th,
                k,
              });
            }
            pose = pts.at(-1);
            segments.push({ dir, pts, length: len });
          }
          Object.assign(s.pose, { x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta, v: 0 });
          s.goal = s.navTarget = { x: pose.x, y: pose.y };
          s.autonomyActive = true;
          s._navArriveTries = 1;
          s._setNavPlan({ segments });
          const transitions = [];
          let last = '';
          for (let i = 0; i < 60 * 25; i++) {
            Object.assign(s.pose, { x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta, v: sim.vehicle.v });
            const cmd = s.computeAutonomyCommand(1 / 60);
            if (cmd.maneuverState !== last) {
              transitions.push({
                t: now,
                state: cmd.maneuverState,
                x: s.pose.x,
                y: s.pose.y,
                theta: s.pose.theta,
                v: s.pose.v,
                steer: s._steerEst,
              });
              last = cmd.maneuverState;
            }
            esp.receivePacket(
              encodeControlPacket({
                seq: seq++ & 255,
                armed: true,
                crawlMode: true,
                steering: cmd.steering,
                throttle: cmd.throttle,
              }),
              now * 1000,
            );
            const snap = esp.step(1000 / 60, now * 1000);
            sim.step(snap.escPwmUs, snap.servoPwmUs, 1 / 60, { crawlMode: true });
            now += 1 / 60;
            if (!s.autonomyActive) break;
          }
          cases.push({
            sign,
            direction,
            result: s.navigationResult,
            errorCm: 100 * Math.hypot(s.pose.x - s.goal.x, s.pose.y - s.goal.y),
            transitions,
          });
        }
      return { note: 'Exact-pose controller isolation, not live mapping accuracy', cases };
    });
    fs.mkdirSync('runs', { recursive: true });
    fs.writeFileSync('runs/parking-control.json', JSON.stringify(result, null, 2));
    for (const test of result.cases) assert(test.result === 'arrived' && test.errorCm <= 5, JSON.stringify(test));
    console.log(JSON.stringify({ note: result.note, cases: result.cases.map(({ transitions, ...rest }) => rest) }));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
