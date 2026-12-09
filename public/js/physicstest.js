// Headless check of the MuJoCo truck: settling, launch/brake pitch, turning, rock climbing.
// Run: python3 tests/mapping_bench.py --page physicstest.html
import { SyntheticSCX30World, WHEELBASE } from './sim-world.js';
import { DERIVED } from './vehicle-spec.js';

const deg = (r) => +(r * 57.2958).toFixed(2);
function send(result) {
  const ws = new WebSocket(`ws://${location.host}/ws?role=operator`);
  ws.onopen = () => { ws.send(JSON.stringify({ type: 'bench_result', result })); setTimeout(() => ws.close(), 500); };
  document.getElementById('out').textContent = JSON.stringify(result, null, 2);
}

async function main() {
  const qs = new URLSearchParams(location.search);
  globalThis.__physDbg = { arm: qs.has('arm') ? +qs.get('arm') : undefined, kv: qs.has('kv') ? +qs.get('kv') : undefined, tilt: qs.has('tilt') ? +qs.get('tilt') : undefined };
  globalThis.__physFlatFloor = new URLSearchParams(location.search).get('flat') === '1';
  const sim = new SyntheticSCX30World({ room: 'legacy' });   // its rocks
  const t0 = performance.now();
  const ok = await sim.initPhysics();
  const res = { physics: ok, loadMs: Math.round(performance.now() - t0), error: sim.physicsError || null };
  if (!ok) return send(res);
  const DT = 0.02;
  const pwm = (thr, steer) => [1500 + thr * 500, 1500 + steer * 350];
  const run = (thr, steer, secs, each) => {
    for (let t = 0; t < secs; t += DT) { const [e, s] = pwm(thr, steer); sim.step(e, s, DT, { crawlMode: true }); each?.(sim.vehicle, sim.lastImu); }
  };

  // 1. Rest on the floor
  sim.reset();
  sim.vehicle.x = 0.9; sim.vehicle.y = -1.5; sim.vehicle.theta = Math.PI;
  run(0, 0, 1.0);
  res.rest = { z: +(sim.vehicle.z * 1000).toFixed(1), pitch: deg(sim.vehicle.pitch), roll: deg(sim.vehicle.roll),
    accel: Object.values(sim.lastImu.accel).map((a) => +a.toFixed(2)), wheelsDown: sim.vehicle.wheelsDown };

  // 2. Launch then brake
  let pMax = 0, pMin = 0, vMax = 0;
  run(0.6, 0, 1.2, (v) => { pMax = Math.max(pMax, v.pitch); vMax = Math.max(vMax, v.v); });
  const tB = performance.now();
  let stopT = 0;
  run(0, 0, 1.0, (v) => { pMin = Math.min(pMin, v.pitch); if (Math.abs(v.v) > 0.01) stopT += DT; });
  res.launchBrake = { vMax: +vMax.toFixed(2), squatDeg: deg(pMax), diveDeg: deg(pMin), stopS: +stopT.toFixed(2) };

  // 2b. Full duty on flat floor: top speed against the motor's no-load speed
  sim.reset();
  sim.vehicle.x = -1.2; sim.vehicle.y = 2.4; sim.vehicle.theta = 0;
  const vs2 = [];
  run(1.0, 0, 2.0, (v) => vs2.push(v.v));
  const top = vs2.slice(-25).reduce((a, b) => a + b, 0) / 25;
  const t90 = vs2.findIndex((x) => x > 0.9 * top) * DT;
  res.fullDuty = { topSpeed: +top.toFixed(3), noLoad: +DERIVED.noLoadSpeedMs.toFixed(3), fraction: +(top / DERIVED.noLoadSpeedMs).toFixed(3), t90S: +t90.toFixed(2) };
  res.spec = { massKg: +DERIVED.totalKg.toFixed(3), cgZ: +DERIVED.cgZ.toFixed(4), tipOverDeg: +DERIVED.tipOverDeg.toFixed(1), track: DERIVED.trackM, wheelR: DERIVED.wheelRadiusM };

  // 3. Steady turn: radius, roll, compare with kinematic bicycle
  sim.reset();
  sim.vehicle.x = -1.2; sim.vehicle.y = 3.7; sim.vehicle.theta = 0; // open floor in the annex
  let rollMax = 0; const om = [], vs = [];
  res.turnTrace = [];
  let k = 0;
  run(0.5, -0.8, 3.0, (v) => {
    rollMax = Math.max(rollMax, Math.abs(v.roll)); om.push(v.omega); vs.push(v.v);
    if (k++ % 5 === 0 && res.turnTrace.length < 24) {
      const st = sim.physics.state();
      res.turnTrace.push([+sim.time.toFixed(2), +v.v.toFixed(3), +v.omega.toFixed(2), deg(v.roll), deg(v.pitch), +v.steerAngle.toFixed(2), v.wheelsDown,
        st.wheels.map((w) => +(w.susp * 1000).toFixed(1)).join('/'), Array.from(sim.physics.data.qvel.slice(6, 6)).length]);
    }
  });
  const omM = om.slice(-50).reduce((a, b) => a + b, 0) / 50;
  const vM = vs.slice(-50).reduce((a, b) => a + b, 0) / 50;
  res.turn = { v: +vM.toFixed(2), omega: +omM.toFixed(2), radiusM: +(vM / omM).toFixed(3), rollDeg: deg(rollMax),
    kinematicRadiusM: +(WHEELBASE / Math.tan(0.8 * 0.56)).toFixed(3) };

  // 3b. Full throttle + full lock (crawl mode): does a top-heavy crawler tip over?
  for (const [thr, lbl] of [[1.0, 'crawlFull'], [0.45, 'autonomyCap']]) {
    sim.reset();
    sim.vehicle.x = -1.2; sim.vehicle.y = 3.7; sim.vehicle.theta = 0;
    let rm = 0, vmax = 0;
    run(thr, -1.0, 3.0, (v) => { rm = Math.max(rm, Math.abs(v.roll)); vmax = Math.max(vmax, Math.abs(v.v)); });
    res[lbl] = { vMax: +vmax.toFixed(2), rollMaxDeg: deg(rm), flipped: rm > 1.0 };
  }

  // 4. Drive straight at rocks of increasing height
  res.rocks = [];
  for (const id of ['rock-7', 'rock-1', 'rock-4', 'rock-8', 'rock-2']) {
    const rock = sim.obstacles.find((o) => o.id === id);
    sim.reset();
    sim.vehicle.x = rock.x; sim.vehicle.y = rock.y - rock.radius - 0.18; sim.vehicle.theta = Math.PI / 2;
    let zMax = 0, pUp = 0, pDn = 0, coll = 0, belly = 0, rMax = 0, air = 0;
    const tS = performance.now();
    run(0.7, 0, 5.0, (v) => {
      zMax = Math.max(zMax, v.z); pUp = Math.max(pUp, v.pitch); pDn = Math.min(pDn, v.pitch); rMax = Math.max(rMax, Math.abs(v.roll));
      if (v.collision) coll++; if (v.bellyContact) belly++; if (v.wheelsDown < 3) air++;
    });
    res.rocks.push({ id, heightCm: rock.height * 100, over: sim.vehicle.y > rock.y + rock.radius * 0.9,
      endDy: +(sim.vehicle.y - rock.y).toFixed(2), rideCm: +(zMax * 100).toFixed(1), pitchUp: deg(pUp), pitchDown: deg(pDn),
      rollMax: deg(rMax), blockedFrames: coll, bellyFrames: belly, liftFrames: air, flipped: Math.abs(sim.vehicle.roll) > 1.2 || Math.abs(sim.vehicle.pitch) > 1.2,
      msPerFrame: +((performance.now() - tS) / 250).toFixed(3) });
  }
  // 5. Snapshots: chase + onboard camera while tilted on rocks (visual check of tyre/body/camera pose)
  if (new URLSearchParams(location.search).get('shots') === '1') {
    const cv = document.createElement('canvas'); cv.width = 480; cv.height = 300;
    const ctx = cv.getContext('2d');
    res.shots = [];
    for (const [id, side] of [['rock-1', 0.0], ['rock-7', 0.06]]) {
      const rock = sim.obstacles.find((o) => o.id === id);
      sim.reset();
      sim.vehicle.x = rock.x + side; sim.vehicle.y = rock.y - rock.radius - 0.18; sim.vehicle.theta = Math.PI / 2;
      let best = 0, tBest = 0, t = 0;
      // find the moment of maximum tilt, then replay to it and shoot
      run(0.7, 0, 3.0, (v) => { t += DT; const tl = Math.abs(v.pitch) + Math.abs(v.roll); if (tl > best) { best = tl; tBest = t; } });
      sim.reset();
      sim.vehicle.x = rock.x + side; sim.vehicle.y = rock.y - rock.radius - 0.18; sim.vehicle.theta = Math.PI / 2;
      run(0.7, 0, tBest - DT / 2);
      const v = sim.vehicle;
      sim.renderChaseCamera(ctx, cv.width, cv.height);
      const chase = cv.toDataURL('image/png');
      sim.renderOnboardCamera(ctx, cv.width, cv.height);
      res.shots.push({ id, t: +tBest.toFixed(2), pitch: deg(v.pitch), roll: deg(v.roll), chase, onboard: cv.toDataURL('image/png'),
        wheelUpZ: v.wheels.map((w) => +w.R[5].toFixed(2)) });
    }
    // Close-ups of the truck at rest on open floor: scale check of body, tyres, phone and lidar
    sim.reset();
    sim.vehicle.x = -1.2; sim.vehicle.y = 3.7; sim.vehicle.theta = 0;
    run(0, 0, 0.5);
    for (const [id, yaw, elev] of [['rest-side', Math.PI / 2, 0.12], ['rest-front', Math.PI, 0.12], ['rest-34', 0.75, 0.45]]) {
      sim.chaseOrbit = { yaw, elev, dist: 0.32 };
      sim.renderChaseCamera(ctx, cv.width, cv.height);
      res.shots.push({ id, chase: cv.toDataURL('image/png') });
    }
    sim.resetChaseCamera();
    sim.renderOnboardCamera(ctx, cv.width, cv.height);
    res.shots.push({ id: 'rest', onboard: cv.toDataURL('image/png') });
  }
  send(res);
}
main().catch((e) => send({ error: String(e?.stack || e) }));
