// Independent range and dynamic-contact checks for visible furniture previously absent in physics.
const { chromium } = require('playwright');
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
      const { gtCollisionClearance, MAPPING_ROUTE } = await import('/js/bench-common.js');
      const sim = new SyntheticSCX30World();
      if (!(await sim.initPhysics())) throw Error('MuJoCo required');
      const p = sim.physics,
        boxes = [];
      for (const b of sim.roomSolids) {
        const id = p.mj.mj_name2id(p.model, p.mj.mjtObj.mjOBJ_GEOM.value, `room-${b.id}`);
        if (id < 0) throw Error(`Missing collision shape ${b.id}`);
        boxes.push({
          id: b.id,
          error: Math.max(
            ...[
              (b.x0 + b.x1) / 2 - p.model.geom_pos[id * 3],
              (b.y0 + b.y1) / 2 - p.model.geom_pos[id * 3 + 1],
              (b.z0 + b.z1) / 2 - p.model.geom_pos[id * 3 + 2],
              (b.x1 - b.x0) / 2 - p.model.geom_size[id * 3],
              (b.y1 - b.y0) / 2 - p.model.geom_size[id * 3 + 1],
              (b.z1 - b.z0) / 2 - p.model.geom_size[id * 3 + 2],
            ].map(Math.abs),
          ),
          classified: p.geomKind[id] === 1,
        });
      }
      const cases = [];
      for (const c of [
        { id: 'books', x: 0.83, y: -1.3, theta: -Math.PI / 2, z: 0.04, distance: 0.34 },
        { id: 'box', x: -0.63, y: -1.3, theta: -Math.PI / 2, z: 0.14, distance: 0.28 },
        { id: 'sofa', x: 1.3, y: 0, theta: 0, z: 0.1, distance: 0.28 },
      ]) {
        const direction = [Math.cos(c.theta), Math.sin(c.theta), 0];
        const hit = sim._traceSensorMesh([c.x, c.y, c.z], direction, 1);
        p.reset(c.x, c.y, c.theta, sim.getGroundElevation(c.x, c.y));
        let firstContact = null;
        for (let i = 0; i < 180; i++) {
          const s = p.step(0.2, 0, 1 / 60);
          if (s.contact.wall && !firstContact) firstContact = { x: s.x, y: s.y };
        }
        sim.physics = null;
        sim.reset();
        Object.assign(sim.vehicle, { x: c.x, y: c.y, theta: c.theta, v: 0 });
        let kinematicContact = false;
        for (let i = 0; i < 180; i++) {
          sim.step(1700, 1500, 1 / 60, { crawlMode: true });
          kinematicContact ||= sim.vehicle.collision;
        }
        cases.push({
          id: c.id,
          hitDistance: hit?.distance,
          expectedDistance: c.distance,
          firstContact,
          kinematicContact,
        });
      }
      return {
        boxes,
        cases,
        invalidBookGoal: gtCollisionClearance(sim, 0.9, -1.6),
        safeBoxStart: gtCollisionClearance(sim, -0.55, -1.45),
        safeBookGoal: gtCollisionClearance(sim, 0.9, -1.4),
        mappingWaypointClearances: MAPPING_ROUTE.map(([x, y]) => gtCollisionClearance(sim, x, y)),
      };
    });
    assert(
      result.boxes.every((b) => b.error < 1e-6 && b.classified),
      JSON.stringify(result.boxes),
    );
    for (const c of result.cases) {
      assert(Math.abs(c.hitDistance - c.expectedDistance) < 1e-5, JSON.stringify(c));
      assert(c.firstContact && c.kinematicContact, JSON.stringify(c));
    }
    assert(result.invalidBookGoal < 0 && result.safeBoxStart > 0 && result.safeBookGoal > 0, JSON.stringify(result));
    assert(
      result.mappingWaypointClearances.every((c) => c > 0),
      JSON.stringify(result.mappingWaypointClearances),
    );
    console.log('PASS room meshes, rigid-body and kinematic contacts, footprint scoring', JSON.stringify(result));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
