const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
(async () => {
  const { GroundFlowEvidence } = await import(
    pathToFileURL(path.resolve(__dirname, '../public/js/ground-flow-evidence.js'))
  );
  const K = { fx: 120, fy: 120, cx: 80, cy: 60, k1: 0, k2: 0, k3: 0, p1: 0, p2: 0 };
  const run = ({ height = 0, translation = 0.025, idChanges = false, turn = 0, collect = [] }) => {
    const evidence = new GroundFlowEvidence(K);
    let accepted = 0;
    for (let i = 0; i < 10; i++) {
      const th = i * turn,
        c = Math.cos(th),
        s = Math.sin(th);
      const camera = { C: [i * translation, 0, 0.18], fwd: [c, s, 0], right: [s, -c, 0], down: [0, 0, -1] };
      const d = [0.65 - camera.C[0], 0.1, height - 0.18],
        z = d[0] * c + d[1] * s,
        u = K.cx + (K.fx * (d[0] * s - d[1] * c)) / z,
        v = K.cy - (K.fy * d[2]) / z;
      const points = evidence.update([{ id: idChanges ? i : 1, x: u, y: v }], camera);
      accepted += points.length; collect.push(...points);
    }
    return accepted;
  };
  assert(run({}) > 0, 'observable, consistently tracked floor must be accepted');
  const rug = [];
  assert(run({height:.004,collect:rug}) > 0 && rug.every(p => Math.abs(p.point[2]-.004)<1e-6),
    'small fitted height must retain its depth rather than being flattened');
  assert.equal(run({ height: 0.04 }), 0, 'stationary low object is not floor');
  assert.equal(run({ translation: 0 }), 0, 'no motion gives no depth');
  assert.equal(run({ translation: 0, turn: 0.03 }), 0, 'rotation gives no depth');
  assert.equal(run({ translation: 0.001 }), 0, 'insufficient baseline');
  assert.equal(run({ idChanges: true }), 0, 'new tracks cannot inherit confidence');
  console.log('PASS floor evidence: positive control, low object, stationary, rotation, baseline and lost tracks');
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
