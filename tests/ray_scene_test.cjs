const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
(async () => {
  const { TriangleScene } = await import(pathToFileURL(path.resolve(__dirname, '../public/js/ray-scene.js')));
  const mesh = (vertices) => ({
    vertices: new Float32Array(vertices.flatMap((p) => [...p, 0, 0, 1, 0, 0, 1, 1, 1])),
    indices: new Uint32Array([0, 1, 2]),
  });
  const floor = {
    mesh: mesh([
      [-2, -2, 0],
      [2, -2, 0],
      [0, 2, 0],
    ]),
    kind: 'floor',
  };
  const scene = new TriangleScene([
    floor,
    {
      mesh: mesh([
        [-1, -1, 1],
        [1, -1, 1],
        [0, 1, 1],
      ]),
      kind: 'object',
    },
  ]);
  assert.equal(scene.trace([0, 0, 2], [0, 0, -1]).kind, 'object');
  assert.equal(scene.trace([0, 0, 2], [0, 0, -1]).distance, 1);
  assert.equal(scene.trace([0, 0, 0.5], [0, 0, -1]).kind, 'floor');
  assert.equal(scene.trace([0, 0, -0.5], [0, 0, 1]), null, 'back-face culling matches rendered geometry');
  assert.equal(scene.trace([0, 0, 0.5], [1, 0, 0]), null, 'parallel ray');
  assert.equal(scene.trace([0, 0, 0.5], [0, 0, -1], 0.4), null, 'maximum range');
  assert.equal(scene.trace([0, 0, 0.01], [0, 0, -1], 12, 0.03), null, 'minimum range');
  assert.equal(new TriangleScene([]).trace([0, 0, 1], [0, 0, -1]), null);
  // Enough triangles to split the BVH; intersections agree with an independent plane calculation.
  const many = new TriangleScene(
    Array.from({ length: 100 }, (_, i) => ({
      mesh: mesh([
        [-2, -2, -i],
        [2, -2, -i],
        [0, 2, -i],
      ]),
      kind: String(i),
    })),
  );
  for (let i = 0; i < 70; i++) {
    const z = 100 + i / 10,
      hit = many.trace([0, 0, z], [0, 0, -1], 500);
    assert.equal(hit.kind, '0');
    assert(Math.abs(hit.distance - z) < 1e-6);
  }
  console.log('PASS triangle sensor scene: nearest surface, sidedness, ranges, parallel rays and BVH splits');
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
