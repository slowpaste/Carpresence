const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
(async () => {
  const { normalizeCameraCal, simCameraCal, saveCameraCal, cameraCal, clearCameraCal } = await import(
    pathToFileURL(path.resolve(__dirname, '../public/js/camera-model.js'))
  );
  const c = simCameraCal();
  assert(normalizeCameraCal(c));
  for (const invalid of [
    null,
    {},
    { ...c, w: 0 },
    { ...c, h: 1.5 },
    { ...c, K: { ...c.K, fy: 0 } },
    { ...c, K: { ...c.K, fx: '500' } },
    { ...c, K: { ...c.K, cx: Infinity } },
    { ...c, dist: { k1: NaN } },
    { ...c, mount: { ...c.mount, z: 2 } },
    { ...c, mount: { ...c.mount, yawRad: 10 } },
  ])
    assert.equal(normalizeCameraCal(invalid), null);
  const cleaned = normalizeCameraCal({ ...c, extra: 'discard', source: 'x'.repeat(200), mount: { z: 0.15 }, dist: {} });
  assert.equal(cleaned.source.length, 120);
  assert(!('extra' in cleaned));
  assert(Number.isFinite(cleaned.mount.x) && Number.isFinite(cleaned.mount.y));
  const memory = new Map();
  global.localStorage = {
    getItem: (k) => memory.get(k),
    setItem: (k, v) => memory.set(k, v),
    removeItem: (k) => memory.delete(k),
  };
  saveCameraCal({ ...c, K: { ...c.K, fy: 0 } });
  assert(cameraCal().K.fy > 1, 'invalid saved calibration must use finite defaults');
  saveCameraCal({ ...c, mount: { z: 0.15 } });
  assert(Number.isFinite(cameraCal().mount.x), 'legacy partial mounts must receive the same validated defaults');
  clearCameraCal();
  console.log(
    'PASS camera calibration transport bounds, numeric validation, minimal serialization and saved-data fallback',
  );
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
