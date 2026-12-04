// 8x8 zones count only when the next frame agrees (tof8x8.js Tof8Confirm): flickering zones that
// made phantom obstacles while standing still are dropped; steady floor, an obstacle being driven
// toward and one being reversed away from still count.
const assert = require('node:assert/strict');
(async () => {
  const { Tof8Confirm, validTofZones } = await import('../public/js/tof8x8.js');
  const frame = (mm) => ({ distancesMm: mm, status: mm.map((d) => (d ? 5 : 255)) });
  const base = Array.from({ length: 64 }, (_, i) => (i >> 3) >= 5 ? [220, 135, 90][(i >> 3) - 5] : 0);
  const c = new Tof8Confirm();
  const at = (zs, r, col) => zs.find((z) => z.row === r && z.col === col);
  let t = 0;
  const step = (edit) => { const mm = base.slice(); edit(mm); t += 0.2; const z = validTofZones(frame(mm)); z.motion = { x: 0, y: 0, theta: 0 }; return c.filter(z, t); };
  let out = step(() => {});
  assert.equal(out.length, 0, 'first frame: nothing to agree with yet');
  // zone r4c3 flickers 600 / 300 mm; r3c2 approaches at 0.4 m/s from 1.7 m
  const seen = { flicker: 0, approach: 0, floor: 0 };
  for (let k = 0; k < 20; k++) {
    out = step((mm) => { mm[4 * 8 + 3] = k % 3 === 0 ? 300 : 600; mm[3 * 8 + 2] = 1700 - k * 80; /* 0.4 m/s at 5 Hz */ });
    assert(out.motion, 'motion kept');
    if (at(out, 4, 3)?.distM < 0.45) seen.flicker++;
    if (at(out, 3, 2)) seen.approach++;
    seen.floor += out.filter((z) => z.row >= 5).length;
  }
  assert.equal(seen.flicker, 0, 'a near reading that the frames on either side disagree with never counts');
  assert.equal(seen.floor, 20 * 24, 'steady floor zones always count');
  assert.equal(seen.approach, 19, 'an obstacle approached at 0.4 m/s counts from its second frame on');
  // A gap in the frames: the first frame after it counts nothing
  t += 1;
  out = step(() => {});
  assert.equal(out.length, 0, 'nothing confirmed across a gap');
  console.log('PASS 8x8 frame-to-frame confirmation', seen);
})().catch((e) => { console.error(e); process.exitCode = 1; });
