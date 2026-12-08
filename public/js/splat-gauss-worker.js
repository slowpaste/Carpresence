/**
 * The full Gaussians of the current splat, off the main thread and apart from the matching worker
 * (a search there takes seconds; the view has to keep sorting meanwhile).
 *
 * Messages in: { rid, op, ... }; out: { rid, ok, error?, ... }.
 *   set   { buf }                         a Gaussian set (GSP1) from the relay or just read
 *   place { T, zMin, zMax, budget }       -> { tex (transferred), texW, texH, count }
 *   sort  { zRow, cam, dist }             -> { order (transferred) } back to front
 */
import { decodeGaussians, placeGaussians, sortByDepth } from './splat-gauss.js';

let g = null;
let placed = null;           // { world, count }

self.onmessage = (e) => {
  const { rid, op } = e.data;
  try {
    if (op === 'set') {
      g = decodeGaussians(e.data.buf);
      placed = null;
      self.postMessage({ rid, ok: true, n: g.n });
    } else if (!g) {
      throw new Error('no Gaussians loaded');
    } else if (op === 'place') {
      const r = placeGaussians(g, e.data.T, e.data);
      placed = { world: r.world, count: r.count };
      self.postMessage({ rid, ok: true, tex: r.tex, texW: r.texW, texH: r.texH, count: r.count }, [r.tex.buffer]);
    } else if (op === 'sort') {
      if (!placed) throw new Error('not placed');
      const order = sortByDepth(placed.world, placed.count, e.data.zRow, e.data.cam, e.data.dist);
      self.postMessage({ rid, ok: true, order }, [order.buffer]);
    } else throw new Error(`unknown op ${op}`);
  } catch (err) {
    self.postMessage({ rid, ok: false, error: String(err?.message || err) });
  }
};
