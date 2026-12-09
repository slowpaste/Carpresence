/**
 * The full Gaussians of the current splat, off the main thread and apart from the matching worker
 * (a search there takes seconds; the view has to keep sorting meanwhile).
 *
 * Messages in: { rid, op, ... }; out: { rid, ok, error?, ... }.
 *   set   { buf }                         a Gaussian set (GSP1) from the relay or just read
 *   setSH { buf }                         its view-dependent colour (GSH1)
 *   place { T, zMin, zMax, budget }       -> { tex (transferred), texW, texH, count, tall (walls), and shTex... }
 *   sort  { zRow, cam, dist }             -> { order (transferred) } back to front
 */
import { decodeGaussians, decodeSH, placeGaussians, sortByDepth } from './splat-gauss.js';
import { tallColumns } from './map-cutaway.js';

let g = null;
let sh = null;
let placed = null;           // { world, count }

self.onmessage = (e) => {
  const { rid, op } = e.data;
  try {
    if (op === 'set') {
      g = decodeGaussians(e.data.buf);
      sh = null;
      placed = null;
      self.postMessage({ rid, ok: true, n: g.n });
    } else if (op === 'setSH') {
      const s = decodeSH(e.data.buf);
      if (!g || s.n !== g.n) throw new Error('view-dependent colour does not match the Gaussians');
      sh = s;
      self.postMessage({ rid, ok: true, shK: s.shK });
    } else if (!g) {
      throw new Error('no Gaussians loaded');
    } else if (op === 'place') {
      const r = placeGaussians(g, e.data.T, e.data, e.data.withSH ? sh : null);
      placed = { world: r.world, count: r.count };
      const { world, ...msg } = r;
      msg.tall = tallColumns(r.world, r.count);   // walls, for the cutaway (map-cutaway.js)
      self.postMessage({ rid, ok: true, ...msg }, [r.tex.buffer, ...(r.shTex ? [r.shTex.buffer] : []), ...(msg.tall ? [msg.tall.data.buffer] : [])]);
    } else if (op === 'sort') {
      if (!placed) throw new Error('not placed');
      const order = sortByDepth(placed.world, placed.count, e.data.zRow, e.data.cam, e.data.dist);
      self.postMessage({ rid, ok: true, order }, [order.buffer]);
    } else throw new Error(`unknown op ${op}`);
  } catch (err) {
    self.postMessage({ rid, ok: false, error: String(err?.message || err) });
  }
};
