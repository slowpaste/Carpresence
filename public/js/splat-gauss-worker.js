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

/** Every Gaussian's centre placed on the map (T: splat -> map, row-major 3x4), flat xyz. */
function allPlaced(g, T) {
  const out = new Float32Array(g.n * 3), p = g.pos;
  for (let i = 0; i < g.n; i++) {
    const x = p[i * 3], y = p[i * 3 + 1], z = p[i * 3 + 2];
    out[i * 3] = T[0] * x + T[1] * y + T[2] * z + T[3];
    out[i * 3 + 1] = T[4] * x + T[5] * y + T[6] * z + T[7];
    out[i * 3 + 2] = T[8] * x + T[9] * y + T[10] * z + T[11];
  }
  return out;
}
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
      msg.tall = tallColumns(allPlaced(g, e.data.T), g.n);   // walls, for the cutaway (map-cutaway.js): from every Gaussian, whatever the budget or height cut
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
