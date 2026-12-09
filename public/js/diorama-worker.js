/**
 * The dollhouse cutaway's work, off the main thread (map-cutaway.js DioramaWorker).
 * Messages in: { op: 'source', name, grid } (a source's walls and floor, or null);
 *              { op: 'view', eye, at } -> { grid } (the cut for a camera there looking at a point: {x0, y0, res, w, h, data}, or null).
 */
import { Diorama } from './map-cutaway.js';

const d = new Diorama();
self.onmessage = (e) => {
  const m = e.data;
  if (m.op === 'source') { d.setSource(m.name, m.grid); return; }
  if (m.op !== 'view') return;
  const c = d.cutFor(true, m.eye, m.at, 0, true);
  if (!c) { self.postMessage({ grid: null }); return; }
  const g = c.grid, data = g.data.slice();
  self.postMessage({ grid: { x0: g.x0, y0: g.y0, res: g.res, w: g.w, h: g.h, data } }, [data.buffer]);
};
