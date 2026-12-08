/**
 * Splat work off the cockpit's main thread: reading a file (hundreds of MB for a large splat),
 * analysing it and placing it on the map (splat-align.js). One splat at a time.
 *
 * Messages in: { rid, op, ... }; out: { rid, ok, error?, ... }.
 *   read   { buf, name }        a file -> compact copy + full Gaussian set (GSP1, if the file has
 *                                shapes) + its view-dependent colour (GSH1, if any), all
 *                                transferred, + the cloud for drawing
 *   load   { buf, id }          a compact copy from the server -> the cloud for drawing
 *   align  { map, opts }        search the map
 *   refine { map, pose, opts }  follow from the last placement (opts.accepted: a person confirmed it)
 *   pose   { T }                pose for refine from a stored T
 */
import { readSplatFile, encodeCompact, decodeCompact } from './splat-file.js';
import { analyseCloud, alignToMap, refineAlignment, poseFromT } from './splat-align.js';
import { keepGaussians, encodeGaussians, encodeSH } from './splat-gauss.js';

let current = null;            // { cloud, an }

function summary(an) {
  return { voxels: an.voxels, plans: an.plans.length, rejected: an.rejected };
}

self.onmessage = async (e) => {
  const { rid, op } = e.data;
  const reply = (msg, transfer = []) => self.postMessage({ rid, ok: true, ...msg }, transfer);
  try {
    if (op === 'read' || op === 'load') {
      const cloud = op === 'read' ? await readSplatFile(e.data.buf, e.data.name) : decodeCompact(e.data.buf);
      const kept = cloud.full ? keepGaussians(cloud.full) : null;
      const gauss = kept ? encodeGaussians(kept, { name: e.data.name }) : null;
      const sh = kept ? encodeSH(kept) : null;
      delete cloud.full;
      const an = analyseCloud(cloud.pos, cloud.rgba, cloud.n);
      current = { cloud, an };
      const compact = op === 'read' ? encodeCompact(cloud, { name: e.data.name }) : null;
      const pos = cloud.pos.slice(), rgba = cloud.rgba.slice();
      reply({ n: cloud.n, original: cloud.original, format: cloud.format, pos, rgba, compact, gauss, sh, analysis: summary(an) },
        [pos.buffer, rgba.buffer, ...(compact ? [compact] : []), ...(gauss ? [gauss] : []), ...(sh ? [sh] : [])]);
    } else if (!current) {
      throw new Error('no splat loaded');
    } else if (op === 'align') {
      reply({ result: alignToMap(current.an, e.data.map, e.data.opts || {}) });
    } else if (op === 'refine') {
      reply({ result: refineAlignment(current.an, e.data.map, e.data.pose, e.data.opts || {}) });
    } else if (op === 'pose') {
      reply({ pose: poseFromT(current.an, e.data.T) });
    } else throw new Error(`unknown op ${op}`);
  } catch (err) {
    self.postMessage({ rid, ok: false, error: String(err?.message || err) });
  }
};
