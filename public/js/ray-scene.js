/** Static triangle BVH for simulated sensors. Camera and sensors can share the same geometry.
 * No simulator truth is exposed to SLAM: callers receive ordinary range returns.
 */
export class TriangleScene {
  constructor(batches) {
    this.kinds = [];
    const packed = [];
    for (const { mesh, model, cull = true, kind } of batches) {
      const label = this.kinds.push(kind) - 1;
      const point = (index) => {
        const v = mesh.vertices,
          i = index * 11,
          x = v[i],
          y = v[i + 1],
          z = v[i + 2],
          m = model;
        return m
          ? [
              m[0] * x + m[4] * y + m[8] * z + m[12],
              m[1] * x + m[5] * y + m[9] * z + m[13],
              m[2] * x + m[6] * y + m[10] * z + m[14],
            ]
          : [x, y, z];
      };
      for (let i = 0; i < mesh.indices.length; i += 3) {
        const a = point(mesh.indices[i]),
          b = point(mesh.indices[i + 1]),
          c = point(mesh.indices[i + 2]);
        const e = b.map((x, k) => x - a[k]),
          f = c.map((x, k) => x - a[k]);
        packed.push(
          ...a,
          ...e,
          ...f,
          ...a.map((x, k) => Math.min(x, b[k], c[k])),
          ...a.map((x, k) => Math.max(x, b[k], c[k])),
          ...a.map((x, k) => (x + b[k] + c[k]) / 3),
          label,
          cull ? 1 : 0,
        );
      }
    }
    this.data = new Float32Array(packed);
    this.order = Uint32Array.from({ length: packed.length / 20 }, (_, i) => i);
    this.nodes = [];
    const build = (start, end) => {
      const lo = [Infinity, Infinity, Infinity],
        hi = [-Infinity, -Infinity, -Infinity];
      for (let i = start; i < end; i++) {
        const t = this.order[i] * 20;
        for (let k = 0; k < 3; k++) {
          lo[k] = Math.min(lo[k], this.data[t + 9 + k]);
          hi[k] = Math.max(hi[k], this.data[t + 12 + k]);
        }
      }
      const node = { lo, hi, start, end, left: -1, right: -1 },
        index = this.nodes.push(node) - 1;
      if (end - start > 12) {
        let axis = 0;
        for (let k = 1; k < 3; k++) if (hi[k] - lo[k] > hi[axis] - lo[axis]) axis = k;
        this.order.subarray(start, end).sort((a, b) => this.data[a * 20 + 15 + axis] - this.data[b * 20 + 15 + axis]);
        const mid = (start + end) >> 1;
        node.left = build(start, mid);
        node.right = build(mid, end);
      }
      return index;
    };
    this.root = this.order.length ? build(0, this.order.length) : -1;
  }

  trace(origin, direction, maximum = 12, minimum = 0.03) {
    if (this.root < 0) return null;
    const d = this.data,
      stack = [this.root];
    let best = maximum,
      found = -1;
    while (stack.length) {
      const node = this.nodes[stack.pop()];
      let near = minimum,
        far = best;
      for (let k = 0; k < 3 && near <= far; k++) {
        if (Math.abs(direction[k]) < 1e-12) {
          if (origin[k] < node.lo[k] || origin[k] > node.hi[k]) near = Infinity;
          continue;
        }
        const a = (node.lo[k] - origin[k]) / direction[k],
          b = (node.hi[k] - origin[k]) / direction[k];
        near = Math.max(near, Math.min(a, b));
        far = Math.min(far, Math.max(a, b));
      }
      if (near > far) continue;
      if (node.left >= 0) {
        stack.push(node.left, node.right);
        continue;
      }
      for (let i = node.start; i < node.end; i++) {
        const t = this.order[i] * 20;
        const px = direction[1] * d[t + 8] - direction[2] * d[t + 7],
          py = direction[2] * d[t + 6] - direction[0] * d[t + 8],
          pz = direction[0] * d[t + 7] - direction[1] * d[t + 6];
        const determinant = d[t + 3] * px + d[t + 4] * py + d[t + 5] * pz;
        if (d[t + 19] ? determinant < 1e-10 : Math.abs(determinant) < 1e-10) continue;
        const tx = origin[0] - d[t],
          ty = origin[1] - d[t + 1],
          tz = origin[2] - d[t + 2],
          inverse = 1 / determinant;
        const u = (tx * px + ty * py + tz * pz) * inverse;
        if (u < 0 || u > 1) continue;
        const qx = ty * d[t + 5] - tz * d[t + 4],
          qy = tz * d[t + 3] - tx * d[t + 5],
          qz = tx * d[t + 4] - ty * d[t + 3];
        const v = (direction[0] * qx + direction[1] * qy + direction[2] * qz) * inverse;
        if (v < 0 || u + v > 1) continue;
        const distance = (d[t + 6] * qx + d[t + 7] * qy + d[t + 8] * qz) * inverse;
        if (distance >= minimum && distance < best) {
          best = distance;
          found = t;
        }
      }
    }
    return found < 0
      ? null
      : { distance: best, kind: this.kinds[d[found + 18]], point: origin.map((x, k) => x + direction[k] * best) };
  }
}
