/** Sparse measured-depth visibility test. Unknown pixels stay unknown: a 2D lidar is not RGB-D. */
export class PaintDepth {
  constructor(w, h) {
    this.w = w;
    this.h = h;
    this.depth = new Float32Array(w * h);
    this.depth.fill(Infinity);
  }
  add(u, v, z) {
    if (![u, v, z].every(Number.isFinite) || z <= 0) return;
    const x = Math.round(u),
      y = Math.round(v);
    for (let j = Math.max(0, y - 1); j <= Math.min(this.h - 1, y + 1); j++) {
      for (let i = Math.max(0, x - 1); i <= Math.min(this.w - 1, x + 1); i++) {
        const k = j * this.w + i;
        this.depth[k] = Math.min(this.depth[k], z);
      }
    }
  }
  visible(u, v, z) {
    const x = Math.round(u),
      y = Math.round(v);
    if (x < 0 || y < 0 || x >= this.w || y >= this.h) return false;
    const measured = this.depth[y * this.w + x];
    return Number.isFinite(measured) && z <= measured + 0.04 + 0.02 * z;
  }
}

/** Bilinear RGB lookup (the caller has already checked the image boundary). */
export function sampleColour(img, u, v) {
  const x = Math.floor(u),
    y = Math.floor(v),
    fx = u - x,
    fy = v - y;
  const a = (y * img.w + x) * 4,
    b = a + 4,
    c = a + img.w * 4,
    d = c + 4;
  return [0, 1, 2].map(
    (k) =>
      (img.data[a + k] * (1 - fx) + img.data[b + k] * fx) * (1 - fy) +
      (img.data[c + k] * (1 - fx) + img.data[d + k] * fx) * fy,
  );
}
