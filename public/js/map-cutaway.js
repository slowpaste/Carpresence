/**
 * Cutaway for the 3D map: what stands between the camera and the orbit's centre (the truck, when
 * following) above a cut height is drawn as a faint ghost instead of solid, so a near wall never
 * blocks the view; walls beyond the centre and to the sides keep their full height. Orbiting round
 * lowers whichever side is nearest. Nothing is removed: it only depends on where you look from.
 *
 * "Between" is by depth along the view: nearer than the centre by more than CUT_MARGIN_M, fading in
 * over CUT_FADE_M; "above" is CUT_HEIGHT_M over the truck's floor, fading in over CUT_FADE_Z_M.
 * Only two things are cut; the rest of the room stays solid (furniture, and walls below WALL_CUT_M
 * away from the truck):
 * - what blocks the area round the truck. Above the cut height: the line of sight through it lands
 *   on the floor within FLOOR_R_M of the truck (FLOOR_R_SPAN of the view's span when zoomed out
 *   further), fading out by FLOOR_FADE_M further. Lower down (from CUT_LOW_M over the floor): it
 *   lands on the screen within CONE_R_M of the truck (as measured at its distance), fading out by
 *   CONE_FADE_M further: from car view's low camera the foot of a wall just behind the truck would
 *   otherwise still cover it.
 * - walls, which swing in front when rotating the view: above the cut height, anything standing in
 *   a tall column (something in it reaches over WALL_CUT_M above the floor: walls, bookcases, the
 *   fridge; not sofas, tables or counters), and anything over WALL_CUT_M itself (fading in over
 *   WALL_FADE_M). Columns: cut.tall(x, y), from the voxel map's column tops for the map's points;
 *   in the splat shader a grid of them made from the Gaussians (tallColumns).
 * Looking down steeply nothing can be in the way, so the cutaway fades out between 55° and 75°
 * of tilt. Used by vslam.js (the map's points) and splat-gl.js
 * (photographic splats, the same rule in the shader).
 */

export const CUT_HEIGHT_M = 0.25;
export const CUT_MARGIN_M = 0.10;
export const CUT_FADE_M = 0.15;
export const CUT_FADE_Z_M = 0.05;
export const CUT_LOW_M = 0.03;
export const CONE_R_M = 0.45;
export const CONE_FADE_M = 0.2;
export const FLOOR_R_M = 0.6;
export const FLOOR_R_SPAN = 0.25;
export const FLOOR_FADE_M = 0.2;
export const WALL_CUT_M = 1.0;
export const WALL_FADE_M = 0.1;
export const TALL_CELL_M = 0.05;
export const TALL_MIN_GAUSS = 3;   // Gaussians over WALL_CUT_M in a cell for it to count (stray floaters don't)
export const GHOST_ALPHA = 0.22;      // how much of a ghosted point shows
// how much of a ghosted Gaussian shows (photographic view): a wall is many overlapping layers of
// them, which at GHOST_ALPHA each stacked back up to a near-solid haze
export const GHOST_ALPHA_GAUSS = 0.05;
const PITCH_FULL = (55 * Math.PI) / 180, PITCH_OFF = (75 * Math.PI) / 180;

const smooth = (e0, e1, x) => { const t = Math.max(0, Math.min(1, (x - e0) / (e1 - e0))); return t * t * (3 - 2 * t); };

/**
 * The cutaway for a camera (vslam._get3DCameraParams: dist, pitch through sinP / cosP), or null
 * when off: {k: strength 0..1, z: cut height (map), d0: depth where it starts, d1: depth where
 * it's full, zLow: the low cut's height, tx, ty: where the truck is on the screen (view x / depth,
 * y up / depth), r0, r1: the low cut's radius round it, full and faded out (same units), eye: the
 * camera (map), fz: the floor's height, wx, wy: the truck (map), R0, R1: radius on the floor round
 * it, full and faded out, zWall: the high walls' cut height (map), tall: (x, y) → whether that
 * column is tall, set by the caller (vslam.js), or null}.
 * dist: the truck's (or the centre's) view depth; tx, ty: its screen position as above; eye, at:
 * the camera and the truck (or the centre) in the map; spanM: the view's span.
 */
export function cutawayFor(on, pitch, dist, floorZ, tx = 0, ty = 0, eye = [0, 0, 1e9], at = [0, 0], spanM = 0) {
  if (!on) return null;
  const k = 1 - smooth(PITCH_FULL, PITCH_OFF, pitch);
  if (k <= 0) return null;
  const d0 = dist - CUT_MARGIN_M;
  return { k, z: floorZ + CUT_HEIGHT_M, d0, d1: d0 - CUT_FADE_M, zLow: floorZ + CUT_LOW_M,
    tx, ty, r0: CONE_R_M / dist, r1: (CONE_R_M + CONE_FADE_M) / dist,
    zWall: floorZ + WALL_CUT_M, tall: null, eye, fz: floorZ, wx: at[0], wy: at[1], R0: Math.max(FLOOR_R_M, FLOOR_R_SPAN * spanM), R1: Math.max(FLOOR_R_M, FLOOR_R_SPAN * spanM) + FLOOR_FADE_M };
}

/**
 * How far from the truck (or the centre) the line of sight through a point lands on the floor, m
 * (Infinity when it never does).
 */
export function floorHitDistance(cut, wx, wy, wz) {
  const e = cut.eye, h = e[2] - cut.fz, dh = e[2] - wz;
  if (dh <= 1e-6 || h <= 0) return Infinity;
  const t = h / dh;
  return Math.hypot(e[0] + t * (wx - e[0]) - cut.wx, e[1] + t * (wy - e[1]) - cut.wy);
}

/**
 * How much of a point (map wx, wy, wz) at view depth zc and screen position u, v (view x / depth,
 * y up / depth) is cut away, 0..1.
 */
export function cutAmount(cut, wx, wy, wz, zc, u, v) {
  if (!cut || wz <= cut.zLow || zc >= cut.d0) return 0;
  const above = wz > cut.z ? smooth(cut.z, cut.z + CUT_FADE_Z_M, wz) : 0;
  let a = 0;
  if (above > 0) a = cut.tall && cut.tall(wx, wy) ? above : above * smooth(cut.R1, cut.R0, floorHitDistance(cut, wx, wy, wz));
  if (wz > cut.zWall) a = Math.max(a, smooth(cut.zWall, cut.zWall + WALL_FADE_M, wz));
  {
    const r = Math.hypot(u - cut.tx, v - cut.ty);
    if (r < cut.r1) a = Math.max(a, smooth(cut.r1, cut.r0, r) * smooth(cut.zLow, cut.zLow + CUT_FADE_Z_M, wz));
  }
  return a > 0 ? cut.k * smooth(cut.d0, cut.d1, zc) * a : 0;
}

/**
 * Whether a point is drawn as a ghost: cut amounts between 0 and 1 dither by a hash of its position
 * (steady from frame to frame), so the edge of the cutaway fades instead of a hard line.
 */
export function isGhost(cut, wx, wy, wz, zc, u, v) {
  const a = cutAmount(cut, wx, wy, wz, zc, u, v);
  if (a <= 0) return false;
  if (a >= 1) return true;
  const h = Math.sin(wx * 127.1 + wy * 311.7 + wz * 74.7) * 43758.5453;
  return h - Math.floor(h) < a;
}

/**
 * Lays ghost pixels over the solid ones (ImageData pixels as Uint32 ABGR): where a ghost is nearer
 * than what's drawn it's blended in at GHOST_ALPHA; where nothing is drawn it shows faintly alone.
 */
export function compositeGhosts(pix, zbuf, gpix, gz, emptyZ) {
  const a = GHOST_ALPHA, b = 1 - a, aa = Math.round(a * 255) << 24;
  for (let i = 0; i < pix.length; i++) {
    const zg = gz[i];
    if (zg === Infinity || zg >= zbuf[i]) continue;
    const g = gpix[i];
    if (zbuf[i] >= emptyZ) { pix[i] = (aa | (g & 0xffffff)) >>> 0; continue; }
    const p = pix[i];
    const r = (p & 255) * b + (g & 255) * a, gg = ((p >> 8) & 255) * b + ((g >> 8) & 255) * a, bb = ((p >> 16) & 255) * b + ((g >> 16) & 255) * a;
    pix[i] = ((255 << 24) | (bb << 16) | (gg << 8) | r) >>> 0;
  }
}

/**
 * The tall columns of a set of points (map metres, flat xyz), as a grid for the splat shader:
 * {x0, y0, res, w, h, data: Uint8Array (1 = tall)}, or null. A cell is tall with TALL_MIN_GAUSS
 * points over WALL_CUT_M above floorZ in it; grown by one cell, so a wall's lower points that fall
 * in the next cell still count.
 */
export function tallColumns(world, count, floorZ = 0) {
  if (!count) return null;
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (let i = 0; i < count; i++) {
    const x = world[i * 3], y = world[i * 3 + 1];
    if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
  }
  const res = TALL_CELL_M, w = Math.min(1024, Math.ceil((x1 - x0) / res) + 1), h = Math.min(1024, Math.ceil((y1 - y0) / res) + 1);
  const n = new Uint16Array(w * h), zc = floorZ + WALL_CUT_M;
  for (let i = 0; i < count; i++) {
    if (world[i * 3 + 2] <= zc) continue;
    const cx = Math.floor((world[i * 3] - x0) / res), cy = Math.floor((world[i * 3 + 1] - y0) / res);
    if (cx >= 0 && cy >= 0 && cx < w && cy < h && n[cy * w + cx] < 65535) n[cy * w + cx]++;
  }
  const data = new Uint8Array(w * h);
  for (let cy = 0; cy < h; cy++) for (let cx = 0; cx < w; cx++) {
    if (n[cy * w + cx] < TALL_MIN_GAUSS) continue;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      const X = cx + dx, Y = cy + dy;
      if (X >= 0 && Y >= 0 && X < w && Y < h) data[Y * w + X] = 1;
    }
  }
  return { x0, y0, res, w, h, data };
}
