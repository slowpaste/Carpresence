/**
 * Cutaway for the 3D views, as a dollhouse: the room's walls on the side you look in from are
 * lowered to a stub (drawn as faint ghosts above it), with whatever stands beyond them; the walls
 * on the far side and to the sides keep their full height, and nothing else is touched: the sofa,
 * the counter, a table stay solid (and may hide the truck, as they would in the room).
 *
 * Walls: something reaches over WALL_TOP_M in that spot (taller than any sofa, counter or table)
 * and it runs straight for WALL_RUN_M or more (a fridge or a shelf unit standing alone doesn't).
 * From the splat's Gaussians (tallColumns, in its worker) and from the map's own columns (voxelWalls)
 * where those are that tall.
 *
 * Which walls: only those you see from behind (back-face culling, as dollhouse floor-plan viewers
 * do). The rooms are where the floor is (the splat's Gaussians at floor height; the map's known
 * ground), small gaps under furniture closed, split into rooms by the walls. The room you look at
 * is the one under the middle of the view (the orbit's centre: the truck in car view; in VR where
 * you look on the floor). From the camera out along every bearing, everything is cut until the line
 * of sight reaches that room's floor: the wall you look over from outside, and whatever stands
 * outside it (other rooms' walls in between, floaters). Inside the room nothing is: its far walls
 * and the walls to the sides face you, and its furniture stands. With the camera over the room
 * (looking down from inside, car view) nothing is cut. Off any floor, any room counts.
 * Diorama.cutFor gives the cut for a view; cutAmount / isGhost what it does to a point.
 * Used by vslam.js (the map's points), splat-gl.js (the cockpit's splat) and vr-splat.js /
 * vr-cloud.js (VR: VR_CUT_GLSL).
 */

export const STUB_M = 0.25;            // walls kept up to this height over the floor
export const STUB_FADE_M = 0.05;
export const WALL_TOP_M = 1.4;
// the voxel map only reaches 1.30 m (mapping.js Z_MIN + Z_DIM * Z_RES): its walls are columns over
// 1.2 m, still above any counter (0.9 m) or sofa back
export const VOXEL_WALL_TOP_M = 1.2;
export const WALL_RUN_M = 1.0;
export const WALL_CELL_M = 0.05;
export const TALL_MIN_GAUSS = 3;       // Gaussians over WALL_TOP_M in a cell for it to count (stray floaters don't)
export const ENTER_FADE_M = 0.1;       // the cut fades out over this, into the room
export const FLOOR_BAND_M = [-0.15, 0.25]; // Gaussians this near the floor mark it (a cell needs TALL_MIN_GAUSS)
const SPECK_CELLS = 2;                 // floor specks smaller than this (cells) aren't a room
const CLOSE_CELLS = 10;                // gaps in the floor up to twice this (50 cm: under a sofa) closed
export const GHOST_ALPHA = 0.22;       // how much of a ghosted point shows
// how much of a ghosted Gaussian shows (photographic view): a wall is many overlapping layers of
// them, which at GHOST_ALPHA each stacked back up to a near-solid haze
export const GHOST_ALPHA_GAUSS = 0.05;
const BEARINGS = 1440;                 // 0.25°: a 5 cm cell at 11 m
const SWEEP_MS = 100;                  // the cut follows a moving view at most this often
const PAD_M = 3;                       // the grid reaches this far round the walls and floor (floaters outside)

const smooth = (e0, e1, x) => { const t = Math.max(0, Math.min(1, (x - e0) / (e1 - e0))); return t * t * (3 - 2 * t); };

function sameBytes(a, b) {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}

/**
 * A square max (grow) or min (shrink) filter of radius r cells over a 0/1 grid, separably, with
 * running counts (its cost doesn't grow with r). Off the grid counts as 0.
 */
function morph(src, w, h, r, grow) {
  const tmp = new Uint8Array(w * h), out = new Uint8Array(w * h), full = 2 * r + 1;
  const pass = (get, set, n, lines) => {
    for (let l = 0; l < lines; l++) {
      let c = 0;
      for (let k = 0; k < Math.min(r, n); k++) c += get(l, k);
      for (let i = 0; i < n; i++) {
        if (i + r < n) c += get(l, i + r);
        if (i - r - 1 >= 0) c -= get(l, i - r - 1);
        set(l, i, grow ? (c > 0 ? 1 : 0) : (c === full ? 1 : 0));
      }
    }
  };
  pass((y, x) => src[y * w + x], (y, x, v) => { tmp[y * w + x] = v; }, w, h);
  pass((x, y) => tmp[y * w + x], (x, y, v) => { out[y * w + x] = v; }, h, w);
  return out;
}

/**
 * Where the walls and rooms are and what a view cuts. Sources (named grids, as tallColumns gives:
 * 1 tall, 2 floor) are merged: walls kept to the straight runs, the floor to rooms. Sweeping a
 * view is cheap when it hasn't moved (a cell's worth).
 */
export class Diorama {
  constructor() {
    this.sources = {};
    this.walls = null;        // {x0, y0, res, w, h, data: Uint8 1 = wall}
    this.inside = null;       // the rooms' floor, same cells (Uint8 1 = in a room)
    this.rooms = null;        // Int32 room number per cell (0: none)
    this.grid = null;         // the cut: same cells, data 0..255
    this.version = 0;         // of grid
    this._dirty = false;
    this._key = '';
  }

  /** A grid ({x0, y0, res, w, h, data: bit 1 tall, bit 2 floor}) from a source ('splat', 'map'), or null. */
  setSource(name, grid) {
    const old = this.sources[name];
    if (old === grid) return;
    // the same walls again (the map's, re-read every couple of seconds): nothing to rebuild
    if (old && grid && old.x0 === grid.x0 && old.y0 === grid.y0 && old.w === grid.w && old.h === grid.h && old.res === grid.res && sameBytes(old.data, grid.data)) return;
    this.sources[name] = grid;
    this._dirty = true;
  }

  _buildWalls() {
    this._dirty = false;
    const src = Object.values(this.sources).filter(Boolean);
    this.walls = null;
    this.inside = null;
    this._key = '';
    if (!src.length) return;
    const res = WALL_CELL_M;
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const g of src) { x0 = Math.min(x0, g.x0); y0 = Math.min(y0, g.y0); x1 = Math.max(x1, g.x0 + g.w * g.res); y1 = Math.max(y1, g.y0 + g.h * g.res); }
    x0 -= PAD_M; y0 -= PAD_M; x1 += PAD_M; y1 += PAD_M;
    const w = Math.min(1024, Math.ceil((x1 - x0) / res) + 1), h = Math.min(1024, Math.ceil((y1 - y0) / res) + 1);
    const tall = new Uint8Array(w * h), floor = new Uint8Array(w * h);
    for (const g of src) {
      for (let cy = 0; cy < g.h; cy++) for (let cx = 0; cx < g.w; cx++) {
        const v = g.data[cy * g.w + cx];
        if (!v) continue;
        const X = Math.floor((g.x0 + (cx + 0.5) * g.res - x0) / res), Y = Math.floor((g.y0 + (cy + 0.5) * g.res - y0) / res);
        if (X >= 0 && Y >= 0 && X < w && Y < h) { if (v & 1) tall[Y * w + X] = 1; if (v & 2) floor[Y * w + X] = 1; }
      }
    }
    // straight runs: along one of 8 directions, most of WALL_RUN_M round the cell is tall too
    const n = Math.round(WALL_RUN_M / res), dirs = Array.from({ length: 8 }, (_, k) => [Math.cos(k * Math.PI / 8), Math.sin(k * Math.PI / 8)]);
    const run = new Uint8Array(w * h);
    for (let cy = 0; cy < h; cy++) for (let cx = 0; cx < w; cx++) {
      if (!tall[cy * w + cx]) continue;
      for (const [dx, dy] of dirs) {
        let hit = 0;
        for (let k = -n / 2; k <= n / 2; k++) {
          // a cell either side of the line counts (a wall a cell thick drawn at an angle)
          const X = Math.round(cx + dx * k), Y = Math.round(cy + dy * k);
          if (X < 0 || Y < 0 || X >= w || Y >= h) continue;
          if (tall[Y * w + X] || (X + 1 < w && tall[Y * w + X + 1]) || (Y + 1 < h && tall[(Y + 1) * w + X])) hit++;
        }
        if (hit >= 0.75 * (n + 1)) {
          // the run: its tall cells, out to its ends (a wall's last half metre, into a corner, too)
          for (let k = -n / 2; k <= n / 2; k++) {
            const X = Math.round(cx + dx * k), Y = Math.round(cy + dy * k);
            if (X >= 0 && Y >= 0 && X < w && Y < h && tall[Y * w + X]) run[Y * w + X] = 1;
          }
          break;
        }
      }
    }
    const data = new Uint8Array(w * h);   // grown by a cell: a wall's Gaussians spread a little
    for (let cy = 0; cy < h; cy++) for (let cx = 0; cx < w; cx++) {
      if (!run[cy * w + cx]) continue;
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        const X = cx + dx, Y = cy + dy;
        if (X >= 0 && Y >= 0 && X < w && Y < h) data[Y * w + X] = 1;
      }
    }
    this.walls = { x0, y0, res, w, h, data };
    // the rooms: the floor without its specks (floaters level with it), gaps closed, off the walls
    let ins = morph(morph(floor, w, h, SPECK_CELLS, false), w, h, SPECK_CELLS, true);
    ins = morph(morph(ins, w, h, CLOSE_CELLS, true), w, h, CLOSE_CELLS, false);
    for (let i = 0; i < w * h; i++) if (data[i]) ins[i] = 0;
    this.inside = ins;
    // rooms: the floor's connected parts (4-neighbours), the walls between them
    const rooms = new Int32Array(w * h), stack = new Int32Array(w * h);
    let nRoom = 0;
    for (let i = 0; i < w * h; i++) {
      if (!ins[i] || rooms[i]) continue;
      rooms[i] = ++nRoom;
      let sp = 0; stack[sp++] = i;
      while (sp) {
        const k = stack[--sp], x = k % w, y = (k / w) | 0;
        if (x > 0 && ins[k - 1] && !rooms[k - 1]) { rooms[k - 1] = nRoom; stack[sp++] = k - 1; }
        if (x < w - 1 && ins[k + 1] && !rooms[k + 1]) { rooms[k + 1] = nRoom; stack[sp++] = k + 1; }
        if (y > 0 && ins[k - w] && !rooms[k - w]) { rooms[k - w] = nRoom; stack[sp++] = k - w; }
        if (y < h - 1 && ins[k + w] && !rooms[k + w]) { rooms[k + w] = nRoom; stack[sp++] = k + w; }
      }
    }
    this.rooms = rooms;
    this.grid = { x0, y0, res, w, h, data: new Uint8Array(w * h), version: 0 };
  }

  /**
   * The cut for a view, or null (off, or no walls known): {k, z: the stub's top (map), fz: the
   * floor, grid}. eye: the camera (map xyz), at: the middle of the view (map xy: its room is the one
   * looked at), fz: the floor, now: sweep at once however lately the last was.
   */
  cutFor(on, eye, at, fz = 0, now = false) {
    if (!on) return null;
    if (this._dirty) this._buildWalls();
    const W = this.walls;
    if (!W) return null;
    const q = (v) => Math.round(v / W.res);
    const room = this.roomAt(at);
    const key = `${q(eye[0])},${q(eye[1])},${room}`;
    // at most every SWEEP_MS while the view glides (a sweep of a big map takes tens of ms); at once on a jump
    const t = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const p = this._sweptView, jump = !p || Math.hypot(eye[0] - p[0], eye[1] - p[1]) > 0.5;
    if (key !== this._key && (now || !this._key || jump || !(t - this._sweptAt < SWEEP_MS))) {
      this._key = key; this._sweptAt = t; this._sweptView = [eye[0], eye[1]]; this._sweep(eye, room);
    }
    return { k: 1, z: fz + STUB_M, fz, grid: this.grid };
  }

  /** The room (number) under a point (map xy), or the nearest within 0.5 m; 0: none. */
  roomAt(p) {
    const W = this.walls, R = this.rooms;
    if (!W || !R || !p) return 0;
    const X = Math.floor((p[0] - W.x0) / W.res), Y = Math.floor((p[1] - W.y0) / W.res), n = Math.round(0.5 / W.res);
    let best = 0, bd = Infinity;
    for (let dy = -n; dy <= n; dy++) for (let dx = -n; dx <= n; dx++) {
      const x = X + dx, y = Y + dy;
      if (x < 0 || y < 0 || x >= W.w || y >= W.h) continue;
      const r = R[y * W.w + x], d = dx * dx + dy * dy;
      if (r && d < bd) { bd = d; best = r; }
    }
    return best;
  }

  _sweep(eye, room = 0) {
    const W = this.walls, G = this.grid, { x0, y0, res, w, h } = W, R = this.rooms;
    // the room looked at (or, off any floor, every room)
    const ins = room ? R.map((r) => (r === room ? 1 : 0)) : this.inside;
    const ex = eye[0], ey = eye[1];
    // how far out each bearing from the camera first reaches a room's floor (Infinity: never)
    const enter = new Float32Array(BEARINGS).fill(Infinity);
    const far = Math.hypot(Math.max(Math.abs(ex - x0), Math.abs(x0 + w * res - ex)), Math.max(Math.abs(ey - y0), Math.abs(y0 + h * res - ey)));
    const cx0 = Math.floor((ex - x0) / res), cy0 = Math.floor((ey - y0) / res);
    const eyeInside = cx0 >= 0 && cy0 >= 0 && cx0 < w && cy0 < h && ins[cy0 * w + cx0];
    let maxEnter = 0;
    if (!eyeInside) {
      for (let b = 0; b < BEARINGS; b++) {
        const a = (b + 0.5) * 2 * Math.PI / BEARINGS, dx = Math.cos(a), dy = Math.sin(a);
        for (let r = 0; r < far; r += res * 0.5) {
          const X = Math.floor((ex + dx * r - x0) / res), Y = Math.floor((ey + dy * r - y0) / res);
          if (X < 0 || Y < 0 || X >= w || Y >= h) continue;   // (the camera may be off the grid)
          if (ins[Y * w + X]) { enter[b] = r; if (r > maxEnter) maxEnter = r; break; }
        }
      }
    }
    const out = G.data;
    out.fill(0);
    if (!eyeInside) {
      const lim = maxEnter + ENTER_FADE_M;
      for (let cy = 0; cy < h; cy++) {
        const py = y0 + (cy + 0.5) * res - ey;
        if (Math.abs(py) > lim) continue;
        for (let cx = 0; cx < w; cx++) {
          const px = x0 + (cx + 0.5) * res - ex, r = Math.hypot(px, py);
          if (r > lim) continue;
          let a = Math.atan2(py, px);
          if (a < 0) a += 2 * Math.PI;
          const rin = enter[Math.min(BEARINGS - 1, Math.floor(a * BEARINGS / (2 * Math.PI)))];
          if (rin === Infinity) continue;
          const v = 1 - smooth(rin, rin + ENTER_FADE_M, r);
          if (v > 0) out[cy * w + cx] = Math.round(v * 255);
        }
      }
    }
    G.version = ++this.version;
  }
}

/**
 * The Diorama in a worker (diorama-worker.js), for the live views: building the rooms and sweeping
 * a big map takes tens to hundreds of ms, too long for the frame. Same calls; cutFor returns the
 * latest cut the worker has sent (a frame or two behind a moving camera), asking for a new one when
 * the camera has moved a cell or the walls have changed.
 */
export class DioramaWorker {
  constructor() {
    this.sources = {};
    this.grid = null;
    this.version = 0;
    this._gen = 0;            // of the sources
    this._asked = '';         // what the last request was for
    this._busy = false;
    this._next = null;
    this.worker = new Worker(new URL('./diorama-worker.js', import.meta.url), { type: 'module' });
    this.worker.onmessage = (e) => {
      this._busy = false;
      const g = e.data.grid;
      if (!g) this.grid = null;
      else if (this.grid && this.grid.w === g.w && this.grid.h === g.h && this.grid.x0 === g.x0 && this.grid.y0 === g.y0) { this.grid.data.set(g.data); this.grid.version = ++this.version; }
      else this.grid = { ...g, version: ++this.version };
      if (this._next) { const n = this._next; this._next = null; this._ask(n); }
    };
  }

  setSource(name, grid) {
    const old = this.sources[name];
    if (old === grid) return;
    if (old && grid && old.x0 === grid.x0 && old.y0 === grid.y0 && old.w === grid.w && old.h === grid.h && old.res === grid.res && sameBytes(old.data, grid.data)) return;
    this.sources[name] = grid;
    this._gen++;
    this.worker.postMessage({ op: 'source', name, grid });
  }

  _ask(view) {
    if (this._busy) { this._next = view; return; }
    this._busy = true;
    this.worker.postMessage({ op: 'view', ...view });
  }

  cutFor(on, eye, at, fz = 0) {
    if (!on) return null;
    const key = `${Math.round(eye[0] / WALL_CELL_M)},${Math.round(eye[1] / WALL_CELL_M)},${Math.round(at[0] / 0.25)},${Math.round(at[1] / 0.25)},${this._gen}`;
    if (key !== this._asked) { this._asked = key; this._ask({ eye: [eye[0], eye[1], eye[2]], at: [at[0], at[1]] }); }
    return this.grid ? { k: 1, z: fz + STUB_M, fz, grid: this.grid } : null;
  }
}

/** How much of a point (map wx, wy, wz) is cut away, 0..1. (Further arguments are ignored.) */
export function cutAmount(cut, wx, wy, wz) {
  if (!cut || wz <= cut.z) return 0;
  const g = cut.grid, X = Math.floor((wx - g.x0) / g.res), Y = Math.floor((wy - g.y0) / g.res);
  if (X < 0 || Y < 0 || X >= g.w || Y >= g.h) return 0;
  const v = g.data[Y * g.w + X];
  return v ? cut.k * (v / 255) * smooth(cut.z, cut.z + STUB_FADE_M, wz) : 0;
}

/**
 * Whether a point is drawn as a ghost: cut amounts between 0 and 1 dither by a hash of its position
 * (steady from frame to frame), so the edge of the cutaway fades instead of a hard line.
 */
export function isGhost(cut, wx, wy, wz) {
  const a = cutAmount(cut, wx, wy, wz);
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
 * The tall and floor cells of a set of points (map metres, flat xyz): {x0, y0, res, w, h, data:
 * Uint8Array (bit 1 tall, bit 2 floor)}, or null. A cell is tall with TALL_MIN_GAUSS points over
 * WALL_TOP_M above floorZ, floor with as many in FLOOR_BAND_M round it.
 */
export function tallColumns(world, count, floorZ = 0) {
  if (!count) return null;
  const zc = floorZ + WALL_TOP_M;
  // the grid's bounds: round the tall points, past the outermost 0.5% each way (scan floaters far off)
  const xs = [], ys = [], step = Math.max(1, Math.floor(count / 200000));
  const f0 = floorZ + FLOOR_BAND_M[0], f1 = floorZ + FLOOR_BAND_M[1];
  for (let i = 0; i < count; i += step) { const z = world[i * 3 + 2]; if (z > zc || (z >= f0 && z <= f1)) { xs.push(world[i * 3]); ys.push(world[i * 3 + 1]); } }
  if (!xs.length) return null;
  const q = (a, f) => a[Math.min(a.length - 1, Math.floor(f * a.length))];
  const fx = Float64Array.from(xs).sort(), fy = Float64Array.from(ys).sort();
  const x0 = q(fx, 0.005) - 0.5, y0 = q(fy, 0.005) - 0.5, x1 = q(fx, 0.995) + 0.5, y1 = q(fy, 0.995) + 0.5;
  const res = WALL_CELL_M, w = Math.min(1024, Math.ceil((x1 - x0) / res) + 1), h = Math.min(1024, Math.ceil((y1 - y0) / res) + 1);
  const n = new Uint16Array(w * h), nf = new Uint16Array(w * h);
  for (let i = 0; i < count; i++) {
    const z = world[i * 3 + 2], isTall = z > zc;
    if (!isTall && !(z >= f0 && z <= f1)) continue;
    const cx = Math.floor((world[i * 3] - x0) / res), cy = Math.floor((world[i * 3 + 1] - y0) / res);
    if (cx < 0 || cy < 0 || cx >= w || cy >= h) continue;
    const k = cy * w + cx;
    if (isTall) { if (n[k] < 65535) n[k]++; } else if (nf[k] < 65535) nf[k]++;
  }
  const data = new Uint8Array(w * h);
  let any = false;
  for (let i = 0; i < w * h; i++) {
    if (n[i] >= TALL_MIN_GAUSS) { data[i] |= 1; any = true; }
    if (nf[i] >= TALL_MIN_GAUSS) data[i] |= 2;
  }
  return any ? { x0, y0, res, w, h, data } : null;
}

/**
 * The map's own tall and floor cells (mapping.js VoxelMap or brain-link.js VoxelReplica: each
 * column's top, maxZ, and its known ground, groundZ), cropped to where there are any, as
 * tallColumns gives; or null.
 */
export function voxelWalls(vm, floorZ = 0) {
  if (!vm?.maxZ) return null;
  const { dim, res } = vm, zc = floorZ + VOXEL_WALL_TOP_M;
  const gz = vm.groundZ, cell = (i) => (vm.maxZ[i] > zc ? 1 : 0) | (gz && Number.isFinite(gz[i]) ? 2 : 0);
  let gx0 = dim, gy0 = dim, gx1 = -1, gy1 = -1, anyTall = false;
  for (let i = 0; i < vm.maxZ.length; i++) {
    const v = cell(i);
    if (!v) continue;
    if (v & 1) anyTall = true;
    const gx = i % dim, gy = (i / dim) | 0;
    if (gx < gx0) gx0 = gx; if (gx > gx1) gx1 = gx; if (gy < gy0) gy0 = gy; if (gy > gy1) gy1 = gy;
  }
  if (!anyTall) return null;
  const w = gx1 - gx0 + 1, h = gy1 - gy0 + 1, data = new Uint8Array(w * h);
  for (let gy = gy0; gy <= gy1; gy++) for (let gx = gx0; gx <= gx1; gx++) data[(gy - gy0) * w + gx - gx0] = cell(gy * dim + gx);
  return { x0: vm.originX - vm.half + gx0 * res, y0: vm.originY - vm.half + gy0 * res, res, w, h, data };
}
