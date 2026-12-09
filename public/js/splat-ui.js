/**
 * Splats on the map (Options → Splats, or drop a file on the map).
 *
 * A splat (Spirula Studio or any 3DGS .ply / .splat / .spz) is read and analysed in a worker
 * (splat-worker.js), uploaded to the server as a compact copy (relay/relay.py SplatStore), so every
 * device that logs in has it, and placed on the truck's map by itself (splat-align.js): up, scale,
 * rotation and position are all found from the map. Once placed it follows the map (a cheap
 * re-fit every few seconds as the map grows or bends) and searches again when the fit is lost; a
 * good placement is saved with the splat so the next device starts from it.
 *
 * When no placement is confident, the best guess is used anyway (provisional): it follows the map
 * like any placement (on a looser test), the search goes on as the map grows, and a confident
 * placement or a clearly better guess replaces it. If it's wrong, hide the splat and Re-match later
 * (a fresh search, whatever it finds). A provisional placement is saved with the splat only when
 * no confident one is.
 *
 * Drawn on the map: top-down (2D) as an image of what is near the floor, coloured; in the 3D map
 * photographic only (every Gaussian as the trainer made it, splat-gl.js; the full set is uploaded
 * next to the compact copy and kept in its own worker, splat-gauss-worker.js). A splat without the
 * full set (uploaded before it was kept) or a browser without WebGL2 shows nothing in 3D. The
 * ceiling is left out so the room can be seen.
 *
 * With nothing chosen on this device (never, not None), the server's only splat loads by itself.
 */
import { GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { GaussianView } from './splat-gl.js';

const SELECTED_KEY = 'carpresence.splat.selected.v1';
const NONE = 'none';             // SELECTED_KEY when None was chosen: no automatic loading
const SHOW_KEY = 'carpresence.splat.show.v1';
const OPACITY_KEY = 'carpresence.splat.opacity.v1';
// Phones draw fewer Gaussians (softer, but smooth)
const PHONE = navigator.maxTouchPoints > 0 && Math.min(screen.width, screen.height) < 900;
const GAUSS_BUDGET = PHONE ? 500_000 : 2_000_000;
const WITH_SH = !PHONE;          // view-dependent colour: tens of MB more to download and three more texture reads a Gaussian
const CHECK_EVERY_MS = 8000;
const TOPDOWN_RES_M = 0.02;

export class SplatLayer {
  constructor({ vslam, mapCanvas, log = () => {} }) {
    this.vslam = vslam;
    this.mapCanvas = mapCanvas;
    this.log = log;
    this.$ = (id) => document.getElementById(id);
    this.list = [];
    this.active = null;          // { id, name, n, pos, rgba }
    this.result = null;          // last placement { ok, T, pose, quality, accepted?, ... }
    this.world = null;           // the placed points: { n, xyz: Float32Array, rgba, order (by z) }
    this.topdown = null;         // { canvas, x0, y1, res }
    this.busy = false;
    this.lastCheck = 0;
    this.lastFullAt = 0;
    this.lastFullOcc = 0;
    this.misses = 0;
    this.savedT = null;
    this.rid = 0;
    this.pending = new Map();
    this.show = localStorage.getItem(SHOW_KEY) !== '0';
    this.opacity = +(localStorage.getItem(OPACITY_KEY) || 0.7);
    this.worker = new Worker(new URL('./splat-worker.js', import.meta.url), { type: 'module' });
    this.worker.onmessage = (e) => {
      const p = this.pending.get(e.data.rid);
      if (!p) return;
      this.pending.delete(e.data.rid);
      e.data.ok ? p.resolve(e.data) : p.reject(new Error(e.data.error));
    };
    // Photographic view: the full Gaussians in their own worker, drawn with WebGL2
    this.gview = null;
    this.gauss = { n: 0, gen: 0, placing: false, placeAgain: null, sorting: false, sortKey: '', drawn: {}, note: '' };   // drawn: per pass, the key it was last drawn for and its picture
    this.gworker = new Worker(new URL('./splat-gauss-worker.js', import.meta.url), { type: 'module' });
    this.gworker.onmessage = this.worker.onmessage;
    // A worker that fails (a module that doesn't load, out of memory) answers nothing: fail what waits
    const failed = (e) => {
      for (const [rid, p] of this.pending) { this.pending.delete(rid); p.reject(new Error(e.message || 'splat worker failed')); }
    };
    this.worker.onerror = failed;
    this.gworker.onerror = failed;
    this._wire();
    this.refreshList().then(() => {
      const id = localStorage.getItem(SELECTED_KEY);
      if (id && this.list.some((s) => s.id === id)) this.select(id);
      else if (id !== NONE && this.list.length === 1) this.select(this.list[0].id);   // the only one
    });
  }

  call(op, data = {}, transfer = [], worker = this.worker) {
    const rid = ++this.rid;
    return new Promise((resolve, reject) => {
      this.pending.set(rid, { resolve, reject });
      worker.postMessage({ rid, op, ...data }, transfer);
    });
  }

  gcall(op, data = {}, transfer = []) { return this.call(op, data, transfer, this.gworker); }

  photoNote(text) {
    this.gauss.note = text;
    const el = this.$('splat-photo');
    if (el) el.textContent = text;
  }

  /** A full Gaussian set (GSP1) for the current splat: into the worker, then placed when the splat is. */
  async _setGaussians(buf, gen = this.gauss.gen) {
    if (!GaussianView.supported()) { this.photoNote('The 3D view of a splat needs WebGL2: not shown in 3D on this browser.'); return; }
    const { n } = await this.gcall('set', { buf }, [buf]);
    if (gen !== this.gauss.gen) return;
    this.gauss.n = n; this.gauss.shK = 0;
    this._photoSummary();
    if (this.result?.ok) this._placeGaussians(this.result);
  }

  /** View-dependent colour (GSH1) for the Gaussians just set: placed again with it. */
  async _setSH(buf, gen = this.gauss.gen) {
    const { shK } = await this.gcall('setSH', { buf }, [buf]);
    if (gen !== this.gauss.gen) return;
    this.gauss.shK = shK;
    this._photoSummary();
    this.gauss.placedT = null;
    if (this.result?.ok) this._placeGaussians(this.result);
  }

  _photoSummary(extra = '') {
    const { n, shK } = this.gauss;
    this.photoNote(`Photographic view: ${n.toLocaleString()} Gaussians${n > GAUSS_BUDGET ? ` (${GAUSS_BUDGET.toLocaleString()} on this device)` : ''}${shK ? `, with view-dependent colour (degree ${shK === 3 ? 1 : shK === 8 ? 2 : 3})` : ''}.${extra}`);
  }

  async _loadGaussians(entry) {
    const gen = this.gauss.gen;
    if (!entry.gaussians) { this.photoNote('Not shown in 3D: this splat was saved without its Gaussians. Load the original file again.'); return; }
    try {
      this.photoNote(`Downloading the photographic copy (${(entry.gaussians.bytes / 1e6).toFixed(0)} MB)…`);
      const r = await fetch(`/api/splats/${entry.id}/gaussians`);
      if (!r.ok) throw new Error(`${r.status}`);
      const buf = await r.arrayBuffer();
      if (gen === this.gauss.gen) await this._setGaussians(buf, gen);
    } catch (err) {
      if (gen === this.gauss.gen) this.photoNote(`Photographic copy not loaded (${err.message}): not shown in 3D.`);
      return;
    }
    if (!WITH_SH || !entry.sh || gen !== this.gauss.gen) return;
    try {
      this._photoSummary(` Downloading the view-dependent colour (${(entry.sh.bytes / 1e6).toFixed(0)} MB)…`);
      const r = await fetch(`/api/splats/${entry.id}/sh`);
      if (!r.ok) throw new Error(`${r.status}`);
      const buf = await r.arrayBuffer();
      if (gen === this.gauss.gen) await this._setSH(buf, gen);
    } catch (err) {
      if (gen === this.gauss.gen) this._photoSummary(` View-dependent colour not loaded (${err.message}).`);
    }
  }

  /** Put the Gaussians where placement r puts the splat (in the worker), then sort for the view. */
  async _placeGaussians(r) {
    if (!this.gauss.n || !r?.T) return;
    const last = this.gauss.placedT;
    if (last && this.gview?.count && r.T.every((v, i) => Math.abs(v - last[i]) < 0.003)) return;   // refits that hardly move
    if (this.gauss.placing) { this.gauss.placeAgain = r; return; }
    this.gauss.placing = true;
    const gen = this.gauss.gen;
    try {
      const zMax = r.plan?.hasCeil ? 0.8 * r.plan.heightM : 1.8;
      const res = await this.gcall('place', { T: r.T, zMin: -0.15, zMax, budget: GAUSS_BUDGET, withSH: WITH_SH && !!this.gauss.shK });
      if (gen !== this.gauss.gen) return;
      this.gview = this.gview || new GaussianView();
      this.gview.setData(res, r.T);
      // its walls, for the map's dollhouse cutaway (map-cutaway.js)
      if (!this.vslam.diorama) this.vslam.cutawayView(false, [0, 0, 0], [0, 0]);
      this.vslam.diorama.setSource('splat', res.tall || null);
      this.gauss.placeGen = (this.gauss.placeGen || 0) + 1;   // a sort begun before this is for the old set
      this.gauss.placedT = r.T;
      this.gauss.sortKey = ''; this.gauss.drawn = {};
    } catch (err) {
      this.photoNote(`Photographic view failed (${err.message}).`);
    } finally {
      this.gauss.placing = false;
      const again = this.gauss.placeAgain;
      this.gauss.placeAgain = null;
      if (again && gen === this.gauss.gen) this._placeGaussians(again);
    }
  }

  _resetGaussians() {
    this.gauss.gen++;
    this.gauss.n = 0; this.gauss.shK = 0; this.gauss.sortKey = ''; this.gauss.drawn = {}; this.gauss.placedT = null;
    if (this.gview) { this.gview.count = 0; this.gview.pending = null; }
    this.vslam.diorama?.setSource('splat', null);
    this.photoNote('');
  }

  status(text) {
    const el = this.$('splat-status');
    if (el) el.textContent = text;
  }

  _wire() {
    const file = this.$('splat-file');
    this.$('btn-splat-load')?.addEventListener('click', () => file.click());
    file?.addEventListener('change', () => { if (file.files[0]) this.loadFile(file.files[0]); file.value = ''; });
    this.$('btn-splat-match')?.addEventListener('click', () => { if (this.active) this.match(true, true); });
    this.$('btn-splat-delete')?.addEventListener('click', () => this.deleteSelected());
    this.$('splat-select')?.addEventListener('change', (e) => this.select(e.target.value));
    const show = this.$('chk-splat-show');
    if (show) { show.checked = this.show; show.addEventListener('change', () => { this.show = show.checked; localStorage.setItem(SHOW_KEY, this.show ? '1' : '0'); }); }
    const op = this.$('slider-splat-opacity');
    if (op) { op.value = this.opacity; op.addEventListener('input', () => { this.opacity = +op.value; localStorage.setItem(OPACITY_KEY, String(this.opacity)); }); }
    // Drop a file anywhere on the map
    const target = this.mapCanvas?.parentElement || this.mapCanvas;
    target?.addEventListener('dragover', (e) => { if ([...(e.dataTransfer?.items || [])].some((i) => i.kind === 'file')) e.preventDefault(); });
    target?.addEventListener('drop', (e) => {
      const f = e.dataTransfer?.files?.[0];
      if (!f) return;
      e.preventDefault();
      this.loadFile(f);
    });
  }

  async refreshList() {
    try {
      const r = await fetch('/api/splats', { cache: 'no-store' });
      if (!r.ok) throw new Error(`${r.status}`);
      this.list = await r.json();
    } catch { this.list = this.list || []; }
    const sel = this.$('splat-select');
    if (!sel) return;
    const cur = this.active?.id || '';
    sel.innerHTML = '<option value="">None</option>' + this.list.map((s) =>
      `<option value="${s.id}">${escapeHtml(s.name)} (${(s.points / 1000).toFixed(0)}k)</option>`).join('');
    sel.value = this.list.some((s) => s.id === cur) ? cur : '';
  }

  async loadFile(f) {
    if (this.busy) { this.status('Busy with the last splat: try again in a moment.'); return; }
    this.busy = true;
    try {
      this.status(`Reading ${f.name} (${(f.size / 1e6).toFixed(0)} MB)…`);
      const buf = await f.arrayBuffer();
      const r = await this.call('read', { buf, name: f.name }, [buf]);
      this._setCloud({ id: null, name: f.name, n: r.n, pos: r.pos, rgba: r.rgba });
      this.status(`${r.n.toLocaleString()} points (of ${r.original.toLocaleString()}). Saving on the server…`);
      let entry = null;
      try {
        const up = await fetch(`/api/splats?name=${encodeURIComponent(f.name)}`, { method: 'POST', body: r.compact, headers: { 'Content-Type': 'application/octet-stream' } });
        entry = await up.json();
        if (!up.ok) throw new Error(entry.error || up.status);
      } catch (err) {
        this.status(`Not saved on the server (${err.message}): shown on this device only.`);
        entry = null;
      }
      if (entry) {
        this.active.id = entry.id;
        localStorage.setItem(SELECTED_KEY, entry.id);
        await this.refreshList();
      }
      this.busy = false;
      const placing = this.match(true);
      if (r.gauss) {
        // The full Gaussians: saved on the server too (for the photographic view on every device)
        const gauss = r.gauss, gen = this.gauss.gen;
        if (entry) {
          this.photoNote(`Saving the photographic copy (${(gauss.byteLength / 1e6).toFixed(0)} MB) on the server…`);
          try {
            const up = await fetch(`/api/splats/${entry.id}/gaussians`, { method: 'POST', body: gauss, headers: { 'Content-Type': 'application/octet-stream' } });
            if (!up.ok) throw new Error((await up.json().catch(() => ({}))).error || up.status);
            await this.refreshList();
          } catch (err) {
            this.photoNote(`Photographic copy not saved on the server (${err.message}).`);
          }
        }
        if (gen === this.gauss.gen) await this._setGaussians(gauss, gen);
        if (r.sh && gen === this.gauss.gen) {
          const sh = r.sh;
          if (entry) {
            this._photoSummary(` Saving the view-dependent colour (${(sh.byteLength / 1e6).toFixed(0)} MB) on the server…`);
            try {
              const up = await fetch(`/api/splats/${entry.id}/sh`, { method: 'POST', body: sh, headers: { 'Content-Type': 'application/octet-stream' } });
              if (!up.ok) throw new Error((await up.json().catch(() => ({}))).error || up.status);
              await this.refreshList();
            } catch (err) {
              this._photoSummary(` View-dependent colour not saved on the server (${err.message}).`);
            }
          }
          if (WITH_SH && gen === this.gauss.gen) await this._setSH(sh, gen);
          else if (gen === this.gauss.gen) this._photoSummary();
        }
      } else this.photoNote('This file has no Gaussian shapes (a point cloud): placed and shown in 2D only.');
      await placing;
    } catch (err) {
      this.status(`Couldn't load ${f.name}: ${err.message}`);
    } finally { this.busy = false; }
  }

  async select(id) {
    if (!id) { this._clear(); localStorage.setItem(SELECTED_KEY, NONE); return; }
    if (this.active?.id === id) return;
    if (this.busy) return;
    const entry = this.list.find((s) => s.id === id);
    if (!entry) return;
    this.busy = true;
    try {
      this.status(`Downloading ${entry.name}…`);
      const r0 = await fetch(`/api/splats/${id}`);
      if (!r0.ok) throw new Error(`${r0.status}`);
      const buf = await r0.arrayBuffer();
      const r = await this.call('load', { buf }, [buf]);
      this._setCloud({ id, name: entry.name, n: r.n, pos: r.pos, rgba: r.rgba });
      this._loadGaussians(entry);
      localStorage.setItem(SELECTED_KEY, id);
      const sel = this.$('splat-select');
      if (sel) sel.value = id;
      this.busy = false;
      // Start from where it was last placed (another device, an earlier visit), if it still fits
      if (entry.align?.T) {
        const { pose } = await this.call('pose', { T: entry.align.T });
        if (pose && await this._refineFrom(pose, this.mapSnapshot(), !!entry.align.accepted, !!entry.align.provisional)) return;
      }
      await this.match(true);
    } catch (err) {
      this.status(`Couldn't load the splat: ${err.message}`);
    } finally { this.busy = false; }
  }

  async deleteSelected() {
    const id = this.active?.id || this.$('splat-select')?.value;
    if (!id) return;
    const entry = this.list.find((s) => s.id === id);
    if (!confirm(`Delete "${entry?.name || id}" from the server, for every device?`)) return;
    const r = await fetch(`/api/splats/${id}/delete`, { method: 'POST' });
    if (!r.ok) { this.status(`Not deleted: ${(await r.json().catch(() => ({}))).error || r.status}`); return; }
    this._clear();
    localStorage.removeItem(SELECTED_KEY);
    await this.refreshList();
    this.status('Deleted.');
  }

  _clear() {
    this.active = null; this.result = null; this.world = null; this.topdown = null;
    this._resetGaussians();
    const s = this.$('splat-summary'); if (s) s.textContent = '';
    this.status('Load a splat to place it on the map.');
  }

  _setCloud(c) {
    this.active = c;
    this.result = null; this.world = null; this.topdown = null;
    this._resetGaussians();
    this.misses = 0; this.lastFullOcc = 0; this.savedT = null;
  }

  /** The map now, for the worker (copied: the map keeps changing). */
  mapSnapshot() {
    const v = this.vslam;
    if (!v.logOdds) return null;
    return { lo: v.logOdds.slice(), dim: GRID_DIM, res: GRID_RES_M,
      x0: (v.gridOriginX || 0) - MAP_HALF_M, y0: (v.gridOriginY || 0) - MAP_HALF_M, groundZ: 0 };
  }

  occupiedCells() {
    const lo = this.vslam.logOdds;
    if (!lo) return 0;
    let n = 0;
    for (let i = 0; i < lo.length; i++) if (lo[i] > 0.6) n++;
    return n;
  }

  /** full: search the whole map (else follow the current placement); fresh: take what it finds (Re-match). */
  async match(full, fresh = false) {
    if (!this.active || this.busy) return;
    const map = this.mapSnapshot();
    if (!map) return;
    this.busy = true;
    try {
      if (!full && this.result?.ok) { await this._refineFrom(this.result.pose, map); return; }
      this.status('Placing the splat on the map…');
      this.lastFullAt = performance.now();
      this.lastFullOcc = this.occupiedCells();
      const { result } = await this.call('align', { map });
      this._apply(result, true, fresh);
    } catch (err) {
      this.status(`Matching failed: ${err.message}`);
    } finally { this.busy = false; }
  }

  async _refineFrom(pose, map = this.mapSnapshot(), accepted = !!this.result?.accepted, provisional = !!this.result?.provisional) {
    if (!map) return false;
    const { result } = await this.call('refine', { map, pose, opts: { accepted, loose: provisional } });
    // a provisional placement becomes a confident one when it passes the full test
    if (result.ok) { this.misses = 0; this._apply({ ...result, accepted, provisional: provisional && !result.confident }, false); return true; }
    this.misses++;
    return false;
  }

  _apply(r, fromSearch, fresh = false) {
    const q = r.quality || {};
    const summary = this.$('splat-summary');
    if (!r.ok) {
      if (!fromSearch) return;
      const cur = this.result?.ok ? this.result : null;
      // Nothing confident: the best guess is used (provisional), unless a placement is in use and
      // this isn't clearly better (or a Re-match asked for whatever the search finds)
      const better = !cur || fresh || (cur.provisional && (q.score || 0) > (cur.quality?.score || 0) + 0.02);
      if (!(r.T && (q.score || 0) > 0.02 && better)) {
        if (!cur) {
          this.result = null;
          this.status(`${this.active?.name || 'Splat'}: ${r.reason}. It tries again as the map grows.`);
          if (summary) summary.textContent = 'not placed';
        }
        return;
      }
      r = { ...r, ok: true, provisional: true };
    }
    const moved = !this.result?.T || !this.world || r.T.some((v, i) => Math.abs(v - this.result.T[i]) > 1e-4);
    this.result = { ...r, accepted: !!r.accepted, provisional: !!r.provisional, at: Date.now() };
    if (moved) { this._placePoints(); }
    const pct = Math.round((q.precision || 0) * 100), unit = `1 splat unit = ${(r.scaleMPerUnit).toPrecision(3)} m`;
    if (r.provisional) {
      this.status(`${this.active.name}: placed on its best guess, not yet confident (${pct}% of its walls on the map's, ${Math.round((q.freeHits || 0) * 100)}% on floor the lidar saw empty; ${unit}). It keeps checking as the map grows and moves it if a better fit turns up; if it's wrong, hide it and Re-match later.`);
      if (summary) summary.textContent = 'placed (best guess)';
    } else {
      this.status(`${this.active.name}: placed${r.accepted ? ' (accepted by a person)' : ''}. ${pct}% of its walls on the map's, ${Math.round((q.recall || 0) * 100)}% of the map's obstacles there explained; ${unit}${r.plan?.hasCeil ? `, room ${r.plan.heightM.toFixed(2)} m high` : ''}.`);
      if (summary) summary.textContent = 'placed';
    }
    // Save the placement with the splat, so the next device starts from it (a best guess only over
    // nothing or another best guess)
    const entry = this.list.find((x) => x.id === this.active.id);
    const mayOverwrite = !r.provisional || !entry?.align || entry.align.provisional;
    if (this.active.id && mayOverwrite && (fromSearch || !this.savedT || r.T.some((v, i) => Math.abs(v - this.savedT[i]) > 0.02))) {
      this.savedT = r.T;
      const align = { T: r.T, quality: q, accepted: !!r.accepted, provisional: !!r.provisional };
      if (entry) entry.align = align;
      fetch(`/api/splats/${this.active.id}/align`, { method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(align) }).catch(() => {});
    }
  }

  /** The splat's points in map coordinates, without the ceiling, sorted by height. */
  _placePoints(r = this.result) {
    const { pos, rgba, n } = this.active, T = r.T;
    const zMax = r.plan?.hasCeil ? 0.8 * r.plan.heightM : 1.8;
    const xyz = new Float32Array(n * 3), keep = [];
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (let i = 0; i < n; i++) {
      const px = pos[i * 3], py = pos[i * 3 + 1], pz = pos[i * 3 + 2];
      const x = T[0] * px + T[1] * py + T[2] * pz + T[3], y = T[4] * px + T[5] * py + T[6] * pz + T[7], z = T[8] * px + T[9] * py + T[10] * pz + T[11];
      xyz[i * 3] = x; xyz[i * 3 + 1] = y; xyz[i * 3 + 2] = z;
      if (z < -0.15 || z > zMax || rgba[i * 4 + 3] < 40) continue;
      keep.push(i);
      if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
    }
    keep.sort((a, b) => xyz[a * 3 + 2] - xyz[b * 3 + 2]);
    this.world = { xyz, rgba, order: Uint32Array.from(keep) };
    // Top-down image: higher points drawn last, so tops of things show
    const res = Math.max(TOPDOWN_RES_M, (Math.max(x1 - x0, y1 - y0) || 1) / 2048);
    const W = Math.max(1, Math.ceil((x1 - x0) / res)), H = Math.max(1, Math.ceil((y1 - y0) / res));
    const canvas = document.createElement('canvas');
    canvas.width = W; canvas.height = H;
    const ctx = canvas.getContext('2d');
    const img = ctx.createImageData(W, H), pix = new Uint32Array(img.data.buffer);
    for (const i of keep) {
      const cx = Math.floor((xyz[i * 3] - x0) / res), cy = Math.floor((y1 - xyz[i * 3 + 1]) / res);
      if (cx < 0 || cy < 0 || cx >= W || cy >= H) continue;
      pix[cy * W + cx] = (255 << 24) | (rgba[i * 4 + 2] << 16) | (rgba[i * 4 + 1] << 8) | rgba[i * 4];
    }
    ctx.putImageData(img, 0, 0);
    this.topdown = { canvas, x0, y1, res };
   
    this._placeGaussians(r);
  }

  /** Called every frame; cheap unless a check is due. */
  tick(nowMs) {
    if (!this.active || this.busy || nowMs - this.lastCheck < CHECK_EVERY_MS) return;
    this.lastCheck = nowMs;
    const occ = this.occupiedCells(), grown = occ > this.lastFullOcc * 1.15 + 20;
    if (this.result?.ok && this.misses < 2) {
      // a best guess in use: search again too as the map grows (or every 30 s), for a better one
      if (this.result.provisional && (grown || nowMs - this.lastFullAt > 30000)) { this.match(true); return; }
      this.match(false);
      return;
    }
    // Not placed (or lost): search again once the map has grown, or now and then
    if (grown || nowMs - this.lastFullAt > 60000) { this.misses = 0; this.match(true); }
  }

  /**
   * pass (3D): undefined draws it all; 'far' what isn't in front of the truck and 'near' what is,
   * for the cockpit to draw the truck between the two (truck-occlusion.js).
   */
  draw(ctx, W, H, pass) {
    const placed = this.result?.ok;
    if (!this.show || !this.world || !placed) return;
    if (pass === 'near' && !this.vslam.mapView.is3D) return;
    const v = this.vslam;
    ctx.save();
    ctx.globalAlpha = this.opacity;
    if (v.mapView.is3D) this._draw3D(ctx, W, H, pass);
    else if (this.topdown) {
      const t = this.topdown;
      const o = v.worldToCanvas(t.x0, t.y1, W, H), ax = v.worldToCanvas(t.x0 + 1, t.y1, W, H), ay = v.worldToCanvas(t.x0, t.y1 + 1, W, H);
      const r = t.res;
      ctx.imageSmoothingEnabled = true;
      ctx.setTransform((ax.px - o.px) * r, (ax.py - o.py) * r, -(ay.px - o.px) * r, -(ay.py - o.py) * r, o.px, o.py);
      ctx.drawImage(t.canvas, 0, 0);
    }
    ctx.restore();
  }

  _draw3D(ctx, W, H, pass) {
    if (!this.gview?.count) return;
    const cam = this.vslam._get3DCameraParams(W, H), cut = cam.cut;
    const boxes = cam.truckBoxes || [];
    const p = !boxes.length || pass === undefined ? 0 : pass === 'near' ? 2 : 1;
    if (pass === 'near' && p !== 2) return;
    const key = [cam.cx, cam.cy, cam.cz, cam.cosY, cam.sinY, cam.cosP, cam.sinP, cam.dist, cam.focalPx, W, H, cut ? cut.k : 0, cut ? cut.z : 0, cut ? cut.grid.version : -1,
      ...boxes.flatMap((b) => [b.c[0], b.c[1], b.c[2], b.cos, b.sin])].map((x) => (+x).toFixed(3)).join(',');
    this._drawPhoto(ctx, cam, key, W, H, p);
  }
}

/** Photographic: re-sort when the camera has turned or moved enough, redraw when it moved at all. */
SplatLayer.prototype._drawPhoto = function (ctx, cam, key, W, H, pass = 0) {
  const g = this.gauss, view = this.gview;
  const r = GaussianView.rows(cam);
  const cx = cam.cx - r.z[0] * cam.dist, cy = cam.cy - r.z[1] * cam.dist, cz = cam.cz - r.z[2] * cam.dist;   // eye
  const sortKey = [r.z[0], r.z[1], r.z[2]].map((x) => x.toFixed(2)).concat([cx, cy, cz].map((x) => x.toFixed(1))).join(',');
  if (sortKey !== g.sortKey && !g.sorting) {
    g.sorting = true;
    const gen = g.gen, count = view.sortCount, placeGen = g.placeGen;
    this.gcall('sort', { zRow: r.z, cam: [cam.cx, cam.cy, cam.cz], dist: cam.dist })
      .then(({ order }) => { if (gen === g.gen && placeGen === g.placeGen && order.length === view.sortCount && count === view.sortCount) { view.setOrder(order); g.sortKey = sortKey; g.drawn = {}; } })
      .catch(() => {})
      .finally(() => { g.sorting = false; });
  }
  if (!view.ready) return false;
  // one picture a pass (0 all; with the truck in view 1 behind it, 2 in front of it), each kept
  // until the view, the truck or the order changes
  let d = g.drawn[pass];
  if (!d || d.key !== key) {
    view.render(cam, W, H, pass);
    if (!d) { d = { canvas: document.createElement('canvas') }; g.drawn[pass] = d; }
    if (d.canvas.width !== W || d.canvas.height !== H) { d.canvas.width = W; d.canvas.height = H; }
    const c2 = d.canvas.getContext('2d');
    c2.clearRect(0, 0, W, H);
    c2.drawImage(view.canvas, 0, 0);
    d.key = key;
  }
  ctx.drawImage(d.canvas, 0, 0);
  return true;
};

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}
