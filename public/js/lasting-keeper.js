/**
 * Keeps the brain's lasting map (lasting-map.js) across restarts, the way a robot vacuum keeps its
 * home map: on start it loads the last save and the brain looks for its place on it
 * (vslam.js setLastingBase); once found, the session's mapping is merged in and saved. A map the
 * brain hasn't placed itself on is never overwritten (exportLastingMap gives it back unchanged).
 *
 *   saves   when the truck finds its place, then every SAVE_MS while the map changes, and before a
 *           Clear map (keeper.saveNow()); the first session's map once it has MIN_KEYFRAMES
 *   keeps   the last few saves (lasting-store.js): Roll back drops the newest, Forget drops all
 *   mirror  optional copy elsewhere (brain.js: to the relay), at most every MIRROR_MS
 *
 * Used by the phone's brain (brain.js, source 'truck') and the cockpit's simulator (app.js).
 */

import { encodeLastingMap, decodeLastingMap } from './lasting-map.js';
import { LastingStore } from './lasting-store.js';

const SAVE_MS = 60_000;
const MIRROR_MS = 10 * 60_000;
const MIN_KEYFRAMES = 15;

export class LastingKeeper {
  /** vslam: the brain; source: storage name; opts.mirror(bytes, entry) copies a save elsewhere. */
  constructor(vslam, source, { mirror = null, log = () => {} } = {}) {
    this.vslam = vslam;
    this.store = new LastingStore(source);
    this.source = source;
    this.mirror = mirror;
    this.log = log;
    this.loaded = null;       // the entry of the version loaded at start (or after a rollback)
    this.lastSave = null;     // the entry of the last save
    this.versions = 0;
    this.error = null;
    this._sig = null;
    this._saveT = 0;
    this._mirrorT = -Infinity;
    this._mergedAt = null;
  }

  /** Loads the newest save and gives it to the brain to look for its place on. */
  async start() {
    try {
      const got = await this.store.latest();
      this.versions = (await this.store.versions()).length;
      const g = got && decodeLastingMap(got.bytes);
      if (g) {
        this.vslam.setLastingBase(g);
        this.loaded = got.entry;
        this.log(`lasting map: version ${got.entry.version} (${g.keyframes.length} keyframes, ${g.meta.sessions || 1} sessions), looking for the truck's place on it`);
      } else this.vslam.setLastingBase(null);
    } catch (e) { this.error = String(e?.message || e); }
    this._sig = this._signature();
    this._saveT = performance.now();
  }

  _signature() {
    const v = this.vslam;
    return `${v.keyframes.length}:${v.poseEdges.length}:${v.loopClosures.length}:${v.lasting?.mergedAt}`;
  }

  /** Call often (e.g. once a second): saves when due. Returns true on the frame the truck found its place. */
  tick(now = performance.now()) {
    const L = this.vslam.lasting;
    let found = false;
    if (L?.mergedAt && L.mergedAt !== this._mergedAt) {
      this._mergedAt = L.mergedAt;
      found = true;
      this.saveNow({ mirror: true });
      return found;
    }
    if (now - this._saveT < SAVE_MS) return found;
    const sig = this._signature();
    if (sig === this._sig) { this._saveT = now; return found; }
    this.saveNow({ mirror: now - this._mirrorT >= MIRROR_MS });
    return found;
  }

  /**
   * Saves the brain's lasting map now if it has changed (and it can: a lasting map the truck hasn't
   * found its place on is kept as it is). The graph is taken at the call, the writing is async.
   */
  saveNow({ mirror = true } = {}) {
    return this._save(this._export(), mirror);
  }

  /**
   * Before the brain's map is cleared (Clear map, a rollover): the session is saved, and the map it
   * was part of becomes the one the next session looks for its place on.
   */
  beforeReset() {
    const ex = this._export();
    if (!ex) return;
    this._save(ex, true);
    this.vslam._lastingBase = ex.graph;
    this.vslam._lastingPrep = null;
  }

  /** The brain's map to save, or null (nothing new, or too little yet). */
  _export() {
    this._saveT = performance.now();
    this._sig = this._signature();
    let ex;
    try { ex = this.vslam.exportLastingMap(); } catch (e) { this.error = String(e?.message || e); return null; }
    return ex.changed && ex.graph.keyframes.length >= MIN_KEYFRAMES ? ex : null;
  }

  _save(ex, mirror) {
    if (!ex) return Promise.resolve(null);
    const bytes = new Uint8Array(encodeLastingMap(ex.graph));
    const meta = { sessions: ex.graph.meta.sessions, keyframes: ex.graph.keyframes.length, edges: ex.graph.edges.length, rejectedLinks: this.vslam.mapStats.rejectedLinks || 0 };
    // One write at a time, in order (a Clear map right after a timed save must not be lost)
    this._chain = (this._chain || Promise.resolve()).then(() => this.store.save(bytes, meta)).then(async (entry) => {
      this.lastSave = entry;
      this.versions = (await this.store.versions()).length;
      this.error = null;
      if (mirror && this.mirror) { this._mirrorT = performance.now(); try { this.mirror(bytes, entry); } catch { /* best effort */ } }
      return entry;
    }).catch((e) => { this.error = String(e?.message || e); return null; });
    return this._chain;
  }

  /** Drops the newest save and starts again on the one before (a new session; goals are cleared). */
  async rollback() {
    try {
      const left = await this.store.rollback();
      this.lastSave = null;
      this._mergedAt = null;
      await this.start();
      this.log(`lasting map rolled back: ${left} version${left === 1 ? '' : 's'} left`);
      return left;
    } catch (e) { this.error = String(e?.message || e); return null; }
  }

  /** Drops every save: the brain starts a map from nothing (a new session; goals are cleared). */
  async forget() {
    try {
      await this.store.forget();
      this.loaded = this.lastSave = null;
      this.versions = 0;
      this._mergedAt = null;
      this.vslam.setLastingBase(null);
      this._sig = this._signature();
      this.log('lasting map forgotten');
    } catch (e) { this.error = String(e?.message || e); }
  }

  /** Small, for brain_state and the cockpit. */
  status() {
    const s = this.vslam.lastingStatus();
    return { ...s, source: this.source, versions: this.versions, loaded: this.loaded?.version ?? null,
      savedAt: this.lastSave?.saved ?? this.loaded?.saved ?? null, savedVersion: this.lastSave?.version ?? null, error: this.error };
  }
}
