/**
 * Where a lasting map (lasting-map.js bytes) is kept on this device: IndexedDB, gzip-compressed,
 * the last MAX_VERSIONS saves of each source ('truck' on the phone, 'sim-<room>' in the cockpit's
 * simulator), so a save that went wrong (the truck placed itself wrongly, a bad merge) can be
 * rolled back to the one before.
 */

const DB_NAME = 'teleplisence-lasting';
const STORE = 'maps';
export const MAX_VERSIONS = 6;

function openDb() {
  return new Promise((resolve, reject) => {
    if (typeof indexedDB === 'undefined') { reject(new Error('no IndexedDB')); return; }
    const rq = indexedDB.open(DB_NAME, 1);
    rq.onupgradeneeded = () => {
      const os = rq.result.createObjectStore(STORE, { keyPath: 'key' });
      os.createIndex('source', 'source');
    };
    rq.onsuccess = () => resolve(rq.result);
    rq.onerror = () => reject(rq.error);
  });
}

const done = (rq) => new Promise((resolve, reject) => { rq.onsuccess = () => resolve(rq.result); rq.onerror = () => reject(rq.error); });

async function squeeze(bytes, way) {
  if (typeof CompressionStream === 'undefined') return bytes;
  const s = new Blob([bytes]).stream().pipeThrough(way === 'gzip' ? new CompressionStream('gzip') : new DecompressionStream('gzip'));
  return new Uint8Array(await new Response(s).arrayBuffer());
}

export class LastingStore {
  constructor(source) {
    this.source = source;
    this._db = null;
  }

  async _os(mode) {
    if (!this._db) this._db = await openDb();
    return this._db.transaction(STORE, mode).objectStore(STORE);
  }

  /** Saved versions, newest first: [{key, version, saved, bytes, meta}] (without the map itself). */
  async versions() {
    const all = await done((await this._os('readonly')).index('source').getAll(this.source));
    return all.map(({ data, ...v }) => v).sort((a, b) => b.version - a.version);
  }

  /** The newest version's map bytes and entry, or null. */
  async latest() {
    const v = (await this.versions())[0];
    if (!v) return null;
    const rec = await done((await this._os('readonly')).get(v.key));
    if (!rec) return null;
    const bytes = rec.gz ? await squeeze(rec.data, 'gunzip') : rec.data;
    return { bytes, entry: v };
  }

  /** Keeps `bytes` (a lasting-map.js encoding) as the newest version; drops the oldest beyond MAX_VERSIONS. */
  async save(bytes, meta = {}) {
    const raw = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
    const data = await squeeze(raw, 'gzip');
    const vs = await this.versions();
    const version = (vs[0]?.version || 0) + 1;
    const rec = { key: `${this.source}#${version}`, source: this.source, version, saved: Date.now(), bytes: raw.length, stored: data.length, gz: data !== raw, meta, data };
    const os = await this._os('readwrite');
    await done(os.put(rec));
    for (const old of vs.slice(MAX_VERSIONS - 1)) await done((await this._os('readwrite')).delete(old.key));
    const { data: _, ...entry } = rec;
    return entry;
  }

  /** Drops the newest version (the one before becomes the lasting map); returns how many are left. */
  async rollback() {
    const vs = await this.versions();
    if (vs[0]) await done((await this._os('readwrite')).delete(vs[0].key));
    return Math.max(0, vs.length - 1);
  }

  /** Drops every version. */
  async forget() {
    for (const v of await this.versions()) await done((await this._os('readwrite')).delete(v.key));
  }
}
