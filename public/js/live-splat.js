/** Same-origin trainer link. Complete snapshots avoid depending on a droppable map queue. */
export async function splatRequest(path, body = null, raw = false) {
  const response = await fetch('/api/splat/' + path, {
    method: body === null ? 'GET' : 'POST',
    headers: body === null ? {} : { 'Content-Type': raw ? 'image/jpeg' : 'application/json' },
    body: body === null ? undefined : raw ? body : JSON.stringify(body),
    signal: AbortSignal.timeout(20000),
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || `Trainer returned ${response.status}`);
  return result;
}

export class LiveSplatClient {
  constructor(capture, onStatus = () => {}) {
    this.capture = capture;
    this.onStatus = onStatus;
    this.active = false;
    this.busy = false;
    this.session = null;
    this.uploaded = new Set();
    this.signature = '';
    this.snapshot = null;
  }
  async start() {
    if (this.busy) throw new Error('Wait for the current upload to finish');
    if (!this.session || this.generation !== this.capture.generation) {
      this.session = (await splatRequest('session', {})).session;
      this.generation = this.capture.generation;
      this.uploaded.clear();
    } else await splatRequest(this.session + '/resume', {});
    this.signature = '';
    if (!this.capture.recording) this.capture.start();
    this.active = true;
  }
  async stop() {
    this.active = false;
    if (this.session) this.onStatus(await splatRequest(this.session + '/pause', {}));
  }
  async tick() {
    if (!this.active || this.busy) return;
    this.busy = true;
    try {
      if (this.generation !== this.capture.generation) {
        this.session = (await splatRequest('session', {})).session;
        this.generation = this.capture.generation;
        this.uploaded.clear();
        this.signature = '';
      }
      const session = this.session,
        s = this.capture.liveSnapshot();
      this.snapshot = s;
      if (s.images.length) {
        for (const image of s.images) {
          if (!this.active) return;
          if (!this.uploaded.has(image.name)) {
            await splatRequest(session + '/image/' + image.name.split('/').pop(), image.blob, true);
            this.uploaded.add(image.name);
          }
        }
        if (!this.active) return;
        const signature = JSON.stringify([s.transforms, s.anchors]);
        if (signature !== this.signature) {
          const { images, ...metadata } = s;
          await splatRequest(session + '/update', metadata);
          this.signature = signature;
        }
      }
      this.onStatus(await splatRequest('status'));
    } catch (e) {
      if (this.active) this.onStatus({ error: e.message });
    } finally {
      this.busy = false;
    }
  }
}

/** Usable in a standalone browser viewer as well as desktop.html. */
export class SplatReceiver {
  constructor(view, onStatus = () => {}) {
    this.view = view;
    this.onStatus = onStatus;
    this.key = '';
    this.busy = false;
    this.enabled = true;
    this.generation = 0;
  }
  setEnabled(enabled) {
    this.enabled = enabled;
    this.generation++;
    this.key = '';
  }
  async poll() {
    if (this.busy || !this.enabled) return;
    this.busy = true;
    const generation = this.generation;
    try {
      const s = await splatRequest('status');
      if (generation !== this.generation || !this.enabled) return;
      this.onStatus(s);
      const key = `${s.session}:${s.epoch}:${s.version}`;
      if (!s.model) {
        this.view.clear();
        this.key = '';
        return;
      }
      if (key === this.key) return;
      const r = await fetch(s.model, { signal: AbortSignal.timeout(20000) });
      if (!r.ok) throw new Error('Model changed; waiting for next snapshot');
      const buffer = await r.arrayBuffer(),
        latest = await splatRequest('status');
      if (
        generation !== this.generation ||
        !this.enabled ||
        latest.session !== s.session ||
        latest.epoch !== s.epoch ||
        latest.version !== s.version
      )
        return;
      this.view.setData(buffer, !this.key);
      this.key = key;
    } catch (e) {
      this.onStatus({ error: e.message });
    } finally {
      this.busy = false;
    }
  }
}
