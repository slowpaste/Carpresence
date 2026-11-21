/**
 * Goose honk, synthesised (no recordings): a buzzy, nasal reed tone with a quick rise-and-drop in
 * pitch, a sub-harmonic rasp, a breathy onset and goose-like formants. Every call is different
 * (one to three honks, pitch, length, rasp, formants) but reproducible from a seed, so the
 * cockpit and the truck can play the same one.
 *
 * Sound files in public/sounds/honks (listed by /api/honks on the phone and the relay) take over
 * when there are any: the seed then picks which one, so everyone hears the same file.
 */

/** Small seeded PRNG (mulberry32): same seed, same honk. */
function rng(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

let shaperCurve = null;
function curve() {
  if (shaperCurve) return shaperCurve;
  const n = 1024;
  shaperCurve = new Float32Array(n);
  for (let i = 0; i < n; i++) {
    const x = (i / (n - 1)) * 2 - 1;
    shaperCurve[i] = Math.tanh(3.2 * x) / Math.tanh(3.2); // soft clip: the reed's buzz
  }
  return shaperCurve;
}

function oneHonk(ctx, out, t0, r, base) {
  const dur = 0.15 + r() * 0.16;
  const f0 = base * (0.94 + r() * 0.14);
  const peakAt = t0 + dur * (0.22 + r() * 0.15);
  const end = t0 + dur;

  // Pitch: up into the honk, then a drop at the end (the "-onk")
  const pitch = (param, k = 1) => {
    param.setValueAtTime(f0 * 0.82 * k, t0);
    param.exponentialRampToValueAtTime(f0 * (1.08 + r() * 0.1) * k, peakAt);
    param.exponentialRampToValueAtTime(f0 * (0.72 + r() * 0.1) * k, end);
  };

  // Reed: two detuned saws + a square (nasal), through a soft clipper
  const mix = ctx.createGain();
  mix.gain.value = 0.35;
  const oscs = [];
  for (const [type, detune, g] of [['sawtooth', -9, 0.5], ['sawtooth', 11, 0.45], ['square', 0, 0.3]]) {
    const o = ctx.createOscillator();
    o.type = type;
    o.detune.value = detune;
    pitch(o.frequency);
    const og = ctx.createGain();
    og.gain.value = g;
    o.connect(og).connect(mix);
    oscs.push(o);
  }

  // Rasp: the tone amplitude-modulated at half its pitch (a goose's rough sub-harmonic)
  const rasp = ctx.createGain();
  const depth = 0.25 + r() * 0.45;
  rasp.gain.value = 1 - depth / 2;
  const sub = ctx.createOscillator();
  sub.type = 'triangle';
  pitch(sub.frequency, 0.5);
  const subGain = ctx.createGain();
  subGain.gain.value = depth / 2;
  sub.connect(subGain).connect(rasp.gain);
  oscs.push(sub);

  const shaper = ctx.createWaveShaper();
  shaper.curve = curve();
  shaper.oversample = '2x';
  mix.connect(rasp).connect(shaper);

  // Formants (in parallel) + a little of the raw buzz
  const voice = ctx.createGain();
  voice.gain.value = 1;
  const fShift = 0.9 + r() * 0.25;
  for (const [f, q, g] of [[850, 4, 1.0], [1900, 6, 0.7], [3000, 8, 0.35]]) {
    const bp = ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.frequency.value = f * fShift;
    bp.Q.value = q;
    const bg = ctx.createGain();
    bg.gain.value = g * 2.2;
    shaper.connect(bp).connect(bg).connect(voice);
  }
  const dry = ctx.createGain();
  dry.gain.value = 0.18;
  shaper.connect(dry).connect(voice);

  // Breath at the onset
  const nLen = Math.floor(ctx.sampleRate * 0.06);
  const buf = ctx.createBuffer(1, nLen, ctx.sampleRate);
  const d = buf.getChannelData(0);
  for (let i = 0; i < nLen; i++) d[i] = (r() * 2 - 1) * (1 - i / nLen);
  const noise = ctx.createBufferSource();
  noise.buffer = buf;
  const nf = ctx.createBiquadFilter();
  nf.type = 'bandpass';
  nf.frequency.value = 2400;
  nf.Q.value = 1.2;
  const ng = ctx.createGain();
  ng.gain.value = 0.25;
  noise.connect(nf).connect(ng).connect(voice);

  // Envelope: sharp attack, held, quick release; a touch louder at the pitch peak
  const env = ctx.createGain();
  env.gain.setValueAtTime(0.0001, t0);
  env.gain.exponentialRampToValueAtTime(1, t0 + 0.012);
  env.gain.setValueAtTime(1, peakAt);
  env.gain.linearRampToValueAtTime(0.75, end - 0.04);
  env.gain.exponentialRampToValueAtTime(0.0001, end);
  const hp = ctx.createBiquadFilter();
  hp.type = 'highpass';
  hp.frequency.value = 220;
  voice.connect(env).connect(hp).connect(out);

  for (const o of oscs) { o.start(t0); o.stop(end + 0.02); }
  noise.start(t0);
  return end;
}

/**
 * Plays a honk on `ctx` into `out` (default: the speakers) at `volume` (0..1). Same `seed`, same
 * honk. Returns its length in seconds.
 */
export function playHonk(ctx, { seed = (Math.random() * 2 ** 32) >>> 0, volume = 0.8, out = ctx.destination } = {}) {
  const r = rng(seed);
  const master = ctx.createGain();
  master.gain.value = volume;
  const comp = ctx.createDynamicsCompressor(); // keeps the buzz loud without clipping
  comp.threshold.value = -12;
  comp.ratio.value = 6;
  master.connect(comp).connect(out);
  const n = r() < 0.55 ? 1 : r() < 0.8 ? 2 : 3;
  const base = 330 + r() * 120;
  const t0 = ctx.currentTime + 0.02;
  let t = t0;
  for (let i = 0; i < n; i++) t = oneHonk(ctx, master, t, r, base * (i ? 0.97 + r() * 0.08 : 1)) + 0.05 + r() * 0.07;
  return t - t0;
}

/** Most honks sounding at once; one more stops the oldest (so every press is heard). */
export const MAX_HONK_VOICES = 4;

/**
 * Honk player: a random file from /api/honks when there are any, else the synthesised honk.
 * Presses stack: up to MAX_HONK_VOICES play over each other, each a little quieter as more
 * overlap so the pile-up doesn't clip.
 */
export class Honker {
  constructor(ctx, maxVoices = MAX_HONK_VOICES) {
    this.ctx = ctx;
    this.maxVoices = maxVoices;
    this.voices = [];     // [{gain, until}] sounding now, oldest first
    this.list = null;     // paths, once fetched
    this.buffers = new Map();
    this._loading = null;
    this.refresh();
  }

  refresh() {
    this._loading = fetch('/api/honks', { cache: 'no-store' })
      .then((r) => (r.ok ? r.json() : []))
      .then((l) => { this.list = Array.isArray(l) ? l.filter((x) => typeof x === 'string') : []; })
      .catch(() => { this.list = []; });
    return this._loading;
  }

  async _buffer(path) {
    if (this.buffers.has(path)) return this.buffers.get(path);
    const data = await fetch(path).then((r) => { if (!r.ok) throw new Error(`${path}: ${r.status}`); return r.arrayBuffer(); });
    const buf = await this.ctx.decodeAudioData(data);
    this.buffers.set(path, buf);
    return buf;
  }

  /** A new voice: its own gain node (so it can be cut), the oldest cut if already at the limit. */
  _voice(volume) {
    const now = this.ctx.currentTime;
    this.voices = this.voices.filter((v) => v.until > now);
    while (this.voices.length >= this.maxVoices) {
      const old = this.voices.shift();
      old.gain.gain.setTargetAtTime(0, now, 0.01); // quick fade instead of a click
      setTimeout(() => { try { old.gain.disconnect(); } catch { /* gone */ } }, 80);
    }
    const g = this.ctx.createGain();
    g.gain.value = volume / Math.sqrt(1 + this.voices.length * 0.5); // overlapping: a bit quieter each
    g.connect(this.ctx.destination);
    const v = { gain: g, until: now + 2 };
    this.voices.push(v);
    return v;
  }

  /** Plays the honk for `seed` at `volume` (over any still sounding); resolves to its length (s). */
  async play(seed = (Math.random() * 2 ** 32) >>> 0, volume = 0.8) {
    if (this.list === null) await this._loading;
    const list = this.list || [];
    if (list.length) {
      try {
        const buf = await this._buffer(list[(seed >>> 0) % list.length]);
        const v = this._voice(volume);
        const src = this.ctx.createBufferSource();
        src.buffer = buf;
        src.connect(v.gain);
        src.start();
        v.until = this.ctx.currentTime + buf.duration;
        src.onended = () => { try { v.gain.disconnect(); } catch { /* cut already */ } };
        return buf.duration;
      } catch (err) { console.warn('honk file', err); } // bad file: the synthesised one instead
    }
    const v = this._voice(1);
    const len = playHonk(this.ctx, { seed, volume, out: v.gain });
    v.until = this.ctx.currentTime + len + 0.05;
    setTimeout(() => { try { v.gain.disconnect(); } catch { /* cut already */ } }, (len + 0.3) * 1000);
    return len;
  }
}
