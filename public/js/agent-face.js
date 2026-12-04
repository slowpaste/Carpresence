/**
 * The AI agent's face on the truck screen: an expressive dot that morphs into a speech bubble
 * (spoken aloud by Android text-to-speech), a thought bubble (silent), or a red recording dot while
 * it listens (with a chime at the start and end). Drawn on one canvas; the whole page already
 * sways with the truck (MainActivity moves the WebView), and the phone feeds that motion in
 * (swayIn) so the dot and bubbles also jiggle inside the screen like jelly.
 *
 * Messages (from the relay's AI agent via the phone hub, type 'agent_face', tagged `from`):
 *   {presence: true|false, name}           while connected (repeated every few seconds)
 *   {mood}                                 neutral happy excited curious thinking surprised sad confused sleepy
 *   {say: text, id, mood?}                 speech bubble + voice
 *   {think: text, id, mood?}               thought bubble, silent
 *   {listen: {id, maxS}}                   recording dot; replies {type:'agent_heard', id, text|error}
 * Replies to the agent: {type:'agent_said', id, spoken, ms} when a bubble's speech ends.
 * Native events (AgentVoice.kt): agentNative({ev, id, ...}).
 */

import { AgentBody } from './agent-body.js';

export const MOODS = ['neutral', 'happy', 'excited', 'curious', 'thinking', 'surprised', 'sad', 'confused', 'sleepy'];

const MOOD = {
  //          colour       eyes        gaze [x,y]   hop amp, Hz   tilt   size  y shift
  neutral:   { c: '#2674d9',   /* the truck's blue (SCX30 Bronco, AXI-2048T1) */ eyes: 'oval',   gaze: [0, 0],        hop: [0, 0],    tilt: 0,     size: 1.0,  dy: 0 },
  happy:     { c: '#fbbf24', eyes: 'happy',  gaze: [0, 0],        hop: [7, 1.6],  tilt: 0,     size: 1.04, dy: 0 },
  excited:   { c: '#fb923c', eyes: 'happy',  gaze: [0, -0.2],     hop: [15, 2.4], tilt: 0,     size: 1.08, dy: 0 },
  curious:   { c: '#2dd4bf', eyes: 'curious', gaze: [0.5, -0.1],  hop: [0, 0],    tilt: 0.22,  size: 1.0,  dy: 0 },
  thinking:  { c: '#a78bfa', eyes: 'oval',   gaze: [0.45, -0.6],  hop: [0, 0],    tilt: -0.1,  size: 0.98, dy: 0 },
  surprised: { c: '#f9a8d4', eyes: 'wide',   gaze: [0, 0],        hop: [0, 0],    tilt: 0,     size: 1.12, dy: -4 },
  sad:       { c: '#64748b', eyes: 'sad',    gaze: [0, 0.45],     hop: [0, 0],    tilt: 0.05,  size: 0.92, dy: 10 },
  confused:  { c: '#a3e635', eyes: 'confused', gaze: [-0.3, 0],   hop: [0, 0],    tilt: 0,     size: 1.0,  dy: 0 },
  sleepy:    { c: '#818cf8', eyes: 'closed', gaze: [0, 0.3],      hop: [0, 0],    tilt: -0.08, size: 0.95, dy: 6 },
};
const REC = '#ef4444';
const SAY_FILL = '#f8fafc';
const THINK_FILL = '#e9e5ff';
const PRESENCE_TIMEOUT_MS = 15000;
const MAX_TEXT = 200;

const hex = (h) => [1, 3, 5].map((i) => parseInt(h.slice(i, i + 2), 16));
const lerp = (a, b, t) => a + (b - a) * t;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const ease = (t) => (t <= 0 ? 0 : t >= 1 ? 1 : t * t * (3 - 2 * t));

/** Damped spring toward a target: s = {x, v}. */
function spring(s, target, k, c, dt) {
  s.v += (k * (target - s.x) - c * s.v) * dt;
  s.x += s.v * dt;
}

export class AgentFace {
  /**
   * @param canvas  full-screen canvas (CSS rotates it 180° like the rest of the screen)
   * @param io      { send(msg), native: window.Android or null, onShown(bool) }
   */
  constructor(canvas, io) {
    this.cv = canvas;
    this.ctx = canvas.getContext('2d');
    this.io = io;
    this.present = { x: 0, v: 0 };
    this.presentTarget = 0;
    this.lastPresence = 0;
    this.name = '';
    this.mood = 'neutral';
    this.col = hex(MOOD.neutral.c);
    this.m = { x: 0, v: 0 };            // morph into a bubble 0..1
    this.think = { x: 0, v: 0 };        // speech (0) ↔ thought (1) shape
    this.rec = { x: 0, v: 0 };          // recording dot 0..1
    this.level = 0;                      // microphone level 0..1 (smoothed)
    this.jelly = { x: 0, v: 0 };        // squash (+ wide / − tall)
    this.ox = { x: 0, v: 0 };           // lag inside the swaying screen
    this.oy = { x: 0, v: 0 };
    this.tilt = { x: 0, v: 0 };
    this.bubble = null;                  // {kind, text, id, from, layout, spoken, voice, closeAt, t0}
    this.lastBubble = null;
    this.listening = null;               // {id, from, ready, maxS, t0}
    this.blinkAt = 2000;
    this.blinkUntil = 0;
    this.sway = null;
    this.last = performance.now();
    this.running = false;
    this.audio = null;
    this.shown = false;
    this.body = new AgentBody();          // the dot as a body in the screen, moved by the truck
    this.agentFrom = undefined;           // the agent's operator id (replies and what it felt go there)
    // What the dot felt (toppled, a hard bump...) goes to the agent, so it can react in words
    this.body.onEvent = (kind) => { if (this.agentFrom !== undefined && this.presentTarget) this.io.send({ type: 'agent_felt', to: this.agentFrom, kind }); };
    this.resize();
    addEventListener('resize', () => this.resize());
    window.agentNative = (ev) => this.onNative(ev);
    window.swayIn = (dx, dy, rot, zoom) => this.onSway(dx, dy, rot, zoom);
    // Truck motion (vehicle frame) and where things are, while the face has the screen
    window.motionIn = (fx, fy, fz, gx, gy, gz, gain) => { this.body.motion(fx, fy, fz, gx, gy, gz, gain, performance.now() / 1000); this.kick(); };
    window.hintIn = (h) => this.body.setHint(h, performance.now() / 1000);
    // The picture sway the screen would have had (physical px right/down, clockwise degrees, zoom):
    // the dot is pushed there instead. The canvas is upside down, so screen +x/+y are our −x/−y.
    window.bodySwayIn = (dx, dy, rot, zoom) => {
      const dpr = this.dpr || 1;
      this.body.swayTo(-dx / dpr, -dy / dpr, rot, zoom, performance.now() / 1000);
      this.kick();
    };
  }

  resize() {
    const dpr = window.devicePixelRatio || 1;
    this.W = this.cv.clientWidth || innerWidth;
    this.H = this.cv.clientHeight || innerHeight;
    this.cv.width = Math.round(this.W * dpr);
    this.cv.height = Math.round(this.H * dpr);
    this.dpr = dpr;
    if (this.bubble) this.bubble.layout = this.layout(this.bubble.kind, this.bubble.text);
    this.kick();
  }

  // --- messages ---------------------------------------------------------------------------------

  onMessage(msg) {
    const now = performance.now();
    if (msg.presence === false) { this.presentTarget = 0; this.endAll(); this.kick(); return; }
    // Anything from the agent means it's here
    this.presentTarget = 1;
    this.lastPresence = now;
    if (msg.from !== undefined) this.agentFrom = msg.from;
    if (msg.name) this.name = String(msg.name).slice(0, 40);
    if (msg.presence !== true || msg.mood || msg.say || msg.think || msg.listen) this.body.poke(now / 1000);
    if (!this.shown) { this.shown = true; this.io.onShown?.(true); }
    if (msg.mood && MOOD[msg.mood]) this.setMood(msg.mood);
    if (typeof msg.say === 'string') this.showBubble('say', msg.say, msg.id, msg.from);
    else if (typeof msg.think === 'string') this.showBubble('think', msg.think, msg.id, msg.from);
    else if (msg.listen) this.startListening(msg.listen, msg.from);
    this.kick();
  }

  setMood(mood) {
    if (mood === this.mood) return;
    this.mood = mood;
    this.jelly.v += mood === 'surprised' ? -9 : mood === 'sad' ? 4 : -5;  // a little start on every change
    if (mood === 'surprised') this.oy.v -= 260;
  }

  showBubble(kind, text, id, from) {
    text = String(text).replace(/\s+/g, ' ').trim().slice(0, MAX_TEXT);
    if (!text) return;
    this.finishBubble(true);
    if (this.listening) this.stopListening();
    const b = { kind, text, id: String(id ?? Date.now()), from, layout: this.layout(kind, text), spoken: 0, voice: false, closeAt: Infinity, t0: performance.now() };
    this.bubble = b;
    this.lastBubble = b;
    this.jelly.v -= 6;
    if (kind === 'say') {
      b.voice = Boolean(this.io.native?.speak?.(b.id, text));
      if (!b.voice) b.closeAt = b.t0 + this.readMs(text);
      else b.closeAt = b.t0 + 30000;          // safety: closes even if the engine never reports done
    } else {
      b.closeAt = b.t0 + this.readMs(text);
    }
  }

  readMs(text) { return clamp(1800 + text.length * 65, 2500, 14000); }

  /** The bubble ends: tell the agent (say), let it shrink back into the dot. */
  finishBubble(replaced = false) {
    const b = this.bubble;
    if (!b) return;
    if (replaced && b.voice) this.io.native?.stopSpeaking?.();
    if (b.from !== undefined) this.io.send({ type: 'agent_said', to: b.from, id: b.id, spoken: b.voice, replaced, ms: Math.round(performance.now() - b.t0) });
    this.bubble = null;
  }

  startListening(req, from) {
    const id = String(req.id ?? Date.now());
    const maxS = clamp(Number(req.maxS) || 8, 1, 15);
    this.finishBubble(true);
    if (this.listening) this.stopListening();
    if (!this.io.native?.listen || this.io.native.aiListenOn?.() === false) {
      this.io.send({ type: 'agent_heard', to: from, id, error: this.io.native?.listen ? 'listening is switched off on the truck (or the microphone is in a call)' : 'no microphone on this screen' });
      return;
    }
    this.listening = { id, from, ready: false, maxS, t0: performance.now() };
    this.jelly.v -= 8;
    // Chime first, then the microphone: the chime itself isn't heard as words
    this.chime(true).then(() => { if (this.listening?.id === id) this.io.native.listen(id, maxS); });
  }

  stopListening() { this.io.native?.stopListening?.(); }

  endAll() {
    this.finishBubble(true);
    if (this.listening) { this.stopListening(); this.listening = null; }
  }

  onNative(ev) {
    const b = this.bubble;
    if (ev.ev === 'say_range' && b && b.id === ev.id) { b.spoken = ev.end; this.jelly.v -= 2.5; }
    else if (ev.ev === 'say_start' && b && b.id === ev.id) { b.spoken = 0; }
    else if (ev.ev === 'say_done' && b && b.id === ev.id) {
      b.spoken = b.text.length;
      b.closeAt = performance.now() + clamp(900 + b.text.length * 15, 1200, 3500); // time to finish reading
    } else if (ev.ev === 'listen_ready' && this.listening?.id === ev.id) this.listening.ready = true;
    else if (ev.ev === 'listen_level' && this.listening?.id === ev.id) this.level = Math.max(this.level, ev.level);
    else if (ev.ev === 'listen_done' && this.listening?.id === ev.id) {
      const l = this.listening;
      this.listening = null;
      this.chime(false);
      this.jelly.v += 6;
      this.io.send({ type: 'agent_heard', to: l.from, id: l.id, ...(ev.error ? { error: ev.error } : { text: ev.text || '' }) });
    }
    this.kick();
  }

  onSway(dx, dy, rot, zoom) {
    const t = performance.now() / 1000;
    const dpr = this.dpr || 1;
    const p = { x: dx / dpr, y: dy / dpr, t };
    const s = this.sway;
    if (s && t > s.t) {
      const dt = t - s.t;
      const vx = (p.x - s.x) / dt, vy = (p.y - s.y) / dt;
      if (s.vx !== undefined) {
        // The screen jolts one way, the soft contents lag the other (the canvas is upside down,
        // so screen +x is our −x)
        const ax = clamp((vx - s.vx) / dt, -6000, 6000), ay = clamp((vy - s.vy) / dt, -6000, 6000);
        this.ox.v += ax * 0.02;
        this.oy.v += ay * 0.02;
        this.jelly.v += (Math.abs(ay) - Math.abs(ax)) * 0.0006;
        this.tilt.v -= (rot - (s.rot ?? rot)) * 0.4;
      }
      p.vx = vx; p.vy = vy;
    }
    p.rot = rot;
    this.sway = p;
    this.kick();
  }

  // --- chimes -------------------------------------------------------------------------------

  /** Start: two notes up. End: two notes down. Resolves when it has finished. */
  chime(start) {
    try {
      this.audio = this.audio || new AudioContext();
      const ctx = this.audio;
      ctx.resume?.();
      const notes = start ? [659.25, 987.77] : [987.77, 659.25];
      const t0 = ctx.currentTime + 0.02;
      notes.forEach((f, i) => {
        const o = ctx.createOscillator(), g = ctx.createGain();
        o.type = 'sine'; o.frequency.value = f;
        const t = t0 + i * 0.13;
        g.gain.setValueAtTime(0, t);
        g.gain.linearRampToValueAtTime(0.35, t + 0.015);
        g.gain.exponentialRampToValueAtTime(0.001, t + 0.22);
        o.connect(g).connect(ctx.destination);
        o.start(t); o.stop(t + 0.24);
      });
      return new Promise((r) => setTimeout(r, 420));
    } catch { return Promise.resolve(); }
  }

  // --- layout -------------------------------------------------------------------------------

  geometry() {
    const { W, H } = this;
    const inset = Math.min(W, H) * 0.11;          // inside the sway's overscan and travel
    const call = document.body.classList.contains('in-call');
    const R = call ? Math.min(W, H) * 0.075 : Math.min(W, H) * 0.17;
    const home = call ? { x: inset + R, y: H - inset - R } : { x: W / 2, y: H * 0.52 };
    return { inset, R, home, rs: Math.max(9, Math.min(W, H) * 0.04), wall: Math.min(W, H) * 0.045 + R * 0.3 };
  }

  layout(kind, text) {
    const { W, H } = this;
    const { inset, rs } = this.geometry();
    const gap = kind === 'think' ? 54 : 40;
    const maxW = W - 2 * inset;
    const maxH = H - 2 * inset - gap - 2 * rs;
    const ctx = this.ctx;
    let best = null;
    for (let size = 30; size >= 13; size -= 1) {
      ctx.font = `${kind === 'think' ? 'italic ' : ''}600 ${size}px system-ui, sans-serif`;
      const pad = Math.round(size * 0.75) + (kind === 'think' ? 6 : 0);
      const lines = this.wrap(text, maxW - 2 * pad);
      const lineH = Math.round(size * 1.25);
      const w = Math.min(maxW, Math.max(...lines.map((l) => ctx.measureText(l.text).width)) + 2 * pad);
      const h = lines.length * lineH + 2 * pad;
      best = { size, pad, lines, lineH, w, h };
      if (h <= maxH && lines.every((l) => ctx.measureText(l.text).width <= maxW - 2 * pad + 0.5)) break;
    }
    const tip = { x: W / 2 + (kind === 'think' ? W * 0.16 : W * 0.12), y: Math.min(H - inset - rs, inset + best.h + gap + rs) };
    return { ...best, cx: W / 2, cy: inset + best.h / 2, tip, font: `${kind === 'think' ? 'italic ' : ''}600 ${best.size}px system-ui, sans-serif` };
  }

  /** Word wrap with each line's start index in the text (for spoken-word highlighting). */
  wrap(text, maxW) {
    const ctx = this.ctx;
    const words = [...text.matchAll(/\S+/g)];
    const lines = [];
    let cur = null;
    for (const w of words) {
      const cand = cur ? `${cur.text} ${w[0]}` : w[0];
      if (cur && ctx.measureText(cand).width > maxW) { lines.push(cur); cur = { text: w[0], start: w.index }; }
      else cur = cur ? { ...cur, text: cand } : { text: w[0], start: w.index };
    }
    if (cur) lines.push(cur);
    return lines;
  }

  // --- animation ----------------------------------------------------------------------------

  kick() {
    if (this.running) return;
    this.running = true;
    this.last = performance.now();
    requestAnimationFrame((t) => this.frame(t));
  }

  frame(now) {
    const dt = clamp((now - this.last) / 1000, 0.001, 0.05);
    this.last = now;
    if (this.presentTarget && now - this.lastPresence > PRESENCE_TIMEOUT_MS) { this.presentTarget = 0; this.endAll(); }
    if (this.bubble && now > this.bubble.closeAt) this.finishBubble(false);

    spring(this.present, this.presentTarget, 60, 13, dt);
    spring(this.m, this.bubble ? 1 : 0, this.bubble ? 70 : 90, this.bubble ? 9 : 14, dt);   // a little overshoot opening
    spring(this.think, (this.bubble || this.lastBubble)?.kind === 'think' ? 1 : 0, 120, 20, dt);
    spring(this.rec, this.listening ? 1 : 0, 110, 15, dt);
    spring(this.jelly, 0, 230, 7, dt);
    spring(this.ox, 0, 140, 9, dt);
    spring(this.oy, 0, 140, 9, dt);
    spring(this.tilt, MOOD[this.mood].tilt, 60, 9, dt);
    this.ox.x = clamp(this.ox.x, -18, 18); this.oy.x = clamp(this.oy.x, -18, 18);
    this.jelly.x = clamp(this.jelly.x, -0.35, 0.35);
    this.level *= Math.exp(-dt * 6);
    // Colour: the mood's, red while recording
    const want = hex(this.rec.x > 0.5 || this.listening ? REC : MOOD[this.mood].c);
    this.col = this.col.map((c, i) => lerp(c, want[i], 1 - Math.exp(-dt * 6)));
    if (now > this.blinkAt) { this.blinkUntil = now + 130; this.blinkAt = now + 2200 + Math.random() * 3500; }
    const g0 = this.geometry();
    this.body.step(dt, {
      // Walls: the screen's edge less a margin for the dot's glow
      R: g0.R, ex: Math.max(0, this.W / 2 - g0.wall - g0.R),
      eyTop: Math.max(0, g0.home.y - g0.wall - g0.R), eyBot: Math.max(0, this.H - g0.home.y - g0.wall - g0.R),
    }, now / 1000);

    this.draw(now / 1000);

    const settled = this.presentTarget === 0 && this.present.x < 0.01 && Math.abs(this.present.v) < 0.01;
    if (settled) {
      this.running = false;
      this.ctx.clearRect(0, 0, this.cv.width, this.cv.height);
      this.lastBubble = null;
      if (this.shown) { this.shown = false; this.io.onShown?.(false); }
      return;
    }
    requestAnimationFrame((t) => this.frame(t));
  }

  draw(t) {
    const { ctx, W, H, dpr } = this;
    const g = this.geometry();
    const mood = MOOD[this.mood];
    const vis = clamp(this.present.x, 0, 1.2);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    if (vis < 0.005) return;

    const m = clamp(this.m.x, -0.05, 1.08);
    const me = ease(clamp(m, 0, 1));
    const rec = ease(clamp(this.rec.x, 0, 1));
    const lay = (this.bubble || this.lastBubble)?.layout;
    const thinkS = clamp(this.think.x, 0, 1);

    // Mood motion, calmer while it's a bubble or recording
    const calm = 1 - Math.max(me, rec);
    const [hopA, hopF] = mood.hop;
    const hopS = Math.abs(Math.sin(Math.PI * hopF * t));
    const hop = -hopA * hopS * calm;
    const landing = hopA ? Math.pow(1 - hopS, 6) * 0.18 * calm : 0;
    const breathe = 1 + Math.sin(t * 2 * Math.PI * (this.mood === 'sleepy' ? 0.15 : 0.25)) * (this.mood === 'sleepy' ? 0.05 : 0.025);
    const wobbleTilt = this.mood === 'confused' ? Math.sin(t * 2 * Math.PI * 0.7) * 0.2 * calm : 0;
    const drift = this.mood === 'thinking' ? Math.sin(t * 2 * Math.PI * 0.3) * 5 * calm : 0;

    // The face dot: at home, or shrunk at the bubble's tail, or a steady recording dot
    const R = g.R * lerp(mood.size * breathe, 0.82, rec) * (0.6 + 0.4 * Math.min(1, vis));
    const tip = lay ? lay.tip : g.home;
    const B = this.body;
    const free = 1 - me * 0.8;                                   // at a bubble's tail it moves less
    const fr = lerp(R, g.rs, me) * (1 + B.hop.x * 0.5) * B.zoom;
    // Flattened against a wall: the centre moves toward it so the edge stays on the wall
    const flatX = B.sqx.x < 0 ? -B.sqx.x * fr * Math.sign(B.x) : 0;
    const flatY = B.sqy.x < 0 ? -B.sqy.x * fr * Math.sign(B.y) : 0;
    const fx = lerp(g.home.x + drift, tip.x, me) + this.ox.x + (B.x + flatX + B.shakeX) * free;
    const fy = lerp(g.home.y + mood.dy * calm + hop, tip.y, me) + this.oy.x + (B.y + flatY) * free;
    const sq = this.jelly.x + landing;
    const fsx = (1 + sq) * (1 + (B.sqx.x - 0.5 * B.sqy.x) * free);
    const fsy = (1 - sq) * (1 + (B.sqy.x - 0.5 * B.sqx.x) * free);
    const rgb = this.col.map(Math.round);
    const faceCol = `rgb(${rgb.join(',')})`;
    ctx.globalAlpha = clamp(vis, 0, 1) * (this.mood === 'sleepy' ? 0.85 : 1);

    // Bubble (grows out of the dot, which shrinks down to the tail's end)
    if (lay && me > 0.01) {
      const bx = lerp(g.home.x, lay.cx, me) + this.ox.x * 1.4 + clamp(B.x * 0.1, -6, 6);
      const by = lerp(g.home.y, lay.cy, me) + this.oy.x * 1.4 + clamp(B.y * 0.1, -6, 6);
      const bw = lerp(2 * R, lay.w, me) * (1 + this.jelly.x * 0.5);
      const bh = lerp(2 * R, lay.h, me) * (1 - this.jelly.x * 0.5);
      const br = lerp(R, 20, me);
      const fill = hex(thinkS > 0.5 ? THINK_FILL : SAY_FILL);
      const bc = rgb.map((c, i) => Math.round(lerp(c, fill[i], clamp(me * 1.3, 0, 1))));
      const bubbleCol = `rgb(${bc.join(',')})`;
      ctx.save();
      ctx.shadowColor = `rgba(${rgb.join(',')},0.45)`;
      ctx.shadowBlur = 18 * me;
      ctx.fillStyle = bubbleCol;
      ctx.beginPath();
      this.roundRect(bx - bw / 2, by - bh / 2, bw, bh, Math.min(br, bw / 2, bh / 2));
      ctx.fill();
      // Thought: a scalloped cloud edge and a trail of little puffs down to the dot
      const cloud = thinkS * me;
      if (cloud > 0.02) {
        const pr = 13 * cloud;
        const per = 2 * (bw + bh);
        const n = Math.max(8, Math.round(per / (pr * 1.7)));
        ctx.beginPath();
        for (let i = 0; i < n; i++) {
          const [px, py] = this.perimeterPoint(bx, by, bw - pr * 0.8, bh - pr * 0.8, (i + 0.5) / n);
          ctx.moveTo(px + pr, py);
          ctx.arc(px, py, pr, 0, Math.PI * 2);
        }
        ctx.fill();
        for (const [f, r] of [[0.35, 0.95], [0.68, 0.65]]) {
          const px = lerp(bx, fx, f + (1 - f) * 0.1), py = lerp(by + bh / 2 + pr * 0.4, fy, f);
          ctx.beginPath(); ctx.arc(px, py, g.rs * r * cloud * 1.1, 0, Math.PI * 2); ctx.fill();
        }
      }
      // Speech: a tail from the bubble down to the dot
      const tail = (1 - thinkS) * me;
      if (tail > 0.02) {
        const baseY = by + bh / 2 - 2;
        const baseX = clamp(lerp(bx, fx, 0.45), bx - bw / 2 + 24, bx + bw / 2 - 24);
        const half = 15 * tail;
        ctx.beginPath();
        ctx.moveTo(baseX - half, baseY);
        ctx.quadraticCurveTo(lerp(baseX, fx, 0.6) - 2, lerp(baseY, fy, 0.55), fx - fr * 0.3, fy - fr * 0.6);
        ctx.quadraticCurveTo(lerp(baseX, fx, 0.4) + 8, lerp(baseY, fy, 0.4), baseX + half, baseY);
        ctx.closePath();
        ctx.fill();
      }
      ctx.restore();
      // Words, once it has opened; spoken words full strength, the rest waiting
      const ta = clamp((me - 0.72) / 0.25, 0, 1);
      if (ta > 0) {
        const b = this.bubble || this.lastBubble;
        const spoken = b.voice ? b.spoken : b.text.length;
        ctx.font = lay.font;
        ctx.textBaseline = 'middle';
        ctx.textAlign = 'left';
        const top = by - lay.h / 2 + lay.pad + lay.lineH / 2;
        lay.lines.forEach((ln, i) => {
          const x0 = bx - lay.w / 2 + lay.pad;
          const y = top + i * lay.lineH;
          const n = clamp(spoken - ln.start, 0, ln.text.length);
          const done = ln.text.slice(0, n), rest = ln.text.slice(n);
          const ink = thinkS > 0.5 ? '59,51,96' : '15,23,42';
          ctx.fillStyle = `rgba(${ink},${ta})`;
          ctx.fillText(done, x0, y);
          if (rest) {
            ctx.fillStyle = `rgba(${ink},${ta * 0.38})`;
            ctx.fillText(rest, x0 + ctx.measureText(done).width, y);
          }
        });
      }
    }

    // Recording: rings around the dot, one following the microphone level
    if (rec > 0.02) {
      const l = this.listening;
      const pulse = (t * 0.8) % 1;
      ctx.save();
      ctx.strokeStyle = REC;
      ctx.lineWidth = 3;
      ctx.globalAlpha = clamp(vis, 0, 1) * rec * (1 - pulse) * (l?.ready ? 0.7 : 0.3);
      ctx.beginPath(); ctx.arc(fx, fy, fr * (1.15 + pulse * 0.7), 0, Math.PI * 2); ctx.stroke();
      ctx.globalAlpha = clamp(vis, 0, 1) * rec * 0.55;
      ctx.lineWidth = 4;
      ctx.beginPath(); ctx.arc(fx, fy, fr * (1.12 + this.level * 0.55), 0, Math.PI * 2); ctx.stroke();
      ctx.restore();
    }

    // The dot itself
    ctx.save();
    ctx.translate(fx, fy);
    const rot = this.tilt.x + wobbleTilt + B.spin;
    ctx.scale(fsx, fsy);           // squashed along the screen's axes (against its edges)…
    ctx.rotate(rot);               // …while the face turns inside
    ctx.shadowColor = faceCol;
    ctx.shadowBlur = fr * 0.6;
    ctx.fillStyle = faceCol;
    ctx.beginPath(); ctx.arc(0, 0, fr, 0, Math.PI * 2); ctx.fill();
    ctx.shadowBlur = 0;
    // Soft highlight
    const hl = ctx.createRadialGradient(-fr * 0.35, -fr * 0.4, 0, -fr * 0.35, -fr * 0.4, fr * 0.9);
    hl.addColorStop(0, 'rgba(255,255,255,0.35)'); hl.addColorStop(1, 'rgba(255,255,255,0)');
    ctx.fillStyle = hl;
    ctx.beginPath(); ctx.arc(0, 0, fr, 0, Math.PI * 2); ctx.fill();
    // Eyes: fade out as it becomes a recording dot; still there on the small dot by a bubble
    const eyeA = (1 - rec) * clamp((fr - 7) / 10, 0, 1);
    if (eyeA > 0.02) this.eyes(fr, now(), eyeA, rot);
    ctx.restore();
    ctx.globalAlpha = 1;
  }

  eyes(r, nowMs, alpha, rot = 0) {
    const ctx = this.ctx;
    const mood = MOOD[this.mood];
    const B = this.body;
    const reflex = B.eyes;                                   // dizzy / squeeze / sleepy override the mood
    const blink = !reflex && nowMs < this.blinkUntil && mood.eyes !== 'closed' && mood.eyes !== 'happy';
    // Where it looks (screen directions), turned into the dot's own frame since it may be rotated
    const mg = B.idleOnly ? mood.gaze : [mood.gaze[0] * 0.25, mood.gaze[1] * 0.25];
    const wx = clamp(mg[0] + B.gaze.x, -1.1, 1.1), wy = clamp(mg[1] + B.gaze.y, -1.1, 1.1);
    const gx = wx * Math.cos(rot) + wy * Math.sin(rot), gy = -wx * Math.sin(rot) + wy * Math.cos(rot);
    const sx = r * 0.33, ey = -r * 0.06;
    const ew = r * 0.13, eh = r * 0.24;
    ctx.fillStyle = `rgba(11,18,32,${0.85 * alpha})`;
    ctx.strokeStyle = `rgba(11,18,32,${0.85 * alpha})`;
    ctx.lineCap = 'round';
    ctx.lineWidth = Math.max(2, r * 0.09);
    for (const side of [-1, 1]) {
      const x = side * sx + gx * r * 0.25, y = ey + gy * r * 0.22;
      let kind = reflex === 'sleepy' ? 'closed' : reflex || mood.eyes;
      if (kind === 'confused') kind = side < 0 ? 'oval' : 'line';
      if (kind === 'curious') kind = side > 0 ? 'big' : 'oval';
      if (blink && kind !== 'line') kind = 'line';
      ctx.beginPath();
      if (kind === 'oval') ctx.ellipse(x, y, ew, eh, 0, 0, Math.PI * 2), ctx.fill();
      else if (kind === 'big') ctx.ellipse(x, y, ew * 1.25, eh * 1.2, 0, 0, Math.PI * 2), ctx.fill();
      else if (kind === 'wide') ctx.ellipse(x, y, ew * 1.5, ew * 1.5, 0, 0, Math.PI * 2), ctx.fill();
      else if (kind === 'happy') { ctx.arc(x, y + eh * 0.35, ew * 1.4, Math.PI * 1.1, Math.PI * 1.9); ctx.stroke(); }
      else if (kind === 'sad') { ctx.ellipse(x, y + eh * 0.2, ew, eh * 0.75, 0, 0, Math.PI); ctx.fill(); ctx.beginPath(); ctx.moveTo(x - ew * 1.5, y - eh * (side < 0 ? 0.2 : 0.75)); ctx.lineTo(x + ew * 1.5, y - eh * (side < 0 ? 0.75 : 0.2)); ctx.lineWidth = Math.max(1.5, r * 0.06); ctx.stroke(); }
      else if (kind === 'dizzy') {
        // A little spiral, turning
        ctx.lineWidth = Math.max(1.5, r * 0.06);
        const a0 = nowMs / 160 * side;
        for (let i = 0; i <= 18; i++) {
          const a = a0 + i * 0.6 * side, rr = ew * 1.6 * (i / 18);
          const px = x + Math.cos(a) * rr, py = y + Math.sin(a) * rr;
          if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py);
        }
        ctx.stroke();
      } else if (kind === 'squeeze') {
        // > <
        ctx.moveTo(x - side * ew * 1.2, y - eh * 0.55); ctx.lineTo(x + side * ew * 1.0, y); ctx.lineTo(x - side * ew * 1.2, y + eh * 0.55);
        ctx.stroke();
      } else if (kind === 'closed') { ctx.arc(x, y - eh * 0.1, ew * 1.3, Math.PI * 0.15, Math.PI * 0.85); ctx.stroke(); }
      else { ctx.moveTo(x - ew * 1.2, y); ctx.lineTo(x + ew * 1.2, y); ctx.stroke(); }
    }
  }

  roundRect(x, y, w, h, r) {
    const c = this.ctx;
    c.moveTo(x + r, y);
    c.arcTo(x + w, y, x + w, y + h, r);
    c.arcTo(x + w, y + h, x, y + h, r);
    c.arcTo(x, y + h, x, y, r);
    c.arcTo(x, y, x + w, y, r);
    c.closePath();
  }

  /** A point a fraction f of the way round a rectangle (centre cx, cy). */
  perimeterPoint(cx, cy, w, h, f) {
    let d = f * 2 * (w + h);
    const x0 = cx - w / 2, y0 = cy - h / 2;
    if (d < w) return [x0 + d, y0];
    d -= w; if (d < h) return [x0 + w, y0 + d];
    d -= h; if (d < w) return [x0 + w - d, y0 + h];
    d -= w; return [x0, y0 + h - d];
  }
}

const now = () => performance.now();
