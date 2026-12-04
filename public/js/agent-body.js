/**
 * The AI face's dot as a little body living inside the truck screen (agent-face.js draws it).
 *
 * The phone sends the truck's own motion (vehicle frame: accelerometer f with gravity, gyro, ~30 Hz;
 * x forward, y left, z up). A loose thing in the cabin feels −f sideways, so the dot leans down a
 * slope, is thrown forward when braking and outward in turns, and is held toward the middle by a
 * soft spring (its "muscles"). It squashes against the screen's edges (the "walls"), with squeezed
 * eyes after a hard hit. Reflexes on top: tipped over → it tumbles with dizzy eyes, then shakes
 * itself off once the truck is upright; spinning on the spot → dizzy; a sharp bump → a hop; a long
 * still spell with nobody talking → drowsy.
 *
 * Gaze: where it is driving (into turns, backwards when reversing), now and then a glance at where
 * it is trying to go (the next point of its planned path), at the person it follows or the nearest
 * person when stopped, else small idle glances. The phone sends these as bearings from the brain.
 *
 * Canvas frame (the canvas is shown upside down, read from the hood end): canvas x = vehicle left,
 * canvas y = vehicle forward. So "ahead" is down the canvas, toward the people in front.
 */

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const G = 9.81;

export class AgentBody {
  constructor() {
    this.x = 0; this.y = 0; this.vx = 0; this.vy = 0;   // px from home
    this.sqx = { x: 0, v: 0 }; this.sqy = { x: 0, v: 0 }; // squash per axis (− = flattened along it)
    this.hop = { x: 0, v: 0 };                             // bump hop (dot grows, as if nearer)
    this.spin = 0; this.spinV = 0;                         // body rotation (rad)
    this.gaze = { x: 0, y: 0, vx: 0, vy: 0 };
    this.gain = 1;
    this.f = null;            // smoothed accelerometer (vehicle frame)
    this.fzSlow = G;
    this.g = [0, 0, 0];
    this.motionT = -1e9;      // when the last motion came (s)
    this.hint = null;
    this.hintT = -1e9;
    this.eyes = null;         // reflex eyes overriding the mood: 'dizzy' | 'squeeze' | 'sleepy'
    this.tippedS = 0; this.uprightS = 0;
    this.tumbling = false;
    this.shakeUntil = 0; this.shakeT0 = 0;
    this.spinS = 0; this.dizzyUntil = 0;
    this.squeezeUntil = 0;
    this.lastHop = 0;
    this.quietS = 0; this.lastPoke = 0;
    this.glanceUntil = 0; this.nextGlance = 3;
    this.idleGaze = [0, 0]; this.nextIdle = 2;
    this.events = [];         // recent reflexes for the agent: {kind, t}
    this.sway = null;         // where the screen's picture sway would put it: {x, y, rot (rad), zoom}
    this.swayT = -1e9;
    this.zoom = 1;            // the sway's bounce, as size
  }

  /**
   * The picture sway (Sway.kt) the screen would have had, in canvas px from home: the dot is pushed
   * there instead of the screen moving, so it slides around inside the still screen's edges.
   */
  swayTo(x, y, rotDeg, zoom, nowS) {
    this.sway = { x, y, rot: rotDeg * Math.PI / 180, zoom };
    this.swayT = nowS;
  }

  /** Truck motion from the phone (vehicle frame, m/s² and rad/s); gain from the screen sway setting. */
  motion(fx, fy, fz, gx, gy, gz, gain, nowS) {
    const a = 0.45; // light smoothing (motor vibration)
    this.f = this.f ? [this.f[0] + a * (fx - this.f[0]), this.f[1] + a * (fy - this.f[1]), this.f[2] + a * (fz - this.f[2])] : [fx, fy, fz];
    this.rawFz = fz;
    this.g = [gx, gy, gz];
    this.gain = gain;
    this.motionT = nowS;
  }

  /** Where things are, from the brain: {v, auto, next:[bearing, dist], goal, people:[[b, d]], follow}. */
  setHint(h, nowS) { this.hint = h; this.hintT = nowS; }

  /** The agent said or did something: wakes it. */
  poke(nowS) { this.lastPoke = nowS; if (this.eyes === 'sleepy') { this.eyes = null; this.hop.v += 1.2; } }

  get physical() { return this.gain > 0; }

  step(dt, box, t) {
    const live = t - this.motionT < 0.5 && this.f;
    const f = live ? this.f : [0, 0, G];
    const gyro = live ? this.g : [0, 0, 0];
    const gain = live ? this.gain : 0;
    const S = 330 * gain;                                      // px/s² per m/s² felt
    const fmag = Math.hypot(f[0], f[1], f[2]) || G;
    const tiltDeg = Math.acos(clamp(f[2] / fmag, -1, 1)) * 180 / Math.PI;

    // --- reflexes ---
    if (live && tiltDeg > 65) { this.tippedS += dt; this.uprightS = 0; } else { this.uprightS += dt; this.tippedS = 0; }
    if (!this.tumbling && this.tippedS > 0.25 && gain > 0) { this.tumbling = true; this.note('toppled', t); }
    if (this.tumbling && this.uprightS > 0.6) {
      this.tumbling = false;
      this.shakeT0 = t; this.shakeUntil = t + 1.4;
      this.note('righted', t);
    }
    if (Math.abs(gyro[2]) > 2.2 && gain > 0) this.spinS += dt; else this.spinS = Math.max(0, this.spinS - dt * 2);
    if (this.spinS > 1.0) { if (this.dizzyUntil < t) this.note('spun', t); this.dizzyUntil = t + 1.6; }
    // Bump: a sharp vertical jolt
    this.fzSlow += (f[2] - this.fzSlow) * Math.min(1, dt * 3);
    const jolt = live ? (this.rawFz ?? f[2]) - this.fzSlow : 0;
    if (gain > 0 && Math.abs(jolt) > 3.5 && t - this.lastHop > 0.3) {
      this.lastHop = t;
      this.hop.v += clamp(Math.abs(jolt) / 5, 0.6, 2.5) * gain;
      this.sqy.v -= 1.5 * gain;
      if (Math.abs(jolt) > 7) this.note('bump', t);
    }
    // Quiet: no motion felt and nobody talking for a while → drowsy
    const moving = Math.hypot(f[0], f[1]) > 0.6 || Math.abs(jolt) > 1 || Math.hypot(...gyro) > 0.3 || Math.abs(this.hint?.v || 0) > 0.03;
    this.quietS = moving ? 0 : this.quietS + dt;
    const drowsy = this.quietS > 90 && t - this.lastPoke > 60;
    if (moving && this.eyes === 'sleepy') this.hop.v += 1;

    // --- body: felt acceleration, muscles, walls ---
    // With the picture sway coming in, it is pulled firmly to where the sway puts it (the walls
    // still stop it); otherwise it feels the truck's acceleration on a soft spring. Tumbling, it
    // just falls about.
    const sw = !this.tumbling && this.sway && t - this.swayT < 0.5 ? this.sway : null;
    const muscles = this.tumbling ? 0 : sw ? 700 : 26;
    const damp = this.tumbling ? 1.2 : sw ? 40 : 3.4;
    const ax = sw ? muscles * sw.x : -f[1] * S;                // canvas x = left, y = forward
    const ay = sw ? muscles * sw.y : -f[0] * S;
    let impact = 0;
    for (let h = dt; h > 1e-6; h -= 0.004) {
      const s = Math.min(h, 0.004);
      this.vx += (ax - muscles * this.x - damp * this.vx) * s;
      this.vy += (ay - muscles * this.y - damp * this.vy) * s;
      this.x += this.vx * s; this.y += this.vy * s;
      // Walls (the dot's edge stays inside the box)
      for (const [p, v, lo, hi, sq] of [['x', 'vx', -box.ex, box.ex, this.sqx], ['y', 'vy', -box.eyTop, box.eyBot, this.sqy]]) {
        if (this[p] < lo || this[p] > hi) {
          const into = this[p] > hi ? 1 : -1;
          this[p] = into > 0 ? hi : lo;
          const hit = this[v] * into;
          if (hit > 0) {
            impact = Math.max(impact, hit);
            sq.v -= hit * 0.0045;                              // splat along the axis it hit
            this[v] = -this[v] * 0.3;                          // a soft bounce
          }
        }
      }
    }
    if (impact > 260) { this.squeezeUntil = t + 0.45 + Math.min(0.5, impact / 2000); if (impact > 600) this.note('hit a wall', t); }
    // Pressed against a wall: stays flattened while the push lasts
    const press = (pos, lo, hi, acc, k) => {
      const at = pos >= hi - 2 ? 1 : pos <= lo + 2 ? -1 : 0;
      return at ? -clamp(Math.max(0, acc * at - k * Math.abs(pos)) / 2600, 0, 0.32) : 0;
    };
    const tx = press(this.x, -box.ex, box.ex, ax, muscles);
    const ty = press(this.y, -box.eyTop, box.eyBot, ay, muscles);
    for (const [sq, target] of [[this.sqx, tx], [this.sqy, ty]]) {
      sq.v += (260 * (target - sq.x) - 9 * sq.v) * dt;
      sq.x = clamp(sq.x + sq.v * dt, -0.4, 0.3);
    }
    this.hop.v += (-90 * this.hop.x - 7 * this.hop.v) * dt;
    this.hop.x = clamp(this.hop.x + this.hop.v * dt, -0.2, 0.6);
    this.zoom += ((sw ? sw.zoom : 1) - this.zoom) * Math.min(1, dt * 20);

    // Spin: rolls while tumbling, otherwise leans a little into its sideways motion and rights itself
    if (this.tumbling) this.spinV += ((this.vx - this.vy) / Math.max(20, box.R) * 0.6 + 1.5 - this.spinV) * Math.min(1, dt * 3);
    else this.spinV += (-60 * (this.spin - clamp(this.vx * 0.0012, -0.3, 0.3) - (sw ? sw.rot : 0)) - 9 * this.spinV) * dt;
    this.spin += this.spinV * dt;
    if (!this.tumbling) this.spin = ((this.spin + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;

    // Shaking itself off after being righted
    this.shakeX = 0;
    if (t < this.shakeUntil) {
      const k = (t - this.shakeT0) / (this.shakeUntil - this.shakeT0);
      const amp = Math.sin(Math.PI * Math.min(1, k * 3)) * (1 - k) * 11;
      this.shakeX = Math.sin((t - this.shakeT0) * 2 * Math.PI * 9) * amp;
      this.sqy.v += Math.sin((t - this.shakeT0) * 2 * Math.PI * 9) * amp * 0.08;
    }

    // --- eyes ---
    this.eyes = this.tumbling || t < this.dizzyUntil ? 'dizzy'
      : t < this.squeezeUntil ? 'squeeze'
        : t < this.shakeUntil ? 'squeeze'
          : drowsy ? 'sleepy' : null;
    this.updateGaze(dt, t);
  }

  updateGaze(dt, t) {
    const h = t - this.hintT < 2 ? this.hint : null;
    const dir = (b, mag = 1) => [Math.sin(b) * mag, Math.cos(b) * mag];   // bearing → canvas
    let target = null;
    if (!this.eyes && h) {
      const v = h.v || 0;
      const yaw = this.g[2] || 0;
      if (Math.abs(v) > 0.04) {
        if (!this.wasMoving) this.nextGlance = t + 2 + Math.random() * 2;    // look where it goes first
        this.wasMoving = true;
        // Where it's going: into the turn; backwards (rear swinging out) when reversing
        target = dir(v >= 0 ? Math.atan(yaw * 0.8) : Math.PI + Math.atan(yaw * 0.8));
        // Now and then a glance at where it's trying to get to
        if (h.next && t > this.nextGlance) { this.glanceUntil = t + 0.9; this.nextGlance = t + 3 + Math.random() * 3; }
        if (h.next && t < this.glanceUntil) target = dir(h.next[0]);
      } else {
        this.wasMoving = false;
        if (h.auto && h.next) target = dir(h.next[0]);             // working out how to get there
      }
      if (!target && Math.abs(v) <= 0.04) {
        if (h.follow) target = dir(h.follow[0]);
        else if (h.people?.length && h.people[0][1] < 3) target = dir(h.people[0][0]);
      }
    }
    if (!target && !this.eyes) {
      if (t > this.nextIdle) {
        this.idleGaze = Math.random() < 0.45 ? [0, 0] : [(Math.random() - 0.5) * 0.8, (Math.random() - 0.5) * 0.6];
        this.nextIdle = t + 1.8 + Math.random() * 3.5;
      }
      target = this.idleGaze;
      this.idleOnly = true;
    } else this.idleOnly = false;
    target = target || [0, 0];
    // Quick saccades, not a slow drift
    for (const [p, v, tg] of [['x', 'vx', target[0]], ['y', 'vy', target[1]]]) {
      this.gaze[v] += (420 * (tg - this.gaze[p]) - 38 * this.gaze[v]) * dt;
      this.gaze[p] += this.gaze[v] * dt;
    }
  }

  note(kind, t) {
    this.events.push({ kind, t });
    if (this.events.length > 8) this.events.shift();
    this.onEvent?.(kind);
  }
}
