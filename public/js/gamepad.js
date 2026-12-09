/**
 * Browser Gamepad API + Keyboard Fallback + On-Screen Virtual Joystick Controller
 */

import { clamp } from './protocol.js';

/**
 * Keyboard steering: A/D move the wheels rather than set them. Holding a key turns them steadily
 * toward lock, and they stay where they're left. Moving, they drift back to centre (the tyres
 * self-centre) at a rate that grows with speed: stopped they hold, slow a tap now and then keeps
 * the turn, and at full speed the key has to be held to stay at lock. Lock itself never shrinks.
 */
export const KB_STEER = {
  rate: 2.0,          // 1/s while held: centre → full lock in 0.5 s
  counterRate: 4.0,   // 1/s while held against the current turn (back through centre faster)
  centreRate: 3.0,    // 1/s self-centring at full speed (lock → centre in ~0.33 s); × speed fraction
  stillFrac: 0.05,    // speed fraction counted as stopped (the speed estimate jitters when parked)
};

/**
 * One frame of keyboard steering. steer: current position (−1…1), dir: keys held (−1, 0, +1),
 * speedFrac: |speed| / top speed (0…1), dt: s. Self-centring only acts while no key is held.
 */
export function keyboardSteerStep(steer, dir, speedFrac, dt, K = KB_STEER) {
  if (dir !== 0) {
    const rate = steer * dir < 0 ? K.counterRate : K.rate;
    return clamp(steer + dir * rate * dt, -1, 1);
  }
  const moving = clamp((speedFrac - K.stillFrac) / (1 - K.stillFrac), 0, 1);
  const back = K.centreRate * moving * dt;
  return Math.abs(steer) <= back ? 0 : steer - Math.sign(steer) * back;
}

/** Keyboard throttle with momentum (per second): builds up while a key is held, coasts down
 * when none is, brakes with the opposite key; stopHold: s held at a stop before going the other way. */
export const KB_THROTTLE = { accel: 1.0, coast: 0.35, brake: 2.2, stopHold: 0.3 };

/**
 * One frame of keyboard throttle, like a hobby RC car's simulated brake. s: { throttle, hold }
 * (start from { throttle: 0, hold: 0 }), want: keys held (+1 forward, −1 reverse, 0 none / both),
 * dt: s. Holding the opposite direction brakes to a stop, stays there stopHold (the truck comes to
 * rest, the ESC sees neutral), then drives the other way without letting go (it used to need the
 * key released and pressed again, which was awkward). Returns the new state.
 */
export function keyboardThrottleStep(s, want, dt, K = KB_THROTTLE) {
  const t = s.throttle;
  let hold = s.hold || 0;
  if (hold > 0) {
    if (want === 0) return { throttle: 0, hold: 0 };
    hold -= dt;
    if (hold > 0) return { throttle: 0, hold };
    return { throttle: clamp(want * K.accel * -hold, -1, 1), hold: 0 };
  }
  if (want !== 0 && t * want < 0) {                  // braking against the motion
    const b = K.brake * dt;
    if (Math.abs(t) <= b) return { throttle: 0, hold: K.stopHold };
    return { throttle: t - Math.sign(t) * b, hold: 0 };
  }
  if (want !== 0) return { throttle: clamp(t + want * K.accel * dt, -1, 1), hold: 0 };
  const c = K.coast * dt;
  return { throttle: Math.abs(t) <= c ? 0 : t - Math.sign(t) * c, hold: 0 };
}

/** Dead zones per axis (fraction of travel) before any are set in the Driving menu. */
export const DEFAULT_DEADZONES = { steer: 0.11, lookX: 0.11, lookY: 0.11, r2: 0.02, l2: 0.02 };

export class GamepadController {
  constructor({ deadzones = {} } = {}) {
    // Per axis, as a fraction of its travel (Driving menu → Dead zones): sticks rest a little off
    // centre, triggers a little pressed. steer = left stick X, lookX / lookY = right stick, r2 / l2.
    this.deadzones = { ...DEFAULT_DEADZONES, ...deadzones };
    this.raw = { steer: 0, lookX: 0, lookY: 0, r2: 0, l2: 0 };   // last raw readings, for the menu
    this.keys = new Set();
    this.kbSteer = 0;   // keyboard steering position (keyboardSteerStep)
    this.kbThrottle = { throttle: 0, hold: 0 }; // keyboard throttle with momentum (keyboardThrottleStep)
    this.virtual = { active: false, steering: 0, throttle: 0 };
    this._prevButtons = [];
    this.connectedGamepadName = null;
    this.gamepadIndex = null;

    this._onKeyDown = (e) => {
      const tag = e.target?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
      const code = e.code;
      if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Space'].includes(code)) {
        e.preventDefault();
      }
      if (!e.repeat) {
        if (code === 'Space') { this._queuedActions.push('estop'); this.kbThrottle = { throttle: 0, hold: 0 }; }
        if (code === 'KeyC') this._queuedActions.push('toggleCamera');
        if (code === 'KeyV') this._queuedActions.push('swapPip');
        if (code === 'KeyM') this._queuedActions.push('toggleCrawl');
        if (code === 'KeyR') this._queuedActions.push('resetVslam');
        if (code === 'KeyT') this._queuedActions.push('toggleMap3D');
        if (code === 'KeyH') this._queuedActions.push('honk');
      }
      this.keys.add(code);
    };

    this._onKeyUp = (e) => {
      this.keys.delete(e.code);
    };
    // Focus lost (another window, tab switch): the key-ups never come, so let go of everything
    // and drop the keyboard's speed rather than let the truck roll on
    this._onBlur = () => { this.keys.clear(); this.kbThrottle = { throttle: 0, hold: 0 }; };

    this._onGamepadConnected = (e) => {
      this.gamepadIndex = e.gamepad.index;
      this.connectedGamepadName = e.gamepad.id;
    };

    this._onGamepadDisconnected = (e) => {
      if (this.gamepadIndex === e.gamepad.index) {
        this.gamepadIndex = null;
        this.connectedGamepadName = null;
        this._prevButtons = [];
      }
    };

    this._queuedActions = [];

    window.addEventListener('keydown', this._onKeyDown);
    window.addEventListener('keyup', this._onKeyUp);
    window.addEventListener('blur', this._onBlur);
    window.addEventListener('gamepadconnected', this._onGamepadConnected);
    window.addEventListener('gamepaddisconnected', this._onGamepadDisconnected);
  }

  destroy() {
    window.removeEventListener('keydown', this._onKeyDown);
    window.removeEventListener('keyup', this._onKeyUp);
    window.removeEventListener('blur', this._onBlur);
    window.removeEventListener('gamepadconnected', this._onGamepadConnected);
    window.removeEventListener('gamepaddisconnected', this._onGamepadDisconnected);
  }

  setVirtualStick(steering, throttle) {
    this.virtual.active = true;
    this.virtual.steering = clamp(steering, -1, 1);
    this.virtual.throttle = clamp(throttle, -1, 1);
  }

  clearVirtualStick() {
    this.virtual.active = false;
    this.virtual.steering = 0;
    this.virtual.throttle = 0;
  }

  /** Stick axis: nothing inside its dead zone, then 0 → ±1 over the rest of the travel. */
  _applyDeadzone(val, dz = DEFAULT_DEADZONES.steer) {
    if (Math.abs(val) < dz) return 0;
    const sign = Math.sign(val);
    return (sign * Math.min(1, (Math.abs(val) - dz) / (1 - dz)));
  }

  /** Keyboard steering back to straight (autonomy took over, VR opened, …). */
  centreKeyboardSteer() { this.kbSteer = 0; }

  /**
   * dt: s since the last poll; speedFrac: |speed| / top speed, for the keyboard's self-centring.
   */
  poll({ gamepads = true, dt = 0.016, speedFrac = 0 } = {}) {
    const actions = this._queuedActions.splice(0, this._queuedActions.length);

    let gpSteer = 0;
    let gpThrot = 0;
    let gpActive = false;
    let gamepadActivity = false; // deliberate use (above drift), even if not driving
    const look = { x: 0, y: 0 }; // right stick: map orbit
    let zoomDir = 0;             // +1 hold R1 (zoom in), -1 hold L1 (zoom out)

    const pads = gamepads && navigator.getGamepads ? navigator.getGamepads() : [];
    let activePad = null;
    if (this.gamepadIndex !== null && pads[this.gamepadIndex]) {
      activePad = pads[this.gamepadIndex];
    } else {
      for (const p of pads) {
        if (p && p.connected) {
          activePad = p;
          this.gamepadIndex = p.index;
          this.connectedGamepadName = p.id;
          break;
        }
      }
    }

    if (activePad) {
      const isStandard = activePad.mapping === 'standard';
      const dz = this.deadzones;
      const rawLeftX = activePad.axes[0] || 0;
      const leftX = this._applyDeadzone(rawLeftX, dz.steer);
      const leftY = this._applyDeadzone(activePad.axes[1] || 0, dz.steer); // not used to drive; only counts as activity
      let rawRightX = 0, rawRightY = 0;

      let rightX = 0;
      let rightY = 0;
      let r2 = 0;
      let l2 = 0;

      if (isStandard) {
        rawRightX = activePad.axes[2] || 0;
        rawRightY = activePad.axes[3] || 0;
        r2 = activePad.buttons[7]?.value || 0;
        l2 = activePad.buttons[6]?.value || 0;
      } else {
        // Linux raw evdev/DualSense layout: axes[2]=L2 (-1..+1), axes[3]=RightX, axes[4]=RightY, axes[5]=R2
        rawRightX = activePad.axes[3] || 0;
        rawRightY = activePad.axes[4] || 0;
        const rawL2 = activePad.axes[2];
        const rawR2 = activePad.axes[5];
        if (typeof rawL2 === 'number' && typeof rawR2 === 'number' && (rawL2 < -0.5 || rawR2 < -0.5)) {
          l2 = clamp((rawL2 + 1) * 0.5, 0, 1);
          r2 = clamp((rawR2 + 1) * 0.5, 0, 1);
        } else {
          r2 = activePad.buttons[7]?.value || 0;
          l2 = activePad.buttons[6]?.value || 0;
        }
      }

      rightX = this._applyDeadzone(rawRightX, dz.lookX);
      rightY = this._applyDeadzone(rawRightY, dz.lookY);
      this.raw = { steer: rawLeftX, lookX: rawRightX, lookY: rawRightY, r2, l2 };

      // Left stick steers (sideways only); the triggers drive (R2 forward, L2 reverse / brake), so
      // steering and throttle are fully independent. The right stick drives the view camera.
      gpSteer = leftX;
      look.x = rightX;
      look.y = rightY;
      const l1 = Boolean(activePad.buttons[4]?.pressed);
      const r1 = Boolean(activePad.buttons[5]?.pressed);
      zoomDir = (r1 ? 1 : 0) - (l1 ? 1 : 0);
      gamepadActivity = Math.max(Math.abs(leftX), Math.abs(leftY), Math.abs(rightX), Math.abs(rightY)) > 0.3
        || r2 > 0.3 || l2 > 0.3
        || activePad.buttons.some((b) => b?.pressed);
      // Each trigger: nothing inside its dead zone, then 0 → 1 over the rest of the travel (no
      // jump at the edge)
      const trig = (v, tdz) => (v > tdz ? Math.min(1, (v - tdz) / (1 - tdz)) : 0);
      gpThrot = trig(r2, dz.r2) - trig(l2, dz.l2);
      gpActive = Math.abs(gpSteer) > 0 || Math.abs(gpThrot) > 0;

      // Edge-triggered buttons (standard mapping): ✕/A 0, ○/B 1, □/X 2, △/Y 3, Select 8, Start 9, D-pad 12-15
      const btnMap = [
        [0, 'honk'],                          // ✕ / A
        [1, 'estop'],
        // Face buttons (standard: 2 □ / X, 3 △ / Y; the raw Linux layout has them the other way)
        [isStandard ? 2 : 3, 'toggleAssist'], // □: assisted ↔ unassisted
        [isStandard ? 3 : 2, 'toggleCrawl'],  // △: Crawl ↔ Full speed cap
        [9, 'resetVslam'],                    // Start / Options / Menu: reset the map
        [8, 'swapPip'], // Select / Back / Share: main view camera ↔ map
        [isStandard ? 12 : -1, 'toggleUpCam'], // D-pad up: forward ↔ the truck's top camera (raw Linux layout: 12 is the right-stick click)
        [14, 'trimLeft'],
        [15, 'trimRight'],
        // Right-stick click: toggle map/car view lock (raw Linux layout reports it as 12)
        [isStandard ? 11 : 12, 'toggleMapOrient'],
      ];
      for (const [idx, action] of btnMap) {
        const pressed = Boolean(activePad.buttons[idx]?.pressed);
        const wasPressed = Boolean(this._prevButtons[idx]);
        if (pressed && !wasPressed) {
          actions.push(action);
        }
        this._prevButtons[idx] = pressed;
      }
    }

    // Keyboard driving: throttle with momentum (keyboardThrottleStep), steering a position the
    // keys move (keyboardSteerStep)
    let kbDir = 0;
    let kbWant = 0;
    if (this.keys.has('KeyA') || this.keys.has('ArrowLeft')) kbDir -= 1;
    if (this.keys.has('KeyD') || this.keys.has('ArrowRight')) kbDir += 1;
    if (this.keys.has('KeyW') || this.keys.has('ArrowUp')) kbWant += 1;
    if (this.keys.has('KeyS') || this.keys.has('ArrowDown')) kbWant -= 1;
    // Another input driving takes over: the keyboard's speed is dropped
    if (gpActive || this.virtual.active) this.kbThrottle = { throttle: 0, hold: 0 };
    else this.kbThrottle = keyboardThrottleStep(this.kbThrottle, kbWant, dt);
    const kbThrot = this.kbThrottle.throttle;
    // Still the driver while coasting (or held stopped), so autonomy doesn't take over mid-roll
    const kbActive = kbDir !== 0 || kbWant !== 0 || kbThrot !== 0;
    // Another input steering takes the wheels: the keys start again from straight
    if (gpActive || (!kbActive && this.virtual.active)) this.kbSteer = 0;
    else this.kbSteer = keyboardSteerStep(this.kbSteer, kbDir, speedFrac, dt);
    const kbSteer = this.kbSteer;

    let steering = 0;
    let throttle = 0;
    let source = 'IDLE';

    if (gpActive) {
      steering = gpSteer;
      throttle = gpThrot;
      source = 'GAMEPAD';
    } else if (kbActive) {
      steering = kbSteer;
      throttle = kbThrot;
      source = 'KEYBOARD';
    } else if (this.virtual.active) {
      steering = this.virtual.steering;
      throttle = this.virtual.throttle;
      source = 'JOYSTICK';
    } else {
      // No key held: the wheels stay where the keys left them (not an override: autonomy may drive)
      steering = kbSteer;
    }

    return {
      steering: clamp(steering, -1, 1),
      throttle: clamp(throttle, -1, 1),
      source,
      manualOverride: source !== 'IDLE',
      look,
      zoomDir,
      gamepadActivity,
      keyboardActivity: kbActive,
      connectedGamepadName: this.connectedGamepadName,
      actions,
    };
  }
}
