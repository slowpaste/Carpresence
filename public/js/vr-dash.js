/**
 * VR dashboard: a panel drawn on a 2D canvas (texture) with the live camera view on its own mesh,
 * a compass (truck heading; clicking it switches god ↔ driver view) and buttons. Pointing is done
 * by the caller (controller rays or the mouse): it hands us the hit's uv and we map it to canvas
 * pixels.
 *
 * Canvas 1024 × 832 px ↔ panel 0.5 m × 0.41 m.
 */

import * as THREE from 'three';
import { pixelToNormalised } from './camera-model.js';

export const DASH_W_PX = 1024;
export const DASH_H_PX = 832;
export const DASH_W_M = 0.5;
export const DASH_H_M = DASH_W_M * (DASH_H_PX / DASH_W_PX);

const CAM_RECT = { x: 16, y: 16, w: 576, h: 360 };
export const COMPASS = { x: 808, y: 176, r: 150 };

export class Dashboard {
  /**
   * buttons: [{id, label: () => string, active?: () => bool, danger?: () => bool, onClick: () => void}] (rows of 6)
   * info: () => {mode, status: {level, text}, lines: [string], heading (rad) | null, hasFrame}
   */
  constructor(frameTexture, { buttons, info, onCompass }) {
    this.canvas = document.createElement('canvas');
    this.canvas.width = DASH_W_PX;
    this.canvas.height = DASH_H_PX;
    this.ctx = this.canvas.getContext('2d');
    this.texture = new THREE.CanvasTexture(this.canvas);
    this.texture.anisotropy = 4;
    this.info = info;
    this.onCompass = onCompass;
    this.buttons = buttons.map((b, i) => {
      const row = Math.floor(i / 6), col = i % 6;
      const w = (DASH_W_PX - 16 * 7) / 6;
      return { ...b, x: 16 + col * (w + 16), y: 452 + row * 96, w, h: 80 };
    });
    this.hover = null;

    this.group = new THREE.Group();
    const mat = new THREE.MeshBasicMaterial({ map: this.texture, transparent: true, depthTest: false, depthWrite: false, side: THREE.DoubleSide });
    this.mesh = new THREE.Mesh(new THREE.PlaneGeometry(DASH_W_M, DASH_H_M), mat);
    this.mesh.renderOrder = 20;
    this.group.add(this.mesh);
    // Camera view: its own mesh over CAM_RECT (the frame texture is shared with the projection)
    // transparent too, so it sorts after the (transparent) panel by renderOrder instead of under it
    this.camMat = new THREE.MeshBasicMaterial({ map: frameTexture, transparent: true, depthTest: false, depthWrite: false });
    this.camMesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), this.camMat);
    this.camMesh.renderOrder = 21;
    this.group.add(this.camMesh);
    this.setFrameAspect(1.6);
    this._lastDraw = -1e9;
    this.dirty = true;
  }

  /** Fit the camera mesh into CAM_RECT for a frame of aspect w/h (letterboxed). */
  setFrameAspect(aspect) {
    this._aspect = aspect;
    const r = CAM_RECT;
    let w = r.w, h = r.w / aspect;
    if (h > r.h) { h = r.h; w = h * aspect; }
    const s = DASH_W_M / DASH_W_PX;
    this.camMesh.scale.set(w * s, h * s, 1);
    this.camMesh.position.set((r.x + r.w / 2 - DASH_W_PX / 2) * s, -(r.y + r.h / 2 - DASH_H_PX / 2) * s, 0.0005);
  }

  /**
   * Show the camera view undistorted with intrinsics K (camera-model forFrame): a grid whose
   * vertices sit at each pixel's undistorted position, fitted into CAM_RECT, with the pixel as its
   * texture coordinate. null: the plain picture.
   */
  setLens(K) {
    const key = K ? [K.w, K.h, K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.p1, K.p2, K.k3].join(',') : 'none';
    if (key === this._lensKey) return;
    this._lensKey = key;
    if (!K) { this.camMesh.geometry.dispose(); this.camMesh.geometry = new THREE.PlaneGeometry(1, 1); this.setFrameAspect(this._aspect || 1.6); return; }
    const NX = 24, NY = 15, pts = [];
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (let j = 0; j <= NY; j++) for (let i = 0; i <= NX; i++) {
      const [x, y] = pixelToNormalised((i / NX) * K.w, (j / NY) * K.h, K);
      pts.push(x, y);
      x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
    }
    // Unit square centred on 0 (setFrameAspect scales it into CAM_RECT), y up
    const pos = [], uv = [], idx = [];
    for (let j = 0; j <= NY; j++) for (let i = 0; i <= NX; i++) {
      const k = (j * (NX + 1) + i) * 2;
      pos.push((pts[k] - x0) / (x1 - x0) - 0.5, 0.5 - (pts[k + 1] - y0) / (y1 - y0), 0);
      uv.push(i / NX, 1 - j / NY);
    }
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) {
      const a = j * (NX + 1) + i, b = a + 1, c = a + NX + 1, d = c + 1;
      idx.push(a, c, b, b, c, d);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
    g.setIndex(idx);
    this.camMesh.geometry.dispose();
    this.camMesh.geometry = g;
    this.setFrameAspect((x1 - x0) * K.fx / ((y1 - y0) * K.fy));
  }

  /** uv on the panel mesh → canvas px. */
  static uvToPx(uv) { return { x: uv.x * DASH_W_PX, y: (1 - uv.y) * DASH_H_PX }; }

  _hitAt(px) {
    for (const b of this.buttons) if (px.x >= b.x && px.x <= b.x + b.w && px.y >= b.y && px.y <= b.y + b.h) return b.id;
    if (Math.hypot(px.x - COMPASS.x, px.y - COMPASS.y) <= COMPASS.r) return 'compass';
    return null;
  }

  setHover(uv) {
    const id = uv ? this._hitAt(Dashboard.uvToPx(uv)) : null;
    if (id !== this.hover) { this.hover = id; this.dirty = true; }
  }

  /** Click at canvas px (tests) or uv (pointing). Returns the id clicked, or null. */
  clickAt(px) {
    const id = this._hitAt(px);
    if (id === 'compass') this.onCompass();
    else if (id) this.buttons.find((b) => b.id === id).onClick();
    if (id) this.dirty = true;
    return id;
  }

  click(uv) { return this.clickAt(Dashboard.uvToPx(uv)); }

  /** Redraw when dirty, or every 250 ms for the status and compass. */
  update(now) {
    if (!this.dirty && now - this._lastDraw < 250) return;
    this.dirty = false;
    this._lastDraw = now;
    this.draw();
  }

  draw() {
    const c = this.ctx, I = this.info();
    c.clearRect(0, 0, DASH_W_PX, DASH_H_PX);
    roundRect(c, 0, 0, DASH_W_PX, DASH_H_PX, 28);
    c.fillStyle = 'rgba(8, 13, 24, 0.88)';
    c.fill();
    c.lineWidth = 3;
    c.strokeStyle = 'rgba(56, 189, 248, 0.45)';
    c.stroke();

    // Camera area (the frame itself is a separate mesh above this)
    const r = CAM_RECT;
    c.fillStyle = '#000';
    c.fillRect(r.x, r.y, r.w, r.h);
    if (I.showCamera === false) {
      c.fillStyle='#7dd3fc';c.font='700 38px system-ui, sans-serif';c.textAlign='center';
      c.fillText('FUSED VIEW',r.x+r.w/2,r.y+110);
      c.fillStyle='#94a3b8';c.font='24px system-ui, sans-serif';
      c.fillText('Camera projected into the world',r.x+r.w/2,r.y+165);
      c.fillText(I.recovery || 'Point at the ground to choose a destination',r.x+r.w/2,r.y+210,r.w-24);
    } else if (!I.hasFrame) {
      c.fillStyle = '#64748b';
      c.font = '600 30px system-ui, sans-serif';
      c.textAlign = 'center';
      c.fillText('no camera frames', r.x + r.w / 2, r.y + r.h / 2);
    }

    // Compass: fixed truck needle up, card turned so N (the map's +x) is where it is from the truck
    const { x: cx, y: cy, r: cr } = COMPASS;
    c.save();
    c.translate(cx, cy);
    c.beginPath();
    c.arc(0, 0, cr, 0, Math.PI * 2);
    c.fillStyle = this.hover === 'compass' ? 'rgba(56, 189, 248, 0.22)' : 'rgba(15, 23, 42, 0.95)';
    c.fill();
    c.lineWidth = 4;
    c.strokeStyle = I.mode === 'god' ? '#a78bfa' : '#38bdf8';
    c.stroke();
    if (I.heading !== null && I.heading !== undefined) {
      c.save();
      c.rotate(I.heading);
      for (let i = 0; i < 36; i++) {
        c.rotate(Math.PI / 18);
        c.fillStyle = i % 9 === 8 ? '#e2e8f0' : '#475569';
        c.fillRect(-2, -cr + 6, 4, i % 9 === 8 ? 22 : 11);
      }
      c.font = '700 30px system-ui, sans-serif';
      c.textAlign = 'center';
      c.textBaseline = 'middle';
      [['N', 0, '#f43f5e'], ['E', Math.PI / 2, '#e2e8f0'], ['S', Math.PI, '#e2e8f0'], ['W', -Math.PI / 2, '#e2e8f0']].forEach(([t, a, col]) => {
        c.save();
        c.rotate(a);
        c.translate(0, -cr + 48);
        c.rotate(-a - I.heading);
        c.fillStyle = col;
        c.fillText(t, 0, 0);
        c.restore();
      });
      c.restore();
      // Truck needle
      c.beginPath();
      c.moveTo(0, -cr + 62); c.lineTo(16, 18); c.lineTo(0, 6); c.lineTo(-16, 18); c.closePath();
      c.fillStyle = '#facc15';
      c.fill();
      const deg = ((((-I.heading * 180) / Math.PI) % 360) + 360) % 360;
      c.font = '600 26px system-ui, sans-serif';
      c.fillStyle = '#e2e8f0';
      c.fillText(`${Math.round(deg)}°`, 0, 58);
    } else {
      c.font = '600 24px system-ui, sans-serif';
      c.textAlign = 'center';
      c.fillStyle = '#64748b';
      c.fillText('no pose', 0, 8);
    }
    c.restore();
    c.font = '700 26px system-ui, sans-serif';
    c.textAlign = 'center';
    c.fillStyle = I.mode === 'god' ? '#c4b5fd' : '#7dd3fc';
    c.fillText(I.modeLabel, cx, 360);
    c.font = '500 19px system-ui, sans-serif';
    c.fillStyle = '#94a3b8';
    c.fillText('tap the compass to switch view', cx, 386);

    // Status
    c.textAlign = 'left';
    c.font = '600 22px system-ui, sans-serif';
    c.fillStyle = { ok: '#22c55e', warn: '#facc15', bad: '#f43f5e' }[I.status.level];
    c.beginPath(); c.arc(28, 408, 8, 0, Math.PI * 2); c.fill();
    c.fillText(I.status.text, 46, 416, 960);
    c.fillStyle = '#94a3b8';
    c.font = '500 19px system-ui, sans-serif';
    c.fillText(I.lines.join('   '), 16, 442, 990);
    // What each controller reports, one line each, over the bottom of the picture
    if (I.controllers?.length) {
      const r = CAM_RECT, n = I.controllers.length;
      c.fillStyle = 'rgba(2, 6, 16, 0.82)';
      c.fillRect(r.x, r.y + r.h - 12 - 26 * n, r.w, 12 + 26 * n);
      c.fillStyle = '#e2e8f0';
      c.font = '500 18px ui-monospace, monospace';
      I.controllers.forEach((t, i) => c.fillText(t, r.x + 10, r.y + r.h - 12 - 26 * (n - 1 - i), r.w - 20));
    }

    // Buttons
    for (const b of this.buttons) {
      const on = b.active ? b.active() : false;
      const red = b.danger ? b.danger() : false;
      roundRect(c, b.x, b.y, b.w, b.h, 14);
      c.fillStyle = red ? (this.hover === b.id ? '#ef4444' : '#b91c1c') : this.hover === b.id ? (on ? '#0ea5e9' : '#334155') : on ? '#0369a1' : '#1e293b';
      c.fill();
      c.lineWidth = 2;
      c.strokeStyle = on ? '#7dd3fc' : '#475569';
      c.stroke();
      const [l1, l2] = String(b.label()).split('\n');
      c.fillStyle = '#f1f5f9';
      c.textAlign = 'center';
      c.font = '600 21px system-ui, sans-serif';
      if (l2 !== undefined) {
        c.fillText(l1, b.x + b.w / 2, b.y + 33, b.w - 10);
        c.font = '500 19px system-ui, sans-serif';
        c.fillStyle = '#cbd5e1';
        c.fillText(l2, b.x + b.w / 2, b.y + 60, b.w - 10);
      } else c.fillText(l1, b.x + b.w / 2, b.y + 48, b.w - 10);
    }
    this.texture.needsUpdate = true;
  }
}

function roundRect(c, x, y, w, h, r) {
  c.beginPath();
  c.moveTo(x + r, y);
  c.arcTo(x + w, y, x + w, y + h, r);
  c.arcTo(x + w, y + h, x, y + h, r);
  c.arcTo(x, y + h, x, y, r);
  c.arcTo(x, y, x + w, y, r);
  c.closePath();
}
