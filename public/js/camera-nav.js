/**
 * Navigating from the camera picture: a click on the floor in the camera view becomes a goal, and
 * the goal's planned path plus the path the truck is driving right now are drawn on the picture,
 * in the same style as the prediction ribbon (driving-aids.js drawPath).
 *
 * Uses the calibrated lens and mount (camera-model.js: intrinsics, distortion, mount angles; the
 * simulator's own camera in sim mode) and the truck's pitch / roll, so clicks land where the
 * picture shows and lines sit on the floor.
 */

import { cameraCal, forFrame, mountAxes, pixelToNormalised, distortToPixel } from './camera-model.js';
import { curvatureForSteering } from './navigation.js';
import { inFrontOfTruck } from './truck-occlusion.js';

const BODY_HALF_W = 0.036;
const MAX_GOAL_M = 6;
const ARC_S = 0.7;            // how far ahead the driving arc is drawn (m)

/** The camera now: K for a W×H picture, position and axes in the level, heading-aligned frame. */
function cameraNow(W, H, pose, att) {
  const cal = cameraCal();
  const K = forFrame(cal, W, H);
  const ax = mountAxes(cal.mount || {});
  const cr = Math.cos(att?.roll || 0), sr = Math.sin(att?.roll || 0);
  const cp = Math.cos(att?.pitch || 0), sp = Math.sin(att?.pitch || 0);
  // Body → level (roll about x, then pitch about y, nose-up positive), as vslam _collectRays
  const lv = ([x, y, z]) => { const y1 = y * cr - z * sr, z1 = y * sr + z * cr; return [x * cp - z1 * sp, y1, x * sp + z1 * cp]; };
  const m = cal.mount || {};
  return { K, C: lv([m.x || 0, m.y || 0, m.z || 0.07]), f: lv(ax.fwd), l: lv(ax.left), u: lv(ax.up), pose };
}

/** Canvas pixel → world floor point {x, y}, or null (sky, too far, behind). */
export function pixelToGround(px, py, W, H, pose, att, groundZ = 0) {
  const cam = cameraNow(W, H, pose, att);
  const [xn, yn] = pixelToNormalised(px, py, cam.K);
  // Optical (x right, y down, z forward) → level body frame
  const d = [0, 1, 2].map((i) => cam.f[i] - xn * cam.l[i] - yn * cam.u[i]);
  const h = cam.C[2] - groundZ;
  if (d[2] > -1e-3) return null; // at or above the horizon
  const t = h / -d[2];
  const bx = cam.C[0] + d[0] * t, by = cam.C[1] + d[1] * t;
  if (Math.hypot(bx, by) > MAX_GOAL_M) return null;
  const c = Math.cos(pose.theta), s = Math.sin(pose.theta);
  return { x: pose.x + bx * c - by * s, y: pose.y + bx * s + by * c };
}

/** World point (z above the truck's floor) → canvas pixel, or null if behind the camera / far outside. */
export function worldToPixel(wx, wy, wz, W, H, cam) {
  const p = cam.pose;
  const c = Math.cos(p.theta), s = Math.sin(p.theta);
  const dx = wx - p.x, dy = wy - p.y;
  const v = [c * dx + s * dy - cam.C[0], -s * dx + c * dy - cam.C[1], wz - cam.C[2]];
  const zf = v[0] * cam.f[0] + v[1] * cam.f[1] + v[2] * cam.f[2];
  if (zf < 0.05) return null;
  const xr = -(v[0] * cam.l[0] + v[1] * cam.l[1] + v[2] * cam.l[2]) / zf;
  const yd = -(v[0] * cam.u[0] + v[1] * cam.u[1] + v[2] * cam.u[2]) / zf;
  if (Math.abs(xr) > 1.5 || Math.abs(yd) > 1.5) return null; // distortion terms run away outside the lens
  const q = distortToPixel(xr, yd, cam.K);
  return q;
}

/** World floor point → canvas pixel for a camera at pose / attitude (W×H picture), or null. */
export function groundToPixel(wx, wy, W, H, pose, att, z = 0) {
  return worldToPixel(wx, wy, z, W, H, cameraNow(W, H, pose, att));
}

/** Points [[x, y]] → densified so the ribbon bends with the lens, at most every `step` m. */
function densify(pts, step = 0.05) {
  const out = [];
  for (let i = 0; i < pts.length; i++) {
    if (i === 0) { out.push(pts[0]); continue; }
    const [x0, y0] = pts[i - 1], [x1, y1] = pts[i];
    const n = Math.max(1, Math.ceil(Math.hypot(x1 - x0, y1 - y0) / step));
    for (let k = 1; k <= n; k++) out.push([x0 + ((x1 - x0) * k) / n, y0 + ((y1 - y0) * k) / n]);
  }
  return out;
}

/** A body-wide ribbon along pts on the floor: fill fading with distance, solid edges. */
function ribbon(ctx, pts, W, H, cam, rgb, { fill = [0.08, 0.2], dash = null, width = 2 } = {}) {
  if (pts.length < 2) return;
  const P = densify(pts);
  const heading = (i) => {
    const a = P[Math.max(0, i - 1)], b = P[Math.min(P.length - 1, i + 1)];
    return Math.atan2(b[1] - a[1], b[0] - a[0]);
  };
  const L = [], R = [];
  for (let i = 0; i < P.length; i++) {
    const th = heading(i);
    const ox = -Math.sin(th) * BODY_HALF_W, oy = Math.cos(th) * BODY_HALF_W;
    L.push(worldToPixel(P[i][0] + ox, P[i][1] + oy, 0, W, H, cam));
    R.push(worldToPixel(P[i][0] - ox, P[i][1] - oy, 0, W, H, cam));
  }
  ctx.save();
  for (let i = 0; i < P.length - 1; i++) {
    const a = L[i], b = L[i + 1], c = R[i + 1], d = R[i];
    if (!a || !b || !c || !d) continue;
    const fade = 1 - i / P.length;
    ctx.fillStyle = `rgba(${rgb}, ${(fill[0] + fill[1] * fade).toFixed(3)})`;
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.lineTo(c[0], c[1]); ctx.lineTo(d[0], d[1]); ctx.closePath(); ctx.fill();
  }
  ctx.lineWidth = width;
  ctx.strokeStyle = `rgba(${rgb}, 0.9)`;
  if (dash) ctx.setLineDash(dash);
  for (const E of [L, R]) {
    ctx.beginPath();
    let on = false;
    for (const q of E) { if (!q) { on = false; continue; } if (on) ctx.lineTo(q[0], q[1]); else { ctx.moveTo(q[0], q[1]); on = true; } }
    ctx.stroke();
  }
  ctx.restore();
}

/** A ring on the floor (goal / click marker). */
function ring(ctx, x, y, r, W, H, cam, rgb, lw = 2.5) {
  const pts = [];
  for (let i = 0; i <= 28; i++) { const a = (i / 28) * Math.PI * 2; pts.push(worldToPixel(x + r * Math.cos(a), y + r * Math.sin(a), 0, W, H, cam)); }
  ctx.save();
  ctx.strokeStyle = `rgba(${rgb}, 0.95)`;
  ctx.lineWidth = lw;
  ctx.beginPath();
  let on = false;
  for (const q of pts) { if (!q) { on = false; continue; } if (on) ctx.lineTo(q[0], q[1]); else { ctx.moveTo(q[0], q[1]); on = true; } }
  ctx.stroke();
  ctx.restore();
}

/**
 * Draws on the camera picture (W×H, unshifted coordinates): the planned path to the goal (cyan,
 * as on the map), the goal ring, the arc the truck is driving now while autonomy steers it (yellow,
 * the prediction ribbon's colour), and a fading ring where the last click landed.
 */
export function drawCameraNav(ctx, W, H, { pose, attitude, plannedPath, goal, autonomy, steering, throttle, vehicle, click, nowMs }) {
  if (!pose) return;
  const cam = cameraNow(W, H, pose, attitude);
  // The arc the controller is steering along now (autonomy: prediction shows the operator's input)
  if (autonomy && Math.abs(throttle || 0) > 0.02) {
    const k = curvatureForSteering(steering || 0, vehicle);
    const dir = Math.sign(throttle);
    const pts = [];
    let x = pose.x, y = pose.y, th = pose.theta;
    for (let s = 0; s <= ARC_S; s += 0.04) {
      pts.push([x, y]);
      x += dir * Math.cos(th) * 0.04; y += dir * Math.sin(th) * 0.04; th += dir * k * 0.04;
    }
    ribbon(ctx, pts, W, H, cam, '250, 204, 21', { fill: [0.10, 0.22] });
  }
  // The goal's planned path, from the waypoint nearest the truck on (the start is behind it)
  if (Array.isArray(plannedPath) && plannedPath.length >= 2 && goal) {
    let k = 0, best = Infinity;
    for (let i = 0; i < plannedPath.length; i++) {
      const d = Math.hypot(plannedPath[i].x - pose.x, plannedPath[i].y - pose.y);
      if (d < best) { best = d; k = i; }
    }
    const rest = plannedPath.slice(k).map((p) => [p.x, p.y]);
    ribbon(ctx, [[pose.x, pose.y], ...rest], W, H, cam, '56, 189, 248', { fill: [0.06, 0.16], dash: [8, 5] });
  }
  if (goal) {
    ring(ctx, goal.x, goal.y, 0.06, W, H, cam, '34, 197, 94', 3);
    ring(ctx, goal.x, goal.y, 0.02, W, H, cam, '34, 197, 94', 2);
  }
  if (click && !click.miss && nowMs - click.ms < 1500) {
    const a = 1 - (nowMs - click.ms) / 1500;
    ctx.save(); ctx.globalAlpha = a;
    ring(ctx, click.x, click.y, 0.03 + 0.08 * (1 - a), W, H, cam, click.ok ? '250, 204, 21' : '244, 63, 94', 2);
    ctx.restore();
  }
}

/* ---------------- The camera picture on the cockpit's 3D map ---------------- */

const PROJ_NX = 24, PROJ_NY = 15;     // mesh cells across / down the picture
const PROJ_MAX_M = 1.5;               // rays that hit nothing end on a sphere this far from the camera
const PROJ_STEP_M = 0.025;            // ray march step
const PROJ_WALL_TOP_M = 0.4;          // an occupied map cell blocks rays below this height
const PROJ_TEAR = 1.6;                // depth ratio across a cell above which it is left out (an edge)
let projCanvas = null;
let layerCanvas = null; // drawn solid here, then laid on the map at once (no seams where cells overlap)

/*
 * The mesh on the GPU: one textured draw instead of 720 clipped canvas drawImage calls (those made
 * the whole cockpit drop frames whenever the picture was on screen). null = WebGL unavailable or
 * lost: the canvas path below is used instead.
 */
let glLayer;
function projectionGL() {
  if (glLayer !== undefined) return glLayer;
  glLayer = null;
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl', { premultipliedAlpha: true, alpha: true, antialias: false, preserveDrawingBuffer: true });
    if (!gl) return null;
    const shader = (type, src) => {
      const sh = gl.createShader(type); gl.shaderSource(sh, src); gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(sh));
      return sh;
    };
    const prog = gl.createProgram();
    gl.attachShader(prog, shader(gl.VERTEX_SHADER,
      'attribute vec2 p; attribute vec2 t; uniform vec2 size; varying vec2 vt;' +
      'void main(){ vt = t; gl_Position = vec4(p.x / size.x * 2.0 - 1.0, 1.0 - p.y / size.y * 2.0, 0.0, 1.0); }'));
    gl.attachShader(prog, shader(gl.FRAGMENT_SHADER,
      'precision mediump float; uniform sampler2D img; varying vec2 vt;' +
      // Keep the picture's alpha (premultiplied, as the layer composites): forcing it opaque turned
      // faint overlays on a transparent picture (the 8×8 zones' 7% teal) into solid colour
      'void main(){ gl_FragColor = texture2D(img, vt); }'));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog));
    const tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    const buf = gl.createBuffer();
    canvas.addEventListener('webglcontextlost', (e) => { e.preventDefault(); glLayer = null; });
    glLayer = {
      canvas, gl, buf, tex,
      locP: gl.getAttribLocation(prog, 'p'), locT: gl.getAttribLocation(prog, 't'),
      locSize: gl.getUniformLocation(prog, 'size'), prog,
      data: new Float32Array(PROJ_NX * PROJ_NY * 6 * 4),
    };
  } catch (err) {
    console.warn('camera projection: no WebGL, drawing on the canvas', err);
    glLayer = null;
  }
  return glLayer;
}

/** Draws the visible triangles (tris: flat [x, y, u, v] × 3 each, image pixels for u, v) into the GL layer. */
function drawTrianglesGL(L, W, H, img, iw, ih, tris, count) {
  const { gl, canvas } = L;
  if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; }
  gl.viewport(0, 0, W, H);
  gl.clearColor(0, 0, 0, 0);
  gl.clear(gl.COLOR_BUFFER_BIT);
  if (!count) return;
  gl.useProgram(L.prog);
  gl.bindTexture(gl.TEXTURE_2D, L.tex);
  // Uploaded as ImageData (RGBA by definition), never as the canvas itself: on the truck's live
  // feed (hardware-decoded WebRTC video drawn into the canvas) some browsers handed WebGL the
  // canvas in BGR order, and the whole projection came out teal. 320 px wide: the read is cheap.
  const pixels = img.getContext('2d', { willReadFrequently: true }).getImageData(0, 0, iw, ih);
  gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, true);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
  for (let k = 0; k < count * 12; k += 4) { tris[k + 2] /= iw; tris[k + 3] /= ih; }
  gl.bindBuffer(gl.ARRAY_BUFFER, L.buf);
  gl.bufferData(gl.ARRAY_BUFFER, tris.subarray(0, count * 12), gl.STREAM_DRAW);
  gl.enableVertexAttribArray(L.locP);
  gl.vertexAttribPointer(L.locP, 2, gl.FLOAT, false, 16, 0);
  gl.enableVertexAttribArray(L.locT);
  gl.vertexAttribPointer(L.locT, 2, gl.FLOAT, false, 16, 8);
  gl.uniform2f(L.locSize, W, H);
  gl.drawArrays(gl.TRIANGLES, 0, count * 3);
}

/** Draws image triangle (u, v) onto screen triangle (x, y) with an affine map (clipped, slightly grown). */
function texTri(ctx, img, x0, y0, x1, y1, x2, y2, u0, v0, u1, v1, u2, v2) {
  const det = (u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0);
  if (Math.abs(det) < 1e-9) return;
  // Grow the clip ~0.6 px around its centroid so neighbouring cells meet without hairline seams
  const mx = (x0 + x1 + x2) / 3, my = (y0 + y1 + y2) / 3;
  const grow = (x, y) => { const d = Math.hypot(x - mx, y - my) || 1; return [x + ((x - mx) / d) * 0.6, y + ((y - my) / d) * 0.6]; };
  const [a0, b0] = grow(x0, y0), [a1, b1] = grow(x1, y1), [a2, b2] = grow(x2, y2);
  const a = ((x1 - x0) * (v2 - v0) - (x2 - x0) * (v1 - v0)) / det;
  const b = ((y1 - y0) * (v2 - v0) - (y2 - y0) * (v1 - v0)) / det;
  const c = ((x2 - x0) * (u1 - u0) - (x1 - x0) * (u2 - u0)) / det;
  const d = ((y2 - y0) * (u1 - u0) - (y1 - y0) * (u2 - u0)) / det;
  const e = x0 - a * u0 - c * v0;
  const f = y0 - b * u0 - d * v0;
  ctx.save();
  ctx.beginPath(); ctx.moveTo(a0, b0); ctx.lineTo(a1, b1); ctx.lineTo(a2, b2); ctx.closePath(); ctx.clip();
  ctx.transform(a, b, c, d, e, f);
  ctx.drawImage(img, 0, 0);
  ctx.restore();
}

/**
 * The camera picture laid into the 3D map with depth from the map: each mesh vertex's ray
 * (calibrated lens and mount, the truck's pitch / roll) is marched from the camera until it
 * reaches the floor or an occupied map cell (blocked(x, y) → true), or PROJ_MAX_M (then it sits on
 * a sphere that far out, which the floor clips). Cells spanning a big depth step (floor → wall
 * edge) are left out rather than smeared. Fades with distance.
 * project(x, y, z) → {px, py} | null is the map's own projection.
 * frame: {src (drawable), sw, sh, pose {x, y, z, theta}, attitude}.
 * truck {eye, boxes} (the 3D map's eye and cam.truckBoxes, truck-occlusion.js): only the cells that
 * aren't in front of the truck are drawn now (with the outline); the call returns a function that
 * draws the rest, for after the truck. Otherwise returns the number of triangles drawn.
 */
export function drawMapProjection(ctx, project, frame, { opacity = 1, outline = true, blocked = null, floor = true, maxM = PROJ_MAX_M, gl = true, truck = null } = {}) {
  if (!frame?.src || !frame.pose) return truck ? () => {} : 0;
  const sw = frame.sw, sh = frame.sh;
  if (!(sw > 0 && sh > 0)) return truck ? () => {} : 0;
  // A small copy: cheaper to draw many times, and a video element can't be drawn mid-update
  const pw = 320, ph = Math.round((320 * sh) / sw);
  if (!projCanvas) projCanvas = document.createElement('canvas');
  if (projCanvas.width !== pw || projCanvas.height !== ph) { projCanvas.width = pw; projCanvas.height = ph; }
  const pctx = projCanvas.getContext('2d', { willReadFrequently: true }); // read back for the GL upload
  pctx.drawImage(frame.src, 0, 0, pw, ph);
  const pose = frame.pose;
  const cam = cameraNow(pw, ph, pose, frame.attitude);
  const c = Math.cos(pose.theta), s = Math.sin(pose.theta), z0 = pose.z || 0;
  const V = [];
  for (let j = 0; j <= PROJ_NY; j++) {
    for (let i = 0; i <= PROJ_NX; i++) {
      const u = (i / PROJ_NX) * pw, v = (j / PROJ_NY) * ph;
      const [xn, yn] = pixelToNormalised(u, v, cam.K);
      const d0 = [0, 1, 2].map((k) => cam.f[k] - xn * cam.l[k] - yn * cam.u[k]);
      const n = Math.hypot(d0[0], d0[1], d0[2]);
      const d = d0.map((x) => x / n);
      // March: floor (exact crossing), a blocked map cell, or the far sphere
      let r = maxM;
      if (floor && d[2] < -1e-4) r = Math.min(r, cam.C[2] / -d[2]); // floor: off = a plain sphere through it
      if (blocked) {
        for (let t = 0.08; t < r; t += PROJ_STEP_M) {
          const bz = cam.C[2] + d[2] * t;
          if (bz > PROJ_WALL_TOP_M) continue;
          const bx = cam.C[0] + d[0] * t, by = cam.C[1] + d[1] * t;
          if (blocked(pose.x + bx * c - by * s, pose.y + bx * s + by * c)) { r = t; break; }
        }
      }
      const bx = cam.C[0] + d[0] * r, by = cam.C[1] + d[1] * r, bz = cam.C[2] + d[2] * r;
      const wx = pose.x + bx * c - by * s, wy = pose.y + bx * s + by * c, wz = z0 + bz;
      const q = project(wx, wy, wz);
      V.push(q ? { x: q.px, y: q.py, u, v, r, w: [wx, wy, wz] } : null);
    }
  }
  const at = (i, j) => V[j * (PROJ_NX + 1) + i];
  const out = ctx;
  const torn = (...p) => { let lo = Infinity, hi = 0; for (const q of p) { lo = Math.min(lo, q.r); hi = Math.max(hi, q.r); } return hi / Math.max(1e-3, lo) > PROJ_TEAR; };
  // The cells, split by whether they're in front of the truck (their centre, seen from the eye)
  const cells = [], front = [];
  for (let j = 0; j < PROJ_NY; j++) {
    for (let i = 0; i < PROJ_NX; i++) {
      const p00 = at(i, j), p10 = at(i + 1, j), p01 = at(i, j + 1), p11 = at(i + 1, j + 1);
      if (!p00 || !p10 || !p01 || !p11 || torn(p00, p10, p01, p11)) continue;
      const q = [p00, p10, p01, p11];
      if (truck?.boxes?.length) {
        const m = [0, 1, 2].map((k) => (p00.w[k] + p10.w[k] + p01.w[k] + p11.w[k]) / 4);
        if (inFrontOfTruck(truck.eye, m, truck.boxes)) { front.push(q); continue; }
      }
      cells.push(q);
    }
  }
  const L = gl ? projectionGL() : null;
  const draw = (list) => (L ? drawCellsGL(out, L, list, projCanvas, pw, ph, opacity) : drawCellsCanvas(out, list, projCanvas, opacity));
  const drawn = draw(cells);
  drawOutline(out, at, outline);
  if (!truck) return drawn;
  return () => { if (front.length) draw(front); };
}

/** Cells [p00, p10, p01, p11] drawn through the WebGL layer, laid on at opacity. */
function drawCellsGL(out, L, list, img, pw, ph, opacity) {
  // Vertices go to device pixels through the map context's transform (the canvas path's layer
  // inherits it), then the layer is laid on unscaled, as there.
  const m = out.getTransform();
  const tris = L.data;
  let k = 0, drawn = 0;
  const put = (p) => {
    tris[k++] = m.a * p.x + m.c * p.y + m.e; tris[k++] = m.b * p.x + m.d * p.y + m.f;
    tris[k++] = p.u; tris[k++] = p.v;
  };
  for (const [p00, p10, p01, p11] of list) { put(p00); put(p10); put(p11); put(p00); put(p11); put(p01); drawn += 2; }
  drawTrianglesGL(L, out.canvas.width, out.canvas.height, img, pw, ph, tris, drawn);
  out.save();
  out.setTransform(1, 0, 0, 1, 0, 0);
  out.globalAlpha = opacity;
  out.drawImage(L.canvas, 0, 0);
  out.restore();
  return drawn;
}

/** The same without WebGL: textured triangles on a layer canvas. */
function drawCellsCanvas(out, list, img, opacity) {
  if (!layerCanvas) layerCanvas = document.createElement('canvas');
  if (layerCanvas.width !== out.canvas.width || layerCanvas.height !== out.canvas.height) { layerCanvas.width = out.canvas.width; layerCanvas.height = out.canvas.height; }
  const ctx = layerCanvas.getContext('2d');
  ctx.setTransform(out.getTransform());
  ctx.clearRect(0, 0, layerCanvas.width, layerCanvas.height);
  ctx.save();
  let drawn = 0;
  for (const [p00, p10, p01, p11] of list) {
    texTri(ctx, img, p00.x, p00.y, p10.x, p10.y, p11.x, p11.y, p00.u, p00.v, p10.u, p10.v, p11.u, p11.v);
    texTri(ctx, img, p00.x, p00.y, p11.x, p11.y, p01.x, p01.y, p00.u, p00.v, p11.u, p11.v, p01.u, p01.v);
    drawn += 2;
  }
  ctx.restore();
  out.save();
  out.setTransform(1, 0, 0, 1, 0, 0);
  out.globalAlpha = opacity;
  out.drawImage(layerCanvas, 0, 0);
  out.restore();
  return drawn;
}

/** The picture's edge, as VR's yellow frame. */
function drawOutline(ctx, at, outline) {
  ctx.save();
  if (outline) {
    // The picture's edge, as VR's yellow frame
    ctx.strokeStyle = 'rgba(250, 204, 21, 0.55)';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    const edge = [];
    for (let i = 0; i <= PROJ_NX; i++) edge.push(at(i, 0));
    for (let j = 1; j <= PROJ_NY; j++) edge.push(at(PROJ_NX, j));
    for (let i = PROJ_NX - 1; i >= 0; i--) edge.push(at(i, PROJ_NY));
    for (let j = PROJ_NY - 1; j >= 0; j--) edge.push(at(0, j));
    let on = false;
    for (const p of edge) { if (!p) { on = false; continue; } if (on) ctx.lineTo(p.x, p.y); else { ctx.moveTo(p.x, p.y); on = true; } }
    ctx.stroke();
  }
  ctx.restore();
}
