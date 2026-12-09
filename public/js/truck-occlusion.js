/**
 * Depth order between the truck and the layers drawn over the 3D map after it (the floating camera
 * picture, camera-nav.js, and the photographic splat, splat-gl.js). Those are composited as flat
 * images, so without this they covered the truck from every angle. The truck and the trailer are
 * boxes here (yaw only, map frame; vslam.js sets them each frame as cam.truckBoxes): each layer is
 * drawn in two parts, what isn't in front of the truck before it (vslam.drawDeferredTruck) and what
 * is after it. "In front": the ray from the eye to the point enters a box more than NEAR_TOL_M
 * beyond the point. Splat Gaussians inside a box (grown INSIDE_PAD_M sideways and 2 cm up, from
 * 8 mm over its floor) aren't drawn at all: a scan's imperfect floor leaves Gaussians floating
 * where the truck stands, which clouded it.
 */

export const NEAR_TOL_M = 0.02;
export const INSIDE_PAD_M = 0.04;
export const MAX_BOXES = 2;

/** A box: centre (map), yaw, half sizes. */
export function obb(c, yaw, h) {
  return { c, cos: Math.cos(yaw), sin: Math.sin(yaw), h };
}

/** Parameter t (0 at the eye, 1 at p) where the ray from eye through p enters box b, or Infinity. */
export function rayEntry(eye, p, b) {
  const ox = eye[0] - b.c[0], oy = eye[1] - b.c[1], oz = eye[2] - b.c[2];
  const dx = p[0] - eye[0], dy = p[1] - eye[1], dz = p[2] - eye[2];
  const o = [ox * b.cos + oy * b.sin, -ox * b.sin + oy * b.cos, oz];
  const d = [dx * b.cos + dy * b.sin, -dx * b.sin + dy * b.cos, dz];
  let t0 = 0, t1 = Infinity;
  for (let k = 0; k < 3; k++) {
    if (Math.abs(d[k]) < 1e-12) { if (Math.abs(o[k]) > b.h[k]) return Infinity; continue; }
    let a = (-b.h[k] - o[k]) / d[k], c = (b.h[k] - o[k]) / d[k];
    if (a > c) { const s = a; a = c; c = s; }
    if (a > t0) t0 = a;
    if (c < t1) t1 = c;
    if (t0 > t1) return Infinity;
  }
  return t0;
}

/** Whether p is in front of the truck (or trailer) as seen from eye. */
export function inFrontOfTruck(eye, p, boxes) {
  if (!boxes?.length) return false;
  const L = Math.hypot(p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]);
  for (const b of boxes) {
    const t = rayEntry(eye, p, b);
    if (t !== Infinity && (t - 1) * L > NEAR_TOL_M) return true;
  }
  return false;
}

/** The boxes as uniforms (splat-gl.js): {n, c: [x,y,z]*MAX, cs: [cos,sin]*MAX, h: [hx,hy,hz]*MAX}. */
export function boxUniforms(boxes) {
  const n = Math.min(MAX_BOXES, boxes?.length || 0);
  const c = new Float32Array(3 * MAX_BOXES), cs = new Float32Array(2 * MAX_BOXES), h = new Float32Array(3 * MAX_BOXES);
  for (let i = 0; i < n; i++) {
    const b = boxes[i];
    c.set(b.c, i * 3); cs[i * 2] = b.cos; cs[i * 2 + 1] = b.sin; h.set(b.h, i * 3);
  }
  return { n, c, cs, h };
}

/** The same tests in GLSL ES 3.0, for a vertex shader (uniforms u_nBox, u_boxC, u_boxCS, u_boxH). */
export const TRUCK_GLSL = `
uniform int u_nBox;
uniform vec3 u_boxC[${MAX_BOXES}];
uniform vec2 u_boxCS[${MAX_BOXES}];
uniform vec3 u_boxH[${MAX_BOXES}];
vec3 boxLocal(int i, vec3 q) { vec3 d = q - u_boxC[i]; vec2 cs = u_boxCS[i]; return vec3(d.x * cs.x + d.y * cs.y, -d.x * cs.y + d.y * cs.x, d.z); }
bool insideTruck(vec3 p) {
  for (int i = 0; i < ${MAX_BOXES}; i++) {
    if (i >= u_nBox) break;
    // grown sideways and 2 cm up, not down: the floor under the truck stays, what floats over it goes
    vec3 l = boxLocal(i, p), h = u_boxH[i];
    if (abs(l.x) < h.x + ${INSIDE_PAD_M.toFixed(3)} && abs(l.y) < h.y + ${INSIDE_PAD_M.toFixed(3)} && l.z > -h.z + 0.008 && l.z < h.z + 0.02) return true;
  }
  return false;
}
bool inFrontOfTruck(vec3 eye, vec3 p) {
  float L = length(p - eye);
  for (int i = 0; i < ${MAX_BOXES}; i++) {
    if (i >= u_nBox) break;
    vec3 o = boxLocal(i, eye), d = boxLocal(i, p) - o, h = u_boxH[i];
    float t0 = 0.0, t1 = 1e9;
    bool hit = true;
    for (int k = 0; k < 3; k++) {
      if (abs(d[k]) < 1e-9) { if (abs(o[k]) > h[k]) hit = false; continue; }
      float a = (-h[k] - o[k]) / d[k], c = (h[k] - o[k]) / d[k];
      t0 = max(t0, min(a, c)); t1 = min(t1, max(a, c));
    }
    if (hit && t0 <= t1 && (t0 - 1.0) * L > ${NEAR_TOL_M.toFixed(3)}) return true;
  }
  return false;
}
`;
