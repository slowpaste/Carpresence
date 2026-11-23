/** Dependency-free WebGL2 anisotropic Gaussian renderer. 32-byte .splat records, Z up.
 * RGB is view-independent: live Brush batches deliberately train SH degree zero.
 */
const VS = `#version 300 es
precision highp float;
layout(location=0) in vec3 position;
layout(location=1) in vec3 scale;
layout(location=2) in vec4 colour;
layout(location=3) in vec4 rotation;
uniform vec3 eye, right, up, forward;
uniform vec2 viewport;
uniform float focal;
out vec2 radius;
out vec4 rgba;
vec3 rotateQ(vec3 v, vec4 q) { return v + 2.0 * cross(q.yzw, cross(q.yzw,v) + q.x*v); }
vec2 projectAxis(vec3 v, vec3 d, float z) {
  float vz = dot(v,forward);
  // Brush clips the Jacobian to a 15% frustum margin. Otherwise nearby off-screen
  // Gaussians can stretch across the entire map as the orbit camera moves.
  vec2 limit = 0.65 * viewport / focal;
  vec2 uv = clamp(vec2(dot(d,right),dot(d,up))/z, -limit, limit);
  return focal * (vec2(dot(v,right),dot(v,up)) - uv*vz)/z;
}
void main() {
  vec2 corner = vec2((gl_VertexID == 1 || gl_VertexID == 2) ? 1.0 : -1.0, gl_VertexID >= 2 ? 1.0 : -1.0);
  radius = corner * 3.0; rgba = colour;
  vec3 d = position-eye; float z = dot(d,forward);
  if (z < 0.03 || z > 100.0 || colour.a < 0.004) { gl_Position=vec4(2,2,2,1); return; }
  vec4 q = normalize((rotation - 128.0)/127.0);
  vec2 a = projectAxis(rotateQ(vec3(scale.x,0,0),q),d,z);
  vec2 b = projectAxis(rotateQ(vec3(0,scale.y,0),q),d,z);
  vec2 c = projectAxis(rotateQ(vec3(0,0,scale.z),q),d,z);
  float xx = dot(vec3(a.x,b.x,c.x),vec3(a.x,b.x,c.x)) + 0.3;
  float yy = dot(vec3(a.y,b.y,c.y),vec3(a.y,b.y,c.y)) + 0.3;
  float xy = a.x*a.y+b.x*b.y+c.x*c.y;
  float mid=(xx+yy)*0.5, delta=sqrt(max(0.0,(xx-yy)*(xx-yy)*0.25+xy*xy));
  float l1=mid+delta, l2=max(0.1,mid-delta);
  vec2 axis = abs(xy)>0.0001 ? normalize(vec2(xy,l1-xx)) : (xx>=yy ? vec2(1,0) : vec2(0,1));
  vec2 offset = axis*min(1024.0,sqrt(l1))*radius.x + vec2(-axis.y,axis.x)*min(1024.0,sqrt(l2))*radius.y;
  vec2 centre = focal*vec2(dot(d,right),dot(d,up))/z;
  gl_Position=vec4((centre+offset)*2.0/viewport,0,1);
}`;
const FS = `#version 300 es
precision highp float;
in vec2 radius;
in vec4 rgba;
out vec4 outColour;
void main() {
  float r=dot(radius,radius); if(r>9.0) discard;
  float alpha=min(0.99,rgba.a*exp(-0.5*r)); if(alpha<0.003) discard;
  outColour=vec4(rgba.rgb*alpha,alpha);
}`;
const norm = (v) => {
  const n = Math.hypot(...v) || 1;
  return v.map((x) => x / n);
};
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

export class SplatView {
  constructor(canvas) {
    this.canvas = canvas;
    this.target = [0, 0, 0];
    this.yaw = -0.8;
    this.pitch = 0.6;
    this.distance = 4;
    this.raw = null;
    this.dirty = true;
    this.count = 0;
    const gl = (this.gl = canvas.getContext('webgl2', { alpha: false, antialias: false }));
    if (!gl) throw new Error('Gaussian view requires WebGL2');
    const shader = (type, src) => {
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      return s;
    };
    const program = (this.program = gl.createProgram());
    gl.attachShader(program, shader(gl.VERTEX_SHADER, VS));
    gl.attachShader(program, shader(gl.FRAGMENT_SHADER, FS));
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    gl.useProgram(program);
    this.buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    for (const [loc, size, type, normalized, offset] of [
      [0, 3, gl.FLOAT, false, 0],
      [1, 3, gl.FLOAT, false, 12],
      [2, 4, gl.UNSIGNED_BYTE, true, 24],
      [3, 4, gl.UNSIGNED_BYTE, false, 28],
    ]) {
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc, size, type, normalized, 32, offset);
      gl.vertexAttribDivisor(loc, 1);
    }
    this.uniforms = Object.fromEntries(
      ['eye', 'right', 'up', 'forward', 'viewport', 'focal'].map((k) => [k, gl.getUniformLocation(program, k)]),
    );
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.disable(gl.DEPTH_TEST);
    let drag = null;
    canvas.addEventListener('pointerdown', (e) => {
      drag = [e.clientX, e.clientY];
      canvas.setPointerCapture(e.pointerId);
    });
    canvas.addEventListener('pointermove', (e) => {
      if (!drag) return;
      this.yaw -= (e.clientX - drag[0]) * 0.007;
      this.pitch = Math.max(0.05, Math.min(1.5, this.pitch + (e.clientY - drag[1]) * 0.007));
      drag = [e.clientX, e.clientY];
      this.dirty = true;
    });
    canvas.addEventListener('pointerup', () => {
      drag = null;
    });
    canvas.addEventListener('pointercancel', () => {
      drag = null;
    });
    canvas.addEventListener(
      'wheel',
      (e) => {
        e.preventDefault();
        this.distance = Math.max(0.15, Math.min(40, this.distance * Math.exp(e.deltaY * 0.001)));
        this.dirty = true;
      },
      { passive: false },
    );
  }
  setData(buffer, fit = false) {
    if (buffer.byteLength % 32 || buffer.byteLength > 200000 * 32) throw new Error('Invalid splat snapshot');
    this.raw = new Uint8Array(buffer);
    this.count = buffer.byteLength / 32;
    this.dirty = true;
    if (fit && this.count) {
      const a = new Float32Array(buffer),
        axes = [[], [], []];
      for (let i = 0; i < this.count; i += Math.max(1, Math.floor(this.count / 10000)))
        for (let k = 0; k < 3; k++) axes[k].push(a[i * 8 + k]);
      axes.forEach((a) => a.sort((x, y) => x - y));
      const lo = axes.map((a) => a[Math.floor(a.length * 0.02)]),
        hi = axes.map((a) => a[Math.min(a.length - 1, Math.floor(a.length * 0.98))]);
      this.target = lo.map((x, k) => (x + hi[k]) * 0.5);
      this.distance = Math.max(1, Math.min(20, Math.hypot(...hi.map((x, k) => x - lo[k]))));
    }
  }
  clear() {
    this.raw = null;
    this.count = 0;
  }
  project(point) {
    if (!this.camera || !this.count) return null;
    const { eye, right, up, forward, focal, w, h } = this.camera,
      d = point.map((x, i) => x - eye[i]);
    const dot = (a) => d.reduce((s, x, i) => s + x * a[i], 0),
      z = dot(forward);
    if (z < 0.03) return null;
    const u = 0.5 + (focal * dot(right)) / z / w,
      v = 0.5 - (focal * dot(up)) / z / h;
    return u >= 0 && u <= 1 && v >= 0 && v <= 1 ? [u, v] : null;
  }
  follow(p) {
    if (Math.hypot(p.x - this.target[0], p.y - this.target[1]) > 0.08) {
      this.target = [p.x, p.y, p.z || 0];
      this.dirty = true;
    }
  }
  draw() {
    const gl = this.gl,
      c = this.canvas,
      dpr = Math.min(2, devicePixelRatio || 1);
    const w = Math.max(1, Math.round(c.clientWidth * dpr)),
      h = Math.max(1, Math.round(c.clientHeight * dpr));
    if (c.width !== w || c.height !== h) {
      c.width = w;
      c.height = h;
    }
    gl.viewport(0, 0, w, h);
    gl.clearColor(0.02, 0.03, 0.05, 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (!this.count) return;
    const eye = this.target.map(
      (v, i) =>
        v +
        this.distance *
          [Math.cos(this.pitch) * Math.cos(this.yaw), Math.cos(this.pitch) * Math.sin(this.yaw), Math.sin(this.pitch)][
            i
          ],
    );
    const forward = norm(this.target.map((v, i) => v - eye[i])),
      right = norm(cross(forward, [0, 0, 1])),
      up = cross(right, forward);
    this.camera = { eye, right, up, forward, focal: (h * 0.5) / Math.tan(Math.PI / 6), w, h };
    if (this.dirty) {
      const f = new Float32Array(this.raw.buffer),
        depth = new Float32Array(this.count);
      const order = Uint32Array.from({ length: this.count }, (_, i) => i);
      for (let i = 0; i < this.count; i++)
        depth[i] = forward[0] * f[i * 8] + forward[1] * f[i * 8 + 1] + forward[2] * f[i * 8 + 2];
      order.sort((a, b) => depth[b] - depth[a]);
      const sorted = new Uint8Array(this.raw.length);
      for (let i = 0; i < this.count; i++) sorted.set(this.raw.subarray(order[i] * 32, order[i] * 32 + 32), i * 32);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
      gl.bufferData(gl.ARRAY_BUFFER, sorted, gl.DYNAMIC_DRAW);
      this.dirty = false;
    }
    gl.useProgram(this.program);
    for (const [k, v] of Object.entries({ eye, right, up, forward })) gl.uniform3fv(this.uniforms[k], v);
    gl.uniform2f(this.uniforms.viewport, w, h);
    gl.uniform1f(this.uniforms.focal, (h * 0.5) / Math.tan(Math.PI / 6));
    gl.drawArraysInstanced(gl.TRIANGLE_FAN, 0, 4, this.count);
  }
}

/** Immediate Gaussian-disc preview of painted measurements, explicitly distinct from training. */
export function cloudToSplats(measured, floor) {
  const out = new ArrayBuffer(((measured.length + floor.length) / 6) * 32),
    v = new DataView(out);
  let j = 0;
  for (const [points, isFloor] of [
    [measured, false],
    [floor, true],
  ])
    for (let i = 0; i < points.length; i += 6, j++) {
      for (let k = 0; k < 3; k++) v.setFloat32(j * 32 + k * 4, points[i + k], true);
      for (let k = 0; k < 3; k++) v.setFloat32(j * 32 + 12 + k * 4, isFloor && k === 2 ? 0.003 : 0.012, true);
      for (let k = 0; k < 3; k++) v.setUint8(j * 32 + 24 + k, Math.max(0, Math.min(255, points[i + 3 + k])));
      v.setUint8(j * 32 + 27, 220);
      [255, 128, 128, 128].forEach((x, k) => v.setUint8(j * 32 + 28 + k, x));
    }
  return out;
}
