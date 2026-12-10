#version 450
#extension GL_EXT_multiview : require
// One Gaussian = four vertices of one indexed draw (as public/js/vr-splat.js): the vertex number
// gives the slot and corner, the slot's Gaussian comes from the sorted order. Both eyes at once
// (multiview): gl_ViewIndex picks the eye's view and projection.

layout(set = 0, binding = 0) readonly buffer Splats { uvec4 s[]; };   // two per Gaussian
layout(set = 0, binding = 1) readonly buffer Order { uint order[]; }; // slot -> Gaussian, back to front
layout(set = 0, binding = 2) uniform Frame {
    mat4 view[2];   // map -> eye
    mat4 proj[2];   // Vulkan clip (y down)
    vec4 vp;        // one view's width, height (px), opacity, near cull (m)
    vec4 misc;      // x: 1 when the target is sRGB (the splat's colours are sRGB: to linear); y: 1 cut walls
    vec4 cut;       // cut walls: what lies past the plane (n.xy · p.xy + c.z > 0) and above c.w (map z) fades
} F;
float cutFade(vec3 p) { return (F.misc.y > 0.5 && dot(F.cut.xy, p.xy) + F.cut.z > 0.0 && p.z > F.cut.w) ? 0.07 : 1.0; }

layout(location = 0) out vec4 vCol;
layout(location = 1) out vec2 vPos;

void cull() { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); vCol = vec4(0.0); vPos = vec2(9.0); }

void main() {
    int slot = gl_VertexIndex >> 2, corner = gl_VertexIndex & 3;
    vec2 q = vec2((corner & 1) == 1 ? 2.0 : -2.0, (corner & 2) == 2 ? 2.0 : -2.0);   // in sigmas
    uint j = order[slot];
    uvec4 t0 = s[j * 2u];
    vec3 wp = uintBitsToFloat(t0.xyz);
    mat4 V = F.view[gl_ViewIndex], P = F.proj[gl_ViewIndex];
    vec4 mv = V * vec4(wp, 1.0);
    float d = -mv.z;
    if (d < F.vp.w) { cull(); return; }
    vec4 clip = P * mv;
    vec2 ndc = clip.xy / clip.w;
    if (abs(ndc.x) > 1.3 || abs(ndc.y) > 1.3) { cull(); return; }
    float alpha = float(t0.w >> 24) / 255.0 * F.vp.z * cutFade(wp);
    if (alpha < 1.0 / 255.0) { cull(); return; }
    uvec4 t1 = s[j * 2u + 1u];
    vec2 h1 = unpackHalf2x16(t1.x), h2 = unpackHalf2x16(t1.y), h3 = unpackHalf2x16(t1.z);
    mat3 S = mat3(h1.x, h1.y, h2.x,  h1.y, h2.y, h3.x,  h2.x, h3.x, h3.y) * 0.01;   // dm^2 -> m^2
    mat3 W = mat3(V);
    float fx = P[0][0] * 0.5 * F.vp.x, fy = P[1][1] * 0.5 * F.vp.y;
    mat3 J = mat3(fx / d, 0.0, 0.0,  0.0, fy / d, 0.0,  fx * mv.x / (d * d), fy * mv.y / (d * d), 0.0);
    mat3 C = J * W * S * transpose(W) * transpose(J);
    float a = C[0][0] + 0.3, b = C[0][1], e = C[1][1] + 0.3;
    float mid = 0.5 * (a + e), rad = length(vec2(0.5 * (a - e), b));
    float l1 = mid + rad, l2 = max(mid - rad, 0.1);
    vec2 dir = abs(b) > 1e-9 ? normalize(vec2(b, l1 - a)) : (a >= e ? vec2(1.0, 0.0) : vec2(0.0, 1.0));
    vec2 major = min(sqrt(2.0 * l1), 1024.0) * dir, minor = min(sqrt(2.0 * l2), 1024.0) * vec2(dir.y, -dir.x);
    vec2 off = q.x * major + q.y * minor;   // px
    clip.xy += off * 2.0 / F.vp.xy * clip.w;
    gl_Position = clip;
    uint c = t0.w;
    vCol = vec4(float(c & 255u), float((c >> 8) & 255u), float((c >> 16) & 255u), 255.0) / 255.0;
    if (F.misc.x > 0.5) vCol.rgb = mix(vCol.rgb / 12.92, pow((vCol.rgb + 0.055) / 1.055, vec3(2.4)), step(0.04045, vCol.rgb));
    vCol.a = alpha;
    vPos = q;
}
