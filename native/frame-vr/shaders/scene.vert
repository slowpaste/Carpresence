#version 450
#extension GL_EXT_multiview : require
// The map's voxels (points) and the truck (triangles): map-frame positions, a colour each.
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aCol;
layout(set = 0, binding = 2) uniform Frame { mat4 view[2]; mat4 proj[2]; vec4 vp; vec4 misc; vec4 cut; } F;
layout(push_constant) uniform PC { mat4 model; vec4 params; } pc;   // params.x: point size (m)
layout(location = 0) out vec4 vCol;
void main() {
    vec4 wp = pc.model * vec4(aPos, 1.0);
    // cut walls (params.y: this draw is cut, the map's points): not drawn past the plane, above its height
    if (pc.params.y > 0.5 && F.misc.y > 0.5 && dot(F.cut.xy, wp.xy) + F.cut.z > 0.0 && wp.z > F.cut.w) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); gl_PointSize = 1.0; vCol = vec4(0.0); return; }
    vec4 mv = F.view[gl_ViewIndex] * wp;
    gl_Position = F.proj[gl_ViewIndex] * mv;
    gl_PointSize = clamp(pc.params.x * F.proj[gl_ViewIndex][1][1] * 0.5 * F.vp.y / max(-mv.z, 0.05), 1.0, 48.0);
    vCol = aCol;
    if (F.misc.x > 0.5) vCol.rgb = mix(vCol.rgb / 12.92, pow((vCol.rgb + 0.055) / 1.055, vec3(2.4)), step(0.04045, vCol.rgb));
}
