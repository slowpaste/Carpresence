#version 450
#extension GL_EXT_multiview : require
// The truck's camera picture: a quad (model: the unit quad -1..1 -> map frame).
layout(set = 0, binding = 2) uniform Frame { mat4 view[2]; mat4 proj[2]; vec4 vp; vec4 misc; vec4 cut; } F;
layout(push_constant) uniform PC { mat4 model; vec4 params; } pc;
layout(location = 0) out vec2 vUv;
void main() {
    const vec2 c[6] = vec2[](vec2(-1, -1), vec2(1, -1), vec2(-1, 1), vec2(-1, 1), vec2(1, -1), vec2(1, 1));
    vec2 q = c[gl_VertexIndex];
    gl_Position = F.proj[gl_ViewIndex] * F.view[gl_ViewIndex] * pc.model * vec4(q, 0.0, 1.0);
    vUv = vec2(q.x * 0.5 + 0.5, 0.5 - q.y * 0.5);
}
