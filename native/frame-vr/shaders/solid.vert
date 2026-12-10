#version 450
#extension GL_EXT_multiview : require
// The truck's solid model (and its wheels, the trailer): lit, depth-tested (truck-model.js).
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNrm;
layout(location = 2) in vec4 aCol;
layout(set = 0, binding = 2) uniform Frame { mat4 view[2]; mat4 proj[2]; vec4 vp; vec4 misc; vec4 cut; } F;
layout(push_constant) uniform PC { mat4 model; vec4 params; } pc;   // params.xyz: the eye, map frame
layout(location = 0) out vec3 vCol;
layout(location = 1) out vec3 vN;
layout(location = 2) out vec3 vW;
void main() {
    vec4 w = pc.model * vec4(aPos, 1.0);
    vW = w.xyz;
    vN = mat3(pc.model) * aNrm;
    gl_Position = F.proj[gl_ViewIndex] * F.view[gl_ViewIndex] * w;
    vec3 c = aCol.rgb;
    if (F.misc.x > 0.5) c = mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(0.04045, c));
    vCol = c;
}
