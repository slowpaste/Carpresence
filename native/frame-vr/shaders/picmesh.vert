#version 450
#extension GL_EXT_multiview : require
// The camera picture on a sphere round the truck's camera (map-frame positions, picture uv).
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUv;
layout(set = 0, binding = 2) uniform Frame { mat4 view[2]; mat4 proj[2]; vec4 vp; vec4 misc; vec4 cut; } F;
layout(location = 0) out vec2 vUv;
void main() {
    gl_Position = F.proj[gl_ViewIndex] * F.view[gl_ViewIndex] * vec4(aPos, 1.0);
    vUv = aUv;
}
