#version 450
layout(set = 1, binding = 0) uniform sampler2D uPic;   // sRGB texture: sampled as linear
layout(push_constant) uniform PC { mat4 model; vec4 params; } pc;   // params.y: opacity
layout(location = 0) in vec2 vUv;
layout(location = 0) out vec4 fragColor;
// The camera picture (opaque pipeline) and the panels (premultiplied alpha, blended)
void main() { fragColor = texture(uPic, vUv) * pc.params.y; }
