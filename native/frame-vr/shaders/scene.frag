#version 450
layout(location = 0) in vec4 vCol;
layout(location = 0) out vec4 fragColor;
void main() { fragColor = vec4(vCol.rgb, 1.0); }
