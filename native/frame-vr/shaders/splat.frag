#version 450
layout(location = 0) in vec4 vCol;
layout(location = 1) in vec2 vPos;
layout(location = 0) out vec4 fragColor;
void main() {
    float A = -dot(vPos, vPos);
    if (A < -4.0) discard;
    float B = exp(A) * vCol.a;
    fragColor = vec4(B * vCol.rgb, B);   // premultiplied: blended ONE, ONE_MINUS_SRC_ALPHA
}
