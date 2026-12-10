#version 450
layout(push_constant) uniform PC { mat4 model; vec4 params; } pc;
layout(location = 0) in vec3 vCol;
layout(location = 1) in vec3 vN;
layout(location = 2) in vec3 vW;
layout(location = 0) out vec4 o;
void main() {
    vec3 n = normalize(vN);
    vec3 toEye = normalize(pc.params.xyz - vW);
    if (dot(n, toEye) < 0.0) n = -n;                           // seen from inside (through a gap)
    vec3 key = normalize(vec3(0.35, 0.25, 0.9));               // light from above
    float diff = max(dot(n, key), 0.0), head = max(dot(n, toEye), 0.0);
    float spec = pow(max(dot(reflect(-key, n), toEye), 0.0), 24.0) * 0.18;
    o = vec4(min(vCol * (0.30 + 0.50 * diff + 0.32 * head) + spec, vec3(1.0)), 1.0);
}
