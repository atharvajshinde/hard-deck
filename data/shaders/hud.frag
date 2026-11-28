#version 450 core
in vec3 vPos;
in vec2 vUV;
in float vKind;

layout(binding = 0) uniform sampler2D uFontTex;

uniform vec3 uEye;            // pilot eye (cockpit space)
uniform vec3 uCombinerOrigin; // bottom-left corner of the combiner glass
uniform vec3 uCombinerU;      // edge along the bottom (left -> right)
uniform vec3 uCombinerV;      // edge up the side (bottom -> top)
uniform vec4 uHudColor;       // rgb pre-multiplied by brightness

out vec4 FragColor;

void main() {
    // Collimated image is only visible where the eye ray passes through the combiner glass.
    vec3 dir = vPos - uEye;
    vec3 n = cross(uCombinerU, uCombinerV);
    float denom = dot(dir, n);
    if (abs(denom) < 1e-8) discard;
    float t = dot(uCombinerOrigin - uEye, n) / denom;
    if (t <= 0.0) discard;
    vec3 d = uEye + dir * t - uCombinerOrigin;
    float s = dot(d, uCombinerU) / dot(uCombinerU, uCombinerU);
    float r = dot(d, uCombinerV) / dot(uCombinerV, uCombinerV);
    float edge = min(min(s, 1.0 - s) * length(uCombinerU), min(r, 1.0 - r) * length(uCombinerV));
    float mask = smoothstep(0.0, 0.004, edge); // metres on the glass

    float a;
    if (vKind < 0.5) {
        a = 1.0 - smoothstep(0.30, 1.0, abs(vUV.y)); // anti-aliased line core
    } else {
        a = texture(uFontTex, vUV).r;
    }
    a *= mask;
    if (a < 0.003) discard;
    FragColor = vec4(uHudColor.rgb * a, 1.0);
}
