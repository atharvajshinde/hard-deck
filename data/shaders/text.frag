#version 450 core
in vec2 vUV;
in vec4 vColor;

layout(binding = 0) uniform sampler2D uFontTex;

out vec4 FragColor;

void main() {
    float alpha = 1.0;
    if (vUV.x >= 0.0) {
        alpha = texture(uFontTex, vUV).r;
    }
    FragColor = vec4(vColor.rgb, vColor.a * alpha);
    if (FragColor.a < 0.02) discard;
}
