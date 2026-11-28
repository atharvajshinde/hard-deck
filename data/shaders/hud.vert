#version 450 core
// Collimated HUD symbols (render/HudRenderer). Positions are already in cockpit space.
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUV;
layout(location = 2) in float aKind;

layout(std140, binding = 0) uniform PerFrameData {
    mat4 uViewProj;
};

out vec3 vPos;
out vec2 vUV;
out float vKind;

void main() {
    vPos = aPos;
    vUV = aUV;
    vKind = aKind;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
