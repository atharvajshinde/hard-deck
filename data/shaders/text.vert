#version 450 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUV;
layout(location = 2) in vec4 aColor;
layout(location = 3) in float aMode; // 0.0 = 3D (cockpit space), 1.0 = 2D (screen space NDC)

layout(std140, binding = 0) uniform PerFrameData {
    mat4 uViewProj;
    mat4 uBodyToWorld;
    vec4 uCameraPos;
    vec4 uSunDir;
    vec4 uBacklightColor;
    vec4 uLensApertureCenter;
    vec4 uBoresightDir;
    vec4 uFilamentColor;
    vec4 uWorldParams;
    vec4 uSunDirNED;
    vec4 uDroneParams;
    vec4 uPlayerPosNED;
    vec4 uCamRight;
    vec4 uCamUp;
    vec4 uCamFwd;
    vec4 uStandby;
};

out vec2 vUV;
out vec4 vColor;

void main() {
    vUV = aUV;
    vColor = aColor;
    if (aMode < 0.5) {
        gl_Position = uViewProj * vec4(aPos, 1.0);
    } else {
        gl_Position = vec4(aPos.xy, aPos.z, 1.0);
    }
}
