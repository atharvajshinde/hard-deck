#version 450 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUV;
layout(location = 3) in vec4 aMatParams; // x=metallic, y=roughness, z=gaugeID, w=ao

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

out VS_OUT {
    vec3 worldPos;
    vec3 normal;
    vec2 uv;
    vec4 matParams;
} vs_out;

void main() {
    vs_out.worldPos = aPos;
    vs_out.normal = aNormal;
    vs_out.uv = aUV;
    vs_out.matParams = aMatParams;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
