#version 450 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUV;
layout(location = 3) in vec4 aMatParams;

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

layout(std140, binding = 1) uniform InstrumentTransformBlock {
    mat4 uModelMatrices[48];
};

out vec3 vNormal;
out vec3 vWorldPos;
out float vInstanceID;

void main() {
    mat4 model = uModelMatrices[gl_InstanceID];
    vec4 worldPos = model * vec4(aPos, 1.0);
    vWorldPos = worldPos.xyz;
    vNormal = mat3(model) * aNormal;
    vInstanceID = float(gl_InstanceID);
    gl_Position = uViewProj * worldPos;
}
