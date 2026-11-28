#version 450 core
in vec3 vNormal;
in vec3 vWorldPos;
in float vInstanceID;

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

out vec4 FragColor;

void main() {
    vec3 N = normalize(vNormal);
    vec3 L = normalize(uSunDir.xyz);
    float NdotL = max(dot(N, L), 0.0);

    // Phosphorescent white needle body with high-contrast tip
    vec3 needleColor = vec3(0.96, 0.98, 0.95);

    // Distinguish primary pointers
    if (abs(vInstanceID - 1.0) < 0.5) {
        needleColor = vec3(0.98, 0.75, 0.15); // Mach pointer (yellow-striped)
    }

    vec3 ambient = needleColor * 0.65;
    vec3 diffuse = needleColor * NdotL * 0.35;
    vec3 glow = needleColor * uBacklightColor.rgb * 0.45;

    FragColor = vec4(ambient + diffuse + glow, 1.0);
}
