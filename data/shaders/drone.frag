#version 450 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;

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

    // Aggressor Camouflage: Charcoal Grey with High-Vis Day-Glo Red wingtips & vertical fins
    vec3 droneColor = vec3(0.28, 0.31, 0.34);
    if (vUV.y < 0.18) {
        droneColor = vec3(0.95, 0.22, 0.12); // Day-Glo Red tactical wingtips
    }

    vec3 diffuse = droneColor * (0.35 + 0.65 * NdotL);

    // Hit flash reaction (magnesium white-hot)
    if (uDroneParams.x > 0.01) {
        diffuse = mix(diffuse, vec3(3.0, 2.8, 2.2), clamp(uDroneParams.x * 4.5, 0.0, 1.0));
    }

    // Engine exhaust afterburner glow at the tail nozzle
    if (vUV.x > 0.88) {
        diffuse += vec3(1.0, 0.65, 0.18) * 4.5;
    }

    FragColor = vec4(diffuse, 1.0);
}
