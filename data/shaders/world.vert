#version 450 core
layout(std140, binding = 0) uniform PerFrameData {
    mat4 uViewProj;
    mat4 uBodyToWorld;
    vec4 uCameraPos; // xyz = eye, w = aspect
    vec4 uSunDir;
    vec4 uBacklightColor;
    vec4 uLensApertureCenter;
    vec4 uBoresightDir;
    vec4 uFilamentColor;
    vec4 uWorldParams;
    vec4 uSunDirNED;
    vec4 uDroneParams;
    vec4 uPlayerPosNED;
    vec4 uCamRight;   // camera basis in cockpit space (free-look)
    vec4 uCamUp;
    vec4 uCamFwd;     // w = tan(fovY / 2)
    vec4 uStandby;
};

out vec3 vRayNED;

void main() {
    vec2 grid = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    vec2 ndc = grid * 2.0 - 1.0;

    // Reverse-Z: far plane is at 0.00001
    gl_Position = vec4(ndc, 0.00001, 1.0);

    // Camera ray in cockpit space (right = +X, up = +Y, forward = -Z), following free-look.
    float tanHalfFov = uCamFwd.w;
    float aspect = max(uCameraPos.w, 0.1);
    vec3 rayCam = normalize(uCamFwd.xyz + uCamRight.xyz * (ndc.x * tanHalfFov * aspect)
                                        + uCamUp.xyz * (ndc.y * tanHalfFov));

    // Convert from Camera/Cockpit space to Aircraft Body axes:
    // Cockpit: +X=right, +Y=up, -Z=forward
    // Body:    +X=forward, +Y=right, +Z=down
    vec3 rayBody = vec3(-rayCam.z, rayCam.x, -rayCam.y);

    // Rotate from Aircraft Body to Earth NED frame (X=North, Y=East, Z=Down)
    vRayNED = normalize(mat3(uBodyToWorld) * rayBody);
}
