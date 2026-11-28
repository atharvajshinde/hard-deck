#version 450 core
in vec3 vFragCockpitPos;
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
};

out vec4 FragColor;

void main() {
    vec3 viewRay = normalize(vFragCockpitPos - uCameraPos.xyz);

    vec2 edgeDist = min(vUV, 1.0 - vUV);
    float glassEdge = smoothstep(0.015, 0.04, min(edgeDist.x, edgeDist.y));
    vec3 glassTint = mix(vec3(0.12, 0.35, 0.28), vec3(0.03, 0.12, 0.09), glassEdge);
    float glassAlpha = mix(0.30, 0.10, glassEdge);

    vec3 sightForward = normalize(uBoresightDir.xyz);
    vec3 sightRight = normalize(cross(sightForward, vec3(0.0, 1.0, 0.0)));
    vec3 sightUp = cross(sightRight, sightForward);

    float thetaX = dot(viewRay - sightForward, sightRight) * 1000.0;
    float thetaY = dot(viewRay - sightForward, sightUp) * 1000.0;
    float rMils = length(vec2(thetaX, thetaY));

    // K-14A / Ferranti ISIS reticle pattern
    float pipper = 1.0 - smoothstep(1.0, 3.2, rMils);
    float outerRing = smoothstep(48.0, 49.5, rMils) * (1.0 - smoothstep(50.5, 52.0, rMils));
    float crossH = (1.0 - smoothstep(0.6, 1.8, abs(thetaY))) * step(8.0, abs(thetaX)) * step(abs(thetaX), 75.0);
    float crossV = (1.0 - smoothstep(0.6, 1.8, abs(thetaX))) * step(8.0, abs(thetaY)) * step(abs(thetaY), 75.0);

    float reticleMask = clamp(pipper * 1.5 + outerRing + crossH + crossV, 0.0, 1.0);

    // Soft lens aperture vignette (wide generous exit pupil)
    vec3 toLens = uLensApertureCenter.xyz - uCameraPos.xyz;
    float projDist = dot(toLens, viewRay);
    vec3 closestApproach = uCameraPos.xyz + viewRay * projDist - uLensApertureCenter.xyz;
    float radialOffset = length(closestApproach);
    float apertureVignette = 1.0 - smoothstep(uLensApertureCenter.w * 0.75, uLensApertureCenter.w, radialOffset);
    reticleMask *= apertureVignette;

    vec3 reticleColor = uFilamentColor.rgb * vec3(1.0, 0.85, 0.35) * 4.5;
    vec3 finalRGB = mix(glassTint, reticleColor, reticleMask * uFilamentColor.a);
    float alpha = clamp(glassAlpha + reticleMask * 0.95 * uFilamentColor.a, 0.0, 1.0);

    FragColor = vec4(finalRGB, alpha);
}
