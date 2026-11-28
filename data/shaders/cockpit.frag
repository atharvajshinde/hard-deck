#version 450 core
in VS_OUT {
    vec3 worldPos;
    vec3 normal;
    vec2 uv;
    vec4 matParams;
} fs_in;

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
    vec3 N = normalize(fs_in.normal);
    vec3 V = normalize(uCameraPos.xyz - fs_in.worldPos);
    vec3 L = normalize(uSunDir.xyz);
    vec3 H = normalize(V + L);

    float metallic = fs_in.matParams.x;
    float roughness = clamp(fs_in.matParams.y, 0.05, 1.0);
    float gaugeID = fs_in.matParams.z;
    float ao = fs_in.matParams.w;

    // Authentic military cockpit gray (FS 36231 Aircraft Gray)
    vec3 baseColor = vec3(0.32, 0.35, 0.38);
    vec3 emission = vec3(0.0);

    if (gaugeID > 0.5) {
        vec2 uv = fs_in.uv * 2.0 - 1.0;
        float r = length(uv);
        float angle = atan(uv.y, uv.x); // [-PI, PI]

        // 4 Corner mounting screws
        vec2 cornerUV = abs(uv);
        float screwDist = length(cornerUV - vec2(0.85, 0.85));
        float cornerScrew = 1.0 - smoothstep(0.06, 0.09, screwDist);

        // Gauge bezel ring: r in [0.82, 0.98]
        float bezelMask = smoothstep(0.81, 0.84, r) * (1.0 - smoothstep(0.96, 0.99, r));
        float bezelShade = 0.5 + 0.5 * cos(angle + 0.6);
        vec3 bezelColor = vec3(0.18, 0.20, 0.23) * (0.85 + 0.45 * bezelShade) + vec3(cornerScrew * 0.25);

        // Dial face background: r < 0.82
        float faceMask = 1.0 - smoothstep(0.81, 0.83, r);
        vec3 faceColor = vec3(0.08, 0.09, 0.11);

        // Standard radial graduation marks
        float cosMajor = cos(angle * 12.0);
        float majorTick = smoothstep(0.85, 0.96, cosMajor) * step(0.58, r) * step(r, 0.80);

        float cosMinor = cos(angle * 60.0);
        float minorTick = smoothstep(0.80, 0.93, cosMinor) * step(0.68, r) * step(r, 0.80);
        float allTicks = max(majorTick, minorTick);

        // Radium / tritium luminous tick marking color
        vec3 markColor = vec3(0.96, 0.97, 0.92);
        vec3 coloredArc = vec3(0.0);

        // Specific custom gauge rendering
        if (abs(gaugeID - 3.0) < 0.5) {
            // GAUGE #3: ATTITUDE INDICATOR / ARTIFICIAL HORIZON
            float pitch = uWorldParams.x; // pitch rad
            float roll  = uWorldParams.y; // roll rad

            // When aircraft rolls right, horizon ball rotates counter-clockwise
            vec2 horizonUV = vec2(
                uv.x * cos(roll) + uv.y * sin(roll),
               -uv.x * sin(roll) + uv.y * cos(roll)
            );
            // Nose UP (pitch > 0) -> Horizon drops down -> center pip points into blue sky
            float horizonY = horizonUV.y + pitch * 0.9;

            vec3 skyBlue    = vec3(0.16, 0.46, 0.82);
            vec3 earthBrown = vec3(0.48, 0.28, 0.15);
            faceColor = mix(earthBrown, skyBlue, step(0.0, horizonY));

            // Pitch ladder & horizon divider
            float horizonLine = 1.0 - smoothstep(0.015, 0.035, abs(horizonY));
            float pitchBar10P = (1.0 - smoothstep(0.012, 0.030, abs(horizonY - 0.22))) * step(abs(horizonUV.x), 0.32);
            float pitchBar10M = (1.0 - smoothstep(0.012, 0.030, abs(horizonY + 0.22))) * step(abs(horizonUV.x), 0.32);
            float pitchBar20P = (1.0 - smoothstep(0.012, 0.030, abs(horizonY - 0.44))) * step(abs(horizonUV.x), 0.20);
            float pitchBar20M = (1.0 - smoothstep(0.012, 0.030, abs(horizonY + 0.44))) * step(abs(horizonUV.x), 0.20);

            float ladder = max(horizonLine, max(max(pitchBar10P, pitchBar10M), max(pitchBar20P, pitchBar20M)));
            faceColor = mix(faceColor, vec3(0.98), ladder);

            // Fixed aircraft symbol at center (yellow wings and pip)
            float wingBar = (1.0 - smoothstep(0.015, 0.035, abs(uv.y))) * step(0.06, abs(uv.x)) * step(abs(uv.x), 0.32);
            float centerPip = 1.0 - smoothstep(0.025, 0.045, length(uv));
            vec3 aircraftSymbol = vec3(1.0, 0.85, 0.15);
            faceColor = mix(faceColor, aircraftSymbol, max(wingBar, centerPip));

            allTicks = 0.0;
            // Confine emission strictly to circular face
            emission += faceColor * 0.85 * faceMask;
        }
        else if (abs(gaugeID - 1.0) < 0.5) {
            // GAUGE #1: AIRSPEED INDICATOR
            float normAngle = mod(angle + 3.14159, 6.28318);
            if (normAngle > 1.2 && normAngle < 3.8 && r > 0.72 && r < 0.80) {
                coloredArc = vec3(0.2, 0.85, 0.25); // Green operating arc
            } else if (normAngle >= 3.8 && normAngle < 4.8 && r > 0.72 && r < 0.80) {
                coloredArc = vec3(0.95, 0.85, 0.15); // Yellow caution arc
            } else if (abs(normAngle - 5.1) < 0.08 && r > 0.62 && r < 0.81) {
                coloredArc = vec3(1.0, 0.15, 0.1); // Redline Vne
            }
        }
        else if (abs(gaugeID - 5.0) < 0.5) {
            // GAUGE #5: TURN & SLIP INDICATOR
            if (uv.y < -0.30 && uv.y > -0.62 && abs(uv.x) < 0.55) {
                faceColor = vec3(0.12, 0.15, 0.18); // Fluid tube
                float indexMark = (1.0 - smoothstep(0.010, 0.025, abs(abs(uv.x) - 0.12)));
                faceColor = mix(faceColor, vec3(0.95), indexMark);
            }
        }
        else if (abs(gaugeID - 8.0) < 0.5) {
            // GAUGE #8: EGT GAUGE
            float normAngle = mod(angle + 3.14159, 6.28318);
            if (normAngle > 1.0 && normAngle < 3.5 && r > 0.72 && r < 0.80) {
                coloredArc = vec3(0.2, 0.85, 0.25);
            } else if (normAngle >= 3.5 && r > 0.72 && r < 0.80) {
                coloredArc = vec3(1.0, 0.15, 0.1);
            }
        }

        // Central pivot cap
        float hubMask = 1.0 - smoothstep(0.08, 0.11, r);
        vec3 hubColor = vec3(0.18, 0.20, 0.22);

        // Combine dial layers
        baseColor = mix(baseColor, bezelColor, bezelMask);
        baseColor = mix(baseColor, faceColor, faceMask);
        baseColor = mix(baseColor, markColor, allTicks * faceMask);
        if (length(coloredArc) > 0.1) {
            baseColor = mix(baseColor, coloredArc, faceMask);
        }
        baseColor = mix(baseColor, hubColor, hubMask);

        // Backlight glow on markings and numerals
        float glowIntensity = max(uBacklightColor.a, 0.65);
        emission += (allTicks * markColor * 2.2 + coloredArc * 1.8 + faceColor * 0.15) * uBacklightColor.rgb * glowIntensity * faceMask;
    } else {
        // Cockpit panel structure with rivets and seams
        vec2 pUV = fs_in.uv * 14.0;
        vec2 seamDist = abs(fract(pUV) - 0.5);
        float seam = smoothstep(0.47, 0.495, max(seamDist.x, seamDist.y));
        baseColor = mix(vec3(0.32, 0.35, 0.38), vec3(0.20, 0.22, 0.25), seam * 0.45);
    }

    float NdotL = max(dot(N, L), 0.0);
    float NdotH = max(dot(N, H), 0.0);
    float specPower = exp2(8.0 * (1.0 - roughness) + 2.0);
    float spec = (NdotL > 0.0 && NdotH > 0.0) ? pow(max(NdotH, 0.001), specPower) * (1.0 - roughness) * 0.30 : 0.0;

    // Ambient floodlights bathe the cockpit panel so instruments are crystal clear
    vec3 cockpitFlood = vec3(0.95, 0.92, 0.88) * 0.48;
    vec3 skyAmbient = vec3(0.55, 0.65, 0.80) * 0.28;
    vec3 ambient = baseColor * ((cockpitFlood + skyAmbient) * ao);
    vec3 diffuse = baseColor * (1.0 - metallic) * NdotL * 0.45;

    FragColor = vec4(ambient + diffuse + vec3(spec) + emission, 1.0);
}
