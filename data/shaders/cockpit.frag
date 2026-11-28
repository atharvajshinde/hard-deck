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
    vec4 uCamRight;
    vec4 uCamUp;
    vec4 uCamFwd;
    vec4 uStandby;    // x = standby ADI pitch, y = roll (gyro-indicated, rad)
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
        // Round instrument face. Gauge IDs match render/CockpitMeshRenderer (GaugeId).
        int id = int(gaugeID + 0.5);
        vec2 uv = fs_in.uv * 2.0 - 1.0;
        float r = length(uv);
        float ca = atan(uv.x, uv.y);                // clockwise from 12 o'clock, [-PI, PI]
        float frac = mod(ca, 6.2831853) / 6.2831853; // [0, 1)

        // Scale: value at a clock angle (matches the needle laws in PhysicalInstruments.cpp).
        float fullScale = 10.0, sweep = 1.0, major = 1.0, minor = 0.5;
        float lo = 0.0;
        if (id == 1)       { fullScale = 650.0;  sweep = 1.0;   major = 50.0;   minor = 10.0; }  // ASI kt
        else if (id == 3)  { fullScale = 1000.0; sweep = 1.0;   major = 100.0;  minor = 20.0; }  // ALT ft
        else if (id == 5 || id == 11) { fullScale = 110.0; sweep = 0.82; major = 10.0; minor = 5.0; } // RPM %
        else if (id == 6)  { fullScale = 1000.0; sweep = 0.78;  major = 100.0;  minor = 50.0; }  // FTIT C
        else if (id == 7)  { fullScale = 3200.0; sweep = 0.75;  major = 400.0;  minor = 200.0; } // FUEL kg
        else if (id == 8 || id == 9) { fullScale = 4000.0; sweep = 0.75; major = 1000.0; minor = 500.0; } // HYD psi
        else if (id == 10) { fullScale = 35.0;   sweep = 0.375; major = 5.0;    minor = 1.0; }   // DC volts
        else if (id == 4)  { fullScale = 6000.0; sweep = 0.425; major = 1000.0; minor = 500.0; lo = -6000.0; } // VVI fpm

        float value;
        float valuePerRad = fullScale / (sweep * 6.2831853);
        if (id == 4) {
            value = ca / 6.2831853 / sweep * fullScale; // signed: up = climb
        } else {
            value = frac / sweep * fullScale;
        }
        bool onScale = value >= lo - 1e-3 && value <= fullScale + 1e-3;

        // Gauge bezel ring: r in [0.82, 0.98]
        float bezelMask = smoothstep(0.81, 0.84, r) * (1.0 - smoothstep(0.96, 0.99, r));
        float bezelShade = 0.5 + 0.5 * cos(ca + 0.6);
        vec3 bezelColor = vec3(0.14, 0.15, 0.17) * (0.85 + 0.45 * bezelShade);

        float faceMask = 1.0 - smoothstep(0.81, 0.83, r);
        vec3 faceColor = vec3(0.035, 0.038, 0.045);

        // Graduations: distance to the nearest tick, as arc length on the face.
        float dMajor = abs(value - round(value / major) * major) / valuePerRad * r;
        float dMinor = abs(value - round(value / minor) * minor) / valuePerRad * r;
        float majorTick = (1.0 - smoothstep(0.012, 0.022, dMajor)) * step(0.56, r) * step(r, 0.80);
        float minorTick = (1.0 - smoothstep(0.006, 0.014, dMinor)) * step(0.68, r) * step(r, 0.80);
        float allTicks = onScale ? max(majorTick, minorTick) : 0.0;

        vec3 markColor = vec3(0.96, 0.97, 0.92);
        vec3 coloredArc = vec3(0.0);
        float arcBand = step(0.70, r) * step(r, 0.80) * (onScale ? 1.0 : 0.0);
        vec3 green = vec3(0.15, 0.80, 0.25), amber = vec3(0.95, 0.70, 0.10), red = vec3(1.0, 0.12, 0.08);
        if (id == 5 || id == 11) {
            if (value >= 65.0 && value <= 100.0) coloredArc = green;
            else if (value > 100.0 && value <= 102.0) coloredArc = red;
        } else if (id == 6) {
            if (value >= 300.0 && value < 800.0) coloredArc = green;
            else if (value >= 800.0 && value < 900.0) coloredArc = amber;
            else if (value >= 900.0) coloredArc = red;
        } else if (id == 7) {
            if (value < 363.0) coloredArc = red;
        } else if (id == 8 || id == 9) {
            if (value >= 2850.0 && value <= 3250.0) coloredArc = green;
            else if (value < 1000.0) coloredArc = red;
        } else if (id == 10) {
            if (value >= 26.0 && value <= 29.0) coloredArc = green;
            else if (value < 25.0) coloredArc = amber;
        }
        coloredArc *= arcBand;

        if (id == 2) {
            // STANDBY ADI: gyro-indicated attitude (drifts / tumbles with the instrument model).
            float pitch = uStandby.x;
            float roll  = uStandby.y;
            vec2 h = vec2(uv.x * cos(roll) + uv.y * sin(roll),
                         -uv.x * sin(roll) + uv.y * cos(roll));
            float horizonY = h.y + pitch * 1.6; // ball scale: ~0.28 face radii per 10 deg
            vec3 sky = vec3(0.30, 0.34, 0.38);   // standby ADI: grey sky, black earth
            vec3 earth = vec3(0.06, 0.05, 0.05);
            faceColor = mix(earth, sky, step(0.0, horizonY));
            float horizonLine = 1.0 - smoothstep(0.012, 0.03, abs(horizonY));
            float ladder = horizonLine;
            for (int k = 1; k <= 3; ++k) {
                float off = float(k) * 0.279; // 10 deg steps
                float wdt = (k == 1) ? 0.30 : 0.18;
                ladder = max(ladder, (1.0 - smoothstep(0.010, 0.024, abs(horizonY - off))) * step(abs(h.x), wdt));
                ladder = max(ladder, (1.0 - smoothstep(0.010, 0.024, abs(horizonY + off))) * step(abs(h.x), wdt));
            }
            faceColor = mix(faceColor, vec3(0.95), ladder);
            // Bank scale ticks at 10/20/30/60 deg on the upper rim, plus fixed aircraft symbol.
            float bank = atan(uv.x, uv.y);
            float bankTicks = 0.0;
            for (int k = -3; k <= 3; ++k) {
                bankTicks = max(bankTicks, 1.0 - smoothstep(0.015, 0.03, abs(bank - float(k) * 0.1745) * r));
            }
            bankTicks *= step(0.66, r) * step(r, 0.78);
            faceColor = mix(faceColor, vec3(0.95), bankTicks);
            float wing = (1.0 - smoothstep(0.015, 0.035, abs(uv.y))) * step(0.08, abs(uv.x)) * step(abs(uv.x), 0.38);
            float pip = 1.0 - smoothstep(0.025, 0.045, r);
            faceColor = mix(faceColor, vec3(1.0, 0.72, 0.10), max(wing, pip));
            allTicks = 0.0;
            emission += faceColor * 0.55 * faceMask;
        }

        float hubMask = 1.0 - smoothstep(0.08, 0.11, r);
        vec3 hubColor = vec3(0.16, 0.17, 0.19);
        float arcOn = step(0.1, length(coloredArc));

        baseColor = mix(baseColor, bezelColor, bezelMask);
        baseColor = mix(baseColor, faceColor, faceMask);
        baseColor = mix(baseColor, markColor, allTicks * faceMask);
        baseColor = mix(baseColor, coloredArc, arcOn * faceMask);
        if (id != 2) baseColor = mix(baseColor, hubColor, hubMask);

        float glowIntensity = max(uBacklightColor.a, 0.65);
        emission += (allTicks * markColor * 1.6 + coloredArc * 1.4) * uBacklightColor.rgb * glowIntensity * faceMask;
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
