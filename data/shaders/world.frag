#version 450 core
in vec3 vRayNED;

layout(std140, binding = 0) uniform PerFrameData {
    mat4 uViewProj;
    mat4 uBodyToWorld;
    vec4 uCameraPos;
    vec4 uSunDir;
    vec4 uBacklightColor;
    vec4 uLensApertureCenter;
    vec4 uBoresightDir;
    vec4 uFilamentColor;
    vec4 uWorldParams; // x=pitch, y=roll, z=yaw, w=alt
    vec4 uSunDirNED;
    vec4 uDroneParams;
    vec4 uPlayerPosNED; // x=North, y=East, z=Down, w=tas
    vec4 uCamRight;
    vec4 uCamUp;
    vec4 uCamFwd;
    vec4 uStandby;
};

out vec4 FragColor;

void main() {
    vec3 rayNED = normalize(vRayNED);
    vec3 sunDirNED = normalize(uSunDirNED.xyz);

    float elev = -rayNED.z; // >0 is sky, <0 is ground
    vec3 finalColor = vec3(0.0);

    if (elev >= 0.0) {
        // SKY DOME
        vec3 horizonSky = vec3(0.70, 0.80, 0.90);
        vec3 zenithSky  = vec3(0.08, 0.25, 0.62);
        vec3 skyColor   = mix(horizonSky, zenithSky, pow(elev, 0.40));

        // Brilliant Sun Disc with Golden Corona
        float cosSun = max(dot(rayNED, sunDirNED), 0.0);
        float sunDisc = smoothstep(0.9993, 0.9998, cosSun);
        float sunCorona = pow(cosSun, 48.0) * 0.90 + pow(cosSun, 12.0) * 0.35 + pow(cosSun, 3.0) * 0.15;
        vec3 sunColor = vec3(1.0, 0.97, 0.88);

        // High Altitude Cirrus Cloud bands at 7500m
        float cloudDist = (7500.0 - max(uWorldParams.w, 0.0)) / max(elev, 0.05);
        if (cloudDist > 0.0 && elev > 0.08) {
            vec2 cUV = (uPlayerPosNED.xy + rayNED.xy * cloudDist) * 0.00015;
            float cNoise = sin(cUV.x * 6.0 + sin(cUV.y * 4.0)) * cos(cUV.y * 5.0 + sin(cUV.x * 3.0));
            float cirrus = smoothstep(0.35, 0.75, cNoise * 0.5 + 0.5) * 0.30;
            skyColor = mix(skyColor, vec3(0.95, 0.96, 1.0), cirrus * smoothstep(0.08, 0.25, elev));
        }

        finalColor = skyColor + sunColor * (sunDisc * 5.0 + sunCorona);
    } else {
        // GROUND / TERRAIN PLANE
        float altitude = max(uWorldParams.w, 10.0);
        float dist = altitude / max(rayNED.z, 0.0005);
        vec2 groundPos = uPlayerPosNED.xy + rayNED.xy * dist; // Position in meters

        // 1. Military Combat Airbase Runway (3500m long, 60m wide, oriented North-South)
        // Runway Center is located at origin (0, 0)
        vec2 rwyPos = groundPos;
        bool inRunwayBounds = (abs(rwyPos.x) <= 1750.0 && abs(rwyPos.y) <= 30.0);
        bool inAirfieldBase = (abs(rwyPos.x) <= 2400.0 && abs(rwyPos.y) <= 250.0);

        vec3 terrainColor;

        if (inRunwayBounds) {
            // Dark Asphalt runway
            terrainColor = vec3(0.18, 0.19, 0.20);

            // Centerline White Dashes (30m stripe, 20m gap = 50m period)
            float dashPattern = mod(rwyPos.x + 25.0, 50.0);
            if (dashPattern < 30.0 && abs(rwyPos.y) < 0.9) {
                terrainColor = vec3(0.95, 0.95, 0.92); // White centerline
            }

            // Runway threshold stripes (piano keys) at North (+1650m) and South (-1650m) ends
            if ((abs(rwyPos.x - 1650.0) < 40.0 || abs(rwyPos.x + 1650.0) < 40.0) && abs(rwyPos.y) < 24.0) {
                float stripe = mod(rwyPos.y + 24.0, 3.2);
                if (stripe < 1.6) {
                    terrainColor = vec3(0.95, 0.95, 0.92);
                }
            }

            // White runway edge lines
            if (abs(abs(rwyPos.y) - 28.5) < 0.8) {
                terrainColor = vec3(0.95, 0.95, 0.92);
            }

            // Runway edge lights (glowing night/dusk markers)
            float lightDistY = abs(abs(rwyPos.y) - 29.5);
            float lightDistX = mod(abs(rwyPos.x), 60.0);
            if (lightDistY < 1.2 && lightDistX < 2.0) {
                terrainColor += vec3(1.0, 0.95, 0.7) * 2.5; // Runway white edge lights
            }
        } else if (inAirfieldBase) {
            // Concrete apron / taxiway
            terrainColor = vec3(0.28, 0.30, 0.31);
            // Yellow taxiway line
            if (abs(rwyPos.y - 65.0) < 0.6 && abs(rwyPos.x) < 1600.0) {
                terrainColor = vec3(0.95, 0.80, 0.15);
            }
        } else {
            // Natural Patchwork Landscape (Scale: kilometers)
            vec2 kmPos = groundPos * 0.001;

            // Agricultural field checkerboard
            vec2 grid = abs(fract(kmPos * 0.8) - 0.5);
            float hedge = smoothstep(0.46, 0.495, max(grid.x, grid.y));
            float fieldType = mod(floor(kmPos.x * 0.8) + floor(kmPos.y * 0.8), 4.0);

            vec3 field1 = vec3(0.22, 0.32, 0.18); // Dark Forest Green
            vec3 field2 = vec3(0.32, 0.38, 0.22); // Olive Grassland
            vec3 field3 = vec3(0.42, 0.40, 0.26); // Wheat / Harvest Gold
            vec3 field4 = vec3(0.28, 0.34, 0.20); // Pasture

            terrainColor = (fieldType < 1.0) ? field1 : ((fieldType < 2.0) ? field2 : ((fieldType < 3.0) ? field3 : field4));
            terrainColor = mix(terrainColor, vec3(0.14, 0.20, 0.12), hedge * 0.65); // Dark hedgerows

            // Meandering river
            float riverCurve = sin(kmPos.x * 0.4) * 1.8 + cos(kmPos.x * 0.15) * 3.0;
            float riverDist = abs(kmPos.y - riverCurve - 4.5);
            if (riverDist < 0.22) {
                vec3 waterColor = vec3(0.10, 0.22, 0.35);
                terrainColor = mix(waterColor, terrainColor, smoothstep(0.14, 0.22, riverDist));
            }
        }

        // Realistic Rayleigh atmospheric haze over distance (preserving 45km visibility)
        float fogFactor = exp(-dist * 0.000022);
        vec3 horizonHaze = vec3(0.68, 0.76, 0.85);
        finalColor = mix(horizonHaze, terrainColor, clamp(fogFactor, 0.0, 1.0));
    }

    // Atmospheric horizon haze band seamlessly joining sky and terrain
    float haze = exp(-abs(elev) * 22.0);
    vec3 hazeColor = vec3(0.72, 0.79, 0.88);
    finalColor = mix(finalColor, hazeColor, haze * 0.65);

    FragColor = vec4(finalColor, 1.0);
}
