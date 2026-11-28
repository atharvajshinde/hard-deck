#pragma once
#include "core/MathTypes.hpp"
#include <algorithm>
#include <cmath>

namespace Render {

struct ReflectorSightUniforms {
    float lensApertureCenter[4]{0.0f, 0.18f, -0.470f, 0.16f}; // xyz = lens center in cockpit, w = aperture radius (m)
    float boresightDir[4]{0.0f, -0.040f, -1.0f, 1000.0f};     // xyz = gyro-lead vector, w = collimation distance (1000m)
    float filamentColor[4]{1.0f, 0.82f, 0.38f, 1.0f};         // RGB filament shift + intensity
};

class OpticalReflectorSight {
public:
    [[nodiscard]] static ReflectorSightUniforms computeSightState(
        const Core::Math::SimulationState& sim,
        float busVoltageDC,
        float rheostatSetting
    ) noexcept {
        ReflectorSightUniforms out{};

        // Gyro-computed lead angle offset proportional to aircraft angular velocity and G-load
        float leadX = static_cast<float>(-sim.angular_velocity.z * 0.16);
        float leadY = static_cast<float>(sim.angular_velocity.y * 0.16 - std::max(0.0, sim.g_load - 1.0) * 0.006);
        Core::Math::Vec3 dir{leadX, -0.040f + leadY, -1.0};
        dir = dir.normalized();

        out.lensApertureCenter[0] = 0.0f;
        out.lensApertureCenter[1] = 0.18f;
        out.lensApertureCenter[2] = -0.470f;
        out.lensApertureCenter[3] = 0.16f; // Generous 16cm exit pupil

        out.boresightDir[0] = static_cast<float>(dir.x);
        out.boresightDir[1] = static_cast<float>(dir.y);
        out.boresightDir[2] = static_cast<float>(dir.z);
        out.boresightDir[3] = 1000.0f;

        // Incandescent bulb physics: dims & shifts toward deep red below 18V DC
        float vNorm = std::clamp(busVoltageDC / 28.0f, 0.0f, 1.1f) * rheostatSetting;
        float intensity = std::pow(vNorm, 1.5f);
        float greenShift = std::clamp((busVoltageDC - 12.0f) / 16.0f, 0.30f, 0.90f);
        float blueShift  = std::clamp((busVoltageDC - 16.0f) / 12.0f, 0.10f, 0.45f);

        out.filamentColor[0] = 1.0f * intensity;
        out.filamentColor[1] = greenShift * intensity;
        out.filamentColor[2] = blueShift * intensity;
        out.filamentColor[3] = intensity;
        return out;
    }
};

} // namespace Render
