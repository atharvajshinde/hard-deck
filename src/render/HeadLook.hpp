#pragma once
#include "core/MathTypes.hpp"
#include <algorithm>
#include <cmath>

namespace Render {

/**
 * Mouse free-look: the pilot's head yaw/pitch relative to the cockpit. View-only state that
 * lives on the render thread and never reaches the sim, so it cannot affect determinism.
 *
 * Cockpit/GL frame: +x right, +y up, -z forward. Positive yaw looks right, positive pitch up.
 * Limits approximate a strapped-in pilot: +/-160 deg yaw (checking six), -50/+90 deg pitch.
 */
struct HeadLook {
    static constexpr double YAW_LIMIT = 160.0 * Core::Math::DEG2RAD;
    static constexpr double PITCH_MIN = -50.0 * Core::Math::DEG2RAD;
    static constexpr double PITCH_MAX = 90.0 * Core::Math::DEG2RAD;
    static constexpr double RAD_PER_PIXEL = 0.0025;
    static constexpr double RECENTRE_TAU_S = 0.12;     // exponential snap-back time constant
    static constexpr double BASE_PITCH = -0.04;        // design eye looks ~2.3 deg down (rad)

    double yaw{0.0};
    double pitch{0.0};
    bool recentring{false};

    void applyMouse(double dxPixels, double dyPixels) noexcept {
        recentring = false;
        yaw = std::clamp(yaw + dxPixels * RAD_PER_PIXEL, -YAW_LIMIT, YAW_LIMIT);
        pitch = std::clamp(pitch - dyPixels * RAD_PER_PIXEL, PITCH_MIN, PITCH_MAX);
    }

    void recentre() noexcept { recentring = true; }

    void update(double frameDt) noexcept {
        if (!recentring) return;
        const double k = std::exp(-std::max(0.0, frameDt) / RECENTRE_TAU_S);
        yaw *= k;
        pitch *= k;
        if (std::abs(yaw) < 1e-4 && std::abs(pitch) < 1e-4) {
            yaw = pitch = 0.0;
            recentring = false;
        }
    }

    [[nodiscard]] Core::Math::Vec3 forward() const noexcept {
        const double p = pitch + BASE_PITCH;
        return {std::sin(yaw) * std::cos(p), std::sin(p), -std::cos(yaw) * std::cos(p)};
    }

    [[nodiscard]] Core::Math::Vec3 up() const noexcept {
        const double p = pitch + BASE_PITCH;
        return {-std::sin(yaw) * std::sin(p), std::cos(p), std::cos(yaw) * std::sin(p)};
    }
};

} // namespace Render
