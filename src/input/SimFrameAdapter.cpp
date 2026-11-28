#include "input/SimFrameAdapter.hpp"
#include <algorithm>
#include <cmath>

namespace Input {

Sim::PilotInputFrame toSimFrame(const PilotInputFrame& in, SimControlLatch& latch, double dt) noexcept {
    using A = PilotAction;
    using L = SimControlLatch;

    if (in.wasPressed(A::SasToggle)) latch.sasOn = !latch.sasOn;
    if (in.wasPressed(A::TrimReset)) latch.pitchTrim = L::kDefaultPitchTrimRad;
    // Nose-up trim drives the (negative = nose-up) elevator trim more negative.
    latch.pitchTrim = std::clamp(latch.pitchTrim - static_cast<double>(in.trimPitch) * L::kTrimRateRadPerS * dt,
                                 -L::kTrimLimitRad, L::kTrimLimitRad);
    if (in.wasPressed(A::AutoLevel)) {
        latch.autoLevel = true;
    } else if (std::fabs(in.pitch) > L::kAutoLevelBreakout || std::fabs(in.roll) > L::kAutoLevelBreakout) {
        latch.autoLevel = false;  // pilot input overrides auto-level
    }

    Sim::PilotInputFrame f{};
    f.stickPitch = std::clamp(-static_cast<double>(in.pitch), -1.0, 1.0);
    f.stickRoll = std::clamp(static_cast<double>(in.roll), -1.0, 1.0);
    f.rudder = std::clamp(static_cast<double>(in.yaw), -1.0, 1.0);
    f.throttle = std::clamp(static_cast<double>(in.throttle), 0.0, 1.0);
    f.pitchTrim = latch.pitchTrim;
    f.buttons = 0;
    if (in.held(A::Trigger))     f.buttons |= Sim::Buttons::Trigger;
    if (in.held(A::HorizonCage)) f.buttons |= Sim::Buttons::CageKnob;
    if (latch.sasOn)             f.buttons |= Sim::Buttons::SasOn;
    if (latch.autoLevel)         f.buttons |= Sim::Buttons::AutoLevel;
    if (in.wasPressed(A::StarterEngage)) f.buttons |= Sim::Buttons::StarterToggle;
    if (in.wasPressed(A::WeaponsReset))  f.buttons |= Sim::Buttons::WeaponsReset;
    return f;
}

} // namespace Input
