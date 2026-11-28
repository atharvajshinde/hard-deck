#pragma once
// Bridge from the input layer's pilot intent (Input::PilotInputFrame, produced per render frame)
// to the sim's per-tick input (Sim::PilotInputFrame). Header-only dependency on src/sim: no SDL.
//
// Sign conventions differ, so all of them are handled here and nowhere else:
//   Input pitch  +1 = stick aft     = nose up
//   Sim   stickPitch +1 = stick forward = nose down   -> stickPitch = -pitch
//   Input trimPitch +1 = nose-up trim rate; Sim pitchTrim [rad], negative = nose up.
#include "input/PilotInputFrame.hpp"
#include "sim/PilotInputFrame.hpp"

namespace Input {

// Switch positions and trim the game keeps between frames (latched from toggle/press actions).
struct SimControlLatch {
    bool sasOn = true;
    bool autoLevel = false;
    double pitchTrim = kDefaultPitchTrimRad;

    static constexpr double kDefaultPitchTrimRad = -0.005;  // level cruise at 185 m/s, 3500 m (M0 trim)
    static constexpr double kTrimLimitRad = 0.10;
    static constexpr double kTrimRateRadPerS = 0.025;       // full trim rate command
    static constexpr float kAutoLevelBreakout = 0.05f;      // stick deflection that disengages auto-level
};

// Convert one input frame. `dt` [s] integrates the trim rate. Held switches go in
// Sim::Buttons::HeldMask; one-shot events (starter, weapons reset) are set in EdgeMask bits and
// must be delivered with SimThread::pressEdge, since frames can be dropped between ticks.
[[nodiscard]] Sim::PilotInputFrame toSimFrame(const PilotInputFrame& in, SimControlLatch& latch,
                                              double dt) noexcept;

} // namespace Input
