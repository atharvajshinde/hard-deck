#include "input/SimFrameAdapter.hpp"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace Input;
using Catch::Approx;

namespace {
PilotInputFrame pressedFrame(PilotAction a) {
    PilotInputFrame f{};
    f.buttons = f.pressed = PilotInputFrame::bit(a);
    return f;
}
} // namespace

TEST_CASE("Pitch sign: Input +1 (stick aft, nose up) becomes Sim stickPitch -1 (Sim +1 = forward)",
          "[input][adapter]") {
    SimControlLatch latch;
    PilotInputFrame in{};
    in.pitch = 1.f;
    CHECK(toSimFrame(in, latch, 0.0).stickPitch == -1.0);
    in.pitch = -0.5f;
    CHECK(toSimFrame(in, latch, 0.0).stickPitch == 0.5);
    in.pitch = 0.f;
    CHECK(toSimFrame(in, latch, 0.0).stickPitch == 0.0);
}

TEST_CASE("Roll, yaw and throttle pass through with the same sign", "[input][adapter]") {
    SimControlLatch latch;
    PilotInputFrame in{};
    in.roll = 0.25f; in.yaw = -0.75f; in.throttle = 0.6f;
    const Sim::PilotInputFrame f = toSimFrame(in, latch, 0.0);
    CHECK(f.stickRoll == Approx(0.25));
    CHECK(f.rudder == Approx(-0.75));
    CHECK(f.throttle == Approx(0.6));
}

TEST_CASE("Nose-up trim drives Sim pitchTrim negative and clamps; trim reset restores default",
          "[input][adapter]") {
    SimControlLatch latch;
    PilotInputFrame in{};
    in.trimPitch = 1.f;
    const double before = latch.pitchTrim;
    CHECK(toSimFrame(in, latch, 0.1).pitchTrim == Approx(before - 0.1 * SimControlLatch::kTrimRateRadPerS));
    for (int i = 0; i < 1000; ++i) (void)toSimFrame(in, latch, 0.1);
    CHECK(latch.pitchTrim == -SimControlLatch::kTrimLimitRad);
    CHECK(toSimFrame(pressedFrame(PilotAction::TrimReset), latch, 0.0).pitchTrim ==
          SimControlLatch::kDefaultPitchTrimRad);
}

TEST_CASE("SAS toggles, auto-level latches until stick input, edges map to Sim edge bits",
          "[input][adapter]") {
    SimControlLatch latch;
    CHECK(toSimFrame(PilotInputFrame{}, latch, 0.0).has(Sim::Buttons::SasOn));
    CHECK_FALSE(toSimFrame(pressedFrame(PilotAction::SasToggle), latch, 0.0).has(Sim::Buttons::SasOn));

    CHECK(toSimFrame(pressedFrame(PilotAction::AutoLevel), latch, 0.0).has(Sim::Buttons::AutoLevel));
    CHECK(toSimFrame(PilotInputFrame{}, latch, 0.0).has(Sim::Buttons::AutoLevel));
    PilotInputFrame stick{};
    stick.roll = 0.5f;
    CHECK_FALSE(toSimFrame(stick, latch, 0.0).has(Sim::Buttons::AutoLevel));

    const auto s = toSimFrame(pressedFrame(PilotAction::StarterEngage), latch, 0.0);
    CHECK(s.has(Sim::Buttons::StarterToggle));
    CHECK((s.buttons & Sim::Buttons::HeldMask & ~Sim::Buttons::SasOn) == 0);
    PilotInputFrame heldStarter{};
    heldStarter.buttons = PilotInputFrame::bit(PilotAction::StarterEngage);  // held, not pressed
    CHECK_FALSE(toSimFrame(heldStarter, latch, 0.0).has(Sim::Buttons::StarterToggle));
    CHECK(toSimFrame(pressedFrame(PilotAction::WeaponsReset), latch, 0.0).has(Sim::Buttons::WeaponsReset));

    PilotInputFrame trig{};
    trig.buttons = PilotInputFrame::bit(PilotAction::Trigger) | PilotInputFrame::bit(PilotAction::HorizonCage);
    const auto t = toSimFrame(trig, latch, 0.0);
    CHECK(t.has(Sim::Buttons::Trigger));
    CHECK(t.has(Sim::Buttons::CageKnob));
}
