#include "sim/Aircraft.hpp"
#include "sim/SimWorld.hpp"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <memory>

using Sim::PilotInputFrame;
using Sim::SimWorld;

namespace {
void run(SimWorld& w, const PilotInputFrame& f, double seconds) {
    const auto n = static_cast<uint64_t>(seconds * Sim::SIM_RATE_HZ);
    for (uint64_t i = 0; i < n; ++i) w.step(f);
}
bool finite(const Core::Math::SimulationState& s) {
    return std::isfinite(s.ned_position.z) && std::isfinite(s.tas) && std::isfinite(s.attitude.w) &&
           std::isfinite(s.angular_velocity.y);
}
} // namespace

TEST_CASE("Hands-off flight stays finite and airborne for 2 minutes", "[aircraft]") {
    auto w = std::make_unique<SimWorld>();
    run(*w, PilotInputFrame{}, 120.0);
    const auto s = w->playerState();
    REQUIRE(finite(s));
    CHECK(-s.ned_position.z > 1000.0);
    CHECK(s.sim_time == Catch::Approx(120.0));
}

TEST_CASE("Stick aft pitches the nose up (elevator sign convention)", "[aircraft][flcs]") {
    for (uint32_t mode : {Sim::Buttons::SasOn, 0u}) {
        auto w = std::make_unique<SimWorld>();
        PilotInputFrame f{};
        f.buttons = mode;
        f.stickPitch = -0.8;
        run(*w, f, 1.0);
        INFO("SAS " << (mode ? "on" : "off"));
        CHECK(w->playerState().angular_velocity.y > 0.05);
        CHECK(w->player().telemetry().elev_rad < 0.0); // trailing edge up
    }
}

TEST_CASE("Auto-level recovers wings level from a bank", "[aircraft][flcs]") {
    auto w = std::make_unique<SimWorld>();
    PilotInputFrame f{};
    f.stickRoll = 0.9;
    run(*w, f, 1.0);
    REQUIRE(std::abs(w->playerState().attitude.toEulerAngles().x) > 0.3);
    f.stickRoll = 0.0;
    f.buttons |= Sim::Buttons::AutoLevel;
    run(*w, f, 8.0);
    CHECK(std::abs(w->playerState().attitude.toEulerAngles().x) < 0.05);
}

TEST_CASE("Gun fires from SimWorld, uses ammo and feeds recoil", "[aircraft][weapons]") {
    auto w = std::make_unique<SimWorld>();
    const int before = w->player().stores.gunRounds;
    PilotInputFrame f{};
    f.buttons |= Sim::Buttons::Trigger;
    run(*w, f, 0.5);
    CHECK(w->player().stores.gunRounds < before);
    // Recoil is a pulse on each firing tick (every 60 ms), so look for it across a burst.
    float maxRecoil = 0.0f;
    for (int i = 0; i < 12; ++i) {
        w->step(f);
        maxRecoil = std::max(maxRecoil, w->weapons().getRecoilForceN());
    }
    CHECK(maxRecoil > 0.0f);
}

TEST_CASE("SAS yaw damper keeps sideslip small after a bank", "[aircraft][flcs]") {
    // Regression: M0's yaw-rate term had the wrong sign (Cndr < 0) and diverged into dutch roll.
    // A ~200 deg/s roll on the S&L aero briefly builds ~3 deg of sideslip; it must then damp out.
    auto w = std::make_unique<SimWorld>();
    PilotInputFrame f{};
    f.stickRoll = 0.9;
    run(*w, f, 1.3);
    f.stickRoll = 0.0;
    double maxBeta = 0.0, lateBeta = 0.0;
    for (int i = 0; i < 20 * 120; ++i) {
        w->step(f);
        maxBeta = std::max(maxBeta, std::abs(w->playerState().beta));
        if (i > 15 * 120) lateBeta = std::max(lateBeta, std::abs(w->playerState().beta));
    }
    CHECK(maxBeta < 0.07);   // rad, ~4 deg
    CHECK(lateBeta < 0.005); // rad, ~0.3 deg: damped, not pumping
}
