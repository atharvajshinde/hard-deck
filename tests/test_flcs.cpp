// M2b flight model + FLCS: trimmed start, g limits, AoA limit, roll-rate command.
#include "fdm/F100Engine.hpp"
#include "sim/Aircraft.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

using Catch::Approx;
using Core::Math::DEG2RAD;
using Sim::Aircraft;
using Sim::PilotInputFrame;
using Sim::SimConfig;

namespace {
struct Extremes {
    double maxNz{-1e9}, minNz{1e9}, maxAlpha{-1e9}, maxP{0.0};
};

std::unique_ptr<Aircraft> start(double tas, double alt) {
    auto a = std::make_unique<Aircraft>();
    SimConfig cfg;
    cfg.tas_ms = tas;
    cfg.altitude_m = alt;
    a->reset(cfg);
    return a;
}

// Holds the stick for `seconds` after 0.5 s of trimmed flight.
Extremes fly(double tas, double alt, double stickPitch, double stickRoll, double seconds) {
    auto a = start(tas, alt);
    SimConfig cfg;
    cfg.tas_ms = tas;
    cfg.altitude_m = alt;
    PilotInputFrame f{};
    f.throttle = Aircraft::startThrottle(cfg);
    Extremes e;
    const int n = static_cast<int>((0.5 + seconds) * Sim::SIM_RATE_HZ);
    for (int i = 0; i < n; ++i) {
        const bool held = i >= static_cast<int>(0.5 * Sim::SIM_RATE_HZ);
        f.stickPitch = held ? stickPitch : 0.0;
        f.stickRoll = held ? stickRoll : 0.0;
        a->step(Sim::SIM_DT, f, {}, 0.0);
        const auto& s = a->state();
        REQUIRE(std::isfinite(s.g_load));
        e.maxNz = std::max(e.maxNz, s.g_load);
        e.minNz = std::min(e.minNz, s.g_load);
        e.maxAlpha = std::max(e.maxAlpha, s.alpha);
        e.maxP = std::max(e.maxP, std::abs(s.angular_velocity.x));
    }
    return e;
}
} // namespace

TEST_CASE("Start condition is trimmed: hands-off flight holds altitude, speed and AoA", "[flcs][trim]") {
    SimConfig cfg;  // 3 500 m, 185 m/s, 2 450 kg fuel, trimmed throttle
    const auto trim = Aircraft::trimStart(cfg);
    REQUIRE(trim.converged);
    CHECK(trim.throttle > 0.0);
    CHECK(trim.throttle < Fdm::F100::THROTTLE_AB_DETENT);

    auto a = start(cfg.tas_ms, cfg.altitude_m);
    PilotInputFrame f{};
    f.throttle = Aircraft::startThrottle(cfg);
    CHECK(f.throttle == Approx(trim.throttle));
    for (int i = 0; i < 10 * 120; ++i) a->step(Sim::SIM_DT, f, {}, 0.0);
    const auto& s = a->state();
    CHECK(-s.ned_position.z == Approx(cfg.altitude_m).margin(2.0));
    CHECK(s.tas == Approx(cfg.tas_ms).margin(0.5));
    CHECK(s.alpha == Approx(trim.alpha_rad).margin(0.1 * DEG2RAD));
    CHECK(s.g_load == Approx(1.0).margin(0.01));
}

TEST_CASE("Start trim accounts for the steady wind", "[flcs][trim]") {
    auto a = std::make_unique<Aircraft>();
    SimConfig cfg;
    a->reset(cfg, {10.0, -5.0, 0.0});
    CHECK(a->state().tas == Approx(cfg.tas_ms).margin(1e-9));
    CHECK(a->state().beta == Approx(0.0).margin(1e-9));
}

TEST_CASE("FLCS holds the +9 g limit with full aft stick", "[flcs][limits]") {
    for (const auto& [tas, alt] : {std::pair{250.0, 3000.0}, {320.0, 1000.0}, {380.0, 500.0}, {400.0, 6000.0}}) {
        INFO(tas << " m/s at " << alt << " m");
        const auto e = fly(tas, alt, -1.0, 0.0, 6.0);
        CHECK(e.maxNz <= Sim::Flcs::NZ_MAX + 0.1);
        CHECK(e.maxAlpha <= Sim::Flcs::ALPHA_MAX_RAD + 1.0 * DEG2RAD);
    }
    // Fast enough to be g-limited rather than AoA-limited: it actually gets to ~9 g.
    CHECK(fly(380.0, 500.0, -1.0, 0.0, 4.0).maxNz > 8.7);
}

TEST_CASE("FLCS holds the -3 g limit with full forward stick", "[flcs][limits]") {
    for (const auto& [tas, alt] : {std::pair{320.0, 1000.0}, {380.0, 500.0}, {400.0, 6000.0}}) {
        INFO(tas << " m/s at " << alt << " m");
        const auto e = fly(tas, alt, 1.0, 0.0, 4.0);
        CHECK(e.minNz >= Sim::Flcs::NZ_MIN - 0.2);
        CHECK(e.minNz < Sim::Flcs::NZ_MIN + 0.3);
    }
}

TEST_CASE("FLCS holds the 25 deg AoA limit at low speed", "[flcs][limits]") {
    for (const auto& [tas, alt] : {std::pair{100.0, 2000.0}, {120.0, 3000.0}, {150.0, 6000.0}, {200.0, 9000.0},
                                   {250.0, 12000.0}}) {
        INFO(tas << " m/s at " << alt << " m");
        const auto e = fly(tas, alt, -1.0, 0.0, 8.0);
        CHECK(e.maxAlpha <= Sim::Flcs::ALPHA_MAX_RAD + 1.0 * DEG2RAD);
        CHECK(e.maxAlpha > Sim::Flcs::ALPHA_MAX_RAD - 1.5 * DEG2RAD);  // it is the limiter, not the stick
        CHECK(e.maxNz < Sim::Flcs::NZ_MAX);
    }
}

TEST_CASE("FLCS roll is rate command", "[flcs]") {
    // Half stick commands half the maximum roll rate (low AoA, enough aileron authority).
    const double cmd = 0.5 * Sim::Flcs::Gains{}.rollRateMax;
    const auto e = fly(185.0, 3500.0, 0.0, 0.5, 1.5);
    CHECK(e.maxP == Approx(cmd).epsilon(0.1));
}
