#include "avionics/HudSymbology.hpp"
#include "weapons/WeaponsSystem.hpp"
#include "core/Atmosphere.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <cstring>
#include <memory>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
namespace M = Core::Math;
using Avionics::HudFrame;
using Avionics::HudInputs;
using Avionics::HudSymbology;

namespace {

// Body->NED quaternion from ZYX aerospace Euler angles (rad).
M::Quat fromEuler(double roll, double pitch, double yaw) {
    const M::Quat qz{std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)};
    const M::Quat qy{std::cos(pitch / 2), 0, std::sin(pitch / 2), 0};
    const M::Quat qx{std::cos(roll / 2), std::sin(roll / 2), 0, 0};
    return qz * qy * qx;
}

M::SimulationState levelState(double altM = 3500.0, double tas = 200.0) {
    const auto atm = Core::Environment::StandardAtmosphere1976::evaluate(altM);
    M::SimulationState s{};
    s.body_velocity = {tas, 0.0, 0.0};
    s.ned_position = {0.0, 0.0, -altM};
    s.accelerations = {0.0, 0.0, -9.80665}; // 1 g of lift
    s.ambient_pressure = atm.pressure_Pa;
    s.mach = tas / atm.speed_of_sound_ms;
    s.tas = tas;
    s.g_load = 1.0;
    return s;
}

// Finds a line segment longer than minLen whose endpoints both satisfy pred.
template <typename Pred>
bool hasLine(const HudFrame& f, float minLen, Pred pred) {
    for (std::size_t i = 0; i < f.lineCount; ++i) {
        const auto& l = f.lines[i];
        const float len = std::hypot(l.b.u - l.a.u, l.b.v - l.a.v);
        if (len >= minLen && pred(l.a) && pred(l.b)) return true;
    }
    return false;
}

bool hasText(const HudFrame& f, const char* s) {
    for (std::size_t i = 0; i < f.textCount; ++i) {
        if (std::strcmp(f.texts[i].str.data(), s) == 0) return true;
    }
    return false;
}

} // namespace

TEST_CASE("HUD projection is the gnomonic tangent-plane mapping", "[hud]") {
    Avionics::HudPoint p{};
    REQUIRE(HudSymbology::project({1.0, 0.1, -0.05}, p));
    CHECK_THAT(p.u, WithinAbs(0.1, 1e-6));
    CHECK_THAT(p.v, WithinAbs(0.05, 1e-6));
    CHECK_FALSE(HudSymbology::project({-1.0, 0.0, 0.0}, p));
}

TEST_CASE("HUD CAS equals TAS at sea level ISA and drops with altitude", "[hud][airdata]") {
    const auto sl = Core::Environment::StandardAtmosphere1976::evaluate(0.0);
    CHECK_THAT(HudSymbology::calibratedAirspeed(sl.pressure_Pa, 150.0 / sl.speed_of_sound_ms),
               WithinRel(150.0, 1e-4));
    // FL300-ish: CAS well below TAS (density ratio ~0.37).
    const auto hi = Core::Environment::StandardAtmosphere1976::evaluate(9144.0);
    const double cas = HudSymbology::calibratedAirspeed(hi.pressure_Pa, 0.8);
    CHECK(cas < 0.8 * hi.speed_of_sound_ms * 0.70);
    CHECK(cas > 0.8 * hi.speed_of_sound_ms * 0.55);
}

TEST_CASE("HUD baro altitude matches the ISA table and the 27 ft/hPa rule", "[hud][airdata]") {
    for (double h : {0.0, 1000.0, 3000.0, 8000.0}) {
        INFO("alt " << h);
        const auto atm = Core::Environment::StandardAtmosphere1976::evaluate(h);
        // ISA tables are geopotential; at 8 km the geometric/geopotential gap is ~10 m.
        CHECK_THAT(HudSymbology::baroAltitude(atm.pressure_Pa, 101325.0), WithinAbs(h, 12.0));
    }
    // Raising QNH by 1 hPa raises the indication by ~8.4 m (27.6 ft) near sea level.
    const double d = HudSymbology::baroAltitude(101325.0, 101425.0) - HudSymbology::baroAltitude(101325.0, 101325.0);
    CHECK(d > 8.2);
    CHECK(d < 8.7);
}

TEST_CASE("Flight-path marker sits at -alpha, +beta from the boresight", "[hud]") {
    auto frame = std::make_unique<HudFrame>();
    HudInputs in{};
    in.state = levelState();
    const double a = 5.0 * M::DEG2RAD;
    in.state.body_velocity = {200.0, 200.0 * 0.05, 200.0 * std::tan(a)};
    HudSymbology{}.build(in, *frame);
    REQUIRE(frame->readouts.fpmValid);
    CHECK_THAT(frame->readouts.fpm.v, WithinAbs(-std::tan(a), 1e-6));
    CHECK_THAT(frame->readouts.fpm.u, WithinAbs(0.05, 1e-6));
}

TEST_CASE("Pitch ladder horizon line tracks pitch and roll", "[hud]") {
    auto frame = std::make_unique<HudFrame>();
    HudInputs in{};
    in.state = levelState();

    SECTION("10 deg nose up puts the horizon 10 deg below the boresight") {
        const double th = 10.0 * M::DEG2RAD;
        in.state.attitude = fromEuler(0.0, th, 0.0);
        // Velocity horizontal so the ladder centres on gamma = 0.
        in.state.body_velocity = in.state.attitude.conjugateRotate({200.0, 0.0, 0.0});
        HudSymbology{}.build(in, *frame);
        const float hv = static_cast<float>(-std::tan(th));
        CHECK(hasLine(*frame, 0.1f, [&](Avionics::HudPoint p) { return std::abs(p.v - hv) < 2e-3f; }));
    }
    SECTION("90 deg right bank turns the horizon vertical through the boresight") {
        in.state.attitude = fromEuler(M::HALF_PI, 0.0, 0.0);
        HudSymbology{}.build(in, *frame);
        CHECK(hasLine(*frame, 0.1f, [](Avionics::HudPoint p) { return std::abs(p.u) < 2e-3f; }));
    }
}

TEST_CASE("Heading readout and tape labels", "[hud]") {
    auto frame = std::make_unique<HudFrame>();
    HudInputs in{};
    in.state = levelState();
    in.state.attitude = fromEuler(0.0, 0.0, 355.0 * M::DEG2RAD);
    HudSymbology{}.build(in, *frame);
    CHECK_THAT(frame->readouts.headingDeg, WithinAbs(355.0, 1e-6));
    CHECK(hasText(*frame, "35"));
    CHECK(hasText(*frame, "00"));
    CHECK(hasText(*frame, "01"));
}

TEST_CASE("Gun funnel: ownship g pulls the rounds down by 0.5*g*t^2", "[hud][gun]") {
    std::array<Avionics::HudFunnelPoint, Avionics::HUD_FUNNEL_POINTS> f1{}, f2{};
    auto s1 = levelState();
    auto s2 = s1;
    s2.accelerations = {0.0, 0.0, -2.0 * 9.80665}; // one extra g, no rotation
    const auto n1 = HudSymbology::predictFunnel(s1, 10.7, f1);
    const auto n2 = HudSymbology::predictFunnel(s2, 10.7, f2);
    REQUIRE(n1 == Avionics::HUD_FUNNEL_POINTS);
    REQUIRE(n2 == n1);
    for (std::size_t i = 0; i < n1; ++i) {
        INFO("tof " << f1[i].tofS);
        // Rounds fired from a 1 g level jet drop below the gun line.
        CHECK(f1[i].centre.v < -static_cast<float>(Weapons::Gun::BORE_DEPRESSION));
        // Range grows monotonically, wingspan subtends 10.7 m at that range.
        if (i > 0) CHECK(f1[i].rangeM > f1[i - 1].rangeM);
        CHECK_THAT(f1[i].halfWidth, WithinRel(5.35 / f1[i].rangeM, 1e-5));
        // Extra drop: 0.5 g t^2 at the round's along-track distance (x ~ range here).
        const double t = f1[i].tofS;
        const double x = f1[i].rangeM;
        const double expected = 0.5 * 9.80665 * t * t / x;
        CHECK_THAT(f1[i].centre.v - f2[i].centre.v, WithinRel(expected, 0.02));
    }
    CHECK(f1[n1 - 1].tofS > 1.5);
}

TEST_CASE("Gun funnel: body pitch rate rotates the funnel by -q*t", "[hud][gun]") {
    std::array<Avionics::HudFunnelPoint, Avionics::HUD_FUNNEL_POINTS> f0{}, fq{};
    auto s0 = levelState();
    auto sq = s0;
    const double q = 0.20;
    sq.angular_velocity = {0.0, q, 0.0};
    const auto n = HudSymbology::predictFunnel(s0, 10.7, f0);
    REQUIRE(HudSymbology::predictFunnel(sq, 10.7, fq) == n);
    for (std::size_t i = 0; i < n; ++i) {
        const double t = f0[i].tofS;
        INFO("tof " << t);
        const double expected = std::tan(std::atan(f0[i].centre.v) - q * t);
        CHECK_THAT(fq[i].centre.v, WithinAbs(expected, 1e-5));
        CHECK_THAT(fq[i].centre.u, WithinAbs(0.0, 1e-9));
    }
}

TEST_CASE("HUD stays finite and in budget at extreme attitudes", "[hud]") {
    auto frame = std::make_unique<HudFrame>();
    HudInputs in{};
    in.state = levelState(12000.0, 400.0);
    in.targetValid = true;
    in.targetNED = {300.0, 0.0, -12000.0};
    for (double pitch : {-89.9, -45.0, 0.0, 45.0, 89.9}) {
        for (double roll : {-180.0, -90.0, 0.0, 135.0}) {
            in.state.attitude = fromEuler(roll * M::DEG2RAD, pitch * M::DEG2RAD, 1.0);
            in.state.angular_velocity = {1.0, 0.5, -0.3};
            HudSymbology{}.build(in, *frame);
            REQUIRE(frame->lineCount <= Avionics::HUD_MAX_LINES);
            for (std::size_t i = 0; i < frame->lineCount; ++i) {
                const auto& l = frame->lines[i];
                REQUIRE(std::isfinite(l.a.u));
                REQUIRE(std::isfinite(l.a.v));
                REQUIRE(std::isfinite(l.b.u));
                REQUIRE(std::isfinite(l.b.v));
            }
        }
    }
}
