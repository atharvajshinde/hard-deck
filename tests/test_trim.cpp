// Steady level-flight trim against Stevens & Lewis, "Aircraft Control and Simulation",
// sec. 3.6 F-16 trim example: Vt = 502 ft/s, h = 0, gamma = 0, S&L sea-level density
// 2.377e-3 slug/ft^3. Published trims (alpha, elevator):
//   xcg 0.35: alpha 0.03691 rad (2.1148 deg), elevator -0.7588 deg
//   xcg 0.30: alpha 0.03936 rad (2.2552 deg), elevator -1.931  deg
// S&L trims the full 6-DOF model including the F100 engine (throttle is the unknown);
// here thrust is a free force, so only alpha and elevator are compared. The ~0.002 deg
// alpha difference is not yet explained (candidates: S&L minimise a trim cost numerically
// rather than solving exactly, and use g = 32.17 ft/s^2); elevator agrees to 0.0003 deg.
#include "fdm/AeroData.hpp"
#include "fdm/AeroModel.hpp"
#include "fdm/Trim.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <tuple>

using Catch::Approx;
using Core::Math::RAD2DEG;

namespace {
constexpr double FT = 0.3048;
constexpr double SLUG = 4.4482216152605 / FT;
constexpr double kRhoSL = 2.377e-3 * SLUG / (FT * FT * FT);  // S&L sea-level density
constexpr double kVt = 502.0 * FT;

const Fdm::AeroModel& model() {
    static const Fdm::AeroModel m(Fdm::loadAeroData(HARDDECK_DATA_DIR "/aircraft/f16c/aero.json"));
    return m;
}

Fdm::TrimResult trim(double xcg, double gamma = 0.0) {
    Fdm::TrimRequest r;
    r.vt_ms = kVt;
    r.rho_override = kRhoSL;
    r.xcg = xcg;
    r.gamma_rad = gamma;
    return Fdm::trimLevel(model(), r);
}
} // namespace

TEST_CASE("Trim matches S&L F-16 example, xcg = 0.35", "[trim]") {
    const auto t = trim(0.35);
    REQUIRE(t.converged);
    CHECK(t.alpha_rad * RAD2DEG == Approx(2.1148).margin(0.005));
    CHECK(t.elevator_rad * RAD2DEG == Approx(-0.7588).margin(0.005));
    CHECK(t.thrust_N > 0.0);
}

TEST_CASE("Trim matches S&L F-16 example, xcg = 0.30", "[trim]") {
    const auto t = trim(0.30);
    REQUIRE(t.converged);
    CHECK(t.alpha_rad * RAD2DEG == Approx(2.2552).margin(0.005));
    CHECK(t.elevator_rad * RAD2DEG == Approx(-1.931).margin(0.005));
}

TEST_CASE("Trimmed state really is in equilibrium", "[trim]") {
    const double gamma = 3.0 * Core::Math::DEG2RAD;
    const auto t = trim(0.35, gamma);
    REQUIRE(t.converged);
    Fdm::AeroInput in;
    in.alpha_rad = t.alpha_rad;
    in.elevator_rad = t.elevator_rad;
    in.vt_ms = kVt;
    in.rho_kgm3 = kRhoSL;
    const auto a = model().evaluate(in);
    const double w = model().data().mass_kg * Core::Math::G0;
    CHECK(a.force_N.x + t.thrust_N - w * std::sin(t.theta_rad) == Approx(0.0).margin(1e-6));
    CHECK(a.force_N.z + w * std::cos(t.theta_rad) == Approx(0.0).margin(1e-6));
    CHECK(a.moment_Nm.y == Approx(0.0).margin(1e-6));
    // Climbing needs more thrust than level flight.
    CHECK(t.thrust_N > trim(0.35).thrust_N);
}

// Full S&L trim: the throttle is the unknown, solved through the F100 thrust tables.
// S&L Table 3.6-3 (Vt = 502 ft/s, h = 0): throttle 0.1385 at xcg 0.35, 0.1485 at xcg 0.30.
TEST_CASE("Trim with the F100 engine matches the S&L throttle", "[trim][engine]") {
    for (const auto& [xcg, thtl, alphaDeg, elDeg] :
         {std::tuple{0.35, 0.1385, 2.1148, -0.7588}, std::tuple{0.30, 0.1485, 2.2552, -1.931}}) {
        Fdm::TrimRequest r;
        r.vt_ms = kVt;
        r.rho_override = kRhoSL;
        r.xcg = xcg;
        r.solveThrottle = true;
        const auto t = Fdm::trimLevel(model(), r);
        INFO("xcg " << xcg);
        REQUIRE(t.converged);
        CHECK(t.throttle == Approx(thtl).margin(0.0005));
        CHECK(t.alpha_rad * RAD2DEG == Approx(alphaDeg).margin(0.005));
        CHECK(t.elevator_rad * RAD2DEG == Approx(elDeg).margin(0.005));
    }
}
