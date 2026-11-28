// S&L F100 engine model (Stevens & Lewis App. A: TGEAR, PDOT, RTAU, THRUST) and the
// stateful engine built on it.
#include "fdm/F100Engine.hpp"
#include "systems/EngineThermodynamics.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
namespace F100 = Fdm::F100;

namespace {
constexpr double LBF = 4.4482216152605;
constexpr double FT = 0.3048;
} // namespace

TEST_CASE("F100 thrust reproduces S&L table nodes", "[engine]") {
    // Idle, MIL and max AB at table breakpoints (lbf): A(0,0), B(0,0), C(0,0), B(2,3), C(5,5).
    CHECK(F100::thrustN(0.0, 0.0, 0.0) == Approx(1060.0 * LBF));
    CHECK(F100::thrustN(50.0, 0.0, 0.0) == Approx(12680.0 * LBF));
    CHECK(F100::thrustN(100.0, 0.0, 0.0) == Approx(20000.0 * LBF));
    CHECK(F100::thrustN(50.0, 20000.0 * FT, 0.6) == Approx(7090.0 * LBF));
    CHECK(F100::thrustN(100.0, 50000.0 * FT, 1.0) == Approx(5057.0 * LBF));
    // Idle at high Mach is net drag (negative), as tabulated.
    CHECK(F100::thrustN(0.0, 0.0, 0.8) == Approx(-2700.0 * LBF));
    // Bilinear between nodes: midway in both axes is the mean of the four corners.
    CHECK(F100::thrustN(50.0, 5000.0 * FT, 0.1) ==
          Approx((12680.0 + 12680.0 + 9150.0 + 9150.0) / 4.0 * LBF));
    // Power interpolation: 25 % is halfway from idle to MIL.
    CHECK(F100::thrustN(25.0, 0.0, 0.0) == Approx((1060.0 + 12680.0) / 2.0 * LBF));
}

TEST_CASE("F100 throttle gearing and power lag follow S&L", "[engine]") {
    CHECK(F100::commandedPower(0.0) == 0.0);
    CHECK(F100::commandedPower(0.77) == Approx(64.94 * 0.77));
    CHECK(F100::commandedPower(1.0) == Approx(100.0));
    // Small dry change: 1/tau = 1.0.
    CHECK(F100::powerRate(10.0, 20.0) == Approx(10.0));
    // Large dry change (dp >= 50 is impossible dry; dp = 40 -> 1/tau = 1.9 - 0.036*40).
    CHECK(F100::powerRate(0.0, 40.0) == Approx((1.9 - 0.036 * 40.0) * 40.0));
    // Selecting AB from below MIL: drive toward 60 % with the RTAU rate.
    CHECK(F100::powerRate(30.0, 100.0) == Approx((1.9 - 0.036 * 30.0) * 30.0));
    // In AB: 5 1/s toward the command. Cancelling AB: 5 1/s toward 40 %.
    CHECK(F100::powerRate(60.0, 100.0) == Approx(5.0 * 40.0));
    CHECK(F100::powerRate(80.0, 20.0) == Approx(5.0 * (40.0 - 80.0)));
}

TEST_CASE("Engine spools to max AB, burns fuel faster in AB, and reports gauges", "[engine]") {
    Systems::Propulsion::EngineThermodynamics e;
    Core::Math::SimulationState s{};
    s.ned_position.z = -3000.0;
    s.mach = 0.5;
    s.ambient_temperature = 268.7;
    s.g_load = 1.0;
    e.setSteadyState(0.5, 3000.0, 0.5);
    const double ffDry = e.getTelemetry().fuel_flow_kgs;
    CHECK_FALSE(e.getTelemetry().afterburner);
    for (int i = 0; i < 120 * 10; ++i) e.step(1.0 / 120.0, 1.0, true, false, s);
    const auto& t = e.getTelemetry();
    CHECK(t.power_pct == Approx(100.0).margin(0.5));
    CHECK(t.afterburner);
    CHECK(t.net_thrust_newtons == Approx(F100::thrustN(t.power_pct, 3000.0, 0.5)));
    CHECK(t.fuel_flow_kgs > 3.0 * ffDry);
    CHECK(t.n2_pct == Approx(100.0).margin(0.5));
    CHECK(t.nozzle_pct > 90.0);
}

TEST_CASE("Engine flames out without fuel and relights on the starter", "[engine]") {
    Systems::Propulsion::EngineThermodynamics e;
    Core::Math::SimulationState s{};
    s.ambient_temperature = 288.15;
    s.g_load = 1.0;
    e.setColdAndDark();
    for (int i = 0; i < 120 * 30; ++i) e.step(1.0 / 120.0, 0.0, true, true, s);
    CHECK_FALSE(e.getTelemetry().flameout);
    CHECK(e.getTelemetry().n2_pct > 60.0);
    for (int i = 0; i < 120; ++i) e.step(1.0 / 120.0, 0.5, false, false, s);
    CHECK(e.getTelemetry().flameout);
    CHECK(e.getTelemetry().net_thrust_newtons == 0.0);
}
