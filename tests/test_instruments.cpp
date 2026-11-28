#include "core/Atmosphere.hpp"
#include "systems/AirData.hpp"
#include "systems/PhysicalInstruments.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using Catch::Matchers::WithinRel;
using Catch::Matchers::WithinAbs;
namespace Math = Core::Math;

namespace {
Math::SimulationState cruiseState(double alt_m, double tas_ms) {
    const auto atmo = Core::Environment::StandardAtmosphere1976::evaluate(alt_m);
    Math::SimulationState s{};
    s.ned_position = Math::Vec3{0.0, 0.0, -alt_m};
    s.body_velocity = Math::Vec3{tas_ms, 0.0, 0.0};
    s.tas = tas_ms;
    s.mach = tas_ms / atmo.speed_of_sound_ms;
    s.ambient_pressure = atmo.pressure_Pa;
    s.ambient_temperature = atmo.temperature_K;
    s.ambient_density = atmo.density_kgm3;
    s.dynamic_viscosity = atmo.dynamic_viscosity;
    s.dynamic_pressure = 0.5 * atmo.density_kgm3 * tas_ms * tas_ms;
    return s;
}
} // namespace

TEST_CASE("Pitot-static lines settle to port pressures within a second", "[instruments]") {
    const auto sim = cruiseState(3500.0, 185.0);
    Systems::Avionics::PitotStaticSystem ps{};
    for (int i = 0; i < 60; ++i) ps.step(1.0 / 60.0, sim, true);

    CHECK_THAT(ps.static_case_pressure_Pa, WithinRel(sim.ambient_pressure, 1e-3));
    const double pt = Systems::AirData::pitotTotalPressure(sim.ambient_pressure, sim.mach);
    CHECK_THAT(ps.pitot_case_pressure_Pa, WithinRel(pt, 1e-3));
}

TEST_CASE("Pitot-static lag is not instantaneous", "[instruments]") {
    const auto sim = cruiseState(3500.0, 185.0);
    Systems::Avionics::PitotStaticSystem ps{};
    ps.step(1.0 / 240.0, sim, true);
    // After one 4 ms step the static case must not have fully vented from sea-level pressure.
    CHECK(ps.static_case_pressure_Pa > sim.ambient_pressure + 1000.0);
}
