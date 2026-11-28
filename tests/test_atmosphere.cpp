#include "core/Atmosphere.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using Catch::Matchers::WithinRel;
using Core::Environment::StandardAtmosphere1976;

namespace {
struct IsaRow {
    double geometricAlt_m;
    double T_K;
    double p_Pa;
    double rho;
};

// U.S. Standard Atmosphere 1976, tabulated at geometric altitude.
constexpr IsaRow kIsa1976[] = {
    {0.0,     288.150, 101325.0, 1.22500},
    {5000.0,  255.676,  54048.0, 0.736429},
    {11000.0, 216.774,  22699.9, 0.364801},
    {15000.0, 216.650,  12111.0, 0.194755},
    {20000.0, 216.650,   5529.3, 0.0889097},
    {30000.0, 226.509,   1197.0, 0.0184101},
};
} // namespace

TEST_CASE("ISA 1976 matches reference table within 0.1%", "[atmosphere]") {
    for (const auto& row : kIsa1976) {
        INFO("altitude " << row.geometricAlt_m << " m");
        const auto s = StandardAtmosphere1976::evaluate(row.geometricAlt_m);
        CHECK_THAT(s.temperature_K, WithinRel(row.T_K, 1e-3));
        CHECK_THAT(s.pressure_Pa, WithinRel(row.p_Pa, 1e-3));
        CHECK_THAT(s.density_kgm3, WithinRel(row.rho, 1e-3));
    }
}

TEST_CASE("Speed of sound at sea level is 340.294 m/s", "[atmosphere]") {
    CHECK_THAT(StandardAtmosphere1976::evaluate(0.0).speed_of_sound_ms, WithinRel(340.294, 1e-4));
}

TEST_CASE("Atmosphere is continuous across layer boundaries", "[atmosphere]") {
    for (double hGeometric : {11019.13, 20063.1}) { // 11 km and 20 km geopotential
        const auto below = StandardAtmosphere1976::evaluate(hGeometric - 0.5);
        const auto above = StandardAtmosphere1976::evaluate(hGeometric + 0.5);
        CHECK_THAT(above.pressure_Pa, WithinRel(below.pressure_Pa, 1e-3));
        CHECK_THAT(above.temperature_K, WithinRel(below.temperature_K, 1e-4));
    }
}
