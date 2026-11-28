#include "core/Atmosphere.hpp"
#include <cmath>
#include <algorithm>

namespace Core::Environment {

AtmosphericState StandardAtmosphere1976::evaluate(double geometricAltitude_m) noexcept {
    // Convert geometric altitude to geopotential altitude h
    double h = std::clamp(
        (EARTH_RADIUS_M * geometricAltitude_m) / (EARTH_RADIUS_M + geometricAltitude_m),
        -500.0, H_MAX
    );

    AtmosphericState state{};

    if (h <= H_TROP) {
        state.temperature_K = T0 + L_TROP * h;
        constexpr double exponent = -G0 / (R_GAS * L_TROP);
        state.pressure_Pa = P0 * std::pow(state.temperature_K / T0, exponent);
    } else if (h <= H_STRAT2) {
        state.temperature_K = T_STRAT;
        state.pressure_Pa = P_11 * std::exp((-G0 * (h - H_TROP)) / (R_GAS * T_STRAT));
    } else {
        state.temperature_K = T_STRAT + L_STRAT2 * (h - H_STRAT2);
        state.pressure_Pa = P_20 * std::pow(state.temperature_K / T_STRAT, -G0 / (R_GAS * L_STRAT2));
    }

    state.density_kgm3 = state.pressure_Pa / (R_GAS * state.temperature_K);
    state.speed_of_sound_ms = std::sqrt(GAMMA * R_GAS * state.temperature_K);

    // Sutherland's Law for Dynamic Viscosity
    double tRatio = state.temperature_K / T0;
    state.dynamic_viscosity = MU0 * std::pow(tRatio, 1.5) * ((T0 + S_U) / (state.temperature_K + S_U));

    return state;
}

} // namespace Core::Environment

