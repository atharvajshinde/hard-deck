#pragma once
#include <cstdint>

namespace Core::Environment {

struct AtmosphericState {
    double temperature_K{288.15};       // K
    double pressure_Pa{101325.0};       // Pa
    double density_kgm3{1.225};         // kg/m^3
    double speed_of_sound_ms{340.294};  // m/s
    double dynamic_viscosity{1.7894e-5};// kg/(m*s)
};

class StandardAtmosphere1976 {
public:
    static constexpr double T0     = 288.15;      // Sea level standard temperature (K)
    static constexpr double P0     = 101325.0;    // Sea level standard pressure (Pa)
    static constexpr double L_TROP = -0.0065;     // Troposphere lapse rate (K/m)
    static constexpr double R_GAS  = 287.05287;   // Specific gas constant for dry air (J/(kg*K))
    static constexpr double G0     = 9.80665;     // Standard gravity (m/s^2)
    static constexpr double GAMMA  = 1.4;         // Adiabatic index
    static constexpr double MU0    = 1.7894e-5;   // Reference viscosity (kg/(m*s))
    static constexpr double S_U    = 110.4;       // Sutherland constant (K)
    static constexpr double H_TROP = 11000.0;     // Tropopause geopotential altitude (m)
    static constexpr double T_STRAT= 216.65;      // Lower stratosphere temperature (K)
    static constexpr double P_11   = 22632.06;    // Pressure at 11,000 m (Pa)
    static constexpr double H_STRAT2 = 20000.0;   // Base of 2nd stratospheric layer, geopotential (m)
    static constexpr double L_STRAT2 = 0.001;     // Lapse rate 20-32 km (K/m)
    static constexpr double P_20   = 5474.889;    // Pressure at 20,000 m geopotential (Pa)
    static constexpr double H_MAX  = 32000.0;     // Model ceiling, geopotential (m); clamped above
    static constexpr double EARTH_RADIUS_M = 6356766.0; // Effective radius for geopotential conversion

    // Valid from -500 m to 32 km geopotential (≈32.2 km geometric); altitudes outside are clamped.
    [[nodiscard]] static AtmosphericState evaluate(double geometricAltitude_m) noexcept;
};

} // namespace Core::Environment

