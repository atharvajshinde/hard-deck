#pragma once
#include <algorithm>
#include <cmath>

/**
 * Air-data relations for a pitot-static system (gamma = 1.4).
 * References: ISA sea-level constants; St Venant (isentropic) and Rayleigh pitot formulas.
 */
namespace Systems::AirData {

inline constexpr double P0_SL = 101325.0;   // Sea-level standard pressure (Pa)
inline constexpr double A0_SL = 340.294;    // Sea-level standard speed of sound (m/s)

// Total pressure sensed by a pitot tube at free-stream static pressure p and Mach M.
// Subsonic: isentropic stagnation. Supersonic: Rayleigh pitot (normal shock ahead of the probe).
[[nodiscard]] inline double pitotTotalPressure(double p_static, double mach) noexcept {
    const double m = std::max(0.0, mach);
    if (m <= 1.0) {
        return p_static * std::pow(1.0 + 0.2 * m * m, 3.5);
    }
    const double m2 = m * m;
    return p_static * 166.9215801 * std::pow(m, 7.0) / std::pow(7.0 * m2 - 1.0, 2.5);
}

// Calibrated airspeed (m/s) from impact pressure qc = pt - ps.
// Subsonic CAS uses St Venant; CAS above a0 inverts the Rayleigh formula by fixed-point iteration.
[[nodiscard]] inline double casFromImpactPressure(double qc) noexcept {
    const double ratio = std::max(0.0, qc) / P0_SL;
    if (ratio <= 0.8929298) { // qc/p0 at CAS == a0
        return A0_SL * std::sqrt(5.0 * (std::pow(ratio + 1.0, 2.0 / 7.0) - 1.0));
    }
    double v = 1.0; // CAS / a0
    for (int i = 0; i < 20; ++i) {
        v = 0.8812848 * std::sqrt((ratio + 1.0) * std::pow(1.0 - 1.0 / (7.0 * v * v), 2.5));
    }
    return A0_SL * v;
}

// Mach number from impact pressure and static pressure (inverse of pitotTotalPressure).
[[nodiscard]] inline double machFromPressures(double qc, double p_static) noexcept {
    const double ratio = std::max(0.0, qc) / std::max(1.0, p_static);
    if (ratio <= 0.8929298) {
        return std::sqrt(5.0 * (std::pow(ratio + 1.0, 2.0 / 7.0) - 1.0));
    }
    double m = 1.0;
    for (int i = 0; i < 20; ++i) {
        m = 0.8812848 * std::sqrt((ratio + 1.0) * std::pow(1.0 - 1.0 / (7.0 * m * m), 2.5));
    }
    return m;
}

} // namespace Systems::AirData
