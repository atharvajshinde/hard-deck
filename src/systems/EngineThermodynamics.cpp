#include "systems/EngineThermodynamics.hpp"
#include <cmath>
#include <algorithm>

namespace Systems::Propulsion {

void EngineThermodynamics::step(
    double dt,
    double throttle_lever_norm,
    bool boost_pump_powered,
    bool starter_engaged,
    const Core::Math::SimulationState& sim
) noexcept {
    double clampedThrottle = std::clamp(throttle_lever_norm, 0.0, 1.0);

    // Check fuel starvation or negative-G fuel interruption without boost pump
    bool fuelAvailable = (m_telemetry.fuel_remaining_kg > 1.0) && (boost_pump_powered || sim.g_load > 0.1);
    if (!fuelAvailable) {
        m_telemetry.flameout = true;
    } else if (starter_engaged && m_telemetry.n2_pct > 18.0) {
        m_telemetry.flameout = false;
    }

    // Target N2 and N1 spool speeds with non-linear spool inertia lag
    double targetN2 = m_telemetry.flameout ? (starter_engaged ? 24.0 : (sim.mach * 18.0))
                                           : (60.0 + 40.0 * std::pow(clampedThrottle, 0.82));
    double tauN2 = (targetN2 > m_telemetry.n2_pct) ? 1.85 : 1.15;
    m_telemetry.n2_pct += (dt / tauN2) * (targetN2 - m_telemetry.n2_pct);

    double targetN1 = m_telemetry.flameout ? (sim.mach * 14.0)
                                           : (28.0 + 72.0 * std::pow(clampedThrottle, 1.05));
    double tauN1 = (targetN1 > m_telemetry.n1_pct) ? 2.40 : 1.60;
    m_telemetry.n1_pct += (dt / tauN1) * (targetN1 - m_telemetry.n1_pct);

    // Compressor ratio & Exhaust Gas Temperature
    double ramTempRise = sim.ambient_temperature * (1.0 + 0.2 * sim.mach * sim.mach) - 273.15;
    double combustionTemp = m_telemetry.flameout ? 0.0 : (295.0 + 435.0 * std::pow(m_telemetry.n1_pct / 100.0, 1.7));
    m_telemetry.egt_celsius = ramTempRise + combustionTemp;

    // Thrust computation corrected for density ratio & Mach ram recovery
    constexpr double MAX_STATIC_THRUST_N = 54000.0;
    double sigmaDensity = sim.ambient_density / 1.225;
    double machRecovery = 1.0 + 0.32 * sim.mach - 0.12 * sim.mach * sim.mach;
    double spoolFactor  = std::pow(std::clamp(m_telemetry.n1_pct / 100.0, 0.0, 1.1), 2.35);

    m_telemetry.net_thrust_newtons = m_telemetry.flameout
        ? 0.0
        : MAX_STATIC_THRUST_N * sigmaDensity * machRecovery * spoolFactor;

    // Specific fuel consumption
    m_telemetry.fuel_flow_kgs = m_telemetry.flameout
        ? 0.0
        : 0.14 + 0.92 * spoolFactor * sigmaDensity;
    m_telemetry.fuel_remaining_kg = std::max(0.0, m_telemetry.fuel_remaining_kg - m_telemetry.fuel_flow_kgs * dt);

    m_telemetry.rotor_momentum_kgm2s = 215.0 * (m_telemetry.n2_pct / 100.0);
    m_telemetry.accessory_shaft_rpm  = 5400.0 * (m_telemetry.n2_pct / 100.0);
}

} // namespace Systems::Propulsion

