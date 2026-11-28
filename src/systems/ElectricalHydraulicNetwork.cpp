#include "systems/ElectricalHydraulicNetwork.hpp"
#include <cmath>
#include <algorithm>

namespace Systems::Subsystems {

ElectricalHydraulicNetwork::ElectricalHydraulicNetwork() noexcept {
    // Breakers: [0]=PitotHeat(25A), [1]=FuelBoost(15A), [2]=Sight(10A), [3]=Inverter(30A), etc.
    m_breakers[0] = {25.0, 0.0, 500.0, false};
    m_breakers[1] = {15.0, 0.0, 300.0, false};
    m_breakers[2] = {10.0, 0.0, 150.0, false};
    m_breakers[3] = {30.0, 0.0, 800.0, false};
}

void ElectricalHydraulicNetwork::step(
    double dt,
    double accessory_shaft_rpm,
    double dynamic_pressure_Pa,
    double alpha_rad,
    double beta_rad,
    const Core::Physics::ControlInputs& pilotCommanded
) noexcept {
    // 1. Electrical Bus Network
    bool generatorOnline = (accessory_shaft_rpm >= 2600.0);
    double totalLoadAmps = 42.0; // Base cockpit load
    m_breakers[0].step(dt, 18.5);
    m_breakers[1].step(dt, 11.2);
    m_breakers[2].step(dt, 4.5);
    m_breakers[3].step(dt, 22.0);

    if (generatorOnline) {
        m_state.main_dc_bus_volts = 28.4;
        m_state.emergency_bus_volts = 28.2;
        m_state.generator_load_amps = totalLoadAmps;
        m_state.battery_charge_Ah = std::min(40.0, m_state.battery_charge_Ah + (12.0 * dt / 3600.0));
    } else {
        m_state.generator_load_amps = 0.0;
        m_state.battery_charge_Ah = std::max(0.0, m_state.battery_charge_Ah - (totalLoadAmps * dt / 3600.0));
        double soc = m_state.battery_charge_Ah / 40.0;
        m_state.emergency_bus_volts = 17.5 + 6.8 * soc;
        m_state.main_dc_bus_volts = m_state.emergency_bus_volts;
    }

    // Static Inverter: 28V DC -> 115V AC 400Hz 3-phase
    if (!m_breakers[3].tripped && m_state.main_dc_bus_volts >= 19.0) {
        m_state.avionics_ac_bus_volts = 115.0 * std::clamp(m_state.main_dc_bus_volts / 24.0, 0.85, 1.0);
    } else {
        m_state.avionics_ac_bus_volts = 0.0;
    }

    // 2. Dual 3000 PSI Hydraulic System
    double pumpTargetPsi = std::clamp((accessory_shaft_rpm / 3400.0) * 3000.0, 0.0, 3050.0);
    double actuatorDemandFlow = (std::abs(pilotCommanded.elevator_rad - m_state.actual_elevator_rad)
                               + std::abs(pilotCommanded.aileron_rad - m_state.actual_aileron_rad)
                               + std::abs(pilotCommanded.rudder_rad - m_state.actual_rudder_rad)) * 180.0;

    m_state.hyd_pressure_A_psi += (dt / 0.25) * (pumpTargetPsi - actuatorDemandFlow - m_state.hyd_pressure_A_psi);
    m_state.hyd_pressure_B_psi += (dt / 0.28) * (pumpTargetPsi - actuatorDemandFlow * 0.8 - m_state.hyd_pressure_B_psi);

    double effectiveHydPsi = std::max(m_state.hyd_pressure_A_psi, m_state.hyd_pressure_B_psi);

    // Integrated servo-actuators: S&L F-16 model, first order with a 20.2 1/s bandwidth and
    // rate limits of 60 / 80 / 120 deg/s (elevator / aileron / rudder), position limits
    // +-25 / 21.5 / 30 deg. Available rate scales with hydraulic pressure above 500 psi.
    constexpr double ACTUATOR_BW = 20.2;
    constexpr double D2R = Core::Math::DEG2RAD;
    const double pressureAuthority = std::clamp((effectiveHydPsi - 500.0) / 2500.0, 0.0, 1.0);

    auto actuate = [&](double current, double target, double rateDegS, double limitDeg) noexcept {
        target = std::clamp(target, -limitDeg * D2R, limitDeg * D2R);
        const double maxRate = rateDegS * D2R * pressureAuthority;
        const double rate = std::clamp(ACTUATOR_BW * (target - current), -maxRate, maxRate);
        const double next = current + rate * dt;
        // Never step past the target (first-order lag is exact-stable for dt*BW < 1 anyway).
        return (target - current) * (target - next) < 0.0 ? target : next;
    };

    double targetElev = pilotCommanded.elevator_rad;
    double targetAil  = pilotCommanded.aileron_rad;
    double targetRud  = pilotCommanded.rudder_rad;

    // Aerodynamic hinge-moment blowback when hydraulic pressure drops below 1200 PSI
    if (effectiveHydPsi < 1200.0) {
        double blowbackFactor = (1.0 - effectiveHydPsi / 1200.0) * std::clamp(dynamic_pressure_Pa / 25000.0, 0.0, 1.0);
        targetElev = (1.0 - blowbackFactor) * targetElev + blowbackFactor * (-alpha_rad * 0.65);
        targetAil  = (1.0 - blowbackFactor) * targetAil;
        targetRud  = (1.0 - blowbackFactor) * targetRud  + blowbackFactor * (-beta_rad * 0.75);
    }

    m_state.actual_elevator_rad = actuate(m_state.actual_elevator_rad, targetElev, 60.0, 25.0);
    m_state.actual_aileron_rad  = actuate(m_state.actual_aileron_rad, targetAil, 80.0, 21.5);
    m_state.actual_rudder_rad   = actuate(m_state.actual_rudder_rad, targetRud, 120.0, 30.0);
}

} // namespace Systems::Subsystems

