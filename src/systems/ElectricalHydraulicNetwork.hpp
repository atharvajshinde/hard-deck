#pragma once
#include "core/RigidBody6DOF.hpp"
#include <array>
#include <cstdint>

namespace Systems::Subsystems {

struct ThermalCircuitBreaker {
    double rated_current_A{15.0};
    double thermal_energy_I2t{0.0};
    double trip_threshold_I2t{450.0};
    bool tripped{false};

    void step(double dt, double current_A) noexcept {
        if (tripped) return;
        double excess = current_A - rated_current_A;
        if (excess > 0.0) {
            thermal_energy_I2t += (excess * excess) * dt;
            if (thermal_energy_I2t >= trip_threshold_I2t) {
                tripped = true;
            }
        } else {
            thermal_energy_I2t = std::max(0.0, thermal_energy_I2t - 12.0 * dt);
        }
    }
};

struct ElectricalHydraulicState {
    double battery_charge_Ah{40.0};
    double emergency_bus_volts{24.2};
    double main_dc_bus_volts{28.4};
    double avionics_ac_bus_volts{115.0};
    double generator_load_amps{68.0};

    double hyd_pressure_A_psi{3000.0};
    double hyd_pressure_B_psi{3000.0};

    double actual_elevator_rad{0.0};
    double actual_aileron_rad{0.0};
    double actual_rudder_rad{0.0};
};

class ElectricalHydraulicNetwork {
public:
    ElectricalHydraulicNetwork() noexcept;

    void step(
        double dt,
        double accessory_shaft_rpm,
        double dynamic_pressure_Pa,
        double alpha_rad,
        double beta_rad,
        const Core::Physics::ControlInputs& pilotCommanded
    ) noexcept;

    [[nodiscard]] const ElectricalHydraulicState& getState() const noexcept { return m_state; }
    // Start with the surfaces already at these positions (trimmed start).
    void setSurfaces(double elevator_rad, double aileron_rad, double rudder_rad) noexcept {
        m_state.actual_elevator_rad = elevator_rad;
        m_state.actual_aileron_rad = aileron_rad;
        m_state.actual_rudder_rad = rudder_rad;
    }
    [[nodiscard]] bool isPitotBreakerClosed() const noexcept { return !m_breakers[0].tripped; }
    [[nodiscard]] bool isBoostPumpBreakerClosed() const noexcept { return !m_breakers[1].tripped; }

private:
    ElectricalHydraulicState m_state{};
    std::array<ThermalCircuitBreaker, 8> m_breakers{};
};

} // namespace Systems::Subsystems

