#pragma once
#include "core/MathTypes.hpp"

namespace Systems::Propulsion {

struct TurbofanTelemetry {
    double n1_pct{62.0};
    double n2_pct{78.0};
    double egt_celsius{440.0};
    double fuel_flow_kgs{0.38};
    double fuel_remaining_kg{2450.0};
    double net_thrust_newtons{24500.0};
    double rotor_momentum_kgm2s{165.0};
    double accessory_shaft_rpm{4200.0};
    bool flameout{false};
};

class EngineThermodynamics {
public:
    EngineThermodynamics() noexcept = default;

    void step(
        double dt,
        double throttle_lever_norm,
        bool boost_pump_powered,
        bool starter_engaged,
        const Core::Math::SimulationState& sim
    ) noexcept;

    void setInitialFuel(double fuel_kg) noexcept { m_telemetry.fuel_remaining_kg = fuel_kg; }
    void setColdAndDark() noexcept {
        m_telemetry.n1_pct = 0.0;
        m_telemetry.n2_pct = 0.0;
        m_telemetry.egt_celsius = 20.0;
        m_telemetry.net_thrust_newtons = 0.0;
        m_telemetry.rotor_momentum_kgm2s = 0.0;
        m_telemetry.accessory_shaft_rpm = 0.0;
        m_telemetry.flameout = true;
    }

    [[nodiscard]] const TurbofanTelemetry& getTelemetry() const noexcept { return m_telemetry; }

private:
    TurbofanTelemetry m_telemetry{};
};

} // namespace Systems::Propulsion

