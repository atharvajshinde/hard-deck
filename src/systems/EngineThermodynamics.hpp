#pragma once
// F100-class afterburning turbofan: Stevens & Lewis thrust tables and power lag (fdm/F100Engine),
// plus a start/flameout model and the cockpit-facing gauges derived from power and TSFC.
#include "core/MathTypes.hpp"

namespace Systems::Propulsion {

struct TurbofanTelemetry {
    double power_pct{0.0};        // S&L power state: 0 idle, 50 MIL, 100 max AB
    double n1_pct{0.0};           // fan
    double n2_pct{0.0};           // core (the F-16 RPM gauge)
    double egt_celsius{0.0};      // FTIT
    double nozzle_pct{0.0};       // 0 = closed, 100 = fully open
    double oil_psi{0.0};
    double fuel_flow_kgs{0.0};
    double net_thrust_newtons{0.0};
    double rotor_momentum_kgm2s{0.0};
    double accessory_shaft_rpm{0.0};
    bool afterburner{false};
    bool flameout{true};
};

class EngineThermodynamics {
public:
    // Rotor angular momentum at 100 % N2: S&L HX = 160 slug*ft^2/s.
    static constexpr double ROTOR_H_KGM2S = 160.0 * 1.35581795;
    static constexpr double IDLE_N2_PCT = 70.0;

    EngineThermodynamics() noexcept;

    void step(double dt, double throttle_lever_norm, bool fuel_available, bool starter_engaged,
              const Core::Math::SimulationState& sim) noexcept;

    // Running engine at steady power for this throttle (used by trim at reset).
    void setSteadyState(double throttle, double altitude_m, double mach) noexcept;
    void setColdAndDark() noexcept;

    [[nodiscard]] const TurbofanTelemetry& getTelemetry() const noexcept { return m_t; }

private:
    void updateOutputs(double altitude_m, double mach, double ambientT_K) noexcept;
    TurbofanTelemetry m_t{};
};

} // namespace Systems::Propulsion
