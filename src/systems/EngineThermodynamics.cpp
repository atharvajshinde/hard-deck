#include "systems/EngineThermodynamics.hpp"
#include "fdm/F100Engine.hpp"
#include <algorithm>
#include <cmath>

namespace Systems::Propulsion {
namespace {
// TSFC estimates for an F100-PW-200 class engine (public figures ~0.7-0.8 dry, ~2.0-2.6 wet
// lb/(lbf*h)). Converted to kg/(N*s): lb/(lbf*h) * 0.45359237 / 4.4482216 / 3600.
constexpr double LB_PER_LBF_H = 0.45359237 / 4.4482216152605 / 3600.0;
constexpr double TSFC_DRY = 0.76 * LB_PER_LBF_H;
constexpr double TSFC_AB_INCREMENT = 2.5 * LB_PER_LBF_H;  // on thrust above MIL
constexpr double IDLE_FUEL_FLOW_KGS = 0.13;               // ~1 000 lb/h ground idle
constexpr double STARTER_N2_PCT = 24.0;
constexpr double LIGHTOFF_N2_PCT = 18.0;
constexpr double N2_TAU_S = 0.6;  // core follows the power state with a short lag
} // namespace

EngineThermodynamics::EngineThermodynamics() noexcept { setSteadyState(0.0, 0.0, 0.0); }

void EngineThermodynamics::setSteadyState(double throttle, double altitude_m, double mach) noexcept {
    m_t = TurbofanTelemetry{};
    m_t.flameout = false;
    m_t.power_pct = Fdm::F100::commandedPower(std::clamp(throttle, 0.0, 1.0));
    m_t.n2_pct = IDLE_N2_PCT + (100.0 - IDLE_N2_PCT) * std::min(m_t.power_pct, 50.0) / 50.0;
    updateOutputs(altitude_m, mach, 288.15);
}

void EngineThermodynamics::setColdAndDark() noexcept {
    m_t = TurbofanTelemetry{};
    m_t.flameout = true;
    m_t.egt_celsius = 20.0;
}

void EngineThermodynamics::step(double dt, double throttle, bool fuelAvailable, bool starter,
                                const Core::Math::SimulationState& sim) noexcept {
    throttle = std::clamp(throttle, 0.0, 1.0);
    const double altitude = -sim.ned_position.z;

    if (!fuelAvailable) {
        m_t.flameout = true;
    } else if (m_t.flameout && starter && m_t.n2_pct > LIGHTOFF_N2_PCT) {
        m_t.flameout = false;
        m_t.power_pct = 0.0;
    }

    double targetN2 = 0.0;
    if (m_t.flameout) {
        m_t.power_pct = 0.0;
        targetN2 = starter ? STARTER_N2_PCT : sim.mach * 18.0;  // starter or windmill
    } else {
        // Power lag only once the core is up to idle (during the start it is held at idle).
        if (m_t.n2_pct >= IDLE_N2_PCT - 1.0) {
            const double cmd = Fdm::F100::commandedPower(throttle);
            m_t.power_pct = std::clamp(m_t.power_pct + dt * Fdm::F100::powerRate(m_t.power_pct, cmd), 0.0, 100.0);
        }
        targetN2 = IDLE_N2_PCT + (100.0 - IDLE_N2_PCT) * std::min(m_t.power_pct, 50.0) / 50.0;
    }
    const double tau = m_t.flameout ? 1.8 : (m_t.n2_pct < IDLE_N2_PCT - 1.0 ? 3.0 : N2_TAU_S);
    m_t.n2_pct += (dt / tau) * (targetN2 - m_t.n2_pct);

    updateOutputs(altitude, sim.mach, sim.ambient_temperature);
}

void EngineThermodynamics::updateOutputs(double altitude, double mach, double ambientT) noexcept {
    const double n2 = m_t.n2_pct / 100.0;
    m_t.rotor_momentum_kgm2s = ROTOR_H_KGM2S * n2;
    m_t.accessory_shaft_rpm = 5400.0 * n2;
    // Fan speed: ~60 % at idle core speed, 100 % at MIL.
    m_t.n1_pct = m_t.n2_pct <= IDLE_N2_PCT ? m_t.n2_pct * 60.0 / IDLE_N2_PCT
                                           : 60.0 + (m_t.n2_pct - IDLE_N2_PCT) * 40.0 / (100.0 - IDLE_N2_PCT);
    m_t.oil_psi = m_t.n2_pct > 5.0 ? 15.0 + 30.0 * n2 : 0.0;
    m_t.afterburner = !m_t.flameout && m_t.power_pct > Fdm::F100::POWER_MIL + 0.5;

    const double ramC = ambientT * (1.0 + 0.2 * mach * mach) - 273.15;
    if (m_t.flameout) {
        m_t.net_thrust_newtons = 0.0;
        m_t.fuel_flow_kgs = 0.0;
        m_t.nozzle_pct = 100.0 * std::min(1.0, n2 * 1.2);
        m_t.egt_celsius = ramC + (m_t.egt_celsius - ramC) * 0.995;  // cools toward ram temperature
        return;
    }
    // During the start the core is below idle: thrust and fuel flow ramp in with N2.
    const double spool = std::clamp((m_t.n2_pct - 20.0) / (IDLE_N2_PCT - 20.0), 0.0, 1.0);
    const double p = m_t.power_pct;
    m_t.net_thrust_newtons = spool * Fdm::F100::thrustN(p, altitude, mach);

    const double tMil = Fdm::F100::thrustN(Fdm::F100::POWER_MIL, altitude, mach);
    const double dry = p < Fdm::F100::POWER_MIL ? std::max(0.0, m_t.net_thrust_newtons) : tMil;
    const double wet = std::max(0.0, m_t.net_thrust_newtons - tMil) * (p > Fdm::F100::POWER_MIL ? 1.0 : 0.0);
    m_t.fuel_flow_kgs = spool * std::max(IDLE_FUEL_FLOW_KGS, TSFC_DRY * dry + TSFC_AB_INCREMENT * wet);

    const double milFrac = std::min(p, 50.0) / 50.0;
    const double abFrac = std::max(0.0, p - 50.0) / 50.0;
    // FTIT ~520 C at idle to ~935 C at MIL (F100 limit ~980 C); AB adds a little.
    m_t.egt_celsius = std::max(ramC, spool * (520.0 + 415.0 * milFrac + 25.0 * abFrac) + (1.0 - spool) * 300.0);
    // Convergent nozzle: open at idle, nearly closed at MIL, opens with AB.
    m_t.nozzle_pct = abFrac > 0.0 ? 10.0 + 90.0 * abFrac : 85.0 - 80.0 * milFrac;
}

} // namespace Systems::Propulsion
