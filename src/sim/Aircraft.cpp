#include "sim/Aircraft.hpp"
#include <algorithm>
#include <cmath>

namespace Sim {

using Core::Math::SimulationState;

SurfaceCommand Flcs::compute(const PilotInputFrame& in, const SimulationState& s) noexcept {
    const double stickPitchTarget = std::clamp(in.stickPitch, -1.0, 1.0) * STICK_PITCH_FULL_RAD;
    const double stickRollTarget  = std::clamp(in.stickRoll,  -1.0, 1.0) * STICK_ROLL_FULL_RAD;
    const double targetRud        = std::clamp(in.rudder,     -1.0, 1.0) * RUDDER_FULL_RAD;
    const double pitchTrim        = in.pitchTrim;

    const Core::Math::Vec3 euler = s.attitude.toEulerAngles();
    const double rollAngle = euler.x;
    const double pitchAngle = euler.y;
    const double p = s.angular_velocity.x;
    const double q = s.angular_velocity.y;
    const double r = s.angular_velocity.z;

    SurfaceCommand c{};
    if (in.has(Buttons::AutoLevel)) {
        // Recover straight and level flight
        const double p_target = std::clamp(-rollAngle * 3.5, -2.0, 2.0);
        c.aileron_rad = std::clamp((p_target - p) * 0.28, -0.38, 0.38);
        const double q_target = std::clamp((0.025 - pitchAngle) * 2.5, -0.8, 0.8);
        c.elevator_rad = std::clamp(-(q_target - q) * 0.30 + pitchTrim, -0.42, 0.42);
        // Yaw-rate term is +r: Cndr < 0, so +rudder gives -N; +k*r opposes r (damps).
        // M0 had -r here, which pumped the dutch roll unstable.
        c.rudder_rad = std::clamp(-1.2 * s.beta + 0.35 * r, -0.35, 0.35);
    } else if (in.has(Buttons::SasOn)) {
        // Roll: rate damper + bank hold near wings-level
        if (std::abs(stickRollTarget) < 0.02) {
            const double bankRestore = (std::abs(rollAngle) < 0.18) ? (-0.35 * rollAngle) : 0.0;
            c.aileron_rad = std::clamp(-0.28 * p + bankRestore, -0.38, 0.38);
        } else {
            const double p_cmd = stickRollTarget * 2.8;
            c.aileron_rad = std::clamp(stickRollTarget * 0.32 + (p_cmd - p) * 0.14, -0.38, 0.38);
        }
        // Pitch: 1 g (bank-compensated) hold + pitch-rate damper
        if (std::abs(stickPitchTarget) < 0.02) {
            const double targetG = 1.0 / std::max(0.35, std::cos(rollAngle));
            const double gComp = std::clamp((s.g_load - targetG) * 0.07, -0.16, 0.16);
            c.elevator_rad = std::clamp(pitchTrim + gComp + 0.30 * q, -0.42, 0.42);
        } else {
            const double q_cmd = -stickPitchTarget * 0.70;
            c.elevator_rad = std::clamp(stickPitchTarget * 0.38 - (q_cmd - q) * 0.22 + pitchTrim, -0.42, 0.42);
        }
        // Yaw: turn coordination + yaw damper (sign of the r term: see auto-level above)
        const double r_coord = (Core::Math::G0 * std::sin(rollAngle)) / std::max(50.0, s.tas);
        c.rudder_rad = std::clamp(targetRud * 0.38 - 1.25 * s.beta + 0.45 * (r - r_coord), -0.42, 0.42);
    } else {
        // Direct (SAS off)
        c.elevator_rad = std::clamp(stickPitchTarget + pitchTrim, -0.42, 0.42);
        c.aileron_rad  = std::clamp(stickRollTarget, -0.38, 0.38);
        c.rudder_rad   = std::clamp(targetRud, -0.42, 0.42);
    }
    return c;
}

void ActuatorLag::step(double dt, const SurfaceCommand& cmd) noexcept {
    const double k = std::clamp(RATE_PER_S * dt, 0.0, 1.0);
    out.elevator_rad += (cmd.elevator_rad - out.elevator_rad) * k;
    out.aileron_rad  += (cmd.aileron_rad  - out.aileron_rad)  * k;
    out.rudder_rad   += (cmd.rudder_rad   - out.rudder_rad)   * k;
}

void Aircraft::reset(const SimConfig& cfg) noexcept {
    m_fdm = Core::Physics::RigidBody6DOF{};
    m_engine = Systems::Propulsion::EngineThermodynamics{};
    m_elecHyd = Systems::Subsystems::ElectricalHydraulicNetwork{};
    m_instruments = Systems::Avionics::PhysicalInstrumentCluster{};
    m_servo = ActuatorLag{};
    m_starterEngaged = false;
    damage = DamageState{};
    stores = WeaponStores{};

    m_fdm.reset(cfg.altitude_m, cfg.tas_ms);
    m_engine.setInitialFuel(cfg.fuel_kg);
    if (cfg.coldAndDark != 0) {
        m_engine.setColdAndDark();
        m_instruments.setTumbled(true);
    }
    m_instruments.setPitotHeat(cfg.pitotHeat != 0);
    m_instruments.adjustKollsman(cfg.qnh_pa - 101325.0);
}

void Aircraft::step(double dt, const PilotInputFrame& in, const Core::Math::Vec3& windNED,
                    double gunRecoilN) noexcept {
    const SimulationState pre = m_fdm.getState();

    // 1. Flight control laws on the true state, then servo lag
    m_servo.step(dt, Flcs::compute(in, pre));

    Core::Physics::ControlInputs controls{};
    controls.elevator_rad = m_servo.out.elevator_rad;
    controls.aileron_rad  = m_servo.out.aileron_rad;
    controls.rudder_rad   = m_servo.out.rudder_rad;
    controls.throttle_norm = std::clamp(in.throttle, 0.0, 1.0);

    // 2. Engine (jet fuel starter toggles; cuts out once self-sustaining)
    if (in.has(Buttons::StarterToggle)) {
        m_starterEngaged = !m_starterEngaged;
    }
    m_engine.step(dt, controls.throttle_norm, m_elecHyd.isBoostPumpBreakerClosed(), m_starterEngaged, pre);
    const auto& eng = m_engine.getTelemetry();
    if (m_starterEngaged && !eng.flameout && eng.n2_pct > STARTER_CUTOUT_N2_PCT) {
        m_starterEngaged = false;
    }

    // 3. Electrics / hydraulics, which also run the surface actuators
    m_elecHyd.step(dt, eng.accessory_shaft_rpm, pre.dynamic_pressure, pre.alpha, pre.beta, controls);
    const auto& eh = m_elecHyd.getState();

    // 4. Airframe
    Core::Physics::ControlInputs fdmIn = controls;
    fdmIn.elevator_rad = eh.actual_elevator_rad;
    fdmIn.aileron_rad  = eh.actual_aileron_rad;
    fdmIn.rudder_rad   = eh.actual_rudder_rad;
    fdmIn.thrust_newtons = std::max(0.0, eng.net_thrust_newtons - gunRecoilN);
    fdmIn.engine_angular_momentum = eng.rotor_momentum_kgm2s;
    const double hdt = dt / static_cast<double>(PHYSICS_SUBSTEPS);
    for (int k = 0; k < PHYSICS_SUBSTEPS; ++k) {
        m_fdm.stepRK4(hdt, fdmIn, windNED);
    }

    // 5. Instruments
    m_instruments.pullHorizonCageKnob(in.has(Buttons::CageKnob));
    m_instruments.step(dt, m_fdm.getState(), eng.n1_pct, eng.n2_pct, eng.egt_celsius, eng.fuel_remaining_kg,
                       eh.hyd_pressure_A_psi, eh.hyd_pressure_B_psi, eh.main_dc_bus_volts,
                       eh.avionics_ac_bus_volts);
}

AircraftTelemetry Aircraft::telemetry() const noexcept {
    const auto& eng = m_engine.getTelemetry();
    const auto& eh = m_elecHyd.getState();
    AircraftTelemetry t{};
    t.n1_pct = eng.n1_pct;
    t.n2_pct = eng.n2_pct;
    t.egt_c = eng.egt_celsius;
    t.fuel_kg = eng.fuel_remaining_kg;
    t.hyd_a_psi = eh.hyd_pressure_A_psi;
    t.hyd_b_psi = eh.hyd_pressure_B_psi;
    t.dc_volts = eh.main_dc_bus_volts;
    t.elev_rad = eh.actual_elevator_rad;
    t.ail_rad = eh.actual_aileron_rad;
    t.rud_rad = eh.actual_rudder_rad;
    t.starterEngaged = m_starterEngaged;
    return t;
}

} // namespace Sim
