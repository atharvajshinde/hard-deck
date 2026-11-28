#include "systems/PhysicalInstruments.hpp"
#include "systems/AirData.hpp"
#include <cmath>
#include <algorithm>

namespace Systems::Avionics {

void SecondOrderNeedle::step(double dt, double vibTorque, const Math::Vec3& bodySpecificForce) noexcept {
    double gTorque = unbalance_mr * bodySpecificForce.dot(transverse_axis);
    double totalTorque = vibTorque + gTorque - damping_c * omega_rads - spring_k * (theta_rad - target_rad);
    double alpha_accel = totalTorque / inertia_J;

    omega_rads += alpha_accel * dt;
    theta_rad  += omega_rads * dt;
}

void PitotStaticSystem::step(double dt, const Math::SimulationState& sim, bool pitotPowerAvailable) noexcept {
    // Check icing condition: Pitot heat off or unpowered below 0 C in moisture
    if ((!pitot_heat_enabled || !pitotPowerAvailable) && sim.ambient_temperature < 273.15 && moisture_present) {
        pitot_tube_iced = true;
    } else if (pitot_heat_enabled && pitotPowerAvailable) {
        pitot_tube_iced = false;
    }

    // Isentropic stagnation pressure subsonic, Rayleigh pitot (normal shock) supersonic
    double portTotalPressure = AirData::pitotTotalPressure(sim.ambient_pressure, sim.mach);

    // Static port position error as a function of AoA and Sideslip
    double c_pos = -0.035 * std::sin(2.0 * sim.alpha) + 0.02 * (sim.beta * sim.beta);
    double portStaticPressure = sim.ambient_pressure + sim.dynamic_pressure * c_pos;

    // Poiseuille capillary line: volumetric flow Q = pi d^4 dP / (128 mu L). For an isothermal
    // case of volume V the pressure rate is dp/dt = (p / V) Q, i.e. first-order with
    // k = p pi d^4 / (128 mu L V)  [1/s]  (tau ~ 15-25 ms at sea level .. 3.5 km).
    constexpr double D_TUBE = 0.0042; // 4.2 mm inner diameter
    constexpr double L_TUBE = 3.8;    // 3.8 m tube length
    constexpr double V_CASE = 1.8e-4; // 180 cm^3 instrument case volume
    double d4 = D_TUBE * D_TUBE * D_TUBE * D_TUBE;
    double lineRate = sim.ambient_pressure * (Math::PI * d4)
                    / (128.0 * sim.dynamic_viscosity * L_TUBE * V_CASE);
    double alphaLine = 1.0 - std::exp(-lineRate * dt); // exact discretisation, stable for any dt

    if (!pitot_tube_iced) {
        pitot_case_pressure_Pa += alphaLine * (portTotalPressure - pitot_case_pressure_Pa);
    }
    static_case_pressure_Pa += alphaLine * (portStaticPressure - static_case_pressure_Pa);

    // VSI metering capillary leak with calibrated 1.5s time constant
    constexpr double TAU_VSI = 1.5;
    vsi_chamber_pressure_Pa += (dt / TAU_VSI) * (static_case_pressure_Pa - vsi_chamber_pressure_Pa);
}

void GyroHorizonState::step(double dt, const Math::SimulationState& sim, double latitude_rad) noexcept {
    // Gyro wheel spins up/down based on vacuum pump suction (normal 4.5 - 5.0 inHg)
    double targetRpm = std::clamp((vacuum_suction_inHg / 4.8) * 20000.0, 0.0, 22000.0);
    rotor_rpm += (dt / 12.0) * (targetRpm - rotor_rpm);

    Math::Vec3 euler = sim.attitude.toEulerAngles();

    if (cage_knob_pulled) {
        tumbled = false;
        drift_roll_rad  *= std::exp(-dt * 8.0);
        drift_pitch_rad *= std::exp(-dt * 8.0);
        indicated_roll_rad  = euler.x;
        indicated_pitch_rad = euler.y;
        return;
    }

    // Mechanical outer pitch gimbal stops at +/- 85 degrees
    constexpr double GIMBAL_LIMIT_RAD = 85.0 * Math::DEG2RAD;
    if (std::abs(euler.y) > GIMBAL_LIMIT_RAD || rotor_rpm < 6000.0) {
        tumbled = true;
    }

    // Earth rotation drift (15 deg/hr * sin(lat)) + transport wander + low-vacuum precession
    constexpr double OMEGA_EARTH = 7.2921159e-5;
    double suctionDeficit = std::max(0.0, (4.0 - vacuum_suction_inHg) * 0.015);
    drift_roll_rad  += (OMEGA_EARTH * std::sin(latitude_rad) + suctionDeficit) * dt;
    drift_pitch_rad += (OMEGA_EARTH * std::cos(latitude_rad) * 0.25 + suctionDeficit * 0.7) * dt;

    if (tumbled) {
        // Chaotic gimbal precession until manually caged
        drift_roll_rad  += 1.85 * std::sin(sim.sim_time * 3.7) * dt;
        drift_pitch_rad += 1.40 * std::cos(sim.sim_time * 2.9) * dt;
    }

    indicated_roll_rad  = euler.x + drift_roll_rad;
    indicated_pitch_rad = std::clamp(euler.y + drift_pitch_rad, -GIMBAL_LIMIT_RAD, GIMBAL_LIMIT_RAD);
}

void TurnAndSlipState::step(double dt, const Math::SimulationState& sim, bool dcBusPowered) noexcept {
    // 30-degree canted rate gyro senses both yaw rate r and roll rate p
    constexpr double CANT_RAD = 30.0 * Math::DEG2RAD;
    constexpr double K_GYRO = 4.2;
    double sensedRate = dcBusPowered
        ? K_GYRO * (sim.angular_velocity.z * std::cos(CANT_RAD) + sim.angular_velocity.x * std::sin(CANT_RAD))
        : 0.0;
    turn_rate_needle_rad += (dt / 0.18) * (std::clamp(sensedRate, -0.75, 0.75) - turn_rate_needle_rad);

    // Liquid-damped inclinometer ball inside curved glass tube
    constexpr double ZETA = 0.82;
    constexpr double OMEGA_N = 9.5;
    // The ball only feels lateral *specific force* (gravity acts on ball and airframe alike),
    // so its driving acceleration relative to the tube is -f_y. In a coordinated turn f_y = 0.
    double drivingAccel = -sim.accelerations.y;
    double ballAccel = drivingAccel - 2.0 * ZETA * OMEGA_N * slip_ball_vel_ms - (OMEGA_N * OMEGA_N) * slip_ball_pos_m;

    slip_ball_vel_ms += ballAccel * dt;
    slip_ball_pos_m  = std::clamp(slip_ball_pos_m + slip_ball_vel_ms * dt, -0.035, 0.035);
}

PhysicalInstrumentCluster::PhysicalInstrumentCluster() noexcept {
    for (auto& needle : m_needles) {
        needle.inertia_J = 1.2e-6;
        needle.damping_c = 1.9e-4;
        needle.spring_k  = 5.2e-3;
    }
}

double PhysicalInstrumentCluster::nextWhiteNoise() noexcept {
    m_noiseSeed ^= m_noiseSeed << 13;
    m_noiseSeed ^= m_noiseSeed >> 7;
    m_noiseSeed ^= m_noiseSeed << 17;
    return (static_cast<double>(m_noiseSeed & 0xFFFFFF) / 8388608.0) - 1.0;
}

void PhysicalInstrumentCluster::step(
    double dt,
    const Math::SimulationState& sim,
    double n1_pct,
    double n2_pct,
    double actual_egt_C,
    double fuel_remaining_kg,
    double hyd_pressure_A_psi,
    double hyd_pressure_B_psi,
    double main_dc_volts,
    double ac_bus_volts
) noexcept {
    bool powerOk = (main_dc_volts >= 18.0);
    m_pitotStatic.step(dt, sim, powerOk);

    m_horizon.vacuum_suction_inHg = std::clamp((n2_pct / 85.0) * 4.9, 0.0, 5.2);
    m_horizon.step(dt, sim, 19.2 * Math::DEG2RAD);
    m_turnSlip.step(dt, sim, powerOk);

    // EGT Thermocouple thermal mass lag (tau = 0.8 s)
    constexpr double TAU_THERM = 0.8;
    m_indicated_egt_C += (dt / TAU_THERM) * (actual_egt_C - m_indicated_egt_C);

    // Compute Pitot-Static Indicated Airspeed (Knots), Altimeter (Feet), and VSI (ft/min)
    double qc = std::max(0.0, m_pitotStatic.pitot_case_pressure_Pa - m_pitotStatic.static_case_pressure_Pa);
    double ias_ms = AirData::casFromImpactPressure(qc); // compressible CAS (St Venant / Rayleigh)
    double ias_knots = ias_ms * 1.943844;

    double indicated_alt_m = 44330.77 * (1.0 - std::pow(
        m_pitotStatic.static_case_pressure_Pa / m_pitotStatic.kollsman_setting_Pa, 0.190263
    ));
    double indicated_alt_ft = indicated_alt_m * 3.28084;

    // VSI differential pressure to climb rate
    double dP_vsi = m_pitotStatic.vsi_chamber_pressure_Pa - m_pitotStatic.static_case_pressure_Pa;
    double vsi_fpm = std::clamp(dP_vsi * 18.5, -6000.0, 6000.0);

    // Assign target angles across all 32 physical cockpit needles
    m_needles[0].target_rad  = (ias_knots / 650.0) * Math::TWO_PI;                       // IAS Main Needle
    m_needles[1].target_rad  = (sim.mach / 2.2) * Math::TWO_PI;                          // Mach Sub-needle
    m_needles[2].target_rad  = std::fmod(indicated_alt_ft, 1000.0) / 1000.0 * Math::TWO_PI;   // Altimeter 100-ft
    m_needles[3].target_rad  = std::fmod(indicated_alt_ft, 10000.0) / 10000.0 * Math::TWO_PI; // Altimeter 1000-ft
    m_needles[4].target_rad  = (indicated_alt_ft / 100000.0) * Math::TWO_PI;             // Altimeter 10000-ft
    m_needles[5].target_rad  = (vsi_fpm / 6000.0) * (Math::PI * 0.85);                   // VSI Needle
    m_needles[6].target_rad  = m_turnSlip.turn_rate_needle_rad;                          // Turn Rate Needle
    m_needles[7].target_rad  = std::clamp(sim.alpha * 4.5, -0.8, 1.8);                   // Mechanical AoA Indexer
    m_needles[8].target_rad  = std::clamp((sim.g_load - 1.0) * 0.28, -1.2, 2.4);         // Accelerometer G-Meter
    m_needles[9].target_rad  = (n1_pct / 110.0) * (Math::TWO_PI * 0.82);                 // Tachometer N1
    m_needles[10].target_rad = (n2_pct / 110.0) * (Math::TWO_PI * 0.82);                 // Tachometer N2
    m_needles[11].target_rad = (m_indicated_egt_C / 1000.0) * (Math::TWO_PI * 0.78);     // EGT Gauge
    m_needles[12].target_rad = (hyd_pressure_A_psi / 4000.0) * (Math::TWO_PI * 0.75);    // Hyd Circuit A
    m_needles[13].target_rad = (hyd_pressure_B_psi / 4000.0) * (Math::TWO_PI * 0.75);    // Hyd Circuit B
    m_needles[14].target_rad = (fuel_remaining_kg / 3200.0) * (Math::TWO_PI * 0.75);     // Internal Fuel Gauge
    m_needles[15].target_rad = (main_dc_volts / 35.0) * (Math::PI * 0.75);               // DC Voltmeter
    m_needles[16].target_rad = (ac_bus_volts / 130.0) * (Math::PI * 0.75);               // AC Voltmeter
    m_needles[17].target_rad = (m_horizon.vacuum_suction_inHg / 7.0) * (Math::PI * 0.75);// Suction Gauge

    Math::Vec3 euler = sim.attitude.toEulerAngles();
    m_needles[18].target_rad = -euler.z;                                                 // Gyro Compass Card

    for (size_t i = 19; i < MAX_COCKPIT_NEEDLES; ++i) {
        m_needles[i].target_rad = m_needles[i % 19].target_rad * 0.5;
    }

    // Engine harmonic vibration + post-stall aerodynamic buffet excitation
    double f_engine = (n2_pct / 100.0) * 195.0; // Hz
    double sigmaStall = 0.5 * (1.0 + std::tanh(18.5 * (std::abs(sim.alpha) - 0.314159)));

    for (size_t i = 0; i < MAX_COCKPIT_NEEDLES; ++i) {
        double vibTorque = 2.0e-7 * std::sin(Math::TWO_PI * f_engine * sim.sim_time + static_cast<double>(i))
                         + 1.8e-6 * nextWhiteNoise() * sigmaStall;
        m_needles[i].step(dt, vibTorque, sim.accelerations);
        m_snapshot.needle_angles_rad[i] = static_cast<float>(m_needles[i].theta_rad);
    }

    // Update mechanical odometer drums (altitude & fuel counters)
    m_snapshot.rolling_drum_rotations_rad[0] = static_cast<float>(std::fmod(indicated_alt_ft / 100.0, 10.0) * (Math::TWO_PI / 10.0));
    m_snapshot.rolling_drum_rotations_rad[1] = static_cast<float>(std::fmod(indicated_alt_ft / 1000.0, 10.0) * (Math::TWO_PI / 10.0));
    m_snapshot.rolling_drum_rotations_rad[2] = static_cast<float>(std::fmod(indicated_alt_ft / 10000.0, 10.0) * (Math::TWO_PI / 10.0));
    m_snapshot.rolling_drum_rotations_rad[3] = static_cast<float>(std::fmod(fuel_remaining_kg, 10.0) * (Math::TWO_PI / 10.0));
    m_snapshot.rolling_drum_rotations_rad[4] = static_cast<float>(std::fmod(fuel_remaining_kg / 10.0, 10.0) * (Math::TWO_PI / 10.0));
    m_snapshot.rolling_drum_rotations_rad[5] = static_cast<float>(std::fmod(fuel_remaining_kg / 100.0, 10.0) * (Math::TWO_PI / 10.0));
    m_snapshot.rolling_drum_rotations_rad[6] = static_cast<float>(std::fmod(fuel_remaining_kg / 1000.0, 10.0) * (Math::TWO_PI / 10.0));
    m_snapshot.rolling_drum_rotations_rad[7] = static_cast<float>((m_pitotStatic.kollsman_setting_Pa - 95000.0) * 0.001);

    m_snapshot.horizon_pitch_rad = static_cast<float>(m_horizon.indicated_pitch_rad);
    m_snapshot.horizon_roll_rad  = static_cast<float>(m_horizon.indicated_roll_rad);
    m_snapshot.slip_ball_offset_norm = static_cast<float>(m_turnSlip.slip_ball_pos_m / 0.035);
    m_snapshot.sight_filament_voltage = static_cast<float>(main_dc_volts);
    m_snapshot.panel_backlight_intensity = static_cast<float>(std::clamp(main_dc_volts / 28.0, 0.0, 1.0) * 0.85);
    m_snapshot.master_caution_lamp = (hyd_pressure_A_psi < 1500.0 || hyd_pressure_B_psi < 1500.0 || main_dc_volts < 22.0);
    m_snapshot.stall_warning_horn = (sigmaStall > 0.35);
}

} // namespace Systems::Avionics

