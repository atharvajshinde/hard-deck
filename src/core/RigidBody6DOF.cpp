#include "core/RigidBody6DOF.hpp"
#include <cmath>
#include <algorithm>

namespace Core::Physics {

RigidBody6DOF::RigidBody6DOF() noexcept {
    reset(3500.0, 185.0);
}

void RigidBody6DOF::reset(double altitude_m, double speed_ms) noexcept {
    // [u, v, w, p, q, r, qw, qx, qy, qz, x_N, y_E, z_D]
    m_y = {
        speed_ms, 0.0, 4.5,
        0.0, 0.0, 0.0,
        1.0, 0.0, 0.0, 0.0,
        0.0, 0.0, -altitude_m
    };
    m_stallHysteresisOffset = 0.0;
    m_state.sim_time = 0.0;
    ControlInputs defaultControls{};
    stepRK4(0.0, defaultControls, Math::Vec3{0.0, 0.0, 0.0});
}

RigidBody6DOF::AeroForcesMoments RigidBody6DOF::computeAerodynamics(
    const StateVector13& y,
    const ControlInputs& controls,
    const Math::Vec3& windNED,
    const Environment::AtmosphericState& atmo
) const noexcept {
    AeroForcesMoments out{};

    Math::Quat q{y[6], y[7], y[8], y[9]};
    q.normalize();

    Math::Vec3 windBody = q.conjugateRotate(windNED);
    double u = y[0] - windBody.x;
    double v = y[1] - windBody.y;
    double w = y[2] - windBody.z;

    double tasSq = u * u + v * v + w * w;
    out.tas = std::sqrt( std::max(tasSq, 0.01) );
    out.alpha = std::atan2(w, u);
    out.beta  = std::asin(std::clamp(v / out.tas, -1.0, 1.0));
    out.mach  = out.tas / atmo.speed_of_sound_ms;
    out.qbar  = 0.5 * atmo.density_kgm3 * tasSq;

    // Sigmoid stall blending with post-stall hysteresis
    double effectiveAlphaCrit = m_params.alpha_crit_rad - m_stallHysteresisOffset;
    double absAlpha = std::abs(out.alpha);
    double sigma = 0.5 * (1.0 + std::tanh(m_params.k_stall * (absAlpha - effectiveAlphaCrit)));

    double signAlpha = (out.alpha >= 0.0) ? 1.0 : -1.0;
    double sinA = std::sin(out.alpha);
    double cosA = std::cos(out.alpha);

    double CL_linear = m_params.CL0 + m_params.CLa * out.alpha + m_params.CLde * controls.elevator_rad;
    double CL_separated = 2.0 * signAlpha * sinA * sinA * cosA;
    double CL = (1.0 - sigma) * CL_linear + sigma * CL_separated;

    // Transonic and supersonic wave drag
    double CD_wave = 0.0;
    if (out.mach >= m_params.M_crit && out.mach <= 1.05) {
        double dm = out.mach - m_params.M_crit;
        CD_wave = 20.0 * dm * dm * dm * dm;
    } else if (out.mach > 1.05) {
        CD_wave = m_params.A_sup / std::sqrt(out.mach * out.mach - 1.0);
    }

    double inducedDrag = (CL * CL) / (Math::PI * m_params.aspect_ratio * m_params.oswald_efficiency);
    double postStallFormDrag = sigma * 1.35 * sinA * sinA;
    double CD = m_params.CD0 + inducedDrag + postStallFormDrag + CD_wave
              + m_params.CD_gear * controls.gear_deploy
              + m_params.CD_speedbrake * controls.speedbrake_deploy;

    double CY = m_params.CYb * out.beta + m_params.CYdr * controls.rudder_rad;

    // Dimensional aerodynamic forces in wind/stability axes -> rotated into body axes
    double S = m_params.wing_area_m2;
    double lift = out.qbar * S * CL;
    double drag = out.qbar * S * CD;
    double side = out.qbar * S * CY;

    double Fx_aero = -drag * cosA + lift * sinA;
    double Fy_aero = side;
    double Fz_aero = -drag * sinA - lift * cosA;

    out.bodyForce = Math::Vec3{Fx_aero + controls.thrust_newtons, Fy_aero, Fz_aero};

    // Non-dimensional angular rates
    double inv2V = 1.0 / (2.0 * std::max(out.tas, 5.0));
    double p_hat = y[3] * m_params.wing_span_m * inv2V;
    double q_hat = y[4] * m_params.mean_chord_m * inv2V;
    double r_hat = y[5] * m_params.wing_span_m * inv2V;

    double Cl = m_params.Clb * out.beta + m_params.Clp * p_hat + m_params.Clr * r_hat
              + m_params.Clda * controls.aileron_rad;
    double Cm = m_params.Cm0 + m_params.Cma * out.alpha + m_params.Cmq * q_hat
              + m_params.Cmde * controls.elevator_rad;
    double Cn = m_params.Cnb * out.beta + m_params.Cnp * p_hat + m_params.Cnr * r_hat
              + m_params.Cndr * controls.rudder_rad;

    // Include turbofan rotor gyroscopic pitch/yaw cross-coupling moment
    double L_mom = out.qbar * S * m_params.wing_span_m * Cl;
    double M_mom = out.qbar * S * m_params.mean_chord_m * Cm - controls.engine_angular_momentum * y[5];
    double N_mom = out.qbar * S * m_params.wing_span_m * Cn + controls.engine_angular_momentum * y[4];

    out.bodyMoment = Math::Vec3{L_mom, M_mom, N_mom};
    return out;
}

RigidBody6DOF::StateVector13 RigidBody6DOF::computeDerivatives(
    const StateVector13& y,
    const ControlInputs& controls,
    const Math::Vec3& windNED
) const noexcept {
    StateVector13 dy{};

    double alt_m = -y[12];
    Environment::AtmosphericState atmo = Environment::StandardAtmosphere1976::evaluate(alt_m);
    AeroForcesMoments aero = computeAerodynamics(y, controls, windNED, atmo);

    double u = y[0], v = y[1], w = y[2];
    double p = y[3], q = y[4], r = y[5];
    Math::Quat quat{y[6], y[7], y[8], y[9]};
    quat.normalize();

    // Gravity transformed from NED [0, 0, g0] to Aircraft Body Axis
    Math::Vec3 gBody = quat.conjugateRotate(Math::Vec3{0.0, 0.0, Math::G0});

    double invMass = 1.0 / m_params.mass_kg;
    dy[0] = aero.bodyForce.x * invMass - q * w + r * v + gBody.x;
    dy[1] = aero.bodyForce.y * invMass - r * u + p * w + gBody.y;
    dy[2] = aero.bodyForce.z * invMass - p * v + q * u + gBody.z;

    // Full Inertial Cross-Coupling Rotational Equations
    double Ixx = m_params.Ixx;
    double Iyy = m_params.Iyy;
    double Izz = m_params.Izz;
    double Ixz = m_params.Ixz;
    double gamma = Ixx * Izz - Ixz * Ixz;
    double invGamma = 1.0 / gamma;

    double L = aero.bodyMoment.x;
    double M = aero.bodyMoment.y;
    double N = aero.bodyMoment.z;

    dy[3] = (Ixz * (Ixx - Iyy + Izz) * invGamma) * p * q
          - ((Izz * (Izz - Iyy) + Ixz * Ixz) * invGamma) * q * r
          + (Izz * invGamma) * L
          + (Ixz * invGamma) * N;

    dy[4] = ((Izz - Ixx) / Iyy) * p * r
          - (Ixz / Iyy) * (p * p - r * r)
          + (1.0 / Iyy) * M;

    dy[5] = (Ixz * (Izz - Iyy + Ixx) * invGamma) * q * r
          - ((Ixx * (Ixx - Iyy) + Ixz * Ixz) * invGamma) * p * q
          + (Ixz * invGamma) * L
          + (Ixx * invGamma) * N;

    // Quaternion propagation
    dy[6] = 0.5 * (-p * quat.x - q * quat.y - r * quat.z);
    dy[7] = 0.5 * ( p * quat.w + r * quat.y - q * quat.z);
    dy[8] = 0.5 * ( q * quat.w - r * quat.x + p * quat.z);
    dy[9] = 0.5 * ( r * quat.w + q * quat.x - p * quat.y);

    // Position propagation in NED frame
    Math::Vec3 velNED = quat.rotate(Math::Vec3{u, v, w});
    dy[10] = velNED.x;
    dy[11] = velNED.y;
    dy[12] = velNED.z;

    return dy;
}

void RigidBody6DOF::stepRK4(double dt, const ControlInputs& controls, const Math::Vec3& windNED) noexcept {
    if (dt > 0.0) {
        StateVector13 k1 = computeDerivatives(m_y, controls, windNED);

        StateVector13 y2{};
        for (size_t i = 0; i < 13; ++i) y2[i] = m_y[i] + 0.5 * dt * k1[i];
        StateVector13 k2 = computeDerivatives(y2, controls, windNED);

        StateVector13 y3{};
        for (size_t i = 0; i < 13; ++i) y3[i] = m_y[i] + 0.5 * dt * k2[i];
        StateVector13 k3 = computeDerivatives(y3, controls, windNED);

        StateVector13 y4{};
        for (size_t i = 0; i < 13; ++i) y4[i] = m_y[i] + dt * k3[i];
        StateVector13 k4 = computeDerivatives(y4, controls, windNED);

        for (size_t i = 0; i < 13; ++i) {
            m_y[i] += (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }

        // Prevent subterranean penetration
        if (m_y[12] > 0.0) {
            m_y[12] = 0.0;
            if (m_y[2] > 0.0) m_y[2] = 0.0;
        }
    }

    // Strict attitude quaternion normalization
    Math::Quat q{m_y[6], m_y[7], m_y[8], m_y[9]};
    q.normalize();
    m_y[6] = q.w; m_y[7] = q.x; m_y[8] = q.y; m_y[9] = q.z;

    // Populate telemetry & specific forces
    Environment::AtmosphericState atmo = Environment::StandardAtmosphere1976::evaluate(-m_y[12]);
    AeroForcesMoments aero = computeAerodynamics(m_y, controls, windNED, atmo);

    // Update post-stall hysteresis memory (delays flow reattachment by up to 3.2 deg after stall)
    if (std::abs(aero.alpha) > m_params.alpha_crit_rad) {
        m_stallHysteresisOffset = std::min(m_stallHysteresisOffset + dt * 0.25, 0.0558);
    } else {
        m_stallHysteresisOffset = std::max(m_stallHysteresisOffset - dt * 0.08, 0.0);
    }

    m_state.body_velocity = Math::Vec3{m_y[0], m_y[1], m_y[2]};
    m_state.angular_velocity = Math::Vec3{m_y[3], m_y[4], m_y[5]};
    m_state.attitude = q;
    m_state.ned_position = Math::Vec3{m_y[10], m_y[11], m_y[12]};
    m_state.accelerations = aero.bodyForce / m_params.mass_kg;
    m_state.alpha = aero.alpha;
    m_state.beta = aero.beta;
    m_state.tas = aero.tas;
    m_state.mach = aero.mach;
    m_state.dynamic_pressure = aero.qbar;
    m_state.ambient_pressure = atmo.pressure_Pa;
    m_state.ambient_temperature = atmo.temperature_K;
    m_state.ambient_density = atmo.density_kgm3;
    m_state.dynamic_viscosity = atmo.dynamic_viscosity;
    m_state.g_load = -m_state.accelerations.z / Math::G0;
    m_state.sim_time += dt;
}

} // namespace Core::Physics

