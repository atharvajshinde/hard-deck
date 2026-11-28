#include "core/RigidBody6DOF.hpp"
#include <algorithm>
#include <cmath>

namespace Core::Physics {

void RigidBody6DOF::reset(const InitialState& init, const ILoadModel& loads, const Math::Vec3& windNED) noexcept {
    Math::Quat q = init.attitude;
    q.normalize();
    m_y = {init.body_velocity.x, init.body_velocity.y, init.body_velocity.z,
           init.omega.x, init.omega.y, init.omega.z,
           q.w, q.x, q.y, q.z,
           0.0, 0.0, -init.altitude_m};
    m_state = Math::SimulationState{};
    publish(0.0, loads, windNED);
}

AirState RigidBody6DOF::airState(const StateVector13& y, const Math::Vec3& windNED) noexcept {
    AirState a;
    Math::Quat q{y[6], y[7], y[8], y[9]};
    q.normalize();
    const Math::Vec3 windBody = q.conjugateRotate(windNED);
    const double u = y[0] - windBody.x;
    const double v = y[1] - windBody.y;
    const double w = y[2] - windBody.z;
    const double vt2 = u * u + v * v + w * w;
    a.altitude_m = -y[12];
    a.atmo = Environment::StandardAtmosphere1976::evaluate(a.altitude_m);
    a.tas = std::sqrt(std::max(vt2, 0.01));
    a.alpha = std::atan2(w, u);
    a.beta = std::asin(std::clamp(v / a.tas, -1.0, 1.0));
    a.mach = a.tas / a.atmo.speed_of_sound_ms;
    a.qbar = 0.5 * a.atmo.density_kgm3 * vt2;
    a.omega = {y[3], y[4], y[5]};
    return a;
}

RigidBody6DOF::StateVector13 RigidBody6DOF::derivatives(const StateVector13& y, const ILoadModel& model,
                                                        const Math::Vec3& windNED) const noexcept {
    StateVector13 dy{};
    const BodyLoads L = model.loads(airState(y, windNED));

    const double u = y[0], v = y[1], w = y[2];
    const double p = y[3], q = y[4], r = y[5];
    Math::Quat quat{y[6], y[7], y[8], y[9]};
    quat.normalize();
    const Math::Vec3 gBody = quat.conjugateRotate(Math::Vec3{0.0, 0.0, Math::G0});

    const double invMass = 1.0 / m_mass.mass_kg;
    dy[0] = L.force.x * invMass - q * w + r * v + gBody.x;
    dy[1] = L.force.y * invMass - r * u + p * w + gBody.y;
    dy[2] = L.force.z * invMass - p * v + q * u + gBody.z;

    // S&L eq. 2.5-21 moment equations with the C1..C9 inertia combinations.
    const double Ixx = m_mass.Ixx, Iyy = m_mass.Iyy, Izz = m_mass.Izz, Ixz = m_mass.Ixz;
    const double invGamma = 1.0 / (Ixx * Izz - Ixz * Ixz);
    const double Lm = L.moment.x, M = L.moment.y, N = L.moment.z;
    dy[3] = (Ixz * (Ixx - Iyy + Izz) * invGamma) * p * q - ((Izz * (Izz - Iyy) + Ixz * Ixz) * invGamma) * q * r +
            (Izz * invGamma) * Lm + (Ixz * invGamma) * N;
    dy[4] = ((Izz - Ixx) / Iyy) * p * r - (Ixz / Iyy) * (p * p - r * r) + M / Iyy;
    dy[5] = ((Ixx * (Ixx - Iyy) + Ixz * Ixz) * invGamma) * p * q - (Ixz * (Ixx - Iyy + Izz) * invGamma) * q * r +
            (Ixz * invGamma) * Lm + (Ixx * invGamma) * N;

    dy[6] = 0.5 * (-p * quat.x - q * quat.y - r * quat.z);
    dy[7] = 0.5 * (p * quat.w + r * quat.y - q * quat.z);
    dy[8] = 0.5 * (q * quat.w - r * quat.x + p * quat.z);
    dy[9] = 0.5 * (r * quat.w + q * quat.x - p * quat.y);

    const Math::Vec3 velNED = quat.rotate(Math::Vec3{u, v, w});
    dy[10] = velNED.x;
    dy[11] = velNED.y;
    dy[12] = velNED.z;
    return dy;
}

void RigidBody6DOF::stepRK4(double dt, const ILoadModel& loads, const Math::Vec3& windNED) noexcept {
    if (dt > 0.0) {
        const StateVector13 k1 = derivatives(m_y, loads, windNED);
        StateVector13 y2{}, y3{}, y4{};
        for (size_t i = 0; i < 13; ++i) y2[i] = m_y[i] + 0.5 * dt * k1[i];
        const StateVector13 k2 = derivatives(y2, loads, windNED);
        for (size_t i = 0; i < 13; ++i) y3[i] = m_y[i] + 0.5 * dt * k2[i];
        const StateVector13 k3 = derivatives(y3, loads, windNED);
        for (size_t i = 0; i < 13; ++i) y4[i] = m_y[i] + dt * k3[i];
        const StateVector13 k4 = derivatives(y4, loads, windNED);
        for (size_t i = 0; i < 13; ++i) m_y[i] += (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);

        // No ground model until M2 gear contact: stop at the surface.
        if (m_y[12] > 0.0) {
            m_y[12] = 0.0;
            if (m_y[2] > 0.0) m_y[2] = 0.0;
        }
    }
    publish(dt, loads, windNED);
}

void RigidBody6DOF::publish(double dt, const ILoadModel& loads, const Math::Vec3& windNED) noexcept {
    Math::Quat q{m_y[6], m_y[7], m_y[8], m_y[9]};
    q.normalize();
    m_y[6] = q.w; m_y[7] = q.x; m_y[8] = q.y; m_y[9] = q.z;

    const AirState a = airState(m_y, windNED);
    const BodyLoads L = loads.loads(a);

    m_state.body_velocity = Math::Vec3{m_y[0], m_y[1], m_y[2]};
    m_state.angular_velocity = Math::Vec3{m_y[3], m_y[4], m_y[5]};
    m_state.attitude = q;
    m_state.ned_position = Math::Vec3{m_y[10], m_y[11], m_y[12]};
    m_state.accelerations = L.force / m_mass.mass_kg;
    m_state.alpha = a.alpha;
    m_state.beta = a.beta;
    m_state.tas = a.tas;
    m_state.mach = a.mach;
    m_state.dynamic_pressure = a.qbar;
    m_state.ambient_pressure = a.atmo.pressure_Pa;
    m_state.ambient_temperature = a.atmo.temperature_K;
    m_state.ambient_density = a.atmo.density_kgm3;
    m_state.dynamic_viscosity = a.atmo.dynamic_viscosity;
    m_state.g_load = -m_state.accelerations.z / Math::G0;
    m_state.sim_time += dt;
}

} // namespace Core::Physics
