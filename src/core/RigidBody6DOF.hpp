#pragma once
// 6-DOF rigid-body equations of motion (Stevens & Lewis sec. 2.5 flat-earth, body axes),
// integrated with RK4. Forces and moments come from an ILoadModel, so the airframe knows
// nothing about aerodynamics or engines.
#include "core/Atmosphere.hpp"
#include "core/MathTypes.hpp"
#include <array>

namespace Core::Physics {

// Surface/engine commands handed between FLCS, hydraulics and the load model.
// Signs follow Stevens & Lewis: elevator < 0 = TE up = nose up; aileron > 0 = roll left
// (Cl_da < 0); rudder > 0 = TE left = nose left (Cn_dr < 0).
struct ControlInputs {
    double elevator_rad{0.0};
    double aileron_rad{0.0};
    double rudder_rad{0.0};
    double throttle_norm{0.0};
};

struct MassProperties {
    double mass_kg{9298.6};  // S&L F-16: 20 500 lbf
    double Ixx{12875.0}, Iyy{75674.0}, Izz{85552.0}, Ixz{1331.0};  // kg*m^2 (S&L)
};

// Air-relative state at one RK4 stage, passed to the load model.
struct AirState {
    double alpha{0.0}, beta{0.0}, tas{0.0}, mach{0.0}, qbar{0.0};
    double altitude_m{0.0};
    Math::Vec3 omega;  // body rates p, q, r
    Environment::AtmosphericState atmo;
};

// Aerodynamic + propulsive loads in body axes about the CG (gravity excluded).
struct BodyLoads {
    Math::Vec3 force;
    Math::Vec3 moment;
};

class ILoadModel {
public:
    [[nodiscard]] virtual BodyLoads loads(const AirState& air) const noexcept = 0;

protected:
    ~ILoadModel() = default;
};

struct InitialState {
    double altitude_m{3500.0};
    Math::Vec3 body_velocity{185.0, 0.0, 0.0};
    Math::Quat attitude{};
    Math::Vec3 omega{};
};

class RigidBody6DOF {
public:
    using StateVector13 = std::array<double, 13>;  // [u v w p q r qw qx qy qz xN yE zD]

    void reset(const InitialState& init, const ILoadModel& loads, const Math::Vec3& windNED) noexcept;
    void setMassProperties(const MassProperties& m) noexcept { m_mass = m; }
    [[nodiscard]] const MassProperties& massProperties() const noexcept { return m_mass; }

    void stepRK4(double dt, const ILoadModel& loads, const Math::Vec3& windNED) noexcept;

    [[nodiscard]] const Math::SimulationState& getState() const noexcept { return m_state; }

    // Air-relative state for a raw state vector (exposed for trim/tests).
    [[nodiscard]] static AirState airState(const StateVector13& y, const Math::Vec3& windNED) noexcept;

private:
    [[nodiscard]] StateVector13 derivatives(const StateVector13& y, const ILoadModel& loads,
                                            const Math::Vec3& windNED) const noexcept;
    void publish(double dt, const ILoadModel& loads, const Math::Vec3& windNED) noexcept;

    MassProperties m_mass{};
    StateVector13 m_y{};
    Math::SimulationState m_state{};
};

} // namespace Core::Physics
