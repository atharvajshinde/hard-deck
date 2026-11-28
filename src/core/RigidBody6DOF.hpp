#pragma once
#include "core/MathTypes.hpp"
#include "core/Atmosphere.hpp"
#include <array>

namespace Core::Physics {

struct ControlInputs {
    double elevator_rad{0.0};     // [-0.43, +0.43] rad (stick aft = negative deflection -> nose up)
    double aileron_rad{0.0};      // [-0.38, +0.38] rad
    double rudder_rad{0.0};       // [-0.45, +0.45] rad
    double throttle_norm{0.65};   // [0.0, 1.0]
    double gear_deploy{0.0};      // [0.0, 1.0]
    double speedbrake_deploy{0.0};// [0.0, 1.0]
    double thrust_newtons{28500.0}; // Supplied by Turbofan Core
    double engine_angular_momentum{185.0}; // Gyroscopic rotor momentum H_x (kg*m^2/s)
};

struct AirframeParameters {
    double mass_kg{8450.0};
    double wing_area_m2{26.0};
    double wing_span_m{9.45};
    double mean_chord_m{2.85};
    double aspect_ratio{3.435};
    double oswald_efficiency{0.78};

    // Inertia tensor components (kg*m^2)
    double Ixx{12875.0};
    double Iyy{75674.0};
    double Izz{85552.0};
    double Ixz{1331.0};

    // Non-linear aerodynamic stability & control derivatives
    double CL0{0.08};
    double CLa{4.65};
    double CLde{0.42};
    double alpha_crit_rad{0.314159}; // 18 deg stall AoA
    double k_stall{18.5};            // Sigmoid transition sharpness

    double CD0{0.0175};
    double CD_gear{0.032};
    double CD_speedbrake{0.048};
    double M_crit{0.82};
    double A_sup{0.095};

    double CYb{-0.85};
    double CYdr{0.18};

    double Cm0{0.015};
    double Cma{-0.68};
    double Cmq{-14.5};
    double Cmde{-1.15};

    double Clb{-0.11};
    double Clp{-0.42};
    double Clr{0.14};
    double Clda{0.16};

    double Cnb{0.16};
    double Cnp{-0.035};
    double Cnr{-0.28};
    double Cndr{-0.095};
};

class RigidBody6DOF {
public:
    using StateVector13 = std::array<double, 13>;

    RigidBody6DOF() noexcept;

    void reset(double altitude_m, double speed_ms) noexcept;
    void stepRK4(double dt, const ControlInputs& controls, const Math::Vec3& windNED) noexcept;

    [[nodiscard]] const Math::SimulationState& getState() const noexcept { return m_state; }

private:
    struct AeroForcesMoments {
        Math::Vec3 bodyForce;  // X, Y, Z (N)
        Math::Vec3 bodyMoment; // L, M, N (N*m)
        double alpha{0.0};
        double beta{0.0};
        double tas{0.0};
        double mach{0.0};
        double qbar{0.0};
    };

    [[nodiscard]] AeroForcesMoments computeAerodynamics(
        const StateVector13& y,
        const ControlInputs& controls,
        const Math::Vec3& windNED,
        const Environment::AtmosphericState& atmo
    ) const noexcept;

    [[nodiscard]] StateVector13 computeDerivatives(
        const StateVector13& y,
        const ControlInputs& controls,
        const Math::Vec3& windNED
    ) const noexcept;

    AirframeParameters m_params{};
    StateVector13 m_y{}; // [u, v, w, p, q, r, qw, qx, qy, qz, x_N, y_E, z_D]
    Math::SimulationState m_state{};
    double m_stallHysteresisOffset{0.0};
};

} // namespace Core::Physics

