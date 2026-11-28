#pragma once
// Evaluates the Stevens & Lewis F-16 aerodynamic build-up (subroutine F16 in S&L App. A).
// Inputs and outputs are SI and body axes (x fwd, y right, z down).
// Sign conventions match S&L and the project: negative elevator = trailing edge up = nose up.

#include "core/MathTypes.hpp"
#include "fdm/AeroData.hpp"

namespace Fdm {

struct AeroInput {
    double alpha_rad{0.0};
    double beta_rad{0.0};
    double vt_ms{0.0};          // true airspeed
    double rho_kgm3{1.225};
    double p{0.0}, q{0.0}, r{0.0};  // body rates, rad/s
    double elevator_rad{0.0};
    double aileron_rad{0.0};    // S&L sign: positive aileron gives negative Cl (DLDA < 0)
    double rudder_rad{0.0};
    double xcg{0.35};           // CG as fraction of cbar
};

struct AeroCoefficients {
    double CX{0.0}, CY{0.0}, CZ{0.0};  // body force coefficients
    double Cl{0.0}, Cm{0.0}, Cn{0.0};  // body moment coefficients about the CG
};

struct AeroOutput {
    AeroCoefficients coeff;
    double qbar_Pa{0.0};
    Core::Math::Vec3 force_N;    // body axes, aerodynamic only (no thrust, no gravity)
    Core::Math::Vec3 moment_Nm;  // body axes, about the CG
};

class AeroModel {
public:
    explicit AeroModel(AeroData data) : d_(std::move(data)) {}

    [[nodiscard]] const AeroData& data() const noexcept { return d_; }

    // Coefficients only (no dimensional scaling). No allocation.
    [[nodiscard]] AeroCoefficients coefficients(const AeroInput& in) const noexcept;
    // Coefficients plus forces/moments. No allocation.
    [[nodiscard]] AeroOutput evaluate(const AeroInput& in) const noexcept;

private:
    AeroData d_;
};

} // namespace Fdm
