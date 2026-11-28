#pragma once
// F-16 aerodynamic data set (NASA TP-1538 via Stevens & Lewis), converted to SI on load.
// Table arguments stay in DEGREES, as published; AeroModel converts at its boundary.

#include "core/Table.hpp"

#include <string>

namespace Fdm {

struct AeroData {
    // Geometry (SI)
    double S_m2{0.0};
    double b_m{0.0};
    double cbar_m{0.0};
    double xcg_ref{0.35};  // fraction of cbar

    // Mass properties (SI)
    double mass_kg{0.0};
    double Ixx{0.0}, Iyy{0.0}, Izz{0.0}, Ixz{0.0};  // kg*m^2
    double engine_h{0.0};                           // kg*m^2/s

    // Formula constants (S&L F16 model)
    double CY_beta{0.0}, CY_ail{0.0}, CY_rdr{0.0};
    double CZ_beta2_scale_deg{57.3}, CZ_elev{0.0}, CZ_elev_norm_deg{25.0};
    double ail_norm_deg{20.0}, rdr_norm_deg{30.0};

    // Tables (args in degrees)
    Core::Table2D CX, CM;              // (elevator, alpha)
    Core::Table1D CZ;                  // (alpha)
    Core::Table2D CL, CN;              // (|beta|, alpha), odd in beta
    Core::Table2D DLDA, DLDR, DNDA, DNDR;  // (beta, alpha)
    Core::Table1D CXq, CYr, CYp, CZq, Clr, Clp, Cmq, Cnr, Cnp;  // (alpha)
};

// Throws std::runtime_error on I/O or schema errors (missing keys, wrong table sizes).
[[nodiscard]] AeroData loadAeroData(const std::string& path);

} // namespace Fdm
