#pragma once
// Steady, straight, wings-level trim (Stevens & Lewis sec. 3.6) for the AeroModel.
// Unknowns: alpha, elevator and either a free body-x thrust force or (solveThrottle) the
// throttle lever through the S&L F100 tables at steady power. beta = p = q = r = aileron =
// rudder = 0, theta = alpha + gamma.

#include "fdm/AeroModel.hpp"

namespace Fdm {

struct TrimRequest {
    double vt_ms{153.0};
    double altitude_m{0.0};
    double gamma_rad{0.0};      // flight-path angle (climb positive)
    double xcg{0.35};
    double rho_override{0.0};   // >0: use this density instead of ISA-1976 at altitude_m
    double mass_kg{0.0};        // >0: use this mass instead of the aero data's
    bool solveThrottle{false};  // true: unknown is the F100 throttle, not a free thrust force
};

struct TrimResult {
    bool converged{false};
    int iterations{0};
    double alpha_rad{0.0};
    double elevator_rad{0.0};
    double thrust_N{0.0};
    double throttle{0.0};  // only when solveThrottle
    double theta_rad{0.0};
    double residual{0.0};  // max |normalised residual| (forces / weight, Cm)
};

[[nodiscard]] TrimResult trimLevel(const AeroModel& model, const TrimRequest& req);

} // namespace Fdm
