#include "fdm/AeroModel.hpp"

#include <cmath>

namespace Fdm {

using Core::Math::RAD2DEG;

AeroCoefficients AeroModel::coefficients(const AeroInput& in) const noexcept {
    const double a = in.alpha_rad * RAD2DEG;
    const double b = in.beta_rad * RAD2DEG;
    const double el = in.elevator_rad * RAD2DEG;
    const double dail = in.aileron_rad * RAD2DEG / d_.ail_norm_deg;
    const double drdr = in.rudder_rad * RAD2DEG / d_.rdr_norm_deg;
    const double absb = std::fabs(b);
    const double sgnb = b < 0.0 ? -1.0 : 1.0;

    // S&L: CQ = cbar*q/(2V), B2V = b/(2V). Guard V=0 (rate terms vanish).
    const double vt = in.vt_ms > 1e-6 ? in.vt_ms : 1e-6;
    const double cq = 0.5 * d_.cbar_m * in.q / vt;
    const double b2v = 0.5 * d_.b_m / vt;

    const double cxt = d_.CX(el, a) + cq * d_.CXq(a);
    const double bz = b / d_.CZ_beta2_scale_deg;
    const double czt = d_.CZ(a) * (1.0 - bz * bz) + d_.CZ_elev * (el / d_.CZ_elev_norm_deg) + cq * d_.CZq(a);
    const double cyt = d_.CY_beta * b + d_.CY_ail * dail + d_.CY_rdr * drdr +
                       b2v * (d_.CYr(a) * in.r + d_.CYp(a) * in.p);

    const double dxcg = d_.xcg_ref - in.xcg;
    const double clt = sgnb * d_.CL(absb, a) + dail * d_.DLDA(b, a) + drdr * d_.DLDR(b, a) +
                       b2v * (d_.Clr(a) * in.r + d_.Clp(a) * in.p);
    const double cmt = d_.CM(el, a) + cq * d_.Cmq(a) + czt * dxcg;
    const double cnt = sgnb * d_.CN(absb, a) + dail * d_.DNDA(b, a) + drdr * d_.DNDR(b, a) +
                       b2v * (d_.Cnr(a) * in.r + d_.Cnp(a) * in.p) - cyt * dxcg * d_.cbar_m / d_.b_m;

    return {cxt, cyt, czt, clt, cmt, cnt};
}

AeroOutput AeroModel::evaluate(const AeroInput& in) const noexcept {
    AeroOutput out;
    out.coeff = coefficients(in);
    out.qbar_Pa = 0.5 * in.rho_kgm3 * in.vt_ms * in.vt_ms;
    const double qs = out.qbar_Pa * d_.S_m2;
    const auto& c = out.coeff;
    out.force_N = {qs * c.CX, qs * c.CY, qs * c.CZ};
    out.moment_Nm = {qs * d_.b_m * c.Cl, qs * d_.cbar_m * c.Cm, qs * d_.b_m * c.Cn};
    return out;
}

} // namespace Fdm
