#include "fdm/AeroData.hpp"
#include "fdm/AeroModel.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using Core::Math::DEG2RAD;

namespace {
const Fdm::AeroModel& model() {
    static const Fdm::AeroModel m(Fdm::loadAeroData(HARDDECK_DATA_DIR "/aircraft/f16c/aero.json"));
    return m;
}
} // namespace

TEST_CASE("aero.json loads with S&L geometry and mass in SI", "[aero]") {
    const auto& d = model().data();
    CHECK(d.S_m2 == Approx(300.0 * 0.3048 * 0.3048));
    CHECK(d.cbar_m == Approx(11.32 * 0.3048));
    CHECK(d.b_m == Approx(30.0 * 0.3048));
    CHECK(d.mass_kg == Approx(20500.0 * 0.45359237));  // 20 500 lbm
    CHECK(d.Iyy == Approx(55814.0 * 1.3558179483314));
}

TEST_CASE("Table entries reproduce S&L Appendix A values", "[aero]") {
    const auto& d = model().data();
    CHECK(d.CX(0.0, 0.0) == Approx(-0.021));
    CHECK(d.CX(-24.0, 45.0) == Approx(0.166));
    CHECK(d.CM(24.0, -10.0) == Approx(-0.259));
    CHECK(d.CZ(15.0) == Approx(-1.053));
    CHECK(d.CL(30.0, 30.0) == Approx(-0.091));
    CHECK(d.CN(15.0, 40.0) == Approx(-0.071));
    CHECK(d.DNDR(-30.0, -10.0) == Approx(-0.018));
    CHECK(d.Cmq(-5.0) == Approx(-0.540));
    // S&L CZ extrapolates below alpha = -10 deg.
    CHECK(d.CZ(-15.0) == Approx(0.770 + (0.770 - 0.241)));
}

TEST_CASE("F16 build-up matches hand-computed S&L equations", "[aero]") {
    Fdm::AeroInput in;
    in.alpha_rad = 2.5 * DEG2RAD;
    in.elevator_rad = -6.0 * DEG2RAD;
    in.vt_ms = 150.0;
    in.xcg = 0.30;
    const auto c = model().coefficients(in);
    // Cell means of the (el,alpha) = (-12..0, 0..5) corners.
    CHECK(c.CX == Approx(-0.0215));
    const double czt = -0.258 + (-0.19) * (-6.0 / 25.0);
    CHECK(c.CZ == Approx(czt));
    CHECK(c.Cm == Approx(0.05075 + czt * (0.35 - 0.30)));
    CHECK(c.CY == Approx(0.0).margin(1e-15));
    CHECK(c.Cl == Approx(0.0).margin(1e-15));

    // Sideslip: CL is odd in beta. beta=-7.5, alpha=2.5 -> mean of the |beta| 5..10 cell, sign flipped.
    in.beta_rad = -7.5 * DEG2RAD;
    in.xcg = 0.35;
    const auto s = model().coefficients(in);
    CHECK(s.Cl == Approx(0.01525));
    CHECK(s.CY == Approx(-0.02 * -7.5));
    const double bz = -7.5 / 57.3;
    CHECK(s.CZ == Approx(-0.258 * (1.0 - bz * bz) + 0.0456));

    // Pitch-rate damping: CQ = cbar*q/(2V).
    in.beta_rad = 0.0;
    in.q = 0.2;
    const auto q = model().coefficients(in);
    const double cq = 0.5 * 11.32 * 0.3048 * 0.2 / 150.0;
    CHECK(q.Cm == Approx(0.05075 + cq * (-5.23 + (-5.26 - -5.23) * 0.5)));
}

TEST_CASE("evaluate scales coefficients by qbar", "[aero]") {
    Fdm::AeroInput in;
    in.alpha_rad = 5.0 * DEG2RAD;
    in.vt_ms = 100.0;
    in.rho_kgm3 = 1.2;
    const auto o = model().evaluate(in);
    CHECK(o.qbar_Pa == Approx(6000.0));
    CHECK(o.force_N.z == Approx(6000.0 * model().data().S_m2 * -0.416));
    CHECK(o.moment_Nm.y == Approx(6000.0 * model().data().S_m2 * model().data().cbar_m * -0.005));
}
