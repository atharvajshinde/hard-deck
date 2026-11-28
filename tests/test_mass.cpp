#include "fdm/MassModel.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using Fdm::F16MassModel;

TEST_CASE("Mass model: full and empty fuel", "[mass]") {
    F16MassModel m;
    m.setFuel(1e9);  // clamps to capacity
    CHECK(m.fuelKg() == Approx(F16MassModel::INTERNAL_FUEL_KG));
    const auto full = m.properties();
    CHECK(full.mass_kg == Approx(F16MassModel::DRY_MASS_KG + F16MassModel::INTERNAL_FUEL_KG));

    m.setFuel(0.0);
    const auto dry = m.properties();
    CHECK(dry.mass_kg == Approx(F16MassModel::DRY_MASS_KG));
    CHECK(dry.xcg == Approx(F16MassModel::XCG_REF));
    CHECK(dry.Ixx == Approx(F16MassModel::DRY_IXX));
    CHECK(dry.Iyy == Approx(F16MassModel::DRY_IYY));
    // Wing fuel adds roll inertia; fuselage fuel adds pitch inertia.
    CHECK(full.Ixx > dry.Ixx + 1000.0);
    CHECK(full.Iyy > dry.Iyy + 5000.0);
}

TEST_CASE("Mass model: burn order and CG travel", "[mass]") {
    F16MassModel m;
    m.setFuel(F16MassModel::INTERNAL_FUEL_KG);
    m.burn(405.0);  // the wing tanks go first
    CHECK(m.tankKg(F16MassModel::LeftWing) == Approx(0.0).margin(1e-9));
    CHECK(m.tankKg(F16MassModel::RightWing) == Approx(0.0).margin(1e-9));
    CHECK(m.tankKg(F16MassModel::FwdFuselage) == Approx(1480.0));

    // Burning the fuselage tanks (aft group leads) moves the CG forward.
    const double xcgBefore = m.properties().xcg;
    m.burn(1500.0);
    CHECK(m.properties().xcg < xcgBefore);
    CHECK(m.fuelKg() == Approx(F16MassModel::INTERNAL_FUEL_KG - 1905.0));
    // CG stays within a plausible F-16 range (S&L check cases use 0.30-0.38).
    for (double f = 0.0; f <= F16MassModel::INTERNAL_FUEL_KG; f += 100.0) {
        m.setFuel(f);
        CHECK(m.properties().xcg > 0.30);
        CHECK(m.properties().xcg < 0.38);
    }
    // setFuel is consistent with burning down from full.
    F16MassModel a, b;
    a.setFuel(1000.0);
    b.setFuel(F16MassModel::INTERNAL_FUEL_KG);
    b.burn(F16MassModel::INTERNAL_FUEL_KG - 1000.0);
    CHECK(a.properties().xcg == Approx(b.properties().xcg));
}
