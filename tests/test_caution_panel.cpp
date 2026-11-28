#include "avionics/CautionPanel.hpp"
#include <catch2/catch_test_macros.hpp>

using Avionics::Caution;
using Avionics::CautionInputs;
using Avionics::CautionPanel;
using Avionics::Warning;

TEST_CASE("Nominal systems light nothing", "[caution]") {
    CautionPanel p{};
    p.update(CautionInputs{});
    for (std::size_t i = 0; i < Avionics::CAUTION_COUNT; ++i) {
        CHECK_FALSE(p.caution(static_cast<Caution>(i)));
    }
    CHECK_FALSE(p.masterCaution());
    CHECK_FALSE(p.anyWarning());
}

TEST_CASE("Master caution latches on a new caution and resets independently", "[caution]") {
    CautionPanel p{};
    CautionInputs in{};
    p.update(in);

    in.hydAPsi = 800.0;
    p.update(in);
    CHECK(p.caution(Caution::HydA));
    CHECK(p.masterCaution());
    CHECK_FALSE(p.warning(Warning::HydOil)); // only one system down

    p.resetMasterCaution();
    p.update(in);
    CHECK(p.caution(Caution::HydA)); // light stays while the fault persists
    CHECK_FALSE(p.masterCaution());  // but an existing caution does not re-latch

    in.fuelKg = 300.0; // a second, new caution re-latches
    p.update(in);
    CHECK(p.caution(Caution::FuelLow));
    CHECK(p.masterCaution());

    in.hydBPsi = 500.0;
    p.update(in);
    CHECK(p.warning(Warning::HydOil));
    CHECK(p.anyWarning());
}

TEST_CASE("Caution thresholds", "[caution]") {
    CautionPanel p{};
    CautionInputs in{};
    in.n2Pct = 59.0;
    in.dcVolts = 24.0;
    in.egtC = 950.0;
    in.alphaRad = 0.5;
    in.sasOn = false;
    p.update(in);
    CHECK(p.caution(Caution::Engine));
    CHECK(p.caution(Caution::ElecSys));
    CHECK(p.caution(Caution::Overheat));
    CHECK(p.caution(Caution::AoaLimit));
    CHECK(p.caution(Caution::Flcs));
    CHECK_FALSE(p.warning(Warning::EngFire));
    in.egtC = 1050.0;
    p.update(in);
    CHECK(p.warning(Warning::EngFire));
}
