#include "core/Atmosphere.hpp"
#include "systems/AirData.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using Catch::Matchers::WithinRel;
using Catch::Matchers::WithinAbs;
namespace AD = Systems::AirData;

TEST_CASE("At sea level ISA, CAS equals TAS (sub- and supersonic)", "[airdata]") {
    const auto sl = Core::Environment::StandardAtmosphere1976::evaluate(0.0);
    for (double tas : {50.0, 150.0, 300.0, 340.0, 400.0, 600.0}) {
        INFO("TAS " << tas);
        const double mach = tas / sl.speed_of_sound_ms;
        const double qc = AD::pitotTotalPressure(sl.pressure_Pa, mach) - sl.pressure_Pa;
        CHECK_THAT(AD::casFromImpactPressure(qc), WithinRel(tas, 1e-4));
    }
}

TEST_CASE("Pitot pressure is continuous at Mach 1", "[airdata]") {
    const double p = 30000.0;
    CHECK_THAT(AD::pitotTotalPressure(p, 0.99999), WithinRel(AD::pitotTotalPressure(p, 1.00001), 1e-4));
}

TEST_CASE("Mach round-trips through pitot pressures", "[airdata]") {
    const double p = 22632.0;
    for (double m : {0.2, 0.6, 0.95, 1.2, 1.8, 2.0}) {
        INFO("Mach " << m);
        const double qc = AD::pitotTotalPressure(p, m) - p;
        CHECK_THAT(AD::machFromPressures(qc, p), WithinAbs(m, 1e-5));
    }
}

TEST_CASE("CAS is below TAS at altitude", "[airdata]") {
    const auto atmo = Core::Environment::StandardAtmosphere1976::evaluate(9000.0);
    const double tas = 230.0;
    const double qc = AD::pitotTotalPressure(atmo.pressure_Pa, tas / atmo.speed_of_sound_ms) - atmo.pressure_Pa;
    const double cas = AD::casFromImpactPressure(qc);
    CHECK(cas < tas);
    CHECK(cas > 0.5 * tas);
}
