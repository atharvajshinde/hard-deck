#include "input/AxisCurve.hpp"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>

using Catch::Approx;
using Input::AxisCurve;

TEST_CASE("AxisCurve linear default is identity with clamping", "[input][curve]") {
    AxisCurve c;
    CHECK(c.apply(0.f) == 0.f);
    CHECK(c.apply(0.3f) == Approx(0.3f));
    CHECK(c.apply(-1.f) == -1.f);
    CHECK(c.apply(2.f) == 1.f);
    CHECK(c.apply(std::numeric_limits<float>::quiet_NaN()) == 0.f);
}

TEST_CASE("AxisCurve deadzone is continuous and reaches full scale", "[input][curve]") {
    AxisCurve c{0.1f, 0.9f, 0.f, false};
    CHECK(c.apply(0.05f) == 0.f);
    CHECK(c.apply(0.1f) == 0.f);
    CHECK(c.apply(0.1001f) == Approx(0.0f).margin(1e-3));
    CHECK(c.apply(0.5f) == Approx(0.5f));   // midpoint of [0.1, 0.9]
    CHECK(c.apply(0.9f) == Approx(1.f));
    CHECK(c.apply(0.95f) == 1.f);
}

TEST_CASE("AxisCurve expo matches the analytic blend", "[input][curve]") {
    AxisCurve c{0.f, 1.f, 0.4f, false};
    // out = (1-e)x + e x^3 at x = 0.5: 0.6*0.5 + 0.4*0.125 = 0.35
    CHECK(c.apply(0.5f) == Approx(0.35f));
    CHECK(c.apply(1.f) == Approx(1.f));
    AxisCurve cubic{0.f, 1.f, 1.f, false};
    CHECK(cubic.apply(0.5f) == Approx(0.125f));
}

TEST_CASE("AxisCurve is odd-symmetric and monotonic", "[input][curve]") {
    AxisCurve c{0.05f, 0.97f, 0.35f, false};
    float prev = -2.f;
    for (int i = -1000; i <= 1000; ++i) {
        const float x = static_cast<float>(i) / 1000.f;
        const float y = c.apply(x);
        CHECK(y >= prev);
        CHECK(y == -c.apply(-x));
        prev = y;
    }
}

TEST_CASE("AxisCurve invert and unipolar mapping", "[input][curve]") {
    AxisCurve inv{0.f, 1.f, 0.f, true};
    CHECK(inv.apply(0.7f) == Approx(-0.7f));
    AxisCurve thr{0.02f, 0.98f, 0.f, false};
    CHECK(thr.applyUnipolar(0.f) == 0.f);
    CHECK(thr.applyUnipolar(0.5f) == Approx(0.5f));
    CHECK(thr.applyUnipolar(1.f) == 1.f);
    CHECK(thr.applyUnipolar(-0.5f) == 0.f);
    AxisCurve thrInv{0.f, 1.f, 0.f, true};
    CHECK(thrInv.applyUnipolar(0.f) == 1.f);
    CHECK(thrInv.applyUnipolar(0.25f) == Approx(0.75f));
}

TEST_CASE("AxisCurve validation", "[input][curve]") {
    CHECK(AxisCurve{}.valid());
    CHECK_FALSE((AxisCurve{0.5f, 0.5f, 0.f, false}.valid()));
    CHECK_FALSE((AxisCurve{-0.1f, 1.f, 0.f, false}.valid()));
    CHECK_FALSE((AxisCurve{0.f, 1.f, 1.5f, false}.valid()));
}
