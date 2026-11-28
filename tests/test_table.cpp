#include "core/Table.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using Core::Edge;
using Core::Table1D;
using Core::Table2D;
using Core::Table3D;

TEST_CASE("Table1D interpolates, extrapolates and clamps", "[table]") {
    const Table1D t({std::vector<double>{0.0, 1.0, 3.0}}, {10.0, 20.0, 0.0});
    CHECK(t(0.0) == 10.0);
    CHECK(t(1.0) == 20.0);
    CHECK(t(3.0) == 0.0);
    CHECK(t(0.5) == Approx(15.0));
    CHECK(t(2.0) == Approx(10.0));
    CHECK(t(-1.0) == Approx(0.0));    // extrapolated from [0,1]
    CHECK(t(4.0) == Approx(-10.0));   // extrapolated from [1,3]

    const Table1D c({std::vector<double>{0.0, 1.0, 3.0}}, {10.0, 20.0, 0.0}, Edge::Clamp);
    CHECK(c(-1.0) == 10.0);
    CHECK(c(4.0) == 0.0);
    CHECK(c(2.0) == Approx(10.0));
}

TEST_CASE("Table2D bilinear matches hand values", "[table]") {
    // f(x,y) = x + 10*y + x*y is exactly bilinear, so interpolation must reproduce it.
    const std::vector<double> xs{0.0, 1.0, 2.0}, ys{-1.0, 0.0, 2.0, 5.0};
    std::vector<double> d;
    for (double x : xs)
        for (double y : ys) d.push_back(x + 10.0 * y + x * y);
    const Table2D t({xs, ys}, d);
    for (double x : {0.0, 0.3, 1.0, 1.7, 2.0})
        for (double y : {-1.0, -0.4, 0.0, 1.1, 3.3, 5.0})
            CHECK(t(x, y) == Approx(x + 10.0 * y + x * y));
    // Bilinear extrapolation of a bilinear function is exact too.
    CHECK(t(-1.0, 7.0) == Approx(-1.0 + 70.0 - 7.0));
    // Midpoint of a cell is the mean of its four corners.
    CHECK(t(0.5, -0.5) == Approx((d[0] + d[1] + d[4] + d[5]) / 4.0));
}

TEST_CASE("Table3D trilinear reproduces a trilinear function", "[table]") {
    const std::vector<double> a{0.0, 1.0}, b{0.0, 2.0, 4.0}, c{-1.0, 1.0};
    auto f = [](double x, double y, double z) { return 1.0 + 2.0 * x - y + 3.0 * z + x * y * z; };
    std::vector<double> d;
    for (double x : a)
        for (double y : b)
            for (double z : c) d.push_back(f(x, y, z));
    const Table3D t({a, b, c}, d);
    CHECK(t(0.25, 3.0, 0.5) == Approx(f(0.25, 3.0, 0.5)));
    CHECK(t(1.0, 4.0, 1.0) == Approx(f(1.0, 4.0, 1.0)));
}

TEST_CASE("Table rejects bad breakpoints and sizes", "[table]") {
    CHECK_THROWS_AS(Table1D({std::vector<double>{0.0, 0.0, 1.0}}, {1.0, 2.0, 3.0}), std::invalid_argument);
    CHECK_THROWS_AS(Table1D({std::vector<double>{1.0, 0.0}}, {1.0, 2.0}), std::invalid_argument);
    CHECK_THROWS_AS(Table1D({std::vector<double>{0.0}}, {1.0}), std::invalid_argument);
    CHECK_THROWS_AS(Table2D({std::vector<double>{0.0, 1.0}, std::vector<double>{0.0, 1.0}}, {1.0, 2.0, 3.0}),
                    std::invalid_argument);
}
