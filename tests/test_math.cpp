#include "core/MathTypes.hpp"
#include "core/RingBuffer.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using Catch::Matchers::WithinAbs;
using namespace Core::Math;

namespace {
Quat fromEuler(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}
} // namespace

TEST_CASE("Quaternion rotate and conjugateRotate are inverses", "[math]") {
    Quat q = fromEuler(0.4, -0.3, 2.1);
    const Vec3 v{1.5, -2.0, 0.75};
    const Vec3 back = q.conjugateRotate(q.rotate(v));
    CHECK_THAT(back.x, WithinAbs(v.x, 1e-12));
    CHECK_THAT(back.y, WithinAbs(v.y, 1e-12));
    CHECK_THAT(back.z, WithinAbs(v.z, 1e-12));
}

TEST_CASE("Euler extraction round-trips (ZYX aerospace order)", "[math]") {
    for (double roll : {-2.5, -0.5, 0.0, 1.0, 3.0}) {
        for (double pitch : {-1.2, -0.2, 0.0, 0.7, 1.4}) {
            for (double yaw : {-3.0, 0.0, 0.9, 2.8}) {
                const Vec3 e = fromEuler(roll, pitch, yaw).toEulerAngles();
                CHECK_THAT(e.x, WithinAbs(roll, 1e-9));
                CHECK_THAT(e.y, WithinAbs(pitch, 1e-9));
                CHECK_THAT(e.z, WithinAbs(yaw, 1e-9));
            }
        }
    }
}

TEST_CASE("Body-to-NED rotation: 90 deg yaw maps body X to East", "[math]") {
    const Vec3 ned = fromEuler(0.0, 0.0, HALF_PI).rotate(Vec3{1.0, 0.0, 0.0});
    CHECK_THAT(ned.x, WithinAbs(0.0, 1e-12));
    CHECK_THAT(ned.y, WithinAbs(1.0, 1e-12));
}

TEST_CASE("nlerp takes the short path and stays normalized", "[math]") {
    Quat a = fromEuler(0.0, 0.0, 0.1);
    Quat b = fromEuler(0.0, 0.0, 0.3);
    Quat bNeg{-b.w, -b.x, -b.y, -b.z}; // same rotation, opposite hemisphere
    const Vec3 e = Quat::nlerp(a, bNeg, 0.5).toEulerAngles();
    CHECK_THAT(e.z, WithinAbs(0.2, 1e-3));
}

TEST_CASE("StateInterpolator blends between the last two snapshots", "[math]") {
    Core::StateInterpolator<SimulationState> interp;
    SimulationState s0{}, s1{};
    s0.sim_time = 10.0; s0.tas = 100.0; s0.ned_position = Vec3{0.0, 0.0, -1000.0};
    s1.sim_time = 10.1; s1.tas = 110.0; s1.ned_position = Vec3{10.0, 0.0, -1000.0};
    interp.pushSnapshot(s0);
    interp.pushSnapshot(s1);

    const SimulationState mid = interp.interpolate(10.05);
    CHECK_THAT(mid.tas, WithinAbs(105.0, 1e-9));
    CHECK_THAT(mid.ned_position.x, WithinAbs(5.0, 1e-9));
    CHECK_THAT(interp.interpolate(99.0).tas, WithinAbs(110.0, 1e-9)); // clamps, never extrapolates
}
