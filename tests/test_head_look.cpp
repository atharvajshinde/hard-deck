#include "render/HeadLook.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using Catch::Matchers::WithinAbs;
using Render::HeadLook;

TEST_CASE("Head look basis stays orthonormal and points where expected", "[headlook]") {
    HeadLook h{};
    // Centred: forward is -z, tilted down by the design-eye angle.
    CHECK(h.forward().z < -0.99);
    CHECK(h.forward().y < 0.0);

    h.yaw = Core::Math::HALF_PI; // look right
    h.pitch = -HeadLook::BASE_PITCH;
    CHECK_THAT(h.forward().x, WithinAbs(1.0, 1e-9));
    CHECK_THAT(h.up().y, WithinAbs(1.0, 1e-9));

    for (double y : {-2.0, -0.5, 0.0, 1.0, 2.7}) {
        for (double p : {-0.8, 0.0, 0.7, 1.5}) {
            h.yaw = y;
            h.pitch = p;
            CHECK_THAT(h.forward().length(), WithinAbs(1.0, 1e-12));
            CHECK_THAT(h.up().length(), WithinAbs(1.0, 1e-12));
            CHECK_THAT(h.forward().dot(h.up()), WithinAbs(0.0, 1e-12));
        }
    }
}

TEST_CASE("Head look clamps and recentres", "[headlook]") {
    HeadLook h{};
    h.applyMouse(1e6, -1e6);
    CHECK(h.yaw == HeadLook::YAW_LIMIT);
    CHECK(h.pitch == HeadLook::PITCH_MAX);
    h.recentre();
    for (int i = 0; i < 240; ++i) h.update(1.0 / 60.0);
    CHECK(h.yaw == 0.0);
    CHECK(h.pitch == 0.0);
    CHECK_FALSE(h.recentring);
}
