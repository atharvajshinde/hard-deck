#pragma once
#include "core/MathTypes.hpp"
#include <algorithm>
#include <cmath>

namespace Weapons {

// Oriented box hitbox, centre + attitude (body->NED) + half extents (body axes, m).
struct Hitbox {
    Core::Math::Vec3 centre{};
    Core::Math::Quat attitude{1.0, 0.0, 0.0, 0.0};
    Core::Math::Vec3 half{7.5, 4.7, 2.5};
};

// Segment p0->p1 versus oriented box (slab method in the box frame). On hit returns the
// segment fraction in [0,1] of first contact.
[[nodiscard]] inline bool segmentVsBox(const Core::Math::Vec3& p0, const Core::Math::Vec3& p1,
                                       const Hitbox& box, double& tHit) noexcept {
    const auto a = box.attitude.conjugateRotate(p0 - box.centre);
    const auto b = box.attitude.conjugateRotate(p1 - box.centre);
    const double o[3] = {a.x, a.y, a.z};
    const double d[3] = {b.x - a.x, b.y - a.y, b.z - a.z};
    const double h[3] = {box.half.x, box.half.y, box.half.z};
    double t0 = 0.0, t1 = 1.0;
    for (int i = 0; i < 3; ++i) {
        if (std::abs(d[i]) < 1e-12) {
            if (std::abs(o[i]) > h[i]) return false;
            continue;
        }
        double ta = (-h[i] - o[i]) / d[i];
        double tb = (h[i] - o[i]) / d[i];
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    tHit = t0;
    return true;
}

// Swept test for a round moving p0->p1 while the target moves c0->c1 over the same interval:
// done in the target's frame so a fast crossing target cannot slip between samples.
[[nodiscard]] inline bool sweptRoundVsBox(const Core::Math::Vec3& p0, const Core::Math::Vec3& p1,
                                          const Core::Math::Vec3& c0, const Core::Math::Vec3& c1,
                                          const Hitbox& box, double& tHit) noexcept {
    Hitbox b = box;
    b.centre = Core::Math::Vec3{0.0, 0.0, 0.0};
    return segmentVsBox(p0 - c0, p1 - c1, b, tHit);
}

} // namespace Weapons
