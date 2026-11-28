#include "input/AxisCurve.hpp"
#include <algorithm>
#include <cmath>

namespace Input {

bool AxisCurve::valid() const noexcept {
    return deadzone >= 0.f && deadzone < saturation && saturation <= 1.f && expo >= 0.f && expo <= 1.f;
}

namespace {
// Magnitude shaping shared by both variants: a in [0,1] -> [0,1].
float shape(const AxisCurve& c, float a) noexcept {
    if (!(a > c.deadzone)) return 0.f;  // also catches NaN
    float t = std::min((a - c.deadzone) / (c.saturation - c.deadzone), 1.f);
    return (1.f - c.expo) * t + c.expo * t * t * t;
}
} // namespace

float AxisCurve::apply(float raw) const noexcept {
    float x = std::clamp(raw, -1.f, 1.f);
    if (invert) x = -x;
    float m = shape(*this, std::fabs(x));
    return x < 0.f ? -m : m;
}

float AxisCurve::applyUnipolar(float raw) const noexcept {
    float x = std::clamp(raw, 0.f, 1.f);
    if (invert) x = 1.f - x;
    return shape(*this, x);
}

} // namespace Input
