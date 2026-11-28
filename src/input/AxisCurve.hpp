#pragma once
// Axis response shaping: deadzone, saturation, expo and invert.
namespace Input {

struct AxisCurve {
    float deadzone   = 0.0f;  // |x| below this reads 0. Output is rescaled so it is continuous at the edge.
    float saturation = 1.0f;  // |x| at or above this reads full scale (compensates for sticks that never reach 1).
    float expo       = 0.0f;  // 0 = linear, 1 = pure cubic. out = (1-e)·t + e·t³ (the usual RC "expo").
    bool  invert     = false;

    bool operator==(const AxisCurve&) const = default;

    // Validate ranges: 0 <= deadzone < saturation <= 1, 0 <= expo <= 1.
    [[nodiscard]] bool valid() const noexcept;

    // Bipolar axis: raw in [-1,1] -> [-1,1]; odd-symmetric, monotonic.
    [[nodiscard]] float apply(float raw) const noexcept;

    // Unipolar axis (throttle, brakes): raw in [0,1] -> [0,1]. invert maps raw to 1-raw;
    // the deadzone sits at the low end, saturation at the high end.
    [[nodiscard]] float applyUnipolar(float raw) const noexcept;
};

} // namespace Input
