#include "input/VirtualStick.hpp"
#include <algorithm>
#include <cmath>

namespace Input {
namespace {
constexpr float kPi = 3.14159265358979f;
constexpr float kHeadYawLimit = kPi;           // look straight back
constexpr float kHeadPitchLimit = 1.4f;        // ~80 deg up/down

// Move a key-driven axis: towards ±1 while exactly one direction is held, otherwise back to 0.
float slewAxis(float v, bool pos, bool neg, float slew, float centre, float dt) noexcept {
    if (pos != neg) {
        const float target = pos ? 1.f : -1.f;
        // Reversing direction passes through centre at the faster of the two rates.
        const float rate = (v * target < 0.f) ? std::max(slew, centre) : slew;
        const float step = rate * dt;
        return target > 0.f ? std::min(v + step, 1.f) : std::max(v - step, -1.f);
    }
    const float step = centre * dt;
    if (v > 0.f) return std::max(v - step, 0.f);
    return std::min(v + step, 0.f);
}

float decayTowardZero(float v, float rate, float dt) noexcept {
    if (rate <= 0.f) return v;
    const float k = std::clamp(1.f - rate * dt, 0.f, 1.f);
    return v * k;
}
} // namespace

void VirtualStick::toggleMouseMode() noexcept {
    m_cfg.mouseMode = m_cfg.mouseMode == MouseMode::Stick ? MouseMode::Look : MouseMode::Stick;
    m_mousePitch = m_mouseRoll = 0.f;
}

void VirtualStick::setThrottle(float t) noexcept { m_throttle = std::clamp(t, 0.f, 1.f); }

void VirtualStick::step(const VirtualStickInput& in, float dt) noexcept {
    const auto& c = m_cfg;
    m_keyPitch = slewAxis(m_keyPitch, in.pitchUp, in.pitchDown, c.keySlewRate, c.keyCentreRate, dt);
    m_keyRoll  = slewAxis(m_keyRoll, in.rollRight, in.rollLeft, c.keySlewRate, c.keyCentreRate, dt);
    m_keyYaw   = slewAxis(m_keyYaw, in.yawRight, in.yawLeft, c.keySlewRate, c.keyCentreRate, dt);

    if (in.throttleUp != in.throttleDown)
        m_throttle += (in.throttleUp ? 1.f : -1.f) * c.throttleRate * dt;
    m_throttle = std::clamp(m_throttle + in.wheel * c.wheelThrottleStep, 0.f, 1.f);

    switch (c.mouseMode) {
        case MouseMode::Stick:
            // Pulling the mouse back (+dy, towards the user) pulls the stick aft = nose up.
            m_mousePitch = std::clamp(decayTowardZero(m_mousePitch, c.mouseCentreRate, dt) +
                                          in.mouseDy * c.mouseSensitivity, -1.f, 1.f);
            m_mouseRoll = std::clamp(decayTowardZero(m_mouseRoll, c.mouseCentreRate, dt) +
                                         in.mouseDx * c.mouseSensitivity, -1.f, 1.f);
            break;
        case MouseMode::Look:
            m_headYaw = std::clamp(m_headYaw + in.mouseDx * c.lookSensitivity, -kHeadYawLimit, kHeadYawLimit);
            m_headPitch = std::clamp(m_headPitch - in.mouseDy * c.lookSensitivity, -kHeadPitchLimit, kHeadPitchLimit);
            break;
        case MouseMode::Off:
            break;
    }
}

float VirtualStick::pitch() const noexcept { return std::clamp(m_keyPitch + m_mousePitch, -1.f, 1.f); }
float VirtualStick::roll() const noexcept { return std::clamp(m_keyRoll + m_mouseRoll, -1.f, 1.f); }

bool VirtualStick::active() const noexcept {
    return m_keyPitch != 0.f || m_keyRoll != 0.f || m_keyYaw != 0.f || m_mousePitch != 0.f || m_mouseRoll != 0.f;
}

} // namespace Input
