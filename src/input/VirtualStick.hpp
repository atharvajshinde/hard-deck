#pragma once
// Keyboard + mouse "virtual stick" for players without a HOTAS. Pure, deterministic logic:
// step() is called once per input tick with a fixed dt and the current digital/mouse state.
#include "input/InputBindings.hpp"

namespace Input {

struct VirtualStickInput {
    bool pitchUp = false, pitchDown = false;
    bool rollLeft = false, rollRight = false;
    bool yawLeft = false, yawRight = false;
    bool throttleUp = false, throttleDown = false;
    float mouseDx = 0.f, mouseDy = 0.f;  // relative mouse counts since last step (+x right, +y down screen)
    float wheel = 0.f;                   // wheel notches since last step (+ = away from the user)
};

class VirtualStick {
public:
    explicit VirtualStick(const VirtualStickConfig& cfg = {}) noexcept : m_cfg(cfg) {}

    void setConfig(const VirtualStickConfig& cfg) noexcept { m_cfg = cfg; }
    [[nodiscard]] const VirtualStickConfig& config() const noexcept { return m_cfg; }
    void setMouseMode(MouseMode m) noexcept { m_cfg.mouseMode = m; }
    void toggleMouseMode() noexcept;

    void step(const VirtualStickInput& in, float dt) noexcept;
    // Zero key and mouse deflection (auto-level, cage, trim reset); throttle and head are kept.
    void centreStick() noexcept { m_keyPitch = m_keyRoll = m_keyYaw = m_mousePitch = m_mouseRoll = 0.f; }
    void recentreHead() noexcept { m_headYaw = m_headPitch = 0.f; }
    void reset() noexcept { *this = VirtualStick(m_cfg); }
    void setThrottle(float t) noexcept;

    // Combined key + mouse deflection, clamped to [-1,1].
    [[nodiscard]] float pitch() const noexcept;
    [[nodiscard]] float roll() const noexcept;
    [[nodiscard]] float yaw() const noexcept { return m_keyYaw; }
    [[nodiscard]] float throttle() const noexcept { return m_throttle; }
    [[nodiscard]] float headYaw() const noexcept { return m_headYaw; }
    [[nodiscard]] float headPitch() const noexcept { return m_headPitch; }
    // True when any key or mouse input is currently deflecting the stick.
    [[nodiscard]] bool active() const noexcept;

private:
    VirtualStickConfig m_cfg;
    float m_keyPitch = 0.f, m_keyRoll = 0.f, m_keyYaw = 0.f;
    float m_mousePitch = 0.f, m_mouseRoll = 0.f;
    float m_throttle = 0.f;
    float m_headYaw = 0.f, m_headPitch = 0.f;
};

} // namespace Input
