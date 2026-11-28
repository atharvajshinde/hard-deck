#include "input/InputMapper.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace Input {
namespace {
std::string lower(std::string_view s) {
    std::string r(s);
    for (char& c : r) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return r;
}

// Case-insensitive substring search over a NUL-terminated fixed buffer; no allocation.
bool containsLower(const char* hay, const std::string& needleLower) noexcept {
    const size_t n = needleLower.size();
    if (n == 0) return true;
    for (const char* h = hay; *h; ++h) {
        size_t i = 0;
        while (i < n && h[i] && std::tolower(static_cast<unsigned char>(h[i])) == needleLower[i]) ++i;
        if (i == n) return true;
    }
    return false;
}

bool isUnipolar(PilotAxis a) noexcept {
    return a == PilotAxis::Throttle || a == PilotAxis::BrakeLeft || a == PilotAxis::BrakeRight;
}
} // namespace

bool InputMapper::DeviceMatch::matches(const RawDeviceState& d) const noexcept {
    if (!d.connected) return false;
    switch (kind) {
        case Kind::Keyboard:
        case Kind::Mouse: return false;
        case Kind::Gamepad: return d.kind == DeviceKind::Gamepad;
        case Kind::Joystick: return d.kind == DeviceKind::Joystick;
        case Kind::Any: return true;
        case Kind::Guid: return containsLower(d.guid, pattern) && std::strlen(d.guid) == pattern.size();
        case Kind::Name: return containsLower(d.name, pattern);
    }
    return false;
}

InputMapper::InputMapper() = default;

bool InputMapper::setBindings(const InputBindings& b, const KeyResolver& resolveKey, std::string& err) {
    auto compileMatch = [](const std::string& dev) {
        DeviceMatch m;
        const std::string l = lower(dev);
        using K = DeviceMatch::Kind;
        if (l == "keyboard") m.kind = K::Keyboard;
        else if (l == "mouse") m.kind = K::Mouse;
        else if (l == "gamepad") m.kind = K::Gamepad;
        else if (l == "joystick") m.kind = K::Joystick;
        else if (l == "*") m.kind = K::Any;
        else if (l.rfind("guid:", 0) == 0) { m.kind = K::Guid; m.pattern = l.substr(5); }
        else { m.kind = K::Name; m.pattern = l; }
        return m;
    };

    std::vector<CompiledAxis> axes;
    std::vector<CompiledButton> buttons;
    for (const auto& a : b.axes) {
        if (a.axis < 0 || a.axis >= kMaxAxes) { err = "axis index out of range for device " + a.device; return false; }
        axes.push_back({compileMatch(a.device), a.axis, a.target, a.range, a.curve});
    }
    for (const auto& bb : b.buttons) {
        CompiledButton cb{compileMatch(bb.device), bb.source, bb.index, bb.hatMask, bb.isControl,
                          bb.isControl ? static_cast<uint8_t>(bb.control) : static_cast<uint8_t>(bb.action)};
        if (bb.source == ButtonSource::Key) {
            const int sc = resolveKey ? resolveKey(bb.key) : -1;
            if (sc < 0 || sc >= kMaxKeys) { err = "unknown key name \"" + bb.key + "\""; return false; }
            cb.index = sc;
        } else if (bb.source == ButtonSource::Button && bb.index >= kMaxButtons) {
            err = "button index out of range"; return false;
        } else if (bb.source == ButtonSource::Hat && bb.index >= kMaxHats) {
            err = "hat index out of range"; return false;
        }
        buttons.push_back(std::move(cb));
    }
    m_axes = std::move(axes);
    m_buttons = std::move(buttons);
    m_stick.setConfig(b.virtualStick);
    return true;
}

bool InputMapper::buttonDown(const CompiledButton& b, const RawInputSnapshot& raw) const noexcept {
    switch (b.source) {
        case ButtonSource::Key: return raw.km.keys.test(static_cast<size_t>(b.index));
        case ButtonSource::MouseButton: return (raw.km.mouseButtons >> b.index) & 1u;
        case ButtonSource::Button:
            for (const auto& d : raw.devices)
                if (b.match.matches(d) && b.index < d.numButtons && ((d.buttons >> b.index) & 1u)) return true;
            return false;
        case ButtonSource::Hat:
            for (const auto& d : raw.devices)
                if (b.match.matches(d) && b.index < d.numHats && (d.hats[b.index] & b.hatMask) == b.hatMask) return true;
            return false;
    }
    return false;
}

PilotInputFrame InputMapper::update(const RawInputSnapshot& raw, float dt) noexcept {
    // 1. Digital inputs.
    uint32_t actions = 0;
    bool ctl[static_cast<size_t>(StickControl::Count)] = {};
    for (const auto& b : m_buttons) {
        if (!buttonDown(b, raw)) continue;
        if (b.isControl) ctl[b.id] = true;
        else actions |= 1u << b.id;
    }
    auto c = [&](StickControl s) { return ctl[static_cast<size_t>(s)]; };

    PilotInputFrame f{};
    f.sequence = m_last.sequence + 1;
    f.buttons = actions;
    f.pressed = actions & ~m_last.buttons;
    f.released = ~actions & m_last.buttons;

    // 2. Virtual stick (keyboard, mouse and any button-bound StickControls).
    if (f.wasPressed(PilotAction::MouseModeToggle)) m_stick.toggleMouseMode();
    if (f.wasPressed(PilotAction::ViewCenter)) m_stick.recentreHead();
    VirtualStickInput vin;
    vin.pitchUp = c(StickControl::PitchUp);     vin.pitchDown = c(StickControl::PitchDown);
    vin.rollLeft = c(StickControl::RollLeft);   vin.rollRight = c(StickControl::RollRight);
    vin.yawLeft = c(StickControl::YawLeft);     vin.yawRight = c(StickControl::YawRight);
    vin.throttleUp = c(StickControl::ThrottleUp); vin.throttleDown = c(StickControl::ThrottleDown);
    vin.mouseDx = raw.km.mouseDx; vin.mouseDy = raw.km.mouseDy; vin.wheel = raw.km.wheel;
    m_stick.step(vin, dt);

    // 3. Hardware axes.
    float axis[static_cast<size_t>(PilotAxis::Count)] = {};
    bool hwThrottle = false;
    for (const auto& a : m_axes) {
        for (const auto& d : raw.devices) {
            if (!a.match.matches(d) || a.axis >= d.numAxes) continue;
            const float r = d.axes[static_cast<size_t>(a.axis)];
            float v;
            if (isUnipolar(a.target)) {
                const float u = a.range == AxisRange::Full ? 0.5f * (r + 1.f) : r;
                v = a.curve.applyUnipolar(u);
            } else {
                v = a.curve.apply(r);
            }
            float& slot = axis[static_cast<size_t>(a.target)];
            if (a.target == PilotAxis::Throttle && !hwThrottle) { slot = v; hwThrottle = true; }
            else if (std::fabs(v) > std::fabs(slot)) slot = v;
        }
    }
    auto pick = [](float hw, float vs) { return std::fabs(vs) > std::fabs(hw) ? vs : hw; };
    f.pitch = pick(axis[size_t(PilotAxis::Pitch)], m_stick.pitch());
    f.roll = pick(axis[size_t(PilotAxis::Roll)], m_stick.roll());
    f.yaw = pick(axis[size_t(PilotAxis::Yaw)], m_stick.yaw());
    f.throttle = hwThrottle ? axis[size_t(PilotAxis::Throttle)] : m_stick.throttle();
    if (hwThrottle) m_stick.setThrottle(f.throttle);  // no jump if the HOTAS is unplugged
    const float digitalBrake = f.held(PilotAction::WheelBrakes) ? 1.f : 0.f;
    f.brakeLeft = std::max(axis[size_t(PilotAxis::BrakeLeft)], digitalBrake);
    f.brakeRight = std::max(axis[size_t(PilotAxis::BrakeRight)], digitalBrake);

    auto dir = [&](StickControl pos, StickControl neg) { return (c(pos) ? 1.f : 0.f) - (c(neg) ? 1.f : 0.f); };
    f.trimPitch = dir(StickControl::TrimNoseUp, StickControl::TrimNoseDown);
    f.trimRoll = dir(StickControl::TrimRollRight, StickControl::TrimRollLeft);
    f.trimYaw = dir(StickControl::TrimYawRight, StickControl::TrimYawLeft);
    f.headYaw = m_stick.headYaw();
    f.headPitch = m_stick.headPitch();

    m_last = f;
    return f;
}

} // namespace Input
