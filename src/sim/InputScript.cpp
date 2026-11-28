#include "sim/InputScript.hpp"

namespace Sim {

bool parseInputScript(std::string_view name, InputScript& out) noexcept {
    if (name == "none")     { out = InputScript::None; return true; }
    if (name == "climb")    { out = InputScript::Climb; return true; }
    if (name == "bank")     { out = InputScript::Bank; return true; }
    if (name == "level")    { out = InputScript::Level; return true; }
    if (name == "fire")     { out = InputScript::Fire; return true; }
    if (name == "maneuver") { out = InputScript::Maneuver; return true; }
    return false;
}

namespace {
constexpr uint64_t sec(double s) noexcept { return static_cast<uint64_t>(s * 120.0); }
constexpr bool in(uint64_t t, double a, double b) noexcept { return t >= sec(a) && t < sec(b); }

// Keyboard deflections used by the M0 tests, normalised to the virtual-stick range.
constexpr double KEY_PITCH = 0.36 / 0.42;
constexpr double KEY_ROLL  = 0.34 / 0.38;
} // namespace

void applyInputScript(InputScript script, uint64_t t, PilotInputFrame& f) noexcept {
    switch (script) {
        case InputScript::None: break;
        case InputScript::Climb:
            if (in(t, 0.03, 1.33)) f.stickPitch = -KEY_PITCH;
            break;
        case InputScript::Bank:
            if (in(t, 0.03, 1.33)) f.stickRoll = KEY_ROLL;
            break;
        case InputScript::Level:
            if (in(t, 0.03, 0.42)) f.stickRoll = KEY_ROLL;
            if (t >= sec(0.42)) f.buttons |= Buttons::AutoLevel;
            break;
        case InputScript::Fire:
            if (in(t, 0.03, 0.67)) f.buttons |= Buttons::Trigger;
            break;
        case InputScript::Maneuver:
            // Exercises every input channel: pull, roll, rudder, throttle, trim, gun,
            // SAS off/on, auto-level, cage knob, starter edge and weapons reset.
            if (in(t, 1.0, 4.0))   f.stickPitch = -0.6;
            if (in(t, 5.0, 7.0))   f.stickRoll = 0.8;
            if (in(t, 7.0, 9.0))   f.stickRoll = -0.8;
            if (in(t, 9.0, 10.0))  f.rudder = 0.5;
            if (in(t, 10.0, 20.0)) f.throttle = 1.0;
            if (in(t, 20.0, 25.0)) f.throttle = 0.4;
            if (in(t, 12.0, 14.0)) f.buttons |= Buttons::Trigger;
            if (in(t, 15.0, 18.0)) { f.buttons &= ~Buttons::SasOn; f.stickPitch = -0.1; }
            if (in(t, 18.0, 24.0)) f.buttons |= Buttons::AutoLevel;
            if (in(t, 26.0, 27.0)) f.buttons |= Buttons::CageKnob;
            if (t >= sec(28.0))    f.pitchTrim = -0.010;
            if (t == sec(30.0))    f.buttons |= Buttons::StarterToggle;
            if (t == sec(32.0))    f.buttons |= Buttons::WeaponsReset;
            if (in(t, 33.0, 34.0)) f.buttons |= Buttons::Trigger;
            break;
    }
}

} // namespace Sim
