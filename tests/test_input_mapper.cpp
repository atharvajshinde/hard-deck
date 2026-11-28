#include "core/RingBuffer.hpp"
#include "input/InputMapper.hpp"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

using namespace Input;
using Catch::Approx;

namespace {
// Stand-in for SDL_GetScancodeFromName: single letters map to A=4..Z=29 like SDL; a few named keys.
int fakeScancode(std::string_view n) {
    static const std::map<std::string, int, std::less<>> named{
        {"Space", 44}, {"Return", 40}, {"Escape", 41}, {"Tab", 43}, {"Up", 82}, {"Down", 81},
        {"Left", 80}, {"Right", 79}, {"[", 47}, {"]", 48}, {"Backspace", 42}};
    if (n.size() == 1 && n[0] >= 'A' && n[0] <= 'Z') return 4 + (n[0] - 'A');
    auto it = named.find(n);
    return it == named.end() ? -1 : it->second;
}
int sc(char c) { return 4 + (c - 'A'); }

InputMapper defaultMapper() {
    InputMapper m;
    std::string err;
    REQUIRE(m.setBindings(defaultBindings(), fakeScancode, err));
    return m;
}

RawDeviceState joystick(const char* name, int axes = 4) {
    RawDeviceState d;
    d.connected = true;
    d.kind = DeviceKind::Joystick;
    std::snprintf(d.name, sizeof d.name, "%s", name);
    std::snprintf(d.guid, sizeof d.guid, "%s", "030000004f0400000ab1000011010000");
    d.numAxes = static_cast<uint8_t>(axes);
    d.numButtons = 16;
    d.numHats = 1;
    return d;
}
constexpr float kDt = 1.f / 120.f;
} // namespace

TEST_CASE("PilotInputFrame is a trivially copyable POD that survives a TripleBuffer", "[input][frame]") {
    STATIC_REQUIRE(std::is_trivially_copyable_v<PilotInputFrame>);
    Core::TripleBuffer<PilotInputFrame> buf;
    PilotInputFrame f{};
    f.sequence = 42; f.pitch = 0.25f; f.throttle = 0.8f;
    f.buttons = PilotInputFrame::bit(PilotAction::Trigger);
    buf.publish(f);
    const PilotInputFrame& g = buf.consume();
    CHECK(std::memcmp(&f, &g, sizeof f) == 0);
    CHECK(g.held(PilotAction::Trigger));
    CHECK_FALSE(g.held(PilotAction::Quit));
}

TEST_CASE("Unknown key names fail setBindings and keep old bindings", "[input][mapper]") {
    InputMapper m = defaultMapper();
    InputBindings b;
    ButtonBinding k;
    k.device = "keyboard"; k.source = ButtonSource::Key; k.key = "NoSuchKey";
    b.buttons.push_back(k);
    std::string err;
    CHECK_FALSE(m.setBindings(b, fakeScancode, err));
    CHECK(err.find("NoSuchKey") != std::string::npos);
    RawInputSnapshot raw;
    raw.km.keys.set(static_cast<size_t>(fakeScancode("Space")));
    CHECK(m.update(raw, kDt).held(PilotAction::Trigger));  // defaults still active
}

TEST_CASE("Keyboard virtual stick slews, saturates and self-centres", "[input][virtualstick]") {
    InputMapper m = defaultMapper();
    const float slew = m.virtualStick().config().keySlewRate;      // 2 /s
    const float centre = m.virtualStick().config().keyCentreRate;  // 4 /s
    RawInputSnapshot raw;
    raw.km.keys.set(static_cast<size_t>(sc('S')));  // pitch up (stick aft)

    PilotInputFrame f = m.update(raw, kDt);
    CHECK(f.pitch == Approx(slew * kDt));
    const int ticksToFull = static_cast<int>(std::ceil(1.f / (slew * kDt)));
    for (int i = 1; i < ticksToFull + 5; ++i) f = m.update(raw, kDt);
    CHECK(f.pitch == 1.f);

    raw.km.keys.reset();
    const int ticksToCentre = static_cast<int>(std::ceil(1.f / (centre * kDt)));
    for (int i = 0; i < ticksToCentre + 2; ++i) f = m.update(raw, kDt);
    CHECK(f.pitch == 0.f);

    raw.km.keys.set(static_cast<size_t>(sc('A')));  // roll left
    f = m.update(raw, kDt);
    CHECK(f.roll < 0.f);
}

TEST_CASE("Virtual throttle holds, mouse wheel steps it, mouse stick pulls aft", "[input][virtualstick]") {
    InputMapper m = defaultMapper();
    RawInputSnapshot raw;
    raw.km.keys.set(static_cast<size_t>(fakeScancode("Up")));
    PilotInputFrame f{};
    for (int i = 0; i < 120; ++i) f = m.update(raw, kDt);  // 1 s at 0.5 /s
    CHECK(f.throttle == Approx(0.5f).margin(1e-4));
    raw.km.keys.reset();
    for (int i = 0; i < 60; ++i) f = m.update(raw, kDt);
    CHECK(f.throttle == Approx(0.5f).margin(1e-4));  // holds
    raw.km.wheel = 2.f;
    f = m.update(raw, kDt);
    CHECK(f.throttle == Approx(0.6f).margin(1e-4));
    raw.km.wheel = 0.f;

    raw.km.mouseDy = 50.f;  // mouse pulled back
    f = m.update(raw, kDt);
    CHECK(f.pitch == Approx(50.f * 0.004f));
    raw.km.mouseDy = 0.f;
    f = m.update(raw, kDt);
    CHECK(f.pitch == Approx(50.f * 0.004f));  // centre rate 0: holds
}

TEST_CASE("Mouse-mode toggle switches the mouse to head look; view centre resets", "[input][virtualstick]") {
    InputMapper m = defaultMapper();
    RawInputSnapshot raw;
    raw.km.keys.set(static_cast<size_t>(fakeScancode("Tab")));
    PilotInputFrame f = m.update(raw, kDt);
    CHECK(f.wasPressed(PilotAction::MouseModeToggle));
    f = m.update(raw, kDt);  // still held: no second toggle
    CHECK_FALSE(f.wasPressed(PilotAction::MouseModeToggle));
    raw.km.keys.reset();
    raw.km.mouseDx = 100.f; raw.km.mouseDy = -40.f;
    f = m.update(raw, kDt);
    CHECK(f.headYaw == Approx(0.25f));
    CHECK(f.headPitch == Approx(0.1f));
    CHECK(f.roll == 0.f);
    raw.km.mouseDx = raw.km.mouseDy = 0.f;
    raw.km.mouseButtons = 1u << 1;  // middle = view centre
    f = m.update(raw, kDt);
    CHECK(f.headYaw == 0.f);
    CHECK(f.headPitch == 0.f);
}

TEST_CASE("Hardware axes go through curves; largest deflection wins", "[input][mapper]") {
    InputMapper m = defaultMapper();
    RawInputSnapshot raw;
    raw.devices[0] = joystick("Generic USB Stick");
    raw.devices[0].axes = {0.01f, 0.5f, -1.f, 0.f};  // roll inside deadzone, pitch half aft, throttle lever forward
    PilotInputFrame f = m.update(raw, kDt);
    CHECK(f.roll == 0.f);
    // deadzone 0.02, expo 0.2: t = 0.48/0.98
    const float t = 0.48f / 0.98f;
    CHECK(f.pitch == Approx(0.8f * t + 0.2f * t * t * t));
    CHECK(f.throttle == Approx(1.f));  // inverted full-range lever: -1 raw = full forward

    // A second stick pushing harder overrides; the keyboard can't out-vote a full deflection.
    raw.devices[1] = joystick("Other Stick");
    raw.devices[1].axes = {0.f, -1.f, 1.f, 0.f};
    raw.km.keys.set(static_cast<size_t>(sc('S')));
    f = m.update(raw, kDt);
    CHECK(f.pitch == -1.f);
}

TEST_CASE("Hardware throttle overrides the virtual one and hands over on unplug", "[input][mapper]") {
    InputMapper m = defaultMapper();
    RawInputSnapshot raw;
    raw.devices[0] = joystick("HOTAS");
    raw.devices[0].axes[2] = 0.f;  // lever at mid
    PilotInputFrame f = m.update(raw, kDt);
    CHECK(f.throttle == Approx(0.5f));
    raw.devices[0] = {};  // unplugged
    f = m.update(raw, kDt);
    CHECK(f.throttle == Approx(0.5f));  // no jump to idle
}

TEST_CASE("Buttons and hats produce held/pressed/released edges and trim", "[input][mapper]") {
    InputMapper m = defaultMapper();
    RawInputSnapshot raw;
    raw.devices[0] = joystick("Stick");
    raw.devices[0].buttons = 1u;   // trigger
    raw.devices[0].hats[0] = 4;    // hat down = trim nose up
    PilotInputFrame f = m.update(raw, kDt);
    CHECK(f.held(PilotAction::Trigger));
    CHECK(f.wasPressed(PilotAction::Trigger));
    CHECK(f.trimPitch == 1.f);
    f = m.update(raw, kDt);
    CHECK(f.held(PilotAction::Trigger));
    CHECK_FALSE(f.wasPressed(PilotAction::Trigger));
    raw.devices[0].buttons = 0;
    raw.devices[0].hats[0] = 4 | 8;  // down-left diagonal: nose up + roll left
    f = m.update(raw, kDt);
    CHECK(f.wasReleased(PilotAction::Trigger));
    CHECK(f.trimPitch == 1.f);
    CHECK(f.trimRoll == -1.f);
    CHECK(f.sequence == 3);
}

TEST_CASE("Gamepad bindings only match gamepads; device name and guid matching", "[input][mapper]") {
    InputBindings b;
    b.axes.push_back({"guid:030000004F0400000AB1000011010000", 0, PilotAxis::Yaw, AxisRange::Bipolar, {}});
    b.axes.push_back({"pedals", 1, PilotAxis::BrakeLeft, AxisRange::Half, {}});
    b.axes.push_back({"gamepad", 0, PilotAxis::Roll, AxisRange::Bipolar, {}});
    InputMapper m;
    std::string err;
    REQUIRE(m.setBindings(b, fakeScancode, err));

    RawInputSnapshot raw;
    raw.devices[0] = joystick("Stick");
    raw.devices[0].axes[0] = 0.4f;
    raw.devices[1] = joystick("MFG Crosswind Rudder PEDALS");
    std::snprintf(raw.devices[1].guid, sizeof raw.devices[1].guid, "%s", "0300ffff000000000000000000000000");
    raw.devices[1].axes[1] = 0.7f;
    PilotInputFrame f = m.update(raw, kDt);
    CHECK(f.yaw == Approx(0.4f));
    CHECK(f.brakeLeft == Approx(0.7f));
    CHECK(f.roll == 0.f);  // no gamepad connected
    raw.devices[2].connected = true;
    raw.devices[2].kind = DeviceKind::Gamepad;
    raw.devices[2].numAxes = 6;
    raw.devices[2].axes[0] = -0.3f;
    f = m.update(raw, kDt);
    CHECK(f.roll == Approx(-0.3f));
}

TEST_CASE("Wheel-brake action gives full toe brakes", "[input][mapper]") {
    InputMapper m = defaultMapper();
    RawInputSnapshot raw;
    raw.km.keys.set(static_cast<size_t>(sc('B')));
    PilotInputFrame f = m.update(raw, kDt);
    CHECK(f.brakeLeft == 1.f);
    CHECK(f.brakeRight == 1.f);
}

TEST_CASE("Same input script yields byte-identical frames (replay determinism)", "[input][mapper]") {
    auto run = [] {
        InputMapper m = defaultMapper();
        std::vector<PilotInputFrame> out;
        RawInputSnapshot raw;
        raw.devices[0] = joystick("Stick");
        for (int i = 0; i < 600; ++i) {
            raw.km.keys.reset();
            if ((i / 37) % 2) raw.km.keys.set(static_cast<size_t>(sc('D')));
            if ((i / 53) % 3 == 1) raw.km.keys.set(static_cast<size_t>(fakeScancode("Up")));
            raw.km.mouseDx = static_cast<float>((i * 7) % 11) - 5.f;
            raw.km.mouseDy = static_cast<float>((i * 3) % 13) - 6.f;
            raw.devices[0].axes[1] = static_cast<float>((i % 200) - 100) / 100.f;
            raw.devices[0].buttons = (i % 90) < 10 ? 1u : 0u;
            out.push_back(m.update(raw, kDt));
        }
        return out;
    };
    const auto a = run(), b = run();
    REQUIRE(a.size() == b.size());
    CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(PilotInputFrame)) == 0);
}
