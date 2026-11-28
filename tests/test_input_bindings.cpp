#include "input/InputBindings.hpp"
#include <catch2/catch_test_macros.hpp>
#include <cstdio>
#include <filesystem>

using namespace Input;

TEST_CASE("Default bindings parse", "[input][bindings]") {
    InputBindings b;
    std::string err;
    REQUIRE(parseBindings(defaultBindingsJson(), b, err));
    CHECK(err.empty());
    CHECK_FALSE(b.axes.empty());
    CHECK_FALSE(b.buttons.empty());
    CHECK(defaultBindings() == b);
}

TEST_CASE("Bindings round-trip through JSON", "[input][bindings]") {
    InputBindings b = defaultBindings();
    b.virtualStick.mouseMode = MouseMode::Look;
    b.virtualStick.mouseSensitivity = 0.0031f;
    b.axes.push_back({"guid:0300abcd", 5, PilotAxis::Yaw, AxisRange::Bipolar, {0.07f, 0.93f, 0.25f, true}});
    ButtonBinding hat;
    hat.device = "Thrustmaster";
    hat.source = ButtonSource::Hat;
    hat.index = 1;
    hat.hatMask = 9;
    hat.isControl = true;
    hat.control = StickControl::TrimYawLeft;
    b.buttons.push_back(hat);

    const std::string text = toJson(b);
    InputBindings back;
    std::string err;
    REQUIRE(parseBindings(text, back, err));
    CHECK(back == b);
    CHECK(toJson(back) == text);
}

TEST_CASE("Bindings file save and load", "[input][bindings]") {
    const auto path = (std::filesystem::temp_directory_path() / "harddeck_bindings_test.json").string();
    std::string err;
    REQUIRE(saveBindingsFile(path, defaultBindings(), err));
    InputBindings b;
    REQUIRE(loadBindingsFile(path, b, err));
    CHECK(b == defaultBindings());
    std::remove(path.c_str());
    CHECK_FALSE(loadBindingsFile(path, b, err));
}

TEST_CASE("Bad bindings are rejected with a message", "[input][bindings]") {
    InputBindings b = defaultBindings();
    const InputBindings before = b;
    std::string err;
    const char* bad[] = {
        "{ not json",
        "[]",
        R"({"version": 2})",
        R"({"axes": [{"device": "joystick", "axis": 0, "target": "elevon"}]})",
        R"({"axes": [{"device": "joystick", "axis": -1, "target": "pitch"}]})",
        R"({"axes": [{"device": "joystick", "axis": 0, "target": "pitch", "deadzone": 0.6, "saturation": 0.5}]})",
        R"({"axes": [{"device": "joystick", "axis": 0, "target": "pitch", "invert": 1}]})",
        R"({"buttons": [{"device": "keyboard", "key": "A"}]})",
        R"({"buttons": [{"device": "keyboard", "key": "A", "button": 1, "action": "trigger"}]})",
        R"({"buttons": [{"device": "joystick", "hat": 0, "direction": "sideways", "action": "trigger"}]})",
        R"({"buttons": [{"device": "keyboard", "key": "A", "action": "eject"}]})",
        R"({"virtual_stick": {"mouse_mode": "joystick"}})",
    };
    for (const char* text : bad) {
        INFO(text);
        err.clear();
        CHECK_FALSE(parseBindings(text, b, err));
        CHECK_FALSE(err.empty());
        CHECK(b == before);
    }
}

TEST_CASE("Unknown keys are ignored and defaults filled in", "[input][bindings]") {
    InputBindings b;
    std::string err;
    REQUIRE(parseBindings(R"({"comment": "x", "axes": [{"device": "gamepad", "axis": 2, "target": "throttle", "future": 1}]})", b, err));
    REQUIRE(b.axes.size() == 1);
    CHECK(b.axes[0].range == AxisRange::Full);  // unipolar target defaults to the full-range lever
    CHECK(b.axes[0].curve == AxisCurve{});
}

TEST_CASE("Enum name tables are complete and unique", "[input][bindings]") {
    for (unsigned i = 0; i < unsigned(PilotAction::Count); ++i)
        CHECK(pilotActionFromString(toString(PilotAction(i))) == PilotAction(i));
    for (unsigned i = 0; i < unsigned(PilotAxis::Count); ++i)
        CHECK(pilotAxisFromString(toString(PilotAxis(i))) == PilotAxis(i));
    for (unsigned i = 0; i < unsigned(StickControl::Count); ++i)
        CHECK(stickControlFromString(toString(StickControl(i))) == StickControl(i));
}
