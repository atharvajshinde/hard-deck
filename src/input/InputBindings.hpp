#pragma once
// Binding model and its JSON form (bindings file). See defaultBindingsJson() for an example.
//
// Device match strings:
//   "keyboard" / "mouse"     the keyboard or mouse (key / mouse-button bindings only)
//   "gamepad"                any device SDL recognises as a gamepad (SDL_GamepadAxis/Button indices)
//   "joystick"               any other joystick: HOTAS sticks, throttles, pedals (raw indices)
//   "*"                      any controller
//   "guid:<32 hex>"          one specific device
//   anything else            case-insensitive substring of the device name
#include "input/AxisCurve.hpp"
#include "input/PilotInputFrame.hpp"
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace Input {

enum class PilotAxis : uint8_t { Pitch, Roll, Yaw, Throttle, BrakeLeft, BrakeRight, Count };

// Digital controls that drive the virtual stick/throttle/trim (keys, buttons, hats).
enum class StickControl : uint8_t {
    PitchUp, PitchDown, RollLeft, RollRight, YawLeft, YawRight,
    ThrottleUp, ThrottleDown,
    TrimNoseUp, TrimNoseDown, TrimRollLeft, TrimRollRight, TrimYawLeft, TrimYawRight,
    Count
};

// How the raw normalized device value is read before the curve.
enum class AxisRange : uint8_t {
    Bipolar,   // raw [-1,1] used as is (sticks, pedals)
    Full,      // raw [-1,1] mapped to [0,1] (a joystick throttle lever)
    Half,      // raw [0,1] used as is (gamepad triggers)
};

enum class MouseMode : uint8_t { Stick, Look, Off };

struct AxisBinding {
    std::string device = "joystick";
    int axis = 0;
    PilotAxis target = PilotAxis::Pitch;
    AxisRange range = AxisRange::Bipolar;
    AxisCurve curve{};
    bool operator==(const AxisBinding&) const = default;
};

enum class ButtonSource : uint8_t { Button, Hat, Key, MouseButton };

struct ButtonBinding {
    std::string device = "joystick";
    ButtonSource source = ButtonSource::Button;
    int index = 0;            // button / hat / mouse-button index (0 = left, 1 = middle, 2 = right)
    uint8_t hatMask = 0;      // SDL hat bits: up 1, right 2, down 4, left 8
    std::string key;          // SDL scancode name for ButtonSource::Key, e.g. "Space", "W", "Page Up"
    bool isControl = false;   // true: `control` is used; false: `action`
    PilotAction action = PilotAction::Trigger;
    StickControl control = StickControl::PitchUp;
    bool operator==(const ButtonBinding&) const = default;
};

struct VirtualStickConfig {
    float keySlewRate      = 2.0f;   // stick travel per second while a key is held [1/s]
    float keyCentreRate    = 4.0f;   // return-to-centre rate after release [1/s]
    float throttleRate     = 0.5f;   // throttle travel per second for ThrottleUp/Down [1/s]
    float wheelThrottleStep = 0.05f; // throttle per mouse-wheel notch
    MouseMode mouseMode    = MouseMode::Stick;
    float mouseSensitivity = 0.004f; // stick travel per mouse count
    float mouseCentreRate  = 0.0f;   // spring back towards centre [1/s]; 0 = mouse stick holds position
    float lookSensitivity  = 0.0025f;// head-look [rad] per mouse count
    bool operator==(const VirtualStickConfig&) const = default;
};

struct InputBindings {
    int version = 1;
    VirtualStickConfig virtualStick{};
    std::vector<AxisBinding> axes;
    std::vector<ButtonBinding> buttons;
    bool operator==(const InputBindings&) const = default;
};

inline constexpr int kBindingsSchemaVersion = 1;

// Parse a bindings document. Returns false and sets `err` (and leaves `out` untouched) on error.
bool parseBindings(std::string_view json, InputBindings& out, std::string& err);
std::string toJson(const InputBindings& b);   // pretty-printed, round-trips through parseBindings

bool loadBindingsFile(const std::string& path, InputBindings& out, std::string& err);
bool saveBindingsFile(const std::string& path, const InputBindings& b, std::string& err);

std::string_view defaultBindingsJson() noexcept;
InputBindings defaultBindings();

// Name tables used by the JSON form (snake_case).
std::string_view toString(PilotAction);
std::string_view toString(PilotAxis);
std::string_view toString(StickControl);
std::optional<PilotAction> pilotActionFromString(std::string_view);
std::optional<PilotAxis> pilotAxisFromString(std::string_view);
std::optional<StickControl> stickControlFromString(std::string_view);

} // namespace Input
