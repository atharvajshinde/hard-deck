#include "input/InputBindings.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <fstream>
#include <sstream>

namespace Input {
using nlohmann::json;

namespace {
constexpr std::array<std::string_view, static_cast<size_t>(PilotAction::Count)> kActionNames{
    "trigger", "weapon_release", "weapon_step", "weapons_reset", "master_arm", "starter_engage",
    "horizon_cage", "gear_toggle", "speedbrake_out", "speedbrake_in", "wheel_brakes", "sas_toggle",
    "auto_level", "hud_toggle", "view_center", "mouse_mode_toggle", "pause_toggle", "quit",
    "trim_reset"};
constexpr std::array<std::string_view, static_cast<size_t>(PilotAxis::Count)> kAxisNames{
    "pitch", "roll", "yaw", "throttle", "brake_left", "brake_right"};
constexpr std::array<std::string_view, static_cast<size_t>(StickControl::Count)> kControlNames{
    "pitch_up", "pitch_down", "roll_left", "roll_right", "yaw_left", "yaw_right",
    "throttle_up", "throttle_down", "trim_nose_up", "trim_nose_down", "trim_roll_left",
    "trim_roll_right", "trim_yaw_left", "trim_yaw_right"};
constexpr std::array<std::string_view, 3> kRangeNames{"bipolar", "full", "half"};
constexpr std::array<std::string_view, 3> kMouseModeNames{"stick", "look", "off"};

template <typename E, size_t N>
std::optional<E> lookup(const std::array<std::string_view, N>& names, std::string_view s) {
    for (size_t i = 0; i < N; ++i)
        if (names[i] == s) return static_cast<E>(i);
    return std::nullopt;
}

struct ParseError { std::string msg; };

const json& require(const json& j, const char* key, const std::string& where) {
    auto it = j.find(key);
    if (it == j.end()) throw ParseError{where + ": missing \"" + key + "\""};
    return *it;
}
std::string getString(const json& j, const char* key, const std::string& where) {
    const json& v = require(j, key, where);
    if (!v.is_string()) throw ParseError{where + ": \"" + key + "\" must be a string"};
    return v.get<std::string>();
}
float getFloat(const json& j, const char* key, float def, const std::string& where) {
    auto it = j.find(key);
    if (it == j.end()) return def;
    if (!it->is_number()) throw ParseError{where + ": \"" + key + "\" must be a number"};
    return it->get<float>();
}
int getInt(const json& j, const char* key, const std::string& where) {
    const json& v = require(j, key, where);
    if (!v.is_number_integer() || v.get<long long>() < 0 || v.get<long long>() > 1023)
        throw ParseError{where + ": \"" + key + "\" must be an integer in [0,1023]"};
    return v.get<int>();
}

uint8_t hatMaskFromString(const std::string& s, const std::string& where) {
    if (s == "up") return 1;
    if (s == "right") return 2;
    if (s == "down") return 4;
    if (s == "left") return 8;
    if (s == "up_right") return 3;
    if (s == "right_down" || s == "down_right") return 6;
    if (s == "down_left" || s == "left_down") return 12;
    if (s == "up_left" || s == "left_up") return 9;
    throw ParseError{where + ": unknown hat direction \"" + s + "\""};
}
std::string_view hatMaskToString(uint8_t m) {
    switch (m) {
        case 1: return "up"; case 2: return "right"; case 4: return "down"; case 8: return "left";
        case 3: return "up_right"; case 6: return "down_right"; case 12: return "down_left";
        case 9: return "up_left"; default: return "up";
    }
}

InputBindings parseImpl(const json& root) {
    if (!root.is_object()) throw ParseError{"root must be an object"};
    InputBindings b;
    if (auto it = root.find("version"); it != root.end()) {
        if (!it->is_number_integer()) throw ParseError{"version must be an integer"};
        b.version = it->get<int>();
        if (b.version != kBindingsSchemaVersion)
            throw ParseError{"unsupported bindings version " + std::to_string(b.version)};
    }

    if (auto it = root.find("virtual_stick"); it != root.end()) {
        const json& v = *it;
        const std::string w = "virtual_stick";
        if (!v.is_object()) throw ParseError{w + " must be an object"};
        auto& c = b.virtualStick;
        c.keySlewRate = getFloat(v, "key_slew_rate", c.keySlewRate, w);
        c.keyCentreRate = getFloat(v, "key_centre_rate", c.keyCentreRate, w);
        c.throttleRate = getFloat(v, "throttle_rate", c.throttleRate, w);
        c.wheelThrottleStep = getFloat(v, "wheel_throttle_step", c.wheelThrottleStep, w);
        c.mouseSensitivity = getFloat(v, "mouse_sensitivity", c.mouseSensitivity, w);
        c.mouseCentreRate = getFloat(v, "mouse_centre_rate", c.mouseCentreRate, w);
        c.lookSensitivity = getFloat(v, "look_sensitivity", c.lookSensitivity, w);
        if (v.contains("mouse_mode")) {
            auto m = lookup<MouseMode>(kMouseModeNames, getString(v, "mouse_mode", w));
            if (!m) throw ParseError{w + ": mouse_mode must be stick, look or off"};
            c.mouseMode = *m;
        }
        if (c.keySlewRate < 0 || c.keyCentreRate < 0 || c.throttleRate < 0 || c.mouseCentreRate < 0)
            throw ParseError{w + ": rates must be >= 0"};
    }

    if (auto it = root.find("axes"); it != root.end()) {
        if (!it->is_array()) throw ParseError{"axes must be an array"};
        for (size_t i = 0; i < it->size(); ++i) {
            const json& a = (*it)[i];
            const std::string w = "axes[" + std::to_string(i) + "]";
            if (!a.is_object()) throw ParseError{w + " must be an object"};
            AxisBinding ab;
            ab.device = getString(a, "device", w);
            ab.axis = getInt(a, "axis", w);
            auto t = pilotAxisFromString(getString(a, "target", w));
            if (!t) throw ParseError{w + ": unknown target"};
            ab.target = *t;
            const bool unipolarTarget = ab.target == PilotAxis::Throttle || ab.target == PilotAxis::BrakeLeft ||
                                        ab.target == PilotAxis::BrakeRight;
            ab.range = unipolarTarget ? AxisRange::Full : AxisRange::Bipolar;
            if (a.contains("range")) {
                auto r = lookup<AxisRange>(kRangeNames, getString(a, "range", w));
                if (!r) throw ParseError{w + ": range must be bipolar, full or half"};
                ab.range = *r;
            }
            ab.curve.deadzone = getFloat(a, "deadzone", 0.f, w);
            ab.curve.saturation = getFloat(a, "saturation", 1.f, w);
            ab.curve.expo = getFloat(a, "expo", 0.f, w);
            if (auto inv = a.find("invert"); inv != a.end()) {
                if (!inv->is_boolean()) throw ParseError{w + ": invert must be a boolean"};
                ab.curve.invert = inv->get<bool>();
            }
            if (!ab.curve.valid())
                throw ParseError{w + ": need 0 <= deadzone < saturation <= 1 and 0 <= expo <= 1"};
            b.axes.push_back(std::move(ab));
        }
    }

    if (auto it = root.find("buttons"); it != root.end()) {
        if (!it->is_array()) throw ParseError{"buttons must be an array"};
        for (size_t i = 0; i < it->size(); ++i) {
            const json& j = (*it)[i];
            const std::string w = "buttons[" + std::to_string(i) + "]";
            if (!j.is_object()) throw ParseError{w + " must be an object"};
            ButtonBinding bb;
            bb.device = getString(j, "device", w);
            const int sources = int(j.contains("key")) + int(j.contains("button")) + int(j.contains("hat"));
            if (sources != 1) throw ParseError{w + ": give exactly one of key, button or hat"};
            if (j.contains("key")) {
                bb.source = ButtonSource::Key;
                bb.key = getString(j, "key", w);
                if (bb.key.empty()) throw ParseError{w + ": empty key name"};
            } else if (j.contains("button")) {
                bb.source = bb.device == "mouse" ? ButtonSource::MouseButton : ButtonSource::Button;
                bb.index = getInt(j, "button", w);
                if (bb.source == ButtonSource::MouseButton && bb.index > 31)
                    throw ParseError{w + ": mouse button index must be < 32"};
            } else {
                bb.source = ButtonSource::Hat;
                bb.index = getInt(j, "hat", w);
                bb.hatMask = hatMaskFromString(getString(j, "direction", w), w);
            }
            const bool hasAction = j.contains("action"), hasControl = j.contains("control");
            if (hasAction == hasControl) throw ParseError{w + ": give exactly one of action or control"};
            if (hasAction) {
                auto a = pilotActionFromString(getString(j, "action", w));
                if (!a) throw ParseError{w + ": unknown action"};
                bb.action = *a;
            } else {
                auto c = stickControlFromString(getString(j, "control", w));
                if (!c) throw ParseError{w + ": unknown control"};
                bb.isControl = true;
                bb.control = *c;
            }
            b.buttons.push_back(std::move(bb));
        }
    }
    return b;
}
} // namespace

std::string_view toString(PilotAction a) { return kActionNames.at(static_cast<size_t>(a)); }
std::string_view toString(PilotAxis a) { return kAxisNames.at(static_cast<size_t>(a)); }
std::string_view toString(StickControl c) { return kControlNames.at(static_cast<size_t>(c)); }
std::optional<PilotAction> pilotActionFromString(std::string_view s) { return lookup<PilotAction>(kActionNames, s); }
std::optional<PilotAxis> pilotAxisFromString(std::string_view s) { return lookup<PilotAxis>(kAxisNames, s); }
std::optional<StickControl> stickControlFromString(std::string_view s) { return lookup<StickControl>(kControlNames, s); }

bool parseBindings(std::string_view text, InputBindings& out, std::string& err) {
    json root = json::parse(text.begin(), text.end(), nullptr, /*allow_exceptions=*/false, /*ignore_comments=*/true);
    if (root.is_discarded()) { err = "bindings: malformed JSON"; return false; }
    try {
        out = parseImpl(root);
        return true;
    } catch (const ParseError& e) {
        err = "bindings: " + e.msg;
    } catch (const json::exception& e) {
        err = std::string("bindings: ") + e.what();
    }
    return false;
}

std::string toJson(const InputBindings& b) {
    json root;
    root["version"] = b.version;
    const auto& c = b.virtualStick;
    root["virtual_stick"] = {
        {"key_slew_rate", c.keySlewRate}, {"key_centre_rate", c.keyCentreRate},
        {"throttle_rate", c.throttleRate}, {"wheel_throttle_step", c.wheelThrottleStep},
        {"mouse_mode", kMouseModeNames[static_cast<size_t>(c.mouseMode)]},
        {"mouse_sensitivity", c.mouseSensitivity}, {"mouse_centre_rate", c.mouseCentreRate},
        {"look_sensitivity", c.lookSensitivity}};
    json axes = json::array();
    for (const auto& a : b.axes) {
        axes.push_back({{"device", a.device}, {"axis", a.axis}, {"target", toString(a.target)},
                        {"range", kRangeNames[static_cast<size_t>(a.range)]},
                        {"deadzone", a.curve.deadzone}, {"saturation", a.curve.saturation},
                        {"expo", a.curve.expo}, {"invert", a.curve.invert}});
    }
    root["axes"] = std::move(axes);
    json buttons = json::array();
    for (const auto& bb : b.buttons) {
        json j;
        j["device"] = bb.device;
        switch (bb.source) {
            case ButtonSource::Key: j["key"] = bb.key; break;
            case ButtonSource::Button:
            case ButtonSource::MouseButton: j["button"] = bb.index; break;
            case ButtonSource::Hat: j["hat"] = bb.index; j["direction"] = hatMaskToString(bb.hatMask); break;
        }
        if (bb.isControl) j["control"] = toString(bb.control);
        else j["action"] = toString(bb.action);
        buttons.push_back(std::move(j));
    }
    root["buttons"] = std::move(buttons);
    return root.dump(2) + "\n";
}

bool loadBindingsFile(const std::string& path, InputBindings& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "bindings: cannot open " + path; return false; }
    std::stringstream ss;
    ss << f.rdbuf();
    return parseBindings(ss.str(), out, err);
}

bool saveBindingsFile(const std::string& path, const InputBindings& b, std::string& err) {
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f) { err = "bindings: cannot write " + path; return false; }
    f << toJson(b);
    if (!f) { err = "bindings: write failed for " + path; return false; }
    return true;
}

// Defaults mirror the M0 keyboard layout in main.cpp (W/S pitch, A/D roll, Q/E yaw, arrows throttle,
// Space gun, J starter, C cage), plus a generic gamepad and a generic HOTAS stick.
std::string_view defaultBindingsJson() noexcept {
    return R"json({
  "version": 1,
  "virtual_stick": { "mouse_mode": "stick" },
  "axes": [
    { "device": "joystick", "axis": 0, "target": "roll",     "deadzone": 0.02, "expo": 0.2 },
    { "device": "joystick", "axis": 1, "target": "pitch",    "deadzone": 0.02, "expo": 0.2 },
    { "device": "joystick", "axis": 2, "target": "throttle", "range": "full", "invert": true },
    { "device": "joystick", "axis": 3, "target": "yaw",      "deadzone": 0.05, "expo": 0.3 },
    { "device": "gamepad",  "axis": 0, "target": "roll",     "deadzone": 0.08, "expo": 0.4 },
    { "device": "gamepad",  "axis": 1, "target": "pitch",    "deadzone": 0.08, "expo": 0.4 },
    { "device": "gamepad",  "axis": 2, "target": "yaw",      "deadzone": 0.10, "expo": 0.3 },
    { "device": "gamepad",  "axis": 4, "target": "brake_left",  "range": "half", "deadzone": 0.05 },
    { "device": "gamepad",  "axis": 4, "target": "brake_right", "range": "half", "deadzone": 0.05 }
  ],
  "buttons": [
    { "device": "keyboard", "key": "S",      "control": "pitch_up" },
    { "device": "keyboard", "key": "W",      "control": "pitch_down" },
    { "device": "keyboard", "key": "A",      "control": "roll_left" },
    { "device": "keyboard", "key": "D",      "control": "roll_right" },
    { "device": "keyboard", "key": "Q",      "control": "yaw_left" },
    { "device": "keyboard", "key": "E",      "control": "yaw_right" },
    { "device": "keyboard", "key": "Up",     "control": "throttle_up" },
    { "device": "keyboard", "key": "Down",   "control": "throttle_down" },
    { "device": "keyboard", "key": "]",      "control": "trim_nose_up" },
    { "device": "keyboard", "key": "[",      "control": "trim_nose_down" },
    { "device": "keyboard", "key": "Backspace", "action": "trim_reset" },
    { "device": "keyboard", "key": "Space",  "action": "trigger" },
    { "device": "keyboard", "key": "Return", "action": "weapon_release" },
    { "device": "keyboard", "key": "R",      "action": "weapons_reset" },
    { "device": "keyboard", "key": "J",      "action": "starter_engage" },
    { "device": "keyboard", "key": "C",      "action": "horizon_cage" },
    { "device": "keyboard", "key": "G",      "action": "gear_toggle" },
    { "device": "keyboard", "key": "B",      "action": "wheel_brakes" },
    { "device": "keyboard", "key": "F",      "action": "sas_toggle" },
    { "device": "keyboard", "key": "Z",      "action": "auto_level" },
    { "device": "keyboard", "key": "H",      "action": "hud_toggle" },
    { "device": "keyboard", "key": "Tab",    "action": "mouse_mode_toggle" },
    { "device": "keyboard", "key": "V",      "action": "view_center" },
    { "device": "keyboard", "key": "P",      "action": "pause_toggle" },
    { "device": "keyboard", "key": "Escape", "action": "quit" },
    { "device": "mouse",    "button": 0,     "action": "trigger" },
    { "device": "mouse",    "button": 2,     "action": "auto_level" },
    { "device": "mouse",    "button": 1,     "action": "view_center" },
    { "device": "joystick", "button": 0,     "action": "trigger" },
    { "device": "joystick", "button": 1,     "action": "weapon_release" },
    { "device": "joystick", "button": 2,     "action": "weapon_step" },
    { "device": "joystick", "hat": 0, "direction": "down",  "control": "trim_nose_up" },
    { "device": "joystick", "hat": 0, "direction": "up",    "control": "trim_nose_down" },
    { "device": "joystick", "hat": 0, "direction": "left",  "control": "trim_roll_left" },
    { "device": "joystick", "hat": 0, "direction": "right", "control": "trim_roll_right" },
    { "device": "gamepad",  "button": 10, "action": "trigger" },
    { "device": "gamepad",  "button": 9,  "action": "weapon_release" },
    { "device": "gamepad",  "button": 0,  "action": "weapon_step" },
    { "device": "gamepad",  "button": 6,  "action": "pause_toggle" },
    { "device": "gamepad",  "button": 11, "control": "throttle_up" },
    { "device": "gamepad",  "button": 12, "control": "throttle_down" },
    { "device": "gamepad",  "button": 13, "control": "trim_roll_left" },
    { "device": "gamepad",  "button": 14, "control": "trim_roll_right" }
  ]
}
)json";
}

InputBindings defaultBindings() {
    InputBindings b;
    std::string err;
    parseBindings(defaultBindingsJson(), b, err);  // covered by a unit test; cannot fail at runtime
    return b;
}

} // namespace Input
