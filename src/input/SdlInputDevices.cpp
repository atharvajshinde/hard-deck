#include "input/SdlInputDevices.hpp"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>

namespace Input {
namespace {
float normAxis(Sint16 v) noexcept {
    // SDL axes span [-32768, 32767]; map both ends to exactly ±1.
    return v < 0 ? static_cast<float>(v) / 32768.f : static_cast<float>(v) / 32767.f;
}
} // namespace

SdlInputDevices::SdlInputDevices() = default;
SdlInputDevices::~SdlInputDevices() { shutdown(); }

int SdlInputDevices::scancodeFromName(std::string_view name) {
    const std::string s(name);
    const SDL_Scancode sc = SDL_GetScancodeFromName(s.c_str());
    if (sc == SDL_SCANCODE_UNKNOWN) return -1;
    return static_cast<int>(sc) < kMaxKeys ? static_cast<int>(sc) : -1;
}

bool SdlInputDevices::init(std::string& err) {
    std::string bindErr;
    setBindings(defaultBindings(), bindErr);
    if (!SDL_InitSubSystem(SDL_INIT_JOYSTICK | SDL_INIT_GAMEPAD)) {
        err = std::string("SDL joystick init failed: ") + SDL_GetError();
        return false;
    }
    m_sdlInit = true;
    int count = 0;
    if (SDL_JoystickID* ids = SDL_GetJoysticks(&count)) {
        for (int i = 0; i < count; ++i) open(ids[i]);
        SDL_free(ids);
    }
    return true;
}

void SdlInputDevices::shutdown() {
    for (auto& s : m_slots) {
        if (s.gamepad) SDL_CloseGamepad(s.gamepad);
        else if (s.joystick) SDL_CloseJoystick(s.joystick);
        s = {};
    }
    for (auto& d : m_raw.devices) d = {};
    if (m_sdlInit) {
        SDL_QuitSubSystem(SDL_INIT_JOYSTICK | SDL_INIT_GAMEPAD);
        m_sdlInit = false;
    }
}

bool SdlInputDevices::setBindings(const InputBindings& b, std::string& err) {
    return m_mapper.setBindings(b, &SdlInputDevices::scancodeFromName, err);
}

bool SdlInputDevices::loadBindingsFile(const std::string& path, std::string& err) {
    InputBindings b;
    if (!Input::loadBindingsFile(path, b, err)) return false;
    return setBindings(b, err);
}

void SdlInputDevices::open(SDL_JoystickID id) {
    for (const auto& s : m_slots)
        if (s.joystick && s.id == id) return;  // already open (initial scan + ADDED event)
    auto it = std::find_if(m_slots.begin(), m_slots.end(), [](const Slot& s) { return !s.joystick; });
    if (it == m_slots.end()) return;  // more than kMaxDevices: ignore extras
    Slot s;
    s.id = id;
    if (SDL_IsGamepad(id)) {
        s.gamepad = SDL_OpenGamepad(id);
        s.joystick = s.gamepad ? SDL_GetGamepadJoystick(s.gamepad) : nullptr;
    }
    if (!s.joystick) {
        s.gamepad = nullptr;
        s.joystick = SDL_OpenJoystick(id);
    }
    if (!s.joystick) return;
    *it = s;

    const int i = static_cast<int>(it - m_slots.begin());
    RawDeviceState& d = m_raw.devices[static_cast<size_t>(i)];
    d = {};
    d.connected = true;
    d.kind = s.gamepad ? DeviceKind::Gamepad : DeviceKind::Joystick;
    const char* name = s.gamepad ? SDL_GetGamepadName(s.gamepad) : SDL_GetJoystickName(s.joystick);
    std::snprintf(d.name, sizeof d.name, "%s", name ? name : "");
    SDL_GUIDToString(SDL_GetJoystickGUID(s.joystick), d.guid, sizeof(d.guid));
    if (s.gamepad) {
        d.numAxes = static_cast<uint8_t>(std::min<int>(SDL_GAMEPAD_AXIS_COUNT, kMaxAxes));
        d.numButtons = static_cast<uint8_t>(std::min<int>(SDL_GAMEPAD_BUTTON_COUNT, kMaxButtons));
        d.numHats = 0;
    } else {
        d.numAxes = static_cast<uint8_t>(std::clamp(SDL_GetNumJoystickAxes(s.joystick), 0, kMaxAxes));
        d.numButtons = static_cast<uint8_t>(std::clamp(SDL_GetNumJoystickButtons(s.joystick), 0, kMaxButtons));
        d.numHats = static_cast<uint8_t>(std::clamp(SDL_GetNumJoystickHats(s.joystick), 0, kMaxHats));
    }
}

void SdlInputDevices::close(SDL_JoystickID id) {
    for (size_t i = 0; i < m_slots.size(); ++i) {
        Slot& s = m_slots[i];
        if (!s.joystick || s.id != id) continue;
        if (s.gamepad) SDL_CloseGamepad(s.gamepad);
        else SDL_CloseJoystick(s.joystick);
        s = {};
        m_raw.devices[i] = {};
    }
}

void SdlInputDevices::handleEvent(const SDL_Event& e) {
    switch (e.type) {
        case SDL_EVENT_JOYSTICK_ADDED: open(e.jdevice.which); break;
        case SDL_EVENT_JOYSTICK_REMOVED: close(e.jdevice.which); break;
        case SDL_EVENT_MOUSE_MOTION: m_accDx += e.motion.xrel; m_accDy += e.motion.yrel; break;
        case SDL_EVENT_MOUSE_WHEEL: m_accWheel += e.wheel.y; break;
        default: break;
    }
}

void SdlInputDevices::fill(int i) {
    const Slot& s = m_slots[static_cast<size_t>(i)];
    RawDeviceState& d = m_raw.devices[static_cast<size_t>(i)];
    if (!s.joystick) return;
    d.buttons = 0;
    if (s.gamepad) {
        for (int a = 0; a < d.numAxes; ++a)
            d.axes[static_cast<size_t>(a)] = normAxis(SDL_GetGamepadAxis(s.gamepad, static_cast<SDL_GamepadAxis>(a)));
        for (int b = 0; b < d.numButtons; ++b)
            if (SDL_GetGamepadButton(s.gamepad, static_cast<SDL_GamepadButton>(b))) d.buttons |= 1ull << b;
    } else {
        for (int a = 0; a < d.numAxes; ++a)
            d.axes[static_cast<size_t>(a)] = normAxis(SDL_GetJoystickAxis(s.joystick, a));
        for (int b = 0; b < d.numButtons; ++b)
            if (SDL_GetJoystickButton(s.joystick, b)) d.buttons |= 1ull << b;
        for (int h = 0; h < std::min<int>(d.numHats, kMaxHats); ++h)
            d.hats[static_cast<size_t>(h)] = SDL_GetJoystickHat(s.joystick, h);
    }
}

PilotInputFrame SdlInputDevices::sample(float dt) {
    if (m_sdlInit) SDL_UpdateJoysticks();
    for (int i = 0; i < kMaxDevices; ++i) fill(i);

    auto& km = m_raw.km;
    int numKeys = 0;
    const bool* keys = SDL_GetKeyboardState(&numKeys);
    km.keys.reset();
    if (keys)
        for (int k = 0; k < std::min(numKeys, kMaxKeys); ++k)
            if (keys[k]) km.keys.set(static_cast<size_t>(k));
    km.mouseButtons = static_cast<uint32_t>(SDL_GetMouseState(nullptr, nullptr));
    km.mouseDx = m_accDx; km.mouseDy = m_accDy; km.wheel = m_accWheel;
    m_accDx = m_accDy = m_accWheel = 0.f;

    return m_mapper.update(m_raw, dt);
}

std::vector<SdlInputDevices::DeviceInfo> SdlInputDevices::listDevices() const {
    std::vector<DeviceInfo> out;
    for (const auto& d : m_raw.devices) {
        if (!d.connected) continue;
        out.push_back({d.name, d.guid, d.kind == DeviceKind::Gamepad, d.numAxes, d.numButtons, d.numHats});
    }
    return out;
}

} // namespace Input
