#pragma once
// SDL3 device layer: opens joysticks/gamepads (hot-plug), samples them plus keyboard/mouse into
// a RawInputSnapshot, and runs InputMapper. Main/render thread only: call handleEvent() for every
// polled SDL event, then sample() once per frame; publish the result through
// Core::TripleBuffer<PilotInputFrame> for the sim thread.
#include "input/InputMapper.hpp"
#include <SDL3/SDL.h>
#include <array>
#include <string>
#include <vector>

namespace Input {

class SdlInputDevices {
public:
    struct DeviceInfo {
        std::string name, guid;
        bool gamepad = false;
        int axes = 0, buttons = 0, hats = 0;
    };

    SdlInputDevices();
    ~SdlInputDevices();
    SdlInputDevices(const SdlInputDevices&) = delete;
    SdlInputDevices& operator=(const SdlInputDevices&) = delete;

    // Initializes SDL's joystick + gamepad subsystems, opens attached devices and installs
    // defaultBindings(). Returns false if SDL init fails (keyboard/mouse still work).
    bool init(std::string& err);
    void shutdown();

    bool setBindings(const InputBindings& b, std::string& err);
    bool loadBindingsFile(const std::string& path, std::string& err);

    void handleEvent(const SDL_Event& e);
    // Sample all devices and produce this frame's pilot input. `dt` drives the virtual stick slew.
    PilotInputFrame sample(float dt);

    [[nodiscard]] std::vector<DeviceInfo> listDevices() const;
    [[nodiscard]] InputMapper& mapper() noexcept { return m_mapper; }

    // SDL scancode lookup used for bindings files (SDL_GetScancodeFromName).
    static int scancodeFromName(std::string_view name);

private:
    struct Slot {
        SDL_JoystickID id = 0;
        SDL_Joystick* joystick = nullptr;
        SDL_Gamepad* gamepad = nullptr;
    };
    void open(SDL_JoystickID id);
    void close(SDL_JoystickID id);
    void fill(int slot);

    bool m_sdlInit = false;
    std::array<Slot, kMaxDevices> m_slots{};
    RawInputSnapshot m_raw{};
    float m_accDx = 0.f, m_accDy = 0.f, m_accWheel = 0.f;
    InputMapper m_mapper;
};

} // namespace Input
