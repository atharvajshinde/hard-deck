#include "input/SdlInputDevices.hpp"
#include <catch2/catch_test_macros.hpp>

using namespace Input;

TEST_CASE("SDL scancode names used by the default bindings all resolve", "[input][sdl]") {
    InputMapper m;
    std::string err;
    CHECK(m.setBindings(defaultBindings(), &SdlInputDevices::scancodeFromName, err));
    CHECK(err.empty());
    CHECK(SdlInputDevices::scancodeFromName("Space") == SDL_SCANCODE_SPACE);
    CHECK(SdlInputDevices::scancodeFromName("definitely not a key") == -1);
}

TEST_CASE("SDL device layer initializes, samples and shuts down without devices", "[input][sdl]") {
    SdlInputDevices dev;
    std::string err;
    if (!dev.init(err)) SKIP("SDL joystick subsystem unavailable: " << err);
    SDL_Event e{};
    e.type = SDL_EVENT_MOUSE_MOTION;
    e.motion.xrel = 10.f;
    dev.handleEvent(e);
    const PilotInputFrame f = dev.sample(1.f / 120.f);
    CHECK(f.sequence == 1);
    CHECK(f.roll > 0.f);   // default mouse mode is the virtual stick
    for (const auto& d : dev.listDevices()) CHECK((!d.name.empty() || !d.guid.empty()));
    dev.shutdown();
}
