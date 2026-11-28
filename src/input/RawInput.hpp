#pragma once
// Raw, already-normalized device state, sampled once per input tick. Fixed-size: no heap.
#include <array>
#include <bitset>
#include <cstdint>

namespace Input {

inline constexpr int kMaxDevices = 8;
inline constexpr int kMaxAxes = 16;
inline constexpr int kMaxButtons = 64;
inline constexpr int kMaxHats = 4;
inline constexpr int kMaxKeys = 512;   // >= SDL_SCANCODE_COUNT

enum class DeviceKind : uint8_t { Joystick, Gamepad };

struct RawDeviceState {
    bool connected = false;
    DeviceKind kind = DeviceKind::Joystick;
    char name[64] = {};
    char guid[33] = {};          // 32 hex chars + NUL (SDL_GUIDToString)
    uint8_t numAxes = 0, numButtons = 0, numHats = 0;
    std::array<float, kMaxAxes> axes{};      // sticks [-1,1]; gamepad triggers [0,1]
    uint64_t buttons = 0;                    // bit i = button i
    std::array<uint8_t, kMaxHats> hats{};    // SDL hat bits: up 1, right 2, down 4, left 8
};

struct KeyboardMouseState {
    std::bitset<kMaxKeys> keys;  // indexed by scancode
    uint32_t mouseButtons = 0;   // bit 0 left, 1 middle, 2 right, ...
    float mouseDx = 0.f, mouseDy = 0.f;
    float wheel = 0.f;
};

struct RawInputSnapshot {
    std::array<RawDeviceState, kMaxDevices> devices{};
    KeyboardMouseState km{};
};

} // namespace Input
