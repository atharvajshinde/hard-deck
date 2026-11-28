#pragma once
#include <cstdint>
#include <type_traits>

namespace Sim {

// Button bits in PilotInputFrame::buttons.
// "Held" bits describe a switch/button position for this tick.
// "Edge" bits are one-shot events: set on exactly one tick per press.
namespace Buttons {
    // Held
    inline constexpr uint32_t Trigger    = 1u << 0;
    inline constexpr uint32_t CageKnob   = 1u << 1;
    inline constexpr uint32_t SasOn      = 1u << 2;
    inline constexpr uint32_t AutoLevel  = 1u << 3;
    inline constexpr uint32_t HeldMask   = 0x0000FFFFu;
    // Edge
    inline constexpr uint32_t StarterToggle = 1u << 16;
    inline constexpr uint32_t WeaponsReset  = 1u << 17;
    inline constexpr uint32_t EdgeMask      = 0xFFFF0000u;
} // namespace Buttons

// Raw pilot intent for one 120 Hz sim tick. This is the only thing that drives the
// simulation besides SimConfig, so recording one per tick reproduces a flight exactly.
struct PilotInputFrame {
    double stickPitch{0.0};   // [-1, +1], +1 = stick full forward (nose down)
    double stickRoll{0.0};    // [-1, +1], +1 = stick full right
    double rudder{0.0};       // [-1, +1], +1 = right pedal
    double throttle{0.75};    // [0, 1]
    double pitchTrim{-0.005}; // elevator trim (rad), negative = nose up
    uint32_t buttons{Buttons::SasOn};
    uint32_t reserved{0};     // explicit padding: keeps the on-disk layout well defined

    [[nodiscard]] bool has(uint32_t bit) const noexcept { return (buttons & bit) != 0; }
};

static_assert(std::is_trivially_copyable_v<PilotInputFrame>);
static_assert(std::is_standard_layout_v<PilotInputFrame>);
static_assert(sizeof(PilotInputFrame) == 48, "PilotInputFrame layout is part of the .hdrec format");

} // namespace Sim
