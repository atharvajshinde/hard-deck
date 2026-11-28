#pragma once
// PilotInputFrame: one tick of pilot intent, produced on the main thread by InputMapper and
// handed to the sim thread through Core::TripleBuffer. It is also the unit the M1 recorder
// logs per tick, so it is a fixed-size, padding-free POD that can be memcpy'd and memcmp'd.
#include <cstdint>
#include <type_traits>

namespace Input {

// Discrete pilot commands. Bit i of PilotInputFrame::buttons is PilotAction(i).
enum class PilotAction : uint8_t {
    Trigger,          // gun trigger (second detent)
    WeaponRelease,    // pickle
    WeaponStep,       // cycle selected weapon
    WeaponsReset,
    MasterArm,
    StarterEngage,    // JFS start switch
    HorizonCage,      // hold to cage the standby ADI
    GearToggle,
    SpeedbrakeOut,
    SpeedbrakeIn,
    WheelBrakes,      // digital brakes; mapped to full toe brakes if no brake axis is bound
    SasToggle,
    AutoLevel,
    HudToggle,
    ViewCenter,
    MouseModeToggle,  // switch the mouse between virtual stick and head look
    PauseToggle,
    Quit,
    TrimReset,        // return pitch trim to its takeoff/cruise default and centre the stick
    Count
};
static_assert(static_cast<unsigned>(PilotAction::Count) <= 32, "buttons is a 32-bit mask");

// Sign conventions (normalized, unitless; the FLCS converts to surface commands):
//   pitch    +1 = stick fully aft  = nose-up command   (FLCS maps this to elevator_rad < 0)
//   roll     +1 = stick fully right = right wing down
//   yaw      +1 = right pedal       = nose right
//   throttle  0 = idle, 1 = full forward (afterburner detent is the FLCS/engine's business)
//   brakes    0 = released, 1 = full
//   trim*    trim *rate* command in [-1,1], same signs as the matching axis
//   head*    head-look angles [rad]; yaw + = right, pitch + = up
struct PilotInputFrame {
    uint32_t sequence = 0;      // increments by one per InputMapper::update
    uint32_t buttons  = 0;      // held actions
    uint32_t pressed  = 0;      // actions that went down this frame
    uint32_t released = 0;      // actions that went up this frame
    float pitch = 0.f, roll = 0.f, yaw = 0.f;
    float throttle = 0.f;
    float brakeLeft = 0.f, brakeRight = 0.f;
    float trimPitch = 0.f, trimRoll = 0.f, trimYaw = 0.f;
    float headYaw = 0.f, headPitch = 0.f;

    [[nodiscard]] static constexpr uint32_t bit(PilotAction a) noexcept {
        return 1u << static_cast<unsigned>(a);
    }
    [[nodiscard]] constexpr bool held(PilotAction a) const noexcept { return (buttons & bit(a)) != 0; }
    [[nodiscard]] constexpr bool wasPressed(PilotAction a) const noexcept { return (pressed & bit(a)) != 0; }
    [[nodiscard]] constexpr bool wasReleased(PilotAction a) const noexcept { return (released & bit(a)) != 0; }
};

static_assert(std::is_trivially_copyable_v<PilotInputFrame>);
static_assert(std::is_standard_layout_v<PilotInputFrame>);
static_assert(sizeof(PilotInputFrame) == 4 * 4 + 11 * 4, "no padding: recorder relies on memcmp");

} // namespace Input
