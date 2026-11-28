#pragma once
// InputMapper: RawInputSnapshot + InputBindings -> PilotInputFrame.
//   * Every bound hardware axis goes through its AxisCurve. When several sources drive the same
//     bipolar axis (two sticks, stick + keyboard), the largest deflection wins.
//   * Throttle comes from a bound, connected hardware axis if there is one, else the virtual throttle.
//   * Keys/buttons/hats drive either PilotActions or the VirtualStick (StickControl).
// update() does no heap allocation; setBindings() resolves all strings up front.
#include "input/InputBindings.hpp"
#include "input/PilotInputFrame.hpp"
#include "input/RawInput.hpp"
#include "input/VirtualStick.hpp"
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace Input {

// Maps a key name from the bindings file to a scancode in [0, kMaxKeys), or -1 if unknown.
using KeyResolver = std::function<int(std::string_view)>;

class InputMapper {
public:
    InputMapper();

    // Compile bindings. Returns false (and keeps the previous bindings) if a key name is unknown.
    bool setBindings(const InputBindings& b, const KeyResolver& resolveKey, std::string& err);

    PilotInputFrame update(const RawInputSnapshot& raw, float dt) noexcept;

    [[nodiscard]] VirtualStick& virtualStick() noexcept { return m_stick; }
    [[nodiscard]] const PilotInputFrame& last() const noexcept { return m_last; }

private:
    struct DeviceMatch {
        enum class Kind : uint8_t { Keyboard, Mouse, Gamepad, Joystick, Any, Guid, Name } kind = Kind::Any;
        std::string pattern;  // lower-cased name substring or guid
        [[nodiscard]] bool matches(const RawDeviceState& d) const noexcept;
    };
    struct CompiledAxis {
        DeviceMatch match;
        int axis;
        PilotAxis target;
        AxisRange range;
        AxisCurve curve;
    };
    struct CompiledButton {
        DeviceMatch match;
        ButtonSource source;
        int index;            // button / hat / mouse button / scancode
        uint8_t hatMask;
        bool isControl;
        uint8_t id;           // PilotAction or StickControl
    };

    [[nodiscard]] bool buttonDown(const CompiledButton& b, const RawInputSnapshot& raw) const noexcept;

    std::vector<CompiledAxis> m_axes;
    std::vector<CompiledButton> m_buttons;
    VirtualStick m_stick;
    PilotInputFrame m_last{};
};

} // namespace Input
