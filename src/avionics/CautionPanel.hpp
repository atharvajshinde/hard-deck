#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

/**
 * Caution/warning annunciator logic (F-16 style: amber cautions on the caution panel, a MASTER
 * CAUTION light that latches when any caution comes on and stays lit until the pilot resets it,
 * and a red WARN light for warnings). Pure logic: no GL, no sim state mutation.
 *
 * Thresholds are game values loosely based on public F-16 / F100 figures; each is noted below.
 */
namespace Avionics {

enum class Caution : uint8_t {
    Flcs,       // stability augmentation off
    Engine,     // core RPM below 60 % (F-16 ENGINE caution trips on low RPM)
    HydA,       // system A below 1000 psi (F-16 HYD PRESS lights at 1000 psi)
    HydB,       // system B below 1000 psi
    ElecSys,    // main DC bus below 25 V (nominal 28 V)
    FuelLow,    // internal fuel below 363 kg (800 lb)
    Overheat,   // EGT above 900 C
    AoaLimit,   // alpha above 25 deg, the FLCS AoA limiter value
    Count
};

enum class Warning : uint8_t {
    HydOil,     // both hydraulic systems below 1000 psi
    EngFire,    // EGT above 1000 C
    Count
};

inline constexpr std::size_t CAUTION_COUNT = static_cast<std::size_t>(Caution::Count);
inline constexpr std::size_t WARNING_COUNT = static_cast<std::size_t>(Warning::Count);

[[nodiscard]] std::string_view cautionLabel(Caution c) noexcept;
[[nodiscard]] std::string_view warningLabel(Warning w) noexcept;

struct CautionInputs {
    double n2Pct{100.0};
    double egtC{600.0};
    double fuelKg{2000.0};
    double hydAPsi{3000.0};
    double hydBPsi{3000.0};
    double dcVolts{28.0};
    double alphaRad{0.0};
    bool sasOn{true};
};

class CautionPanel {
public:
    static constexpr double HYD_LOW_PSI = 1000.0;
    static constexpr double DC_LOW_V = 25.0;
    static constexpr double FUEL_LOW_KG = 363.0;   // 800 lb
    static constexpr double ENGINE_LOW_RPM = 60.0;
    static constexpr double OVERHEAT_C = 900.0;
    static constexpr double FIRE_C = 1000.0;
    static constexpr double AOA_LIMIT_RAD = 25.0 * 0.017453292519943295;

    // Evaluates the lights. A caution that turns on (off -> on) latches MASTER CAUTION.
    void update(const CautionInputs& in) noexcept;
    // Pilot presses the MASTER CAUTION light: clears the latch, the individual lights stay on.
    void resetMasterCaution() noexcept { m_masterCaution = false; }

    [[nodiscard]] bool caution(Caution c) const noexcept { return m_cautions[static_cast<std::size_t>(c)]; }
    [[nodiscard]] bool warning(Warning w) const noexcept { return m_warnings[static_cast<std::size_t>(w)]; }
    [[nodiscard]] bool masterCaution() const noexcept { return m_masterCaution; }
    [[nodiscard]] bool anyWarning() const noexcept;

private:
    std::array<bool, CAUTION_COUNT> m_cautions{};
    std::array<bool, WARNING_COUNT> m_warnings{};
    bool m_masterCaution{false};
};

} // namespace Avionics
