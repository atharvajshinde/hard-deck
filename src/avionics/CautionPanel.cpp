#include "avionics/CautionPanel.hpp"
#include <algorithm>
#include <cmath>

namespace Avionics {

std::string_view cautionLabel(Caution c) noexcept {
    switch (c) {
        case Caution::Flcs:     return "FLCS";
        case Caution::Engine:   return "ENGINE";
        case Caution::HydA:     return "HYD A";
        case Caution::HydB:     return "HYD B";
        case Caution::ElecSys:  return "ELEC SYS";
        case Caution::FuelLow:  return "FUEL LOW";
        case Caution::Overheat: return "OVERHEAT";
        case Caution::AoaLimit: return "AOA";
        case Caution::Count:    break;
    }
    return "";
}

std::string_view warningLabel(Warning w) noexcept {
    switch (w) {
        case Warning::HydOil:  return "HYD/OIL";
        case Warning::EngFire: return "ENG FIRE";
        case Warning::Count:   break;
    }
    return "";
}

void CautionPanel::update(const CautionInputs& in) noexcept {
    std::array<bool, CAUTION_COUNT> next{};
    auto set = [&](Caution c, bool on) { next[static_cast<std::size_t>(c)] = on; };
    set(Caution::Flcs, !in.sasOn);
    set(Caution::Engine, in.n2Pct < ENGINE_LOW_RPM);
    set(Caution::HydA, in.hydAPsi < HYD_LOW_PSI);
    set(Caution::HydB, in.hydBPsi < HYD_LOW_PSI);
    set(Caution::ElecSys, in.dcVolts < DC_LOW_V);
    set(Caution::FuelLow, in.fuelKg < FUEL_LOW_KG);
    set(Caution::Overheat, in.egtC > OVERHEAT_C);
    set(Caution::AoaLimit, std::abs(in.alphaRad) > AOA_LIMIT_RAD);

    for (std::size_t i = 0; i < CAUTION_COUNT; ++i) {
        if (next[i] && !m_cautions[i]) {
            m_masterCaution = true;
        }
    }
    m_cautions = next;

    m_warnings[static_cast<std::size_t>(Warning::HydOil)] =
        in.hydAPsi < HYD_LOW_PSI && in.hydBPsi < HYD_LOW_PSI;
    m_warnings[static_cast<std::size_t>(Warning::EngFire)] = in.egtC > FIRE_C;
}

bool CautionPanel::anyWarning() const noexcept {
    return std::any_of(m_warnings.begin(), m_warnings.end(), [](bool b) { return b; });
}

} // namespace Avionics
