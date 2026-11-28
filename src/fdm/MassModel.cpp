#include "fdm/MassModel.hpp"

#include <algorithm>

namespace Fdm {
namespace {
// Fuselage feed split: share of the fuselage burn drawn from the aft group.
constexpr double AFT_FEED_SHARE = 0.55;
} // namespace

void F16MassModel::setFuel(double fuel_kg) noexcept {
    m_fuel = {};
    for (int i = 0; i < TankCount; ++i) m_fuel[i] = TANKS[i].capacity_kg;
    burn(INTERNAL_FUEL_KG - std::clamp(fuel_kg, 0.0, INTERNAL_FUEL_KG));
}

void F16MassModel::burn(double kg) noexcept {
    if (!(kg > 0.0)) return;
    // 1. Wing tanks, symmetrically.
    const double wings = m_fuel[LeftWing] + m_fuel[RightWing];
    const double fromWings = std::min(kg, wings);
    if (wings > 0.0) {
        m_fuel[LeftWing] -= fromWings * 0.5;
        m_fuel[RightWing] -= fromWings * 0.5;
        m_fuel[LeftWing] = std::max(0.0, m_fuel[LeftWing]);
        m_fuel[RightWing] = std::max(0.0, m_fuel[RightWing]);
    }
    kg -= fromWings;
    // 2. Fuselage groups: aft slightly ahead; whichever empties first hands over to the other.
    if (kg <= 0.0) return;
    double aft = std::min(kg * AFT_FEED_SHARE, m_fuel[AftFuselage]);
    double fwd = std::min(kg - aft, m_fuel[FwdFuselage]);
    aft = std::min(kg - fwd, m_fuel[AftFuselage]);
    m_fuel[AftFuselage] -= aft;
    m_fuel[FwdFuselage] -= fwd;
}

double F16MassModel::fuelKg() const noexcept {
    double s = 0.0;
    for (double f : m_fuel) s += f;
    return s;
}

MassProperties F16MassModel::properties() const noexcept {
    // Combined CG (dry CG sits at the reference point), then parallel-axis inertia about it.
    double m = DRY_MASS_KG;
    Core::Math::Vec3 mr{0.0, 0.0, 0.0};
    for (int i = 0; i < TankCount; ++i) {
        m += m_fuel[i];
        mr = mr + TANKS[i].arm_m * m_fuel[i];
    }
    const Core::Math::Vec3 cg = mr / m;

    MassProperties p;
    p.mass_kg = m;
    auto add = [&](double mi, const Core::Math::Vec3& r) {
        const Core::Math::Vec3 d = r - cg;
        p.Ixx += mi * (d.y * d.y + d.z * d.z);
        p.Iyy += mi * (d.x * d.x + d.z * d.z);
        p.Izz += mi * (d.x * d.x + d.y * d.y);
        p.Ixz += mi * d.x * d.z;  // S&L sign: Ixz = +sum(m x z)
    };
    p.Ixx = DRY_IXX;
    p.Iyy = DRY_IYY;
    p.Izz = DRY_IZZ;
    p.Ixz = DRY_IXZ;
    add(DRY_MASS_KG, {0.0, 0.0, 0.0});
    for (int i = 0; i < TankCount; ++i) add(m_fuel[i], TANKS[i].arm_m);
    // xcg is measured aft; body x is forward.
    p.xcg = XCG_REF - cg.x / CBAR_M;
    return p;
}

} // namespace Fdm
