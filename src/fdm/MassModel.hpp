#pragma once
// F-16 mass properties: a fixed dry airframe plus point-mass internal fuel tanks.
// Fuel burn moves the CG (as a fraction of cbar, which the S&L aero model takes as xcg) and
// changes the inertia tensor about the moving CG.
//
// Sources and estimates:
//  - Dry inertia, cbar and xcg_ref = 0.35 are the Stevens & Lewis F-16 values (App. A).
//  - Dry mass 8 700 kg: F-16C Block 50 empty weight ~8 570 kg (USAF fact sheet, 18 900 lb)
//    plus pilot and equipment. S&L's 20 500 lbf model weight is lighter; the S&L trim
//    check-case passes its own mass to the trim solver instead.
//  - Internal fuel 3 175 kg (7 000 lb JP-8, USAF fact sheet), split into F-1/F-2 + forward
//    reservoir, A-1 + aft reservoir and the two wing tanks. Split and tank arms are estimates.
//  - Burn order follows the F-16 fuel system in outline: wing tanks transfer first, then the
//    aft and forward groups feed together with the aft group slightly ahead (so the CG moves
//    forward as fuel burns, as on the real jet).

#include "core/MathTypes.hpp"

#include <array>

namespace Fdm {

struct MassProperties {
    double mass_kg{0.0};
    double Ixx{0.0}, Iyy{0.0}, Izz{0.0}, Ixz{0.0};  // kg*m^2 about the CG, body axes
    double xcg{0.35};                               // CG, fraction of cbar aft of the MAC leading edge
};

class F16MassModel {
public:
    enum Tank { FwdFuselage = 0, AftFuselage, LeftWing, RightWing, TankCount };

    static constexpr double DRY_MASS_KG = 8700.0;
    static constexpr double INTERNAL_FUEL_KG = 3175.0;
    // S&L inertias (slug*ft^2 -> kg*m^2: 1.35581795).
    static constexpr double DRY_IXX = 9496.0 * 1.35581795;
    static constexpr double DRY_IYY = 55814.0 * 1.35581795;
    static constexpr double DRY_IZZ = 63100.0 * 1.35581795;
    static constexpr double DRY_IXZ = 982.0 * 1.35581795;
    static constexpr double CBAR_M = 11.32 * 0.3048;
    static constexpr double XCG_REF = 0.35;

    struct TankDef {
        double capacity_kg;
        Core::Math::Vec3 arm_m;  // body axes, relative to the reference CG (xcg_ref), x forward
    };
    static constexpr std::array<TankDef, TankCount> TANKS{{
        {1480.0, {1.50, 0.0, -0.10}},   // F-1, F-2, forward reservoir
        {1290.0, {-1.55, 0.0, -0.05}},  // A-1, aft reservoir
        {202.5, {-0.60, -2.10, 0.0}},   // left wing
        {202.5, {-0.60, 2.10, 0.0}},    // right wing
    }};

    // Distributes `fuel_kg` (clamped to capacity) as the burn schedule would have left it.
    void setFuel(double fuel_kg) noexcept;
    // Removes `burned_kg` following the burn schedule. No allocation.
    void burn(double burned_kg) noexcept;

    [[nodiscard]] double fuelKg() const noexcept;
    [[nodiscard]] double tankKg(Tank t) const noexcept { return m_fuel[t]; }
    [[nodiscard]] MassProperties properties() const noexcept;

private:
    std::array<double, TankCount> m_fuel{};
};

} // namespace Fdm
