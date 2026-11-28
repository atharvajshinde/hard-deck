#pragma once
#include "core/MathTypes.hpp"

// M61A1 / M56A3-class 20 mm ball ballistics, shared by WeaponsSystem (flies the rounds), the
// HUD funnel and the lead solver so all three use one drag law.
namespace Weapons::Gun {

inline constexpr double MUZZLE_VELOCITY_MS = 1050.0;   // M61A1 with M56A3 ball, 3450 ft/s
inline constexpr double BORE_DEPRESSION = 0.0385;      // gun line: w/u of the muzzle velocity (~2.2 deg down)
inline constexpr double G_ACCEL = 9.80665;             // standard gravity
inline constexpr double RATE_OF_FIRE_RPM = 6000.0;
inline constexpr double SHOT_INTERVAL_S = 60.0 / RATE_OF_FIRE_RPM;
inline constexpr int MAGAZINE_ROUNDS = 511;
inline constexpr double ROUND_MASS_KG = 0.100;         // M56A3 projectile, ~100 g
inline constexpr double ROUND_DIAMETER_M = 0.020;
inline constexpr double ROUND_AREA_M2 = 3.14159265358979 * 0.010 * 0.010;
// Muzzle position, body frame (x fwd, y right, z down): left wing root.
inline constexpr double MUZZLE_X = 3.0, MUZZLE_Y = -0.60, MUZZLE_Z = 0.30;
inline constexpr double CONVERGENCE_M = 350.0;         // harmonisation range of the gun line

// Drag coefficient (reference area = frontal area) vs Mach. Shape follows a generic
// boat-tailed ball projectile; tuned to the 20 mm time-of-flight data in test_gun_ballistics.
[[nodiscard]] double dragCoefficient(double mach) noexcept;

// Acceleration (m/s^2, NED) of a round at altitude altM with NED velocity vel (still air):
// gravity plus Mach-dependent drag.
[[nodiscard]] Core::Math::Vec3 acceleration(const Core::Math::Vec3& vel, double altM) noexcept;

// One semi-implicit Euler step (same integrator everywhere).
void step(Core::Math::Vec3& pos, Core::Math::Vec3& vel, double dt) noexcept;

struct LeadSolution {
    bool valid{false};
    Core::Math::Vec3 aimBody{1.0, 0.0, 0.0}; // unit direction (body) for the bore line to hit the target
    double tofS{0.0};
    double rangeM{0.0};
};

// Solves where to point the gun so a round fired now meets the target: iterates time of flight
// with full drag and gravity drop. aimBody is the direction the *gun line* must point, so the
// HUD draws the lead reticle there and the pilot puts the gun cross on it.
[[nodiscard]] LeadSolution solveLead(const Core::Math::SimulationState& own,
                                     const Core::Math::Vec3& targetPosNED,
                                     const Core::Math::Vec3& targetVelNED) noexcept;

} // namespace Weapons::Gun
