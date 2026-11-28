#include "weapons/GunBallistics.hpp"
#include "core/Atmosphere.hpp"
#include <algorithm>
#include <cmath>

namespace Weapons::Gun {
namespace M = Core::Math;

double dragCoefficient(double mach) noexcept {
    struct P { double m, cd; };
    static constexpr P T[] = {
        {0.0, 0.27}, {0.6, 0.27}, {0.8, 0.29}, {0.9, 0.34}, {1.0, 0.45}, {1.1, 0.48},
        {1.2, 0.47}, {1.5, 0.42}, {2.0, 0.36}, {2.5, 0.32}, {3.5, 0.28},
    };
    constexpr std::size_t N = sizeof(T) / sizeof(T[0]);
    if (mach <= T[0].m) return T[0].cd;
    if (mach >= T[N - 1].m) return T[N - 1].cd;
    for (std::size_t i = 1; i < N; ++i) {
        if (mach <= T[i].m) {
            const double f = (mach - T[i - 1].m) / (T[i].m - T[i - 1].m);
            return T[i - 1].cd + f * (T[i].cd - T[i - 1].cd);
        }
    }
    return T[N - 1].cd;
}

M::Vec3 acceleration(const M::Vec3& vel, double altM) noexcept {
    const auto atm = Core::Environment::StandardAtmosphere1976::evaluate(std::max(0.0, altM));
    const double v = vel.length();
    const double cd = dragCoefficient(v / atm.speed_of_sound_ms);
    const double k = 0.5 * atm.density_kgm3 * cd * ROUND_AREA_M2 / ROUND_MASS_KG; // 1/m
    return vel * (-k * v) + M::Vec3{0.0, 0.0, G_ACCEL};
}

void step(M::Vec3& pos, M::Vec3& vel, double dt) noexcept {
    vel += acceleration(vel, -pos.z) * dt;
    pos += vel * dt;
}

LeadSolution solveLead(const M::SimulationState& own, const M::Vec3& tPos, const M::Vec3& tVel) noexcept {
    LeadSolution sol{};
    const M::Vec3 ownVel = own.attitude.rotate(own.body_velocity);
    const M::Vec3 rel0 = tPos - own.ned_position;
    const double range0 = rel0.length();
    if (range0 < 1.0) return sol;

    constexpr double DT = 1.0 / 120.0;
    // Desired muzzle-relative velocity direction (NED). Start with straight line at the target.
    M::Vec3 dir = rel0 / range0;
    double bestT = range0 / MUZZLE_VELOCITY_MS;
    for (int iter = 0; iter < 8; ++iter) {
        M::Vec3 pos = own.ned_position;
        M::Vec3 vel = ownVel + dir * MUZZLE_VELOCITY_MS;
        // Fly the round, find closest approach to the moving target.
        double bestD = 1e18, tBest = 0.0;
        M::Vec3 miss{};
        double t = 0.0;
        for (int i = 0; i < 480; ++i) {
            step(pos, vel, DT);
            t += DT;
            const M::Vec3 tp = tPos + tVel * t;
            const M::Vec3 d = tp - pos;
            const double dl = d.length();
            if (dl < bestD) { bestD = dl; tBest = t; miss = d; }
            else if (dl > bestD + 50.0) break;
        }
        bestT = tBest;
        dir = (dir * MUZZLE_VELOCITY_MS + miss / std::max(tBest, 1e-3)).normalized();
        if (bestD < 0.05) break;
    }
    sol.valid = true;
    sol.tofS = bestT;
    sol.rangeM = (tPos + tVel * bestT - own.ned_position).length();
    // dir is the launch direction relative to the aircraft = where the gun line must point.
    sol.aimBody = own.attitude.conjugateRotate(dir).normalized();
    return sol;
}

} // namespace Weapons::Gun
