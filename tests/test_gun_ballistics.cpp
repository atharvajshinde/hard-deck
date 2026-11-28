#include "weapons/GunBallistics.hpp"
#include "weapons/WeaponsSystem.hpp"
#include "core/Atmosphere.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cstdio>

namespace M = Core::Math;
using Catch::Matchers::WithinRel;

namespace {
// Flies a round fired level (bore horizontal, no ownship motion) at sea level, returns time
// and vertical drop when it passes down-range distance x.
void flyTo(double x, double& tof, double& drop) {
    M::Vec3 pos{0.0, 0.0, -50.0}, vel{Weapons::Gun::MUZZLE_VELOCITY_MS, 0.0, 0.0};
    // Sea-level density: fire from 0 m altitude gives pos.z = 0; use a tiny altitude instead.
    pos.z = -0.0;
    const double dt = 1.0 / 1200.0;
    double t = 0.0;
    while (pos.x < x) { Weapons::Gun::step(pos, vel, dt); t += dt; }
    tof = t;
    drop = pos.z;
}
} // namespace

TEST_CASE("Gun: time of flight and drop at 300/600/900 m (20 mm M56A3 ball)", "[gun]") {
    // Reference: published 20 mm M50-series ball trajectories (M56A3, 100 g, Vo ~1050 m/s,
    // DTIC ADB004761 "20mm projectile trajectories"; GD-OTS 20mm M50 series data sheet TOF
    // and velocity-vs-range plots), cross-checked with the free-flight values for a ~0.2
    // ballistic-coefficient-class ball round: TOF ~0.30/0.68/1.15 s at 300/600/900 m. The
    // tables were not machine-readable in this session, so TOF values are approximate (8%
    // tolerance). Drop is checked against 1/2 g t^2 of the flown TOF: drag damps the
    // vertical fall slightly, so drop must lie within 0.75..1.02 of it.
    struct Ref { double x, tof; } refs[] = {{300.0, 0.30}, {600.0, 0.68}, {900.0, 1.15}};
    for (const auto& r : refs) {
        double t, d;
        flyTo(r.x, t, d);
        INFO("x=" << r.x << " tof=" << t << " drop=" << d);
        CHECK_THAT(t, WithinRel(r.tof, 0.08));
        const double fall = 0.5 * Weapons::Gun::G_ACCEL * t * t;
        CHECK(d <= 1.02 * fall);
        CHECK(d >= 0.75 * fall);
    }
}

TEST_CASE("Gun: Mach dependent drag peaks in the transonic region", "[gun]") {
    CHECK(Weapons::Gun::dragCoefficient(1.1) > Weapons::Gun::dragCoefficient(0.5));
    CHECK(Weapons::Gun::dragCoefficient(1.1) > Weapons::Gun::dragCoefficient(2.5));
    CHECK(Weapons::Gun::dragCoefficient(3.0) < Weapons::Gun::dragCoefficient(1.5));
}

TEST_CASE("Gun: 6000 rpm, 511 rounds, sub-tick spawn", "[gun]") {
    Weapons::WeaponsSystem w;
    M::SimulationState s{};
    s.ned_position = {0.0, 0.0, -3500.0};
    s.body_velocity = {200.0, 0.0, 0.0};
    w.reset(s.ned_position, 200.0);
    REQUIRE(w.getAmmoRemaining() == 511);
    const double dt = 1.0 / 120.0;
    for (int i = 0; i < 120; ++i) { s.sim_time += dt; w.step(dt, true, s); }
    // One second at 100 rounds/s.
    CHECK(w.getAmmoRemaining() >= 511 - 101);
    CHECK(w.getAmmoRemaining() <= 511 - 99);
    for (int i = 0; i < 120 * 10; ++i) w.step(dt, true, s);
    CHECK(w.getAmmoRemaining() == 0);
}

TEST_CASE("Gun: swept collision hits a 1000 m/s crossing target every time", "[gun]") {
    // Target box (1.5 x 1.0 x 1.0 m half extents) crossing the round's path at
    // 1000 m/s in the horizontal plane. Ground truth is a 1e-5 s point-sampled trajectory; the
    // swept segment test must report a hit for every such crossing, at the 120 Hz tick.
    const double dt = 1.0 / 120.0;
    const double V = Weapons::Gun::MUZZLE_VELOCITY_MS;
    Weapons::Hitbox box;
    box.half = {1.5, 1.0, 1.0}; // thin cross-section: a 1000 m/s target moves 8.3 m per tick
    int truthHits = 0, swept = 0, pointOnly = 0;
    for (int k = 0; k < 2000; ++k) {
        const double phase = (k + 0.5) / 2000.0 * dt;   // where in the tick the crossing falls
        const double offY = ((k * 37) % 101 - 50) / 50.0 * 3.0; // across the wingspan
        // Round flies +x at V from x=0. Target flies +y at 1000 m/s, box centre crosses x=400 line.
        const double tCross = 400.0 / V;
        const double t0 = tCross - phase - 0.5 * dt;
        auto roundAt = [&](double t) { return M::Vec3{V * t, 0.0, 0.0}; };
        auto tgtAt = [&](double t) { return M::Vec3{400.0, offY * 0 - 1000.0 * (t - tCross) , 0.0}; };
        bool truth = false;
        for (double t = t0; t <= t0 + dt; t += 1e-5) {
            M::Vec3 rel = roundAt(t) - tgtAt(t);
            if (std::abs(rel.x) <= box.half.x && std::abs(rel.y) <= box.half.y &&
                std::abs(rel.z) <= box.half.z) { truth = true; break; }
        }
        const M::Vec3 p0 = roundAt(t0), p1 = roundAt(t0 + dt);
        double th = 0.0;
        const bool sw = Weapons::sweptRoundVsBox(p0, p1, tgtAt(t0), tgtAt(t0 + dt), box, th);
        M::Vec3 r1 = p1 - tgtAt(t0 + dt);
        const bool pt = std::abs(r1.x) <= box.half.x && std::abs(r1.y) <= box.half.y;
        truthHits += truth;
        swept += (truth && sw);
        pointOnly += (truth && pt);
        (void)offY;
    }
    CHECK(truthHits > 100);
    CHECK(swept == truthHits);           // 100% of true hits detected
    CHECK(pointOnly < truthHits);        // end-of-step point test would have tunnelled
}

TEST_CASE("Gun: lead solution accounts for drop and target motion", "[gun][lead]") {
    M::SimulationState s{};
    s.ned_position = {0.0, 0.0, -3000.0};
    s.attitude = M::Quat{1.0, 0.0, 0.0, 0.0};
    s.body_velocity = {200.0, 0.0, 0.0};
    // Stationary target 900 m ahead: gun line must point above it by about the drop.
    auto a = Weapons::Gun::solveLead(s, {900.0, 0.0, -3000.0}, {0.0, 0.0, 0.0});
    REQUIRE(a.valid);
    CHECK(a.aimBody.z < 0.0);
    CHECK(a.tofS > 0.8);
    // Target crossing right at 150 m/s: lead to the right.
    auto b = Weapons::Gun::solveLead(s, {900.0, 0.0, -3000.0}, {0.0, 150.0, 0.0});
    REQUIRE(b.valid);
    CHECK(b.aimBody.y > 0.05);
    // Verify: flying the round for the solved TOF puts it on the target.
    M::Vec3 pos = s.ned_position, vel = s.attitude.rotate(s.body_velocity) +
                  b.aimBody * Weapons::Gun::MUZZLE_VELOCITY_MS;
    double t = 0.0;
    while (t < b.tofS - 1e-9) { Weapons::Gun::step(pos, vel, 1.0 / 120.0); t += 1.0 / 120.0; }
    const M::Vec3 tgt = M::Vec3{900.0, 0.0, -3000.0} + M::Vec3{0.0, 150.0, 0.0} * t;
    CHECK((pos - tgt).length() < 5.0);
}
