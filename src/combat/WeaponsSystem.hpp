#pragma once
#include "core/MathTypes.hpp"
#include <array>
#include <cstdint>
#include <cstddef>

namespace Combat {

constexpr size_t MAX_TRACERS = 512;
constexpr size_t MAX_EXPLOSION_PARTICLES = 128;

// Gun ballistics shared by WeaponsSystem and the HUD gun funnel (avionics/HudSymbology).
namespace Gun {
inline constexpr double MUZZLE_VELOCITY_MS = 1030.0;   // M61A1 PGU-28 class, ~1030 m/s
inline constexpr double BORE_DEPRESSION = 0.0385;      // gun line: w/u of the muzzle velocity (~2.2 deg down)
inline constexpr double DRAG_COEFF_PER_M = 5.2e-4;     // a_drag = -k |v| v (game-tuned, not a measured Cd)
inline constexpr double G_ACCEL = 9.80665;             // standard gravity
} // namespace Gun

struct alignas(16) TracerRound {
    Core::Math::Vec3 pos{0.0, 0.0, 0.0};
    Core::Math::Vec3 vel{0.0, 0.0, 0.0};
    float lifetime{0.0f};
    bool active{false};
};

struct alignas(16) ExplosionParticle {
    Core::Math::Vec3 pos{0.0, 0.0, 0.0};
    Core::Math::Vec3 vel{0.0, 0.0, 0.0};
    float life{0.0f};
    float maxLife{1.0f};
    bool active{false};
};

struct alignas(32) TargetDroneState {
    Core::Math::Vec3 pos{0.0, 0.0, -3500.0};
    Core::Math::Vec3 vel{180.0, 0.0, 0.0};
    Core::Math::Quat attitude{1.0, 0.0, 0.0, 0.0};
    float health{100.0f};
    float hitFlashTimer{0.0f};
    float respawnTimer{0.0f};
    bool isDestroyed{false};
    uint32_t kills{0};
    uint32_t hitsScored{0};
};

struct alignas(64) WeaponsRenderSnapshot {
    struct TracerInstance {
        float px, py, pz;
        float vx, vy, vz;
    };
    std::array<TracerInstance, MAX_TRACERS> tracers{};
    size_t activeTracerCount{0};

    struct ParticleInstance {
        float px, py, pz;
        float scale;
        float alpha;
    };
    std::array<ParticleInstance, MAX_EXPLOSION_PARTICLES> particles{};
    size_t activeParticleCount{0};

    // Target Drone position in body space or world space
    TargetDroneState drone{};
    int ammoRemaining{450};
    bool cannonFiring{false};
    float gunRecoilForceN{0.0f};
};

class WeaponsSystem {
public:
    WeaponsSystem() noexcept;

    void reset(const Core::Math::Vec3& playerPos, double playerSpeed) noexcept;

    // Advances weapon ballistics, drone AI, and collision detection
    void step(
        double dt,
        bool triggerHeld,
        const Core::Math::SimulationState& playerSim
    ) noexcept;

    [[nodiscard]] WeaponsRenderSnapshot getSnapshot() const noexcept;
    [[nodiscard]] int getAmmoRemaining() const noexcept { return m_ammoCount; }
    [[nodiscard]] bool isFiring() const noexcept { return m_isFiring; }
    [[nodiscard]] float getRecoilForceN() const noexcept { return m_recoilForceN; }
    [[nodiscard]] const TargetDroneState& getDrone() const noexcept { return m_drone; }

private:
    void spawnTracer(const Core::Math::SimulationState& playerSim) noexcept;
    void spawnExplosion(const Core::Math::Vec3& origin) noexcept;

    std::array<TracerRound, MAX_TRACERS> m_tracers{};
    std::array<ExplosionParticle, MAX_EXPLOSION_PARTICLES> m_particles{};
    TargetDroneState m_drone{};

    int m_ammoCount{450};
    double m_fireTimer{0.0};
    float m_recoilForceN{0.0f};
    bool m_isFiring{false};

    uint32_t m_prngSeed{0x9E3779B9};
    float nextRandomFloat() noexcept {
        m_prngSeed = m_prngSeed * 1664525u + 1013904223u;
        return (static_cast<float>(m_prngSeed & 0x00FFFFFF) / 16777216.0f) * 2.0f - 1.0f;
    }
};

} // namespace Combat
