#pragma once
#include "core/MathTypes.hpp"
#include "weapons/GunBallistics.hpp"
#include "weapons/Collision.hpp"
#include <array>
#include <cstdint>
#include <cstddef>

namespace Weapons {

constexpr size_t MAX_TRACERS = 640;
constexpr size_t MAX_EXPLOSION_PARTICLES = 128;

namespace Gun = ::Weapons::Gun;

struct alignas(16) TracerRound {
    Core::Math::Vec3 pos{0.0, 0.0, 0.0};
    Core::Math::Vec3 vel{0.0, 0.0, 0.0};
    float lifetime{0.0f};
    double age{0.0};     // seconds into the current tick at which flight starts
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
    int ammoRemaining{Gun::MAGAZINE_ROUNDS};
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
    void spawnTracer(const Core::Math::SimulationState& playerSim, double age) noexcept;
    void stepDrone(double dt, const Core::Math::SimulationState& playerSim) noexcept;
    void spawnExplosion(const Core::Math::Vec3& origin) noexcept;

    std::array<TracerRound, MAX_TRACERS> m_tracers{};
    std::array<ExplosionParticle, MAX_EXPLOSION_PARTICLES> m_particles{};
    TargetDroneState m_drone{};
    Core::Math::Vec3 m_dronePrev{};

    int m_ammoCount{Gun::MAGAZINE_ROUNDS};
    double m_fireTimer{0.0};
    float m_recoilForceN{0.0f};
    bool m_isFiring{false};

    uint32_t m_prngSeed{0x9E3779B9};
    float nextRandomFloat() noexcept {
        m_prngSeed = m_prngSeed * 1664525u + 1013904223u;
        return (static_cast<float>(m_prngSeed & 0x00FFFFFF) / 16777216.0f) * 2.0f - 1.0f;
    }
};

} // namespace Weapons
