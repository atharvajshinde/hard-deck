#include "combat/WeaponsSystem.hpp"
#include <cmath>
#include <algorithm>

namespace Combat {

namespace {
constexpr double G_ACCEL = Gun::G_ACCEL;
constexpr double DRAG_COEFF_BALLISTIC = Gun::DRAG_COEFF_PER_M;
constexpr float DRONE_COLLISION_RADIUS = 4.8f;
} // namespace

WeaponsSystem::WeaponsSystem() noexcept {
    reset(Core::Math::Vec3{0.0, 0.0, -3500.0}, 185.0);
}

void WeaponsSystem::reset(const Core::Math::Vec3& playerPos, double playerSpeed) noexcept {
    for (auto& t : m_tracers) {
        t.active = false;
    }
    for (auto& p : m_particles) {
        p.active = false;
    }

    m_ammoCount = 450;
    m_fireTimer = 0.0;
    m_recoilForceN = 0.0f;
    m_isFiring = false;

    // Place target drone 220m directly ahead of the player aligned with 20mm pipper
    m_drone.pos = playerPos + Core::Math::Vec3{220.0, 0.0, -8.8};
    m_drone.vel = Core::Math::Vec3{std::max(160.0, playerSpeed * 0.95), 0.0, 0.0};
    m_drone.attitude = Core::Math::Quat{1.0, 0.0, 0.0, 0.0};
    m_drone.health = 100.0f;
    m_drone.hitFlashTimer = 0.0f;
    m_drone.respawnTimer = 0.0f;
    m_drone.isDestroyed = false;
}

void WeaponsSystem::spawnTracer(const Core::Math::SimulationState& playerSim) noexcept {
    // Find free slot in pre-allocated tracer pool (Zero Heap Allocations)
    for (auto& round : m_tracers) {
        if (!round.active) {
            // Twin wing-root 20mm cannons with 350m boresight convergence
            double lateral = (m_ammoCount % 2 == 0) ? 0.65 : -0.65;
            Core::Math::Vec3 muzzleBody{3.5, lateral, -0.05};
            round.pos = playerSim.ned_position + playerSim.attitude.rotate(muzzleBody);

            constexpr double CONVERGENCE_DIST = 350.0;
            double vLateral = -lateral * (Gun::MUZZLE_VELOCITY_MS / CONVERGENCE_DIST);
            // Converge along 40 mil depressed boresight line at 350m convergence distance
            double vVertical = Gun::BORE_DEPRESSION * Gun::MUZZLE_VELOCITY_MS;

            float dispY = nextRandomFloat() * 0.8f;
            float dispZ = nextRandomFloat() * 0.8f;
            Core::Math::Vec3 vMuzzleBody{
                Gun::MUZZLE_VELOCITY_MS,
                vLateral + static_cast<double>(dispY),
                vVertical + static_cast<double>(dispZ)
            };

            round.vel = playerSim.attitude.rotate(playerSim.body_velocity + vMuzzleBody);
            round.lifetime = 0.0f;
            round.active = true;
            break;
        }
    }
}

void WeaponsSystem::spawnExplosion(const Core::Math::Vec3& origin) noexcept {
    for (auto& p : m_particles) {
        p.pos = origin;
        p.vel = Core::Math::Vec3{
            static_cast<double>(nextRandomFloat() * 60.0f),
            static_cast<double>(nextRandomFloat() * 60.0f),
            static_cast<double>(nextRandomFloat() * 60.0f - 20.0f)
        };
        p.life = 0.0f;
        p.maxLife = 1.2f + (nextRandomFloat() + 1.0f) * 0.4f;
        p.active = true;
    }
}

void WeaponsSystem::step(
    double dt,
    bool triggerHeld,
    const Core::Math::SimulationState& playerSim
) noexcept {
    m_fireTimer -= dt;
    m_isFiring = false;
    m_recoilForceN = 0.0f;

    // Cannon trigger firing
    if (triggerHeld && m_ammoCount > 0) {
        if (m_fireTimer <= 0.0) {
            spawnTracer(playerSim);
            m_ammoCount--;
            m_fireTimer = 0.060; // 1000 rounds/min
            m_isFiring = true;
            m_recoilForceN = 1850.0f;
        }
    }

    // 1. Advance Ballistics for Active Tracers
    for (auto& round : m_tracers) {
        if (!round.active) continue;

        round.lifetime += static_cast<float>(dt);
        if (round.lifetime > 3.2f || round.pos.z > 0.0) { // Time-out or ground hit
            round.active = false;
            continue;
        }

        double speed = round.vel.length();
        Core::Math::Vec3 dragAccel = round.vel * (-DRAG_COEFF_BALLISTIC * speed);
        Core::Math::Vec3 gravityAccel{0.0, 0.0, G_ACCEL};

        round.vel += (dragAccel + gravityAccel) * dt;
        round.pos += round.vel * dt;

        // Bounding-sphere collision test against Target Drone
        if (!m_drone.isDestroyed) {
            Core::Math::Vec3 diff = round.pos - m_drone.pos;
            if (diff.lengthSq() < (DRONE_COLLISION_RADIUS * DRONE_COLLISION_RADIUS)) {
                round.active = false;
                m_drone.health -= 25.0f;
                m_drone.hitFlashTimer = 0.25f;
                m_drone.hitsScored++;

                if (m_drone.health <= 0.0f) {
                    m_drone.isDestroyed = true;
                    m_drone.kills++;
                    m_drone.respawnTimer = 3.5f;
                    spawnExplosion(m_drone.pos);
                }
            }
        }
    }

    // 2. Advance Explosion Particles
    for (auto& p : m_particles) {
        if (!p.active) continue;
        p.life += static_cast<float>(dt);
        if (p.life >= p.maxLife) {
            p.active = false;
            continue;
        }
        p.vel += Core::Math::Vec3{0.0, 0.0, G_ACCEL * 0.4} * dt;
        p.pos += p.vel * dt;
    }

    // 3. Target Drone AI & Dynamics
    if (m_drone.isDestroyed) {
        m_drone.respawnTimer -= static_cast<float>(dt);
        if (m_drone.respawnTimer <= 0.0f) {
            // Respawn ahead of player along their forward velocity vector
            Core::Math::Vec3 velNED = playerSim.attitude.rotate(playerSim.body_velocity);
            Core::Math::Vec3 fwd = velNED.normalized();
            if (fwd.lengthSq() < 0.1) fwd = Core::Math::Vec3{1.0, 0.0, 0.0};

            m_drone.pos = playerSim.ned_position + fwd * 260.0 + Core::Math::Vec3{0.0, 0.0, -10.4};
            m_drone.vel = fwd * 175.0;
            m_drone.attitude = playerSim.attitude;
            m_drone.health = 100.0f;
            m_drone.isDestroyed = false;
        }
    } else {
        if (m_drone.hitFlashTimer > 0.0f) {
            m_drone.hitFlashTimer -= static_cast<float>(dt);
        }

        // Tactical maneuvering: Evasive weave + turns
        double t = playerSim.sim_time;
        double targetRoll = 0.65 * std::sin(t * 0.40) + 0.35 * std::cos(t * 0.18);
        double droneSpeed = m_drone.vel.length();
        if (droneSpeed < 120.0) droneSpeed = 175.0;

        // Turn rate from bank angle: r = (g * tan(roll)) / V
        double yawRate = (G_ACCEL * std::tan(targetRoll)) / droneSpeed;

        // Update heading
        double curHeading = std::atan2(m_drone.vel.y, m_drone.vel.x);
        curHeading += yawRate * dt;

        // Gentle altitude oscillation
        double pitchAngle = 0.08 * std::sin(t * 0.32);

        m_drone.vel.x = droneSpeed * std::cos(pitchAngle) * std::cos(curHeading);
        m_drone.vel.y = droneSpeed * std::cos(pitchAngle) * std::sin(curHeading);
        m_drone.vel.z = -droneSpeed * std::sin(pitchAngle);

        // Keep drone within dogfight range: stay 150m to 520m in front of player
        Core::Math::Vec3 velNED = playerSim.attitude.rotate(playerSim.body_velocity);
        Core::Math::Vec3 fwd = velNED.normalized();
        if (fwd.lengthSq() < 0.1) fwd = Core::Math::Vec3{1.0, 0.0, 0.0};
        Core::Math::Vec3 toDrone = m_drone.pos - playerSim.ned_position;
        double dist = toDrone.length();

        if (dist > 520.0 || toDrone.dot(fwd) < 40.0) {
            Core::Math::Vec3 targetPoint = playerSim.ned_position + fwd * 260.0 + Core::Math::Vec3{0.0, 15.0 * std::sin(t * 0.5), -5.0};
            Core::Math::Vec3 returnDir = (targetPoint - m_drone.pos).normalized();
            m_drone.vel = returnDir * droneSpeed;
            curHeading = std::atan2(m_drone.vel.y, m_drone.vel.x);
        }

        m_drone.pos += m_drone.vel * dt;

        // Construct drone orientation quaternion from heading, pitch, and roll
        double cy = std::cos(curHeading * 0.5);
        double sy = std::sin(curHeading * 0.5);
        double cp = std::cos(pitchAngle * 0.5);
        double sp = std::sin(pitchAngle * 0.5);
        double cr = std::cos(targetRoll * 0.5);
        double sr = std::sin(targetRoll * 0.5);

        m_drone.attitude = Core::Math::Quat{
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy
        };
    }
}

WeaponsRenderSnapshot WeaponsSystem::getSnapshot() const noexcept {
    WeaponsRenderSnapshot snap{};
    snap.drone = m_drone;
    snap.ammoRemaining = m_ammoCount;
    snap.cannonFiring = m_isFiring;
    snap.gunRecoilForceN = m_recoilForceN;

    size_t tCount = 0;
    for (const auto& round : m_tracers) {
        if (round.active && tCount < MAX_TRACERS) {
            snap.tracers[tCount++] = {
                static_cast<float>(round.pos.x),
                static_cast<float>(round.pos.y),
                static_cast<float>(round.pos.z),
                static_cast<float>(round.vel.x),
                static_cast<float>(round.vel.y),
                static_cast<float>(round.vel.z)
            };
        }
    }
    snap.activeTracerCount = tCount;

    size_t pCount = 0;
    for (const auto& p : m_particles) {
        if (p.active && pCount < MAX_EXPLOSION_PARTICLES) {
            float progress = p.life / p.maxLife;
            snap.particles[pCount++] = {
                static_cast<float>(p.pos.x),
                static_cast<float>(p.pos.y),
                static_cast<float>(p.pos.z),
                1.5f + progress * 3.5f,
                1.0f - progress
            };
        }
    }
    snap.activeParticleCount = pCount;

    return snap;
}

} // namespace Combat