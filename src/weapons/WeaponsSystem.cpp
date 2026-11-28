#include "weapons/WeaponsSystem.hpp"
#include <cmath>
#include <algorithm>

namespace Weapons {

namespace {
constexpr double G_ACCEL = Gun::G_ACCEL;
constexpr double ROUND_MIN_SPEED = 250.0; // subsonic tumble: retire the round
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

    m_ammoCount = Gun::MAGAZINE_ROUNDS;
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

void WeaponsSystem::spawnTracer(const Core::Math::SimulationState& playerSim, double age) noexcept {
    // Find free slot in pre-allocated tracer pool (no heap allocation)
    for (auto& round : m_tracers) {
        if (round.active) continue;
        const Core::Math::Vec3 muzzleBody{Gun::MUZZLE_X, Gun::MUZZLE_Y, Gun::MUZZLE_Z};
        // Toe-in so the left-root gun converges on the boresight line at the harmonisation range.
        const double vLateral = -Gun::MUZZLE_Y * (Gun::MUZZLE_VELOCITY_MS / Gun::CONVERGENCE_M);
        const double vVertical = Gun::BORE_DEPRESSION * Gun::MUZZLE_VELOCITY_MS;
        const float dispY = nextRandomFloat() * 0.8f; // ~0.8 mrad class dispersion, m/s
        const float dispZ = nextRandomFloat() * 0.8f;
        const Core::Math::Vec3 vMuzzleBody{
            Gun::MUZZLE_VELOCITY_MS, vLateral + static_cast<double>(dispY),
            vVertical + static_cast<double>(dispZ)};
        const Core::Math::Vec3 ownVelW = playerSim.attitude.rotate(playerSim.body_velocity);
        round.vel = playerSim.attitude.rotate(playerSim.body_velocity + vMuzzleBody);
        // Sub-tick offset: the round left the muzzle `age` seconds after the tick start, so
        // the aircraft (and muzzle) has moved by ownVel*age and the round has not flown yet.
        round.pos = playerSim.ned_position + ownVelW * age + playerSim.attitude.rotate(muzzleBody);
        round.lifetime = 0.0f;
        round.age = age; // time into the current tick at which flight starts
        round.active = true;
        break;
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
    m_isFiring = false;
    m_recoilForceN = 0.0f;

    // 3. Target drone first, so the rounds sweep against the drone's motion over this tick.
    m_dronePrev = m_drone.pos;
    stepDrone(dt, playerSim);

    // Cannon: m_fireTimer is the time from tick start to the next shot (6000 rpm = 1.2 rounds
    // per 120 Hz tick). Several shots can fall in one tick; each gets its own sub-tick offset.
    if (triggerHeld && m_ammoCount > 0) {
        while (m_ammoCount > 0 && m_fireTimer < dt) {
            spawnTracer(playerSim, std::max(0.0, m_fireTimer));
            m_ammoCount--;
            m_fireTimer += Gun::SHOT_INTERVAL_S;
            m_isFiring = true;
            m_recoilForceN = 1850.0f;
        }
    }
    m_fireTimer = std::max(0.0, m_fireTimer - dt);

    // 1. Advance rounds and sweep them against the drone hitbox.
    for (auto& round : m_tracers) {
        if (!round.active) continue;
        const double t0 = round.age;       // time within this tick the round starts flying
        const double h = dt - t0;
        round.age = 0.0;
        round.lifetime += static_cast<float>(h);
        const Core::Math::Vec3 p0 = round.pos;
        Gun::step(round.pos, round.vel, h);
        if (round.lifetime > 4.0f || round.pos.z > 0.0 || round.vel.length() < ROUND_MIN_SPEED) {
            round.active = false;
            continue;
        }
        if (!m_drone.isDestroyed) {
            Hitbox box;
            box.attitude = m_drone.attitude;
            const Core::Math::Vec3 c0 = m_dronePrev + (m_drone.pos - m_dronePrev) * (t0 / dt);
            double tHit = 0.0;
            if (sweptRoundVsBox(p0, round.pos, c0, m_drone.pos, box, tHit)) {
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
}

void WeaponsSystem::stepDrone(double dt, const Core::Math::SimulationState& playerSim) noexcept {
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

} // namespace Weapons