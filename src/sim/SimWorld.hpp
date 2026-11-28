#pragma once
#include "weapons/WeaponsSystem.hpp"
#include "sim/Aircraft.hpp"
#include "sim/PilotInputFrame.hpp"
#include "sim/SimConfig.hpp"
#include <cstdint>

namespace Sim {

// Everything the render/audio side needs from one tick. Plain data, copied through a TripleBuffer.
struct WorldSnapshot {
    uint64_t tick{0};
    Core::Math::SimulationState player{};
    Systems::Avionics::CockpitPanelSnapshot panel{};
    Weapons::WeaponsRenderSnapshot weapons{};
    AircraftTelemetry telemetry{};
    PilotInputFrame input{}; // the frame that produced this tick (HUD shows trim/throttle/modes)
};

// The whole deterministic simulation. step() is the only way time advances.
class SimWorld {
public:
    explicit SimWorld(const SimConfig& cfg = SimConfig{}) noexcept { reset(cfg); }

    void reset(const SimConfig& cfg) noexcept;
    void step(const PilotInputFrame& in) noexcept;

    [[nodiscard]] uint64_t tick() const noexcept { return m_tick; }
    [[nodiscard]] double simTime() const noexcept { return static_cast<double>(m_tick) * SIM_DT; }
    [[nodiscard]] const SimConfig& config() const noexcept { return m_cfg; }
    [[nodiscard]] const Aircraft& player() const noexcept { return m_player; }
    [[nodiscard]] const Weapons::WeaponsSystem& weapons() const noexcept { return m_weapons; }

    // sim_time in the returned state is tick * SIM_DT (exact, not accumulated)
    [[nodiscard]] Core::Math::SimulationState playerState() const noexcept;
    void fillSnapshot(WorldSnapshot& out) const noexcept;

    static constexpr Core::Math::Vec3 WIND_NED{4.5, -2.0, 0.0}; // M0 constant wind

private:
    SimConfig m_cfg{};
    Aircraft m_player{};
    Weapons::WeaponsSystem m_weapons{};
    PilotInputFrame m_lastInput{};
    double m_gunRecoilN{0.0};
    uint64_t m_tick{0};
};

} // namespace Sim
