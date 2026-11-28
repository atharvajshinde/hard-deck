#include "sim/SimWorld.hpp"

namespace Sim {

void SimWorld::reset(const SimConfig& cfg) noexcept {
    m_cfg = cfg;
    m_player.reset(cfg, WIND_NED);
    m_weapons = Weapons::WeaponsSystem{};
    m_weapons.reset(Core::Math::Vec3{0.0, 0.0, -cfg.altitude_m}, cfg.tas_ms);
    m_lastInput = PilotInputFrame{};
    m_lastInput.throttle = Aircraft::startThrottle(cfg);
    m_gunRecoilN = 0.0;
    m_tick = 0;
}

void SimWorld::step(const PilotInputFrame& in) noexcept {
    m_player.step(SIM_DT, in, WIND_NED, m_gunRecoilN);
    ++m_tick;

    const Core::Math::SimulationState s = playerState();
    if (in.has(Buttons::WeaponsReset)) {
        m_weapons.reset(s.ned_position, m_cfg.tas_ms);
    }
    m_weapons.step(SIM_DT, in.has(Buttons::Trigger), s);
    m_gunRecoilN = static_cast<double>(m_weapons.getRecoilForceN()); // applied next tick
    m_player.stores.gunRounds = m_weapons.getAmmoRemaining();
    m_lastInput = in;
}

Core::Math::SimulationState SimWorld::playerState() const noexcept {
    Core::Math::SimulationState s = m_player.state();
    s.sim_time = simTime();
    return s;
}

void SimWorld::fillSnapshot(WorldSnapshot& out) const noexcept {
    out.tick = m_tick;
    out.player = playerState();
    out.panel = m_player.panel();
    out.weapons = m_weapons.getSnapshot();
    out.telemetry = m_player.telemetry();
    out.input = m_lastInput;
}

} // namespace Sim
