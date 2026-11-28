#pragma once
#include "core/RigidBody6DOF.hpp"
#include "sim/PilotInputFrame.hpp"
#include "sim/SimConfig.hpp"
#include "systems/ElectricalHydraulicNetwork.hpp"
#include "systems/EngineThermodynamics.hpp"
#include "systems/PhysicalInstruments.hpp"

namespace Sim {

// Surface commands produced by the flight control laws (rad).
struct SurfaceCommand {
    double elevator_rad{0.0};
    double aileron_rad{0.0};
    double rudder_rad{0.0};
};

// M0 stability-augmentation / auto-level / direct laws, moved out of main.cpp (yaw-damper sign fixed).
// M2b replaces this with the F-16 style g/AoA law. Stateless: reads the true sim state.
class Flcs {
public:
    // Virtual-stick full-deflection scale (rad), matching the M0 clamps.
    static constexpr double STICK_PITCH_FULL_RAD = 0.42;
    static constexpr double STICK_ROLL_FULL_RAD  = 0.38;
    static constexpr double RUDDER_FULL_RAD      = 0.42;

    [[nodiscard]] static SurfaceCommand compute(const PilotInputFrame& in,
                                                const Core::Math::SimulationState& s) noexcept;
};

// First-order servo lag between FLCS and the hydraulic actuators (M0: 14 1/s).
struct ActuatorLag {
    static constexpr double RATE_PER_S = 14.0;
    SurfaceCommand out{};
    void step(double dt, const SurfaceCommand& cmd) noexcept;
};

// Placeholders filled in by M5 (damage) and M4 (stores).
struct DamageState {
    bool destroyed{false};
};
struct WeaponStores {
    int gunRounds{450};
};

struct AircraftTelemetry {
    double n1_pct{0.0}, n2_pct{0.0}, egt_c{0.0}, fuel_kg{0.0};
    double hyd_a_psi{0.0}, hyd_b_psi{0.0}, dc_volts{0.0};
    double elev_rad{0.0}, ail_rad{0.0}, rud_rad{0.0};
    bool starterEngaged{false};
};

// One aircraft: airframe + engine + systems + FLCS + actuators. Player and AI share this path;
// the only input is a PilotInputFrame.
class Aircraft {
public:
    static constexpr double STARTER_CUTOUT_N2_PCT = 50.0;

    void reset(const SimConfig& cfg) noexcept;

    // Advances one sim tick. gunRecoilN (>= 0) is subtracted from engine thrust, as in M0.
    void step(double dt, const PilotInputFrame& in, const Core::Math::Vec3& windNED,
              double gunRecoilN) noexcept;

    [[nodiscard]] const Core::Math::SimulationState& state() const noexcept { return m_fdm.getState(); }
    [[nodiscard]] const Systems::Avionics::CockpitPanelSnapshot& panel() const noexcept {
        return m_instruments.getSnapshot();
    }
    [[nodiscard]] AircraftTelemetry telemetry() const noexcept;

    DamageState damage{};
    WeaponStores stores{};

private:
    Core::Physics::RigidBody6DOF m_fdm{};
    Systems::Propulsion::EngineThermodynamics m_engine{};
    Systems::Subsystems::ElectricalHydraulicNetwork m_elecHyd{};
    Systems::Avionics::PhysicalInstrumentCluster m_instruments{};
    ActuatorLag m_servo{};
    bool m_starterEngaged{false};
};

} // namespace Sim
