#pragma once
#include "core/RigidBody6DOF.hpp"
#include "fdm/AeroModel.hpp"
#include "fdm/MassModel.hpp"
#include "fdm/Trim.hpp"
#include "sim/PilotInputFrame.hpp"
#include "sim/SimConfig.hpp"
#include "systems/ElectricalHydraulicNetwork.hpp"
#include "systems/EngineThermodynamics.hpp"
#include "systems/PhysicalInstruments.hpp"

namespace Sim {

// Surface commands produced by the flight control laws (rad, Stevens & Lewis signs:
// elevator < 0 nose up, aileron > 0 roll left, rudder > 0 nose left).
struct SurfaceCommand {
    double elevator_rad{0.0};
    double aileron_rad{0.0};
    double rudder_rad{0.0};
};

// F-16-style digital flight control system, run once per 120 Hz sim tick.
//  Pitch (normal law, SasOn): stick commands normal load factor from -3 g (full forward) to
//    +9 g (full aft); neutral stick holds a bank/pitch-compensated 1 g. A g-equivalent AoA
//    limiter caps AoA at 25 deg (and -5 deg). Integral on the Nz error, pitch-rate damping,
//    gains scheduled with dynamic pressure. Starts trimmed (integrator = trim elevator).
//  Roll: stability-axis roll-rate command, limit fading with AoA above 15 deg.
//  Yaw: washed-out stability-axis yaw damper and sideslip feedback. (An aileron-rudder
//    interconnect was tried and did not reduce sideslip on this aero model, so there is none.)
//  Direct law (SasOn clear): stick and pedals straight to the surfaces (degraded mode).
class Flcs {
public:
    static constexpr double NZ_MAX = 9.0;
    static constexpr double NZ_MIN = -3.0;
    static constexpr double ALPHA_MAX_RAD = 25.0 * Core::Math::DEG2RAD;
    static constexpr double ALPHA_MIN_RAD = -5.0 * Core::Math::DEG2RAD;
    static constexpr double ELEVATOR_MAX_RAD = 25.0 * Core::Math::DEG2RAD;
    static constexpr double AILERON_MAX_RAD = 21.5 * Core::Math::DEG2RAD;
    static constexpr double RUDDER_MAX_RAD = 30.0 * Core::Math::DEG2RAD;

    // Tuned by grid search against the S&L model at 100-400 m/s, 500-12 000 m (test_flcs.cpp
    // checks the resulting limits).
    struct Gains {
        double nzPrefilterTau{0.25};  // s, stick command shaping
        double nzRateMax{6.0};        // g/s, command onset-rate limit
        double pitchIntErrMax{1.0};   // g, error clamp on the integrator input
        double pitchKp{0.18};         // rad elevator per g error, at the reference qbar
        double pitchKi{0.30};         // rad/s per g error
        double pitchKq{0.35};         // rad per rad/s pitch rate
        double alphaLead{0.50};       // s, AoA-rate lead in the AoA limiter
        double alphaLimit{1.0};       // AoA limiter loop gain
        double rollRateMax{240.0 * Core::Math::DEG2RAD};
        double rollKp{0.20};          // rad aileron per rad/s roll-rate error
        double rollKi{0.10};
        double yawKr{2.0};            // rad rudder per rad/s washed-out stability-axis yaw rate
        double yawKbeta{3.0};         // rad rudder per rad sideslip
        double yawWashoutTau{1.0};    // s
    };
    Gains gains{};

    struct Context {
        double mass_kg{9298.6};
        double wingArea_m2{27.87};
    };

    void reset(double trimElevator_rad) noexcept;
    [[nodiscard]] SurfaceCommand step(double dt, const PilotInputFrame& in, const Core::Math::SimulationState& s,
                                      const Context& ctx) noexcept;
    [[nodiscard]] double nzCommand() const noexcept { return m_nzCmd; }

private:
    double m_pitchInt{0.0};   // elevator integrator (rad)
    double m_rollInt{0.0};    // aileron integrator (rad)
    double m_nzFilt{1.0};     // prefiltered stick Nz command
    double m_nzCmd{1.0};      // final limited Nz command (diagnostic)
    double m_alphaPrev{0.0};
    double m_alphaDot{0.0};
    double m_yawLp{0.0};      // low-pass of stability-axis yaw rate (washout state)
    bool m_first{true};
};

// Placeholders filled in by M5 (damage) and M4 (stores).
struct DamageState {
    bool destroyed{false};
};
struct WeaponStores {
    int gunRounds{511};
};

struct AircraftTelemetry {
    double n1_pct{0.0}, n2_pct{0.0}, egt_c{0.0}, fuel_kg{0.0};
    double hyd_a_psi{0.0}, hyd_b_psi{0.0}, dc_volts{0.0};
    double elev_rad{0.0}, ail_rad{0.0}, rud_rad{0.0};
    double power_pct{0.0}, nozzle_pct{0.0}, oil_psi{0.0}, fuel_flow_kgs{0.0}, thrust_n{0.0};
    double mass_kg{0.0}, xcg{0.0}, nz_cmd{0.0};
    bool afterburner{false};
    bool starterEngaged{false};
};

// One aircraft: S&L aero + F100 engine + mass/fuel + systems + FLCS + actuators. Player and AI
// share this path; the only input is a PilotInputFrame.
class Aircraft {
public:
    static constexpr double STARTER_CUTOUT_N2_PCT = 50.0;

    // The S&L F-16 aero data set, loaded once from data/aircraft/f16c/aero.json.
    [[nodiscard]] static const Fdm::AeroModel& aeroModel();
    // Steady wings-level trim (alpha, elevator, throttle) for the configured start condition.
    [[nodiscard]] static Fdm::TrimResult trimStart(const SimConfig& cfg);
    // cfg.throttle, or the trim throttle when cfg.throttle < 0 ("trimmed", the default).
    [[nodiscard]] static double startThrottle(const SimConfig& cfg);

    // Starts trimmed, wings level, heading north, at cfg's true airspeed relative to the air mass.
    void reset(const SimConfig& cfg, const Core::Math::Vec3& windNED = {}) noexcept;

    // Advances one sim tick. gunRecoilN (>= 0) is subtracted from engine thrust.
    void step(double dt, const PilotInputFrame& in, const Core::Math::Vec3& windNED,
              double gunRecoilN) noexcept;

    [[nodiscard]] const Core::Math::SimulationState& state() const noexcept { return m_fdm.getState(); }
    [[nodiscard]] const Systems::Avionics::CockpitPanelSnapshot& panel() const noexcept {
        return m_instruments.getSnapshot();
    }
    [[nodiscard]] AircraftTelemetry telemetry() const noexcept;
    // FLCS gains (tuning and tests; reset() keeps them).
    [[nodiscard]] Flcs::Gains& flcsGains() noexcept { return m_flcs.gains; }
    [[nodiscard]] const Fdm::TrimResult& startTrim() const noexcept { return m_trim; }
    [[nodiscard]] Fdm::MassProperties massProperties() const noexcept { return m_mass.properties(); }

    DamageState damage{};
    WeaponStores stores{};

private:
    // Aero (S&L tables) + engine thrust along body x + rotor gyroscopic moments.
    class Loads final : public Core::Physics::ILoadModel {
    public:
        const Fdm::AeroModel* aero{nullptr};
        SurfaceCommand surfaces{};
        double thrust_N{0.0};
        double rotorH{0.0};
        double xcg{0.35};
        [[nodiscard]] Core::Physics::BodyLoads loads(const Core::Physics::AirState& air) const noexcept override;
    };

    void applyMass() noexcept;

    Core::Physics::RigidBody6DOF m_fdm{};
    Fdm::F16MassModel m_mass{};
    Loads m_loads{};
    Fdm::TrimResult m_trim{};
    Flcs m_flcs{};
    Systems::Propulsion::EngineThermodynamics m_engine{};
    Systems::Subsystems::ElectricalHydraulicNetwork m_elecHyd{};
    Systems::Avionics::PhysicalInstrumentCluster m_instruments{};
    bool m_starterEngaged{false};
};

} // namespace Sim
