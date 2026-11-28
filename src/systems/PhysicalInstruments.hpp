#pragma once
#include "core/MathTypes.hpp"
#include <array>
#include <cstdint>

namespace Systems::Avionics {

namespace Math = Core::Math;

constexpr size_t MAX_COCKPIT_NEEDLES = 32;

struct SecondOrderNeedle {
    double theta_rad{0.0};
    double omega_rads{0.0};
    double target_rad{0.0};
    double inertia_J{1.2e-6};
    double damping_c{1.8e-4};
    double spring_k{4.5e-3};
    double unbalance_mr{2.5e-6}; // Mass * CG offset for G-load deflection
    Math::Vec3 transverse_axis{0.0, 1.0, 0.0};

    void step(double dt, double vibTorque, const Math::Vec3& bodySpecificForce) noexcept;
};

struct PitotStaticSystem {
    double pitot_case_pressure_Pa{101325.0};
    double static_case_pressure_Pa{101325.0};
    double vsi_chamber_pressure_Pa{101325.0};
    double kollsman_setting_Pa{101325.0};
    bool pitot_heat_enabled{true};
    bool moisture_present{false};
    bool pitot_tube_iced{false};

    void step(double dt, const Math::SimulationState& sim, bool pitotPowerAvailable) noexcept;
};

struct GyroHorizonState {
    double rotor_rpm{20000.0};
    double indicated_roll_rad{0.0};
    double indicated_pitch_rad{0.0};
    double drift_roll_rad{0.0};
    double drift_pitch_rad{0.0};
    bool tumbled{false};
    bool cage_knob_pulled{false};
    double vacuum_suction_inHg{4.8};

    void step(double dt, const Math::SimulationState& sim, double latitude_rad) noexcept;
};

struct TurnAndSlipState {
    double turn_rate_needle_rad{0.0};
    double slip_ball_pos_m{0.0};
    double slip_ball_vel_ms{0.0};

    void step(double dt, const Math::SimulationState& sim, bool dcBusPowered) noexcept;
};

struct alignas(64) CockpitPanelSnapshot {
    std::array<float, MAX_COCKPIT_NEEDLES> needle_angles_rad{};
    std::array<float, 8> rolling_drum_rotations_rad{};
    float horizon_pitch_rad{0.0f};
    float horizon_roll_rad{0.0f};
    float slip_ball_offset_norm{0.0f};
    float sight_filament_voltage{28.0f};
    float panel_backlight_intensity{0.85f};
    bool master_caution_lamp{false};
    bool stall_warning_horn{false};
};

class PhysicalInstrumentCluster {
public:
    PhysicalInstrumentCluster() noexcept;

    void step(
        double dt,
        const Math::SimulationState& sim,
        double n1_pct,
        double n2_pct,
        double actual_egt_C,
        double fuel_remaining_kg,
        double hyd_pressure_A_psi,
        double hyd_pressure_B_psi,
        double main_dc_volts,
        double ac_bus_volts
    ) noexcept;

    void pullHorizonCageKnob(bool pulled) noexcept { m_horizon.cage_knob_pulled = pulled; }
    void adjustKollsman(double delta_Pa) noexcept { m_pitotStatic.kollsman_setting_Pa += delta_Pa; }
    void setPitotHeat(bool enabled) noexcept { m_pitotStatic.pitot_heat_enabled = enabled; }
    void setTumbled(bool tumbled) noexcept { m_horizon.tumbled = tumbled; }

    [[nodiscard]] const CockpitPanelSnapshot& getSnapshot() const noexcept { return m_snapshot; }

private:
    PitotStaticSystem m_pitotStatic{};
    GyroHorizonState m_horizon{};
    TurnAndSlipState m_turnSlip{};
    std::array<SecondOrderNeedle, MAX_COCKPIT_NEEDLES> m_needles{};
    double m_indicated_egt_C{320.0};
    uint64_t m_noiseSeed{0x9E3779B97F4A7C15ULL};
    CockpitPanelSnapshot m_snapshot{};

    [[nodiscard]] double nextWhiteNoise() noexcept;
};

} // namespace Systems::Avionics
