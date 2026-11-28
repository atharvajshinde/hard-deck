#pragma once
#include <cstdint>
#include <type_traits>

namespace Sim {

inline constexpr double SIM_RATE_HZ = 120.0;
inline constexpr double SIM_DT = 1.0 / SIM_RATE_HZ;
inline constexpr int64_t SIM_STEP_NS = 8333333L; // 1/120 s for the real-time pacer only; sim time is tick * SIM_DT
inline constexpr int PHYSICS_SUBSTEPS = 2;       // RK4 at 240 Hz inside each tick (same accuracy as M0)

// Initial conditions. Everything here plus the per-tick PilotInputFrames fully determines a run.
struct SimConfig {
    double altitude_m{3500.0};
    double tas_ms{185.0};
    double fuel_kg{2450.0};
    double qnh_pa{101325.0};
    double throttle{-1.0};     // < 0: the trim throttle for this start condition
    uint8_t pitotHeat{1};
    uint8_t coldAndDark{0};
    uint8_t reserved[6]{};
};

static_assert(std::is_trivially_copyable_v<SimConfig>);
static_assert(sizeof(SimConfig) == 48, "SimConfig layout is part of the .hdrec format");

} // namespace Sim
