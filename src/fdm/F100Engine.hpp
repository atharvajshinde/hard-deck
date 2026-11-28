#pragma once
// Stevens & Lewis F100-class engine model (S&L, Aircraft Control and Simulation, App. A:
// subroutines TGEAR, PDOT, RTAU, THRUST). Tables are installed thrust in lbf vs altitude
// (0..50 000 ft) and Mach (0..1.0); both are linearly extrapolated beyond, as in the Fortran.
// Power is 0..100 %: 0 = idle, 50 = military (MIL), 100 = maximum afterburner.
// Interfaces here are SI (m, N); the lbf/ft conversion happens inside.

namespace Fdm::F100 {

inline constexpr double POWER_MIL = 50.0;
inline constexpr double THROTTLE_AB_DETENT = 0.77;  // S&L TGEAR break point

// Throttle lever (0..1) -> commanded power (0..100 %). S&L TGEAR.
[[nodiscard]] double commandedPower(double throttle) noexcept;

// Power-lag derivative d(power)/dt (%/s). S&L PDOT/RTAU: first-order lag whose rate
// depends on the size of the change, plus the 5 1/s afterburner light/cut path.
[[nodiscard]] double powerRate(double power, double commanded) noexcept;

// Installed thrust (N) at the given power, altitude (m) and Mach. Negative at idle, high Mach
// (ram drag), as in the S&L table. No allocation.
[[nodiscard]] double thrustN(double power, double altitude_m, double mach) noexcept;

} // namespace Fdm::F100
