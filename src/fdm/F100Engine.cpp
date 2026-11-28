#include "fdm/F100Engine.hpp"

#include "core/Table.hpp"

namespace Fdm::F100 {
namespace {

constexpr double LBF = 4.4482216152605;  // N per lbf (exact)
constexpr double FT = 0.3048;            // m per ft (exact)

// S&L THRUST tables, A (idle), B (MIL), C (MAX). Rows: altitude 0, 10k, ..., 50k ft.
// Columns: Mach 0, 0.2, ..., 1.0. (The Fortran DATA statements fill column-major A(alt, mach),
// so each published line of six is one Mach column; transposed here into row-major rows.)
const Core::Table2D& table(int which) noexcept {
    static const std::vector<double> alt{0, 10000, 20000, 30000, 40000, 50000};
    static const std::vector<double> mach{0.0, 0.2, 0.4, 0.6, 0.8, 1.0};
    // clang-format off
    static const Core::Table2D idle({alt, mach}, {
         1060.0,   635.0,    60.0, -1020.0, -2700.0, -3600.0,
          670.0,   425.0,    25.0,  -710.0, -1900.0, -1400.0,
          880.0,   690.0,   345.0,  -300.0, -1300.0,  -595.0,
         1140.0,  1010.0,   755.0,   350.0,  -247.0,  -342.0,
         1500.0,  1330.0,  1130.0,   910.0,   600.0,  -200.0,
         1860.0,  1700.0,  1525.0,  1360.0,  1100.0,   700.0});
    static const Core::Table2D mil({alt, mach}, {
        12680.0, 12680.0, 12610.0, 12640.0, 12390.0, 11680.0,
         9150.0,  9150.0,  9312.0,  9839.0, 10176.0,  9848.0,
         6200.0,  6313.0,  6610.0,  7090.0,  7750.0,  8050.0,
         3950.0,  4040.0,  4290.0,  4660.0,  5320.0,  6100.0,
         2450.0,  2470.0,  2600.0,  2840.0,  3250.0,  3800.0,
         1400.0,  1400.0,  1560.0,  1660.0,  1930.0,  2310.0});
    static const Core::Table2D max({alt, mach}, {
        20000.0, 21420.0, 22700.0, 24240.0, 26070.0, 28886.0,
        15000.0, 15700.0, 16860.0, 18910.0, 21075.0, 23319.0,
        10800.0, 11225.0, 12250.0, 13760.0, 15975.0, 18300.0,
         7000.0,  7323.0,  8154.0,  9285.0, 11115.0, 13484.0,
         4000.0,  4435.0,  5000.0,  5700.0,  6860.0,  8642.0,
         2500.0,  2600.0,  2835.0,  3215.0,  3950.0,  5057.0});
    // clang-format on
    return which == 0 ? idle : (which == 1 ? mil : max);
}

// S&L RTAU: reciprocal time constant (1/s) for a power change of dp %.
double rtau(double dp) noexcept {
    if (dp <= 25.0) return 1.0;
    if (dp >= 50.0) return 0.1;
    return 1.9 - 0.036 * dp;
}

} // namespace

double commandedPower(double throttle) noexcept {
    return throttle <= THROTTLE_AB_DETENT ? 64.94 * throttle : 217.38 * throttle - 117.38;
}

double powerRate(double p3, double p1) noexcept {
    double p2 = 0.0;
    double t = 0.0;
    if (p1 >= POWER_MIL) {
        if (p3 >= POWER_MIL) {
            t = 5.0;
            p2 = p1;
        } else {
            p2 = 60.0;
            t = rtau(p2 - p3);
        }
    } else {
        if (p3 >= POWER_MIL) {
            t = 5.0;
            p2 = 40.0;
        } else {
            p2 = p1;
            t = rtau(p2 - p3);
        }
    }
    return t * (p2 - p3);
}

double thrustN(double power, double altitude_m, double mach) noexcept {
    const double h = altitude_m / FT;
    const double tmil = table(1)(h, mach);
    double t = 0.0;
    if (power < POWER_MIL) {
        const double tidl = table(0)(h, mach);
        t = tidl + (tmil - tidl) * power * 0.02;
    } else {
        const double tmax = table(2)(h, mach);
        t = tmil + (tmax - tmil) * (power - POWER_MIL) * 0.02;
    }
    return t * LBF;
}

} // namespace Fdm::F100
