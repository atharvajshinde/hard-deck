#include "fdm/Trim.hpp"

#include "core/Atmosphere.hpp"
#include "fdm/F100Engine.hpp"

#include <array>
#include <cmath>

namespace Fdm {
namespace {

using Vec = std::array<double, 3>;  // {alpha, elevator, thrust/weight or throttle}

struct Ctx {
    const AeroModel& model;
    double rho, vt, gamma, xcg, weight;
    bool engine;
    double altitude_m, mach;
};

double thrustOverWeight(const Ctx& c, double x2) {
    if (!c.engine) return x2;
    return F100::thrustN(F100::commandedPower(x2), c.altitude_m, c.mach) / c.weight;
}

// Normalised steady-state residuals: body X and Z force balance / weight, and Cm.
Vec residual(const Ctx& c, const Vec& x) {
    AeroInput in;
    in.alpha_rad = x[0];
    in.vt_ms = c.vt;
    in.rho_kgm3 = c.rho;
    in.elevator_rad = x[1];
    in.xcg = c.xcg;
    const AeroOutput a = c.model.evaluate(in);
    const double theta = x[0] + c.gamma;
    return {a.force_N.x / c.weight + thrustOverWeight(c, x[2]) - std::sin(theta),
            a.force_N.z / c.weight + std::cos(theta),
            a.coeff.Cm};
}

double norm(const Vec& r) {
    return std::fmax(std::fabs(r[0]), std::fmax(std::fabs(r[1]), std::fabs(r[2])));
}

bool solve3(std::array<Vec, 3> A, Vec b, Vec& out) {
    // Gaussian elimination with partial pivoting; A[row][col].
    for (int k = 0; k < 3; ++k) {
        int p = k;
        for (int i = k + 1; i < 3; ++i)
            if (std::fabs(A[i][k]) > std::fabs(A[p][k])) p = i;
        if (std::fabs(A[p][k]) < 1e-14) return false;
        std::swap(A[k], A[p]);
        std::swap(b[k], b[p]);
        for (int i = k + 1; i < 3; ++i) {
            const double f = A[i][k] / A[k][k];
            for (int j = k; j < 3; ++j) A[i][j] -= f * A[k][j];
            b[i] -= f * b[k];
        }
    }
    for (int i = 2; i >= 0; --i) {
        double s = b[i];
        for (int j = i + 1; j < 3; ++j) s -= A[i][j] * out[j];
        out[i] = s / A[i][i];
    }
    return true;
}

} // namespace

TrimResult trimLevel(const AeroModel& model, const TrimRequest& req) {
    const auto atmo = Core::Environment::StandardAtmosphere1976::evaluate(req.altitude_m);
    const double rho = req.rho_override > 0.0 ? req.rho_override : atmo.density_kgm3;
    const double mass = req.mass_kg > 0.0 ? req.mass_kg : model.data().mass_kg;
    const Ctx c{model, rho, req.vt_ms, req.gamma_rad, req.xcg, mass * Core::Math::G0,
                req.solveThrottle, req.altitude_m, req.vt_ms / atmo.speed_of_sound_ms};

    Vec x{0.05, 0.0, req.solveThrottle ? 0.3 : 0.05};
    Vec r = residual(c, x);
    TrimResult res;
    constexpr int kMaxIter = 50;
    constexpr double kTol = 1e-12;
    for (int it = 0; it < kMaxIter && norm(r) > kTol; ++it) {
        res.iterations = it + 1;
        std::array<Vec, 3> J{};
        constexpr std::array<double, 3> h{1e-7, 1e-7, 1e-7};
        for (int j = 0; j < 3; ++j) {
            Vec xp = x;
            xp[j] += h[j];
            const Vec rp = residual(c, xp);
            for (int i = 0; i < 3; ++i) J[i][j] = (rp[i] - r[i]) / h[j];
        }
        Vec dx{};
        if (!solve3(J, {-r[0], -r[1], -r[2]}, dx)) break;
        // Backtracking line search on the max-norm.
        double step = 1.0;
        Vec xn{}, rn{};
        for (int ls = 0; ls < 20; ++ls) {
            for (int i = 0; i < 3; ++i) xn[i] = x[i] + step * dx[i];
            rn = residual(c, xn);
            if (norm(rn) < norm(r)) break;
            step *= 0.5;
        }
        x = xn;
        r = rn;
    }
    res.residual = norm(r);
    res.converged = res.residual <= 1e-9;
    res.alpha_rad = x[0];
    res.elevator_rad = x[1];
    res.thrust_N = thrustOverWeight(c, x[2]) * c.weight;
    res.throttle = req.solveThrottle ? x[2] : 0.0;
    res.theta_rad = x[0] + req.gamma_rad;
    return res;
}

} // namespace Fdm
