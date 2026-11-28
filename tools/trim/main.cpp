// harddeck_trim: steady wings-level trim of the S&L F-16 aero model.
//   harddeck_trim --vt=153.01 --alt=0 --xcg=0.35 [--gamma=0] [--rho=kg/m3] [--aero=path]
#include "fdm/AeroData.hpp"
#include "fdm/AeroModel.hpp"
#include "fdm/Trim.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>

#ifndef HARDDECK_DATA_DIR
#define HARDDECK_DATA_DIR "data"
#endif

int main(int argc, char** argv) {
    Fdm::TrimRequest req;
    std::string aero = std::string(HARDDECK_DATA_DIR) + "/aircraft/f16c/aero.json";
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        auto val = [&](const char* key) -> const char* {
            const std::size_t n = std::strlen(key);
            return std::strncmp(a, key, n) == 0 ? a + n : nullptr;
        };
        if (const char* v = val("--vt=")) req.vt_ms = std::atof(v);
        else if (const char* v2 = val("--alt=")) req.altitude_m = std::atof(v2);
        else if (const char* v3 = val("--xcg=")) req.xcg = std::atof(v3);
        else if (const char* v4 = val("--gamma=")) req.gamma_rad = std::atof(v4) * Core::Math::DEG2RAD;
        else if (const char* v5 = val("--rho=")) req.rho_override = std::atof(v5);
        else if (const char* v6 = val("--aero=")) aero = v6;
        else {
            std::printf("usage: harddeck_trim --vt=<m/s> --alt=<m> [--xcg=0.35] [--gamma=<deg>] "
                        "[--rho=<kg/m3>] [--aero=<aero.json>]\n");
            return std::strcmp(a, "--help") == 0 ? 0 : 2;
        }
    }
    try {
        const Fdm::AeroModel model(Fdm::loadAeroData(aero));
        const Fdm::TrimResult r = Fdm::trimLevel(model, req);
        std::printf("converged   %s (%d iterations, residual %.2e)\n", r.converged ? "yes" : "NO",
                    r.iterations, r.residual);
        std::printf("alpha       %.4f deg\n", r.alpha_rad * Core::Math::RAD2DEG);
        std::printf("theta       %.4f deg\n", r.theta_rad * Core::Math::RAD2DEG);
        std::printf("elevator    %.4f deg\n", r.elevator_rad * Core::Math::RAD2DEG);
        std::printf("thrust      %.1f N (%.1f lbf)\n", r.thrust_N, r.thrust_N / 4.4482216152605);
        return r.converged ? 0 : 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "harddeck_trim: %s\n", e.what());
        return 1;
    }
}
