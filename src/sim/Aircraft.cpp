#include "sim/Aircraft.hpp"
#include "fdm/AeroData.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <string>

namespace Sim {

using Core::Math::DEG2RAD;
using Core::Math::G0;
using Core::Math::SimulationState;

namespace {

// --- FLCS tuning (reference condition: qbar 15 kPa, i.e. ~185 m/s at 3 500 m) ---
constexpr double QBAR_REF_PA = 15000.0;
// AoA limiter: g-equivalent of the AoA margin uses a lift-curve slope estimate for the S&L
// tables (CZ(alpha) slope ~ -0.06/deg below stall).
constexpr double CL_ALPHA_PER_RAD = 3.4;

double gainSchedule(double qbar) noexcept { return std::clamp(QBAR_REF_PA / std::max(qbar, 1.0), 0.25, 8.0); }

// Neutral-stick Nz: holds the flight path wings level and in moderate bank (cos(theta)/cos(phi),
// capped at 2 g and faded to 0 at 90 deg), and -cos(theta)*|cos(phi)| style 1 g inverted.
double neutralNz(double theta, double phi) noexcept {
    const double ct = std::cos(theta);
    const double c = std::cos(phi);
    if (c >= 0.5) return ct / c;
    if (c > 0.0) return ct * 4.0 * c;
    return ct * c;
}

} // namespace

void Flcs::reset(double trimElevator) noexcept {
    const Gains g = gains;
    *this = Flcs{};
    gains = g;
    m_pitchInt = trimElevator;
}

SurfaceCommand Flcs::step(double dt, const PilotInputFrame& in, const SimulationState& s,
                          const Context& ctx) noexcept {
    const double stickP = std::clamp(in.stickPitch, -1.0, 1.0);
    const double stickR = std::clamp(in.stickRoll, -1.0, 1.0);
    const double pedal = std::clamp(in.rudder, -1.0, 1.0);

    const Core::Math::Vec3 euler = s.attitude.toEulerAngles();
    const double phi = euler.x;
    const double theta = euler.y;
    const double p = s.angular_velocity.x;
    const double q = s.angular_velocity.y;
    const double r = s.angular_velocity.z;
    const double alpha = s.alpha;
    const double ca = std::cos(alpha), sa = std::sin(alpha);

    if (m_first) {
        m_alphaPrev = alpha;
        m_yawLp = r * ca - p * sa;
        m_nzFilt = s.g_load;
        m_first = false;
    }
    m_alphaDot += (((alpha - m_alphaPrev) / dt) - m_alphaDot) * std::min(1.0, dt / 0.05);
    m_alphaPrev = alpha;

    SurfaceCommand c{};
    if (!in.has(Buttons::SasOn) && !in.has(Buttons::AutoLevel)) {
        // Direct law. Stick forward (+) = elevator TE down (+); stick right = aileron < 0 (S&L).
        c.elevator_rad = std::clamp(stickP * ELEVATOR_MAX_RAD + in.pitchTrim, -ELEVATOR_MAX_RAD, ELEVATOR_MAX_RAD);
        c.aileron_rad = -stickR * AILERON_MAX_RAD;
        c.rudder_rad = -pedal * RUDDER_MAX_RAD;
        m_pitchInt = c.elevator_rad;
        m_rollInt = 0.0;
        m_nzFilt = s.g_load;
        m_nzCmd = s.g_load;
        return c;
    }

    const double sched = gainSchedule(s.dynamic_pressure);

    // ---------------- Pitch: Nz command with AoA limiter ----------------
    const double n0 = neutralNz(theta, phi);
    double nzStick = 0.0;
    double pCmd = 0.0;
    if (in.has(Buttons::AutoLevel)) {
        // Wings level, then zero flight-path angle.
        const double gamma = theta - alpha * std::cos(phi);
        nzStick = std::clamp(n0 - 3.0 * gamma, -1.0, 3.0);
        pCmd = std::clamp(-3.0 * phi, -1.5, 1.5);
    } else {
        const double pull = -stickP;
        nzStick = pull >= 0.0 ? n0 + pull * (NZ_MAX - n0) : n0 + pull * (n0 - NZ_MIN);
        pCmd = stickR * gains.rollRateMax;
    }
    // Command shaping: first-order prefilter plus an onset-rate limit.
    const double dNz = (nzStick - m_nzFilt) * std::min(1.0, dt / gains.nzPrefilterTau);
    m_nzFilt += std::clamp(dNz, -gains.nzRateMax * dt, gains.nzRateMax * dt);

    const double nzPerRad =
        std::max(0.5, s.dynamic_pressure * ctx.wingArea_m2 * CL_ALPHA_PER_RAD / (ctx.mass_kg * G0));
    const double alphaPred = alpha + gains.alphaLead * m_alphaDot;
    const double nzAlphaHi = s.g_load + gains.alphaLimit * nzPerRad * (ALPHA_MAX_RAD - alphaPred);
    const double nzAlphaLo = s.g_load + gains.alphaLimit * nzPerRad * (ALPHA_MIN_RAD - alphaPred);
    m_nzCmd = std::clamp(std::clamp(m_nzFilt, nzAlphaLo, std::max(nzAlphaLo, nzAlphaHi)), NZ_MIN, NZ_MAX);

    const double eNz = m_nzCmd - s.g_load;
    const double elevUnsat = m_pitchInt - sched * gains.pitchKp * eNz + std::sqrt(sched) * gains.pitchKq * q;
    // Anti-windup: only integrate when that does not push further into the stop.
    // The integrator only trims out small errors; large transients are the proportional path's.
    const double dInt = -sched * gains.pitchKi * std::clamp(eNz, -gains.pitchIntErrMax, gains.pitchIntErrMax) * dt;
    if (!((elevUnsat >= ELEVATOR_MAX_RAD && dInt > 0.0) || (elevUnsat <= -ELEVATOR_MAX_RAD && dInt < 0.0))) {
        m_pitchInt = std::clamp(m_pitchInt + dInt, -ELEVATOR_MAX_RAD, ELEVATOR_MAX_RAD);
    }
    c.elevator_rad = std::clamp(elevUnsat, -ELEVATOR_MAX_RAD, ELEVATOR_MAX_RAD);

    // ---------------- Roll: stability-axis rate command ----------------
    const double aoaFade = std::clamp(1.0 - (alpha - 15.0 * DEG2RAD) / (10.0 * DEG2RAD) * 0.7, 0.3, 1.0);
    pCmd *= aoaFade;
    const double pStab = p * ca + r * sa;
    const double eP = pCmd - pStab;
    const double ailUnsat = -(sched * gains.rollKp * eP) + m_rollInt;
    const double dRoll = -sched * gains.rollKi * eP * dt;
    if (!((ailUnsat >= AILERON_MAX_RAD && dRoll > 0.0) || (ailUnsat <= -AILERON_MAX_RAD && dRoll < 0.0))) {
        m_rollInt = std::clamp(m_rollInt + dRoll, -AILERON_MAX_RAD, AILERON_MAX_RAD);
    }
    c.aileron_rad = std::clamp(ailUnsat, -AILERON_MAX_RAD, AILERON_MAX_RAD);

    // ---------------- Yaw: damper and sideslip ----------------
    const double rStab = r * ca - p * sa;
    m_yawLp += (rStab - m_yawLp) * std::min(1.0, dt / gains.yawWashoutTau);
    const double rWashed = rStab - m_yawLp;
    c.rudder_rad = std::clamp(-pedal * RUDDER_MAX_RAD + gains.yawKr * std::sqrt(sched) * rWashed - gains.yawKbeta * s.beta,
                              -RUDDER_MAX_RAD, RUDDER_MAX_RAD);
    return c;
}

// ------------------------------------------------------------------------------------------

// Data directory: $HARDDECK_DATA, else <exe>/../share/harddeck/data (installed / AppImage),
// else the source-tree path baked in at configure time.
static std::string resolveDataDir() {
    if (const char* env = std::getenv("HARDDECK_DATA"); env && *env) return env;
    std::error_code ec;
    const auto exe = std::filesystem::read_symlink("/proc/self/exe", ec);
    if (!ec) {
        const auto installed = exe.parent_path().parent_path() / "share" / "harddeck" / "data";
        if (std::filesystem::exists(installed / "aircraft" / "f16c" / "aero.json", ec)) return installed.string();
    }
    return HARDDECK_DATA_DIR;
}

const Fdm::AeroModel& Aircraft::aeroModel() {
    static const Fdm::AeroModel model = [] {
        static const std::string dataDir = resolveDataDir();
        const std::string pathStr = dataDir + "/aircraft/f16c/aero.json";
        const char* path = pathStr.c_str();
        try {
            return Fdm::AeroModel(Fdm::loadAeroData(path));
        } catch (const std::exception& e) {
            std::fprintf(stderr, "harddeck: cannot load aero data %s: %s\n", path, e.what());
            std::abort();
        }
    }();
    return model;
}

Fdm::TrimResult Aircraft::trimStart(const SimConfig& cfg) {
    Fdm::F16MassModel mass;
    mass.setFuel(cfg.fuel_kg);
    const Fdm::MassProperties mp = mass.properties();
    Fdm::TrimRequest req;
    req.vt_ms = cfg.tas_ms;
    req.altitude_m = cfg.altitude_m;
    req.xcg = mp.xcg;
    req.mass_kg = mp.mass_kg;
    req.solveThrottle = true;
    return Fdm::trimLevel(aeroModel(), req);
}

double Aircraft::startThrottle(const SimConfig& cfg) {
    return cfg.throttle >= 0.0 ? std::clamp(cfg.throttle, 0.0, 1.0) : std::clamp(trimStart(cfg).throttle, 0.0, 1.0);
}

Core::Physics::BodyLoads Aircraft::Loads::loads(const Core::Physics::AirState& air) const noexcept {
    Fdm::AeroInput in;
    in.alpha_rad = air.alpha;
    in.beta_rad = air.beta;
    in.vt_ms = air.tas;
    in.rho_kgm3 = air.atmo.density_kgm3;
    in.p = air.omega.x;
    in.q = air.omega.y;
    in.r = air.omega.z;
    in.elevator_rad = surfaces.elevator_rad;
    in.aileron_rad = surfaces.aileron_rad;
    in.rudder_rad = surfaces.rudder_rad;
    in.xcg = xcg;
    const Fdm::AeroOutput a = aero->evaluate(in);
    Core::Physics::BodyLoads L;
    L.force = {a.force_N.x + thrust_N, a.force_N.y, a.force_N.z};
    // Engine rotor gyroscopics (S&L: M - HX*r, N + HX*q).
    L.moment = {a.moment_Nm.x, a.moment_Nm.y - rotorH * air.omega.z, a.moment_Nm.z + rotorH * air.omega.y};
    return L;
}

void Aircraft::applyMass() noexcept {
    const Fdm::MassProperties mp = m_mass.properties();
    m_fdm.setMassProperties({mp.mass_kg, mp.Ixx, mp.Iyy, mp.Izz, mp.Ixz});
    m_loads.xcg = mp.xcg;
}

void Aircraft::reset(const SimConfig& cfg, const Core::Math::Vec3& windNED) noexcept {
    m_engine = Systems::Propulsion::EngineThermodynamics{};
    m_elecHyd = Systems::Subsystems::ElectricalHydraulicNetwork{};
    m_instruments = Systems::Avionics::PhysicalInstrumentCluster{};
    m_starterEngaged = false;
    damage = DamageState{};
    stores = WeaponStores{};

    m_mass.setFuel(cfg.fuel_kg);
    applyMass();
    m_trim = trimStart(cfg);
    // An unreachable start condition (too slow, too high) still starts at the best iterate.
    const double alpha = std::clamp(m_trim.alpha_rad, -0.2, 0.6);
    const double elev = std::clamp(m_trim.elevator_rad, -Flcs::ELEVATOR_MAX_RAD, Flcs::ELEVATOR_MAX_RAD);
    const double atmoA =
        Core::Environment::StandardAtmosphere1976::evaluate(cfg.altitude_m).speed_of_sound_ms;

    if (cfg.coldAndDark != 0) {
        m_engine.setColdAndDark();
        m_instruments.setTumbled(true);
    } else {
        m_engine.setSteadyState(std::clamp(m_trim.throttle, 0.0, 1.0), cfg.altitude_m, cfg.tas_ms / atmoA);
    }
    m_elecHyd.setSurfaces(elev, 0.0, 0.0);
    m_flcs.reset(elev);

    m_loads.aero = &aeroModel();
    m_loads.surfaces = {elev, 0.0, 0.0};
    m_loads.thrust_N = m_engine.getTelemetry().net_thrust_newtons;
    m_loads.rotorH = m_engine.getTelemetry().rotor_momentum_kgm2s;

    Core::Physics::InitialState init;
    init.altitude_m = cfg.altitude_m;
    init.attitude = Core::Math::Quat{std::cos(0.5 * alpha), 0.0, std::sin(0.5 * alpha), 0.0};  // theta = alpha
    init.body_velocity = Core::Math::Vec3{cfg.tas_ms * std::cos(alpha), 0.0, cfg.tas_ms * std::sin(alpha)} +
                         init.attitude.conjugateRotate(windNED);
    m_fdm.reset(init, m_loads, windNED);

    m_instruments.setPitotHeat(cfg.pitotHeat != 0);
    m_instruments.adjustKollsman(cfg.qnh_pa - 101325.0);
}

void Aircraft::step(double dt, const PilotInputFrame& in, const Core::Math::Vec3& windNED,
                    double gunRecoilN) noexcept {
    const SimulationState pre = m_fdm.getState();
    const Fdm::MassProperties mp = m_mass.properties();

    // 1. Flight control laws on the true state
    const SurfaceCommand cmd = m_flcs.step(dt, in, pre, {mp.mass_kg, aeroModel().data().S_m2});
    Core::Physics::ControlInputs controls{};
    controls.elevator_rad = cmd.elevator_rad;
    controls.aileron_rad = cmd.aileron_rad;
    controls.rudder_rad = cmd.rudder_rad;
    controls.throttle_norm = std::clamp(in.throttle, 0.0, 1.0);

    // 2. Engine (jet fuel starter toggles; cuts out once self-sustaining)
    if (in.has(Buttons::StarterToggle)) {
        m_starterEngaged = !m_starterEngaged;
    }
    const bool fuelAvailable = m_mass.fuelKg() > 1.0 && (m_elecHyd.isBoostPumpBreakerClosed() || pre.g_load > 0.1);
    m_engine.step(dt, controls.throttle_norm, fuelAvailable, m_starterEngaged, pre);
    const auto& eng = m_engine.getTelemetry();
    if (m_starterEngaged && !eng.flameout && eng.n2_pct > STARTER_CUTOUT_N2_PCT) {
        m_starterEngaged = false;
    }
    m_mass.burn(eng.fuel_flow_kgs * dt);
    applyMass();

    // 3. Electrics / hydraulics, which also run the surface actuators
    m_elecHyd.step(dt, eng.accessory_shaft_rpm, pre.dynamic_pressure, pre.alpha, pre.beta, controls);
    const auto& eh = m_elecHyd.getState();

    // 4. Airframe
    m_loads.surfaces = {eh.actual_elevator_rad, eh.actual_aileron_rad, eh.actual_rudder_rad};
    m_loads.thrust_N = eng.net_thrust_newtons - std::max(0.0, gunRecoilN);
    m_loads.rotorH = eng.rotor_momentum_kgm2s;
    const double hdt = dt / static_cast<double>(PHYSICS_SUBSTEPS);
    for (int k = 0; k < PHYSICS_SUBSTEPS; ++k) {
        m_fdm.stepRK4(hdt, m_loads, windNED);
    }

    // 5. Instruments
    m_instruments.pullHorizonCageKnob(in.has(Buttons::CageKnob));
    m_instruments.step(dt, m_fdm.getState(), eng.n1_pct, eng.n2_pct, eng.egt_celsius, m_mass.fuelKg(),
                       eh.hyd_pressure_A_psi, eh.hyd_pressure_B_psi, eh.main_dc_bus_volts,
                       eh.avionics_ac_bus_volts);
}

AircraftTelemetry Aircraft::telemetry() const noexcept {
    const auto& eng = m_engine.getTelemetry();
    const auto& eh = m_elecHyd.getState();
    const Fdm::MassProperties mp = m_mass.properties();
    AircraftTelemetry t{};
    t.n1_pct = eng.n1_pct;
    t.n2_pct = eng.n2_pct;
    t.egt_c = eng.egt_celsius;
    t.fuel_kg = m_mass.fuelKg();
    t.hyd_a_psi = eh.hyd_pressure_A_psi;
    t.hyd_b_psi = eh.hyd_pressure_B_psi;
    t.dc_volts = eh.main_dc_bus_volts;
    t.elev_rad = eh.actual_elevator_rad;
    t.ail_rad = eh.actual_aileron_rad;
    t.rud_rad = eh.actual_rudder_rad;
    t.power_pct = eng.power_pct;
    t.nozzle_pct = eng.nozzle_pct;
    t.oil_psi = eng.oil_psi;
    t.fuel_flow_kgs = eng.fuel_flow_kgs;
    t.thrust_n = eng.net_thrust_newtons;
    t.mass_kg = mp.mass_kg;
    t.xcg = mp.xcg;
    t.nz_cmd = m_flcs.nzCommand();
    t.afterburner = eng.afterburner;
    t.starterEngaged = m_starterEngaged;
    return t;
}

} // namespace Sim
