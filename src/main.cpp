#include "core/MathTypes.hpp"
#include "core/RingBuffer.hpp"
#include "core/RigidBody6DOF.hpp"
#include "systems/PhysicalInstruments.hpp"
#include "systems/EngineThermodynamics.hpp"
#include "systems/ElectricalHydraulicNetwork.hpp"
#include "audio/SimAudio.hpp"
#include "combat/WeaponsSystem.hpp"
#include "render/GLContext.hpp"
#include "render/CockpitMeshRenderer.hpp"
#include "render/ShaderLibrary.hpp"

#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <atomic>
#include <thread>
#include <cstdio>
#include <string_view>
#include <string>
#include <fstream>
#include <vector>
#include <cmath>
#include <cstdlib>

namespace {

void saveScreenshotTGA(const char* filename, int width, int height) {
    std::vector<uint8_t> pixels(width * height * 4);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels.data());
    uint8_t header[18] = {
        0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        static_cast<uint8_t>(width & 0xFF), static_cast<uint8_t>((width >> 8) & 0xFF),
        static_cast<uint8_t>(height & 0xFF), static_cast<uint8_t>((height >> 8) & 0xFF),
        32, 0x00 // 32 bpp, bottom-to-top (matches GL)
    };
    std::ofstream f(filename, std::ios::binary);
    if (f.is_open()) {
        f.write(reinterpret_cast<const char*>(header), 18);
        f.write(reinterpret_cast<const char*>(pixels.data()), pixels.size());
    }
}

// Static Pre-Allocated Engine Arena (Zero Heap Allocations in Tick Loops)
struct alignas(64) EngineStaticArena {
    Core::TripleBuffer<Core::Math::SimulationState> physicsToRenderBuffer{};
    Core::TripleBuffer<Core::Math::SimulationState> physicsToSystemsBuffer{};
    Core::TripleBuffer<Systems::Avionics::CockpitPanelSnapshot> systemsToRenderBuffer{};
    // Split dedicated SPSC control buffers to prevent data races
    Core::TripleBuffer<Core::Physics::ControlInputs> physicsControlsBuffer{};
    Core::TripleBuffer<Core::Physics::ControlInputs> systemsControlsBuffer{};

    Core::Physics::RigidBody6DOF fdm{};
    Systems::Propulsion::EngineThermodynamics engine{};
    Systems::Subsystems::ElectricalHydraulicNetwork elecHyd{};
    Systems::Avionics::PhysicalInstrumentCluster instruments{};

    alignas(64) std::atomic<bool> running{true};
    alignas(64) std::atomic<double> latestThrustN{28500.0};
    alignas(64) std::atomic<double> latestRotorMomentum{185.0};
    alignas(64) std::atomic<double> latestN1{82.0};
    alignas(64) std::atomic<double> latestN2{78.0};
    alignas(64) std::atomic<double> latestEgt{640.0};
    alignas(64) std::atomic<double> latestFuel{2450.0};
    alignas(64) std::atomic<double> latestHydA{3000.0};
    alignas(64) std::atomic<double> latestHydB{3000.0};
    alignas(64) std::atomic<double> latestMainDcVolts{28.4};
    alignas(64) std::atomic<double> latestElevRad{0.0};
    alignas(64) std::atomic<double> latestAilRad{0.0};
    alignas(64) std::atomic<double> latestRudRad{0.0};
    alignas(64) std::atomic<double> latestGunRecoilN{0.0};

    // Render-thread requests applied by the systems thread (never mutate sim objects directly)
    alignas(64) std::atomic<bool> horizonCageRequest{false};
    alignas(64) std::atomic<bool> starterEngaged{false};
};

EngineStaticArena g_arena{};

constexpr double DT_PHYSICS = 1.0 / 240.0;
constexpr int64_t PHYSICS_STEP_NS = 4166667L;
constexpr double DT_SYSTEMS = 1.0 / 60.0;
constexpr int64_t SYSTEMS_STEP_NS = 16666667L;
constexpr int PHYSICS_STEPS_PER_SYSTEMS_STEP = 4;
constexpr double STARTER_CUTOUT_N2_PCT = 50.0;

bool g_pinCores = false; // opt-in via --pin-cores

// Names the thread, and pins it to a core only when --pin-cores was given.
void configureThread(int coreId, const char* threadName) noexcept {
    pthread_t current = pthread_self();
    pthread_setname_np(current, threadName);
    if (!g_pinCores) {
        return;
    }
    const unsigned cores = std::thread::hardware_concurrency();
    if (cores == 0 || static_cast<unsigned>(coreId) >= cores) {
        return;
    }
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(coreId, &cpuset);
    pthread_setaffinity_np(current, sizeof(cpu_set_t), &cpuset);
}

void advanceTimespecNs(struct timespec& ts, int64_t deltaNs) noexcept {
    ts.tv_nsec += deltaNs;
    while (ts.tv_nsec >= 1000000000L) {
        ts.tv_nsec -= 1000000000L;
        ts.tv_sec  += 1;
    }
}

[[nodiscard]] double getMonotonicSeconds() noexcept {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

// One 240 Hz physics step. In real-time mode the published sim_time is the monotonic clock
// (used by the render interpolator); headless runs keep the FDM's own deterministic clock.
void stepPhysics(bool realtimeTimestamp) noexcept {
    const Core::Math::Vec3 windNED{4.5, -2.0, 0.0};
    {
        Core::Physics::ControlInputs cmd = g_arena.physicsControlsBuffer.consume();
        cmd.elevator_rad = g_arena.latestElevRad.load(std::memory_order_relaxed);
        cmd.aileron_rad  = g_arena.latestAilRad.load(std::memory_order_relaxed);
        cmd.rudder_rad   = g_arena.latestRudRad.load(std::memory_order_relaxed);

        double netThrust = g_arena.latestThrustN.load(std::memory_order_relaxed)
                         - g_arena.latestGunRecoilN.load(std::memory_order_relaxed);
        cmd.thrust_newtons = std::max(0.0, netThrust);
        cmd.engine_angular_momentum = g_arena.latestRotorMomentum.load(std::memory_order_relaxed);

        g_arena.fdm.stepRK4(DT_PHYSICS, cmd, windNED);
        Core::Math::SimulationState state = g_arena.fdm.getState();
        if (realtimeTimestamp) {
            state.sim_time = getMonotonicSeconds();
        }

        g_arena.physicsToRenderBuffer.publish(state);
        g_arena.physicsToSystemsBuffer.publish(state);
    }
}

// 240 Hz real-time physics thread
void physicsThreadFunc() noexcept {
    configureThread(0, "SimPhysics240Hz");

    struct timespec nextWake{};
    clock_gettime(CLOCK_MONOTONIC, &nextWake);

    while (g_arena.running.load(std::memory_order_relaxed)) {
        stepPhysics(true);
        advanceTimespecNs(nextWake, PHYSICS_STEP_NS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &nextWake, nullptr);
    }
}

// One 60 Hz subsystems + instruments step.
void stepSystems() noexcept {
    {
        const Core::Math::SimulationState& sim = g_arena.physicsToSystemsBuffer.consume();
        const Core::Physics::ControlInputs& cmd = g_arena.systemsControlsBuffer.consume();

        const bool starter = g_arena.starterEngaged.load(std::memory_order_relaxed);
        g_arena.engine.step(
            DT_SYSTEMS,
            cmd.throttle_norm,
            g_arena.elecHyd.isBoostPumpBreakerClosed(),
            starter,
            sim
        );
        const auto& engTel = g_arena.engine.getTelemetry();
        // Starter cut-out once the engine is self-sustaining
        if (starter && !engTel.flameout && engTel.n2_pct > STARTER_CUTOUT_N2_PCT) {
            g_arena.starterEngaged.store(false, std::memory_order_relaxed);
        }
        g_arena.instruments.pullHorizonCageKnob(g_arena.horizonCageRequest.load(std::memory_order_relaxed));

        g_arena.elecHyd.step(
            DT_SYSTEMS,
            engTel.accessory_shaft_rpm,
            sim.dynamic_pressure,
            sim.alpha,
            sim.beta,
            cmd
        );
        const auto& ehState = g_arena.elecHyd.getState();

        g_arena.latestThrustN.store(engTel.net_thrust_newtons, std::memory_order_relaxed);
        g_arena.latestRotorMomentum.store(engTel.rotor_momentum_kgm2s, std::memory_order_relaxed);
        g_arena.latestN1.store(engTel.n1_pct, std::memory_order_relaxed);
        g_arena.latestN2.store(engTel.n2_pct, std::memory_order_relaxed);
        g_arena.latestEgt.store(engTel.egt_celsius, std::memory_order_relaxed);
        g_arena.latestFuel.store(engTel.fuel_remaining_kg, std::memory_order_relaxed);
        g_arena.latestHydA.store(ehState.hyd_pressure_A_psi, std::memory_order_relaxed);
        g_arena.latestHydB.store(ehState.hyd_pressure_B_psi, std::memory_order_relaxed);
        g_arena.latestMainDcVolts.store(ehState.main_dc_bus_volts, std::memory_order_relaxed);
        g_arena.latestElevRad.store(ehState.actual_elevator_rad, std::memory_order_relaxed);
        g_arena.latestAilRad.store(ehState.actual_aileron_rad, std::memory_order_relaxed);
        g_arena.latestRudRad.store(ehState.actual_rudder_rad, std::memory_order_relaxed);

        g_arena.instruments.step(
            DT_SYSTEMS,
            sim,
            engTel.n1_pct,
            engTel.n2_pct,
            engTel.egt_celsius,
            engTel.fuel_remaining_kg,
            ehState.hyd_pressure_A_psi,
            ehState.hyd_pressure_B_psi,
            ehState.main_dc_bus_volts,
            ehState.avionics_ac_bus_volts
        );

        g_arena.systemsToRenderBuffer.publish(g_arena.instruments.getSnapshot());
    }
}

// 60 Hz real-time subsystems thread
void systemsThreadFunc() noexcept {
    configureThread(4, "SimSystems60Hz");

    struct timespec nextWake{};
    clock_gettime(CLOCK_MONOTONIC, &nextWake);

    while (g_arena.running.load(std::memory_order_relaxed)) {
        stepSystems();
        advanceTimespecNs(nextWake, SYSTEMS_STEP_NS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &nextWake, nullptr);
    }
}

bool stateIsFinite(const Core::Math::SimulationState& s) noexcept {
    const double v[] = {
        s.body_velocity.x, s.body_velocity.y, s.body_velocity.z,
        s.angular_velocity.x, s.angular_velocity.y, s.angular_velocity.z,
        s.attitude.w, s.attitude.x, s.attitude.y, s.attitude.z,
        s.ned_position.x, s.ned_position.y, s.ned_position.z,
        s.alpha, s.beta, s.tas, s.mach, s.g_load
    };
    for (double x : v) {
        if (!std::isfinite(x)) return false;
    }
    return true;
}

// Deterministic, faster-than-real-time run with no window or audio. Same step functions and
// rates as the real-time threads (4 physics steps per systems step), open-loop controls.
// Returns a process exit code: 0 ok, 2 log file error, 3 non-finite state.
int runHeadless(double durationS, const std::string& logPath, const Core::Physics::ControlInputs& controls) {
    std::FILE* log = nullptr;
    if (!logPath.empty()) {
        log = std::fopen(logPath.c_str(), "w");
        if (!log) {
            std::fprintf(stderr, "Cannot open log file %s\n", logPath.c_str());
            return 2;
        }
        std::fprintf(log, "t,north_m,east_m,alt_m,u,v,w,p,q,r,roll_deg,pitch_deg,yaw_deg,"
                          "alpha_deg,beta_deg,tas_ms,mach,g_load,n1_pct,n2_pct,egt_c,fuel_kg,"
                          "hyd_a_psi,hyd_b_psi,dc_volts,elev_rad,ail_rad,rud_rad\n");
    }

    g_arena.physicsControlsBuffer.publish(controls);
    g_arena.systemsControlsBuffer.publish(controls);
    g_arena.physicsToSystemsBuffer.publish(g_arena.fdm.getState());

    const long long systemsSteps = static_cast<long long>(std::llround(durationS / DT_SYSTEMS));
    int exitCode = 0;
    for (long long i = 0; i < systemsSteps; ++i) {
        stepSystems();
        for (int k = 0; k < PHYSICS_STEPS_PER_SYSTEMS_STEP; ++k) {
            stepPhysics(false);
        }

        const Core::Math::SimulationState& s = g_arena.fdm.getState();
        if (!stateIsFinite(s)) {
            std::fprintf(stderr, "Non-finite simulation state at t=%.4f s\n", s.sim_time);
            exitCode = 3;
            break;
        }
        if (log) {
            const Core::Math::Vec3 e = s.attitude.toEulerAngles();
            const double r2d = Core::Math::RAD2DEG;
            std::fprintf(log,
                "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                s.sim_time, s.ned_position.x, s.ned_position.y, -s.ned_position.z,
                s.body_velocity.x, s.body_velocity.y, s.body_velocity.z,
                s.angular_velocity.x, s.angular_velocity.y, s.angular_velocity.z,
                e.x * r2d, e.y * r2d, e.z * r2d, s.alpha * r2d, s.beta * r2d,
                s.tas, s.mach, s.g_load,
                g_arena.latestN1.load(), g_arena.latestN2.load(), g_arena.latestEgt.load(),
                g_arena.latestFuel.load(), g_arena.latestHydA.load(), g_arena.latestHydB.load(),
                g_arena.latestMainDcVolts.load(), g_arena.latestElevRad.load(),
                g_arena.latestAilRad.load(), g_arena.latestRudRad.load());
        }
    }

    if (log) {
        std::fclose(log);
    }
    const Core::Math::SimulationState& s = g_arena.fdm.getState();
    std::printf("headless: t=%.3f s alt=%.1f m tas=%.2f m/s mach=%.3f fuel=%.1f kg status=%s\n",
                s.sim_time, -s.ned_position.z, s.tas, s.mach, g_arena.latestFuel.load(),
                exitCode == 0 ? "ok" : "FAILED");
    return exitCode;
}

void printUsage() {
    std::printf(
        "Usage: harddeck [options]\n"
        "  --alt=M --tas=MS --fuel=KG --qnh=PA     Initial conditions\n"
        "  --throttle=0..1                         Initial throttle (default 0.75)\n"
        "  --pitot-heat=0|1 --cold-dark=0|1        Systems configuration\n"
        "  --width=PX --height=PX                  Window size (default 1920x1080)\n"
        "  --pin-cores                             Pin sim threads to cores 0/4 and render to 2\n"
        "  --shader-dir=DIR                        Load GLSL from DIR instead of embedded copies\n"
        "  --screenshot=FILE.tga --exit-after=N    Capture frame N and quit\n"
        "  --headless --duration=S [--log=F.csv]   Deterministic run without window/audio\n"
        "  --fire-test --climb-test --bank-test --level-test   Scripted input tests\n");
}

} // anonymous namespace

int main(int argc, char* argv[]) {
    // Parse pre-flight configuration from CLI / Launcher if provided
    double initAlt = 3500.0;
    double initTas = 185.0;
    double initFuel = 2450.0;
    double initQnh = 101325.0;
    bool initPitotHeat = true;
    bool coldAndDark = false;
    std::string screenshotPath{};
    int exitAfterFrames = -1;
    bool fireTest = false;
    bool climbTest = false;
    bool bankTest = false;
    bool levelTest = false;
    bool headless = false;
    double headlessDuration = 60.0;
    std::string headlessLog{};
    double initThrottle = 0.75;
    int windowWidth = 1920;
    int windowHeight = 1080;

    for (int i = 1; i < argc; ++i) {
        std::string_view arg = argv[i];
        try {
            if (arg.rfind("--alt=", 0) == 0) {
                initAlt = std::stod(std::string(arg.substr(6)));
            } else if (arg.rfind("--tas=", 0) == 0) {
                initTas = std::stod(std::string(arg.substr(6)));
            } else if (arg.rfind("--fuel=", 0) == 0) {
                initFuel = std::stod(std::string(arg.substr(7)));
            } else if (arg.rfind("--qnh=", 0) == 0) {
                initQnh = std::stod(std::string(arg.substr(6)));
            } else if (arg.rfind("--pitot-heat=", 0) == 0) {
                initPitotHeat = (std::stoi(std::string(arg.substr(13))) != 0);
            } else if (arg.rfind("--cold-dark=", 0) == 0) {
                coldAndDark = (std::stoi(std::string(arg.substr(12))) != 0);
            } else if (arg.rfind("--screenshot=", 0) == 0) {
                screenshotPath = std::string(arg.substr(13));
            } else if (arg.rfind("--exit-after=", 0) == 0) {
                exitAfterFrames = std::stoi(std::string(arg.substr(13)));
            } else if (arg == "--fire-test") {
                fireTest = true;
            } else if (arg == "--climb-test") {
                climbTest = true;
            } else if (arg == "--bank-test") {
                bankTest = true;
            } else if (arg == "--level-test") {
                levelTest = true;
            } else if (arg == "--headless") {
                headless = true;
            } else if (arg.rfind("--duration=", 0) == 0) {
                headlessDuration = std::stod(std::string(arg.substr(11)));
            } else if (arg.rfind("--log=", 0) == 0) {
                headlessLog = std::string(arg.substr(6));
            } else if (arg.rfind("--throttle=", 0) == 0) {
                initThrottle = std::clamp(std::stod(std::string(arg.substr(11))), 0.0, 1.0);
            } else if (arg.rfind("--width=", 0) == 0) {
                windowWidth = std::max(320, std::stoi(std::string(arg.substr(8))));
            } else if (arg.rfind("--height=", 0) == 0) {
                windowHeight = std::max(240, std::stoi(std::string(arg.substr(9))));
            } else if (arg == "--pin-cores") {
                g_pinCores = true;
            } else if (arg.rfind("--shader-dir=", 0) == 0) {
                Render::ShaderLibrary::setOverrideDirectory(std::string(arg.substr(13)));
            } else if (arg == "--help" || arg == "-h") {
                printUsage();
                return 0;
            } else {
                std::fprintf(stderr, "Unknown option: %.*s (see --help)\n",
                             static_cast<int>(arg.size()), arg.data());
            }
        } catch (...) {
            std::fprintf(stderr, "Malformed option: %.*s\n", static_cast<int>(arg.size()), arg.data());
        }
    }

    g_arena.fdm.reset(initAlt, initTas);
    g_arena.engine.setInitialFuel(initFuel);
    if (coldAndDark) {
        g_arena.engine.setColdAndDark();
        g_arena.instruments.setTumbled(true);
    }
    g_arena.instruments.setPitotHeat(initPitotHeat);
    g_arena.instruments.adjustKollsman(initQnh - 101325.0);

    if (headless) {
        Core::Physics::ControlInputs controls{};
        controls.throttle_norm = initThrottle;
        controls.elevator_rad = -0.005; // default cruise trim (matches pitchTrim below)
        return runHeadless(headlessDuration, headlessLog, controls);
    }

    configureThread(2, "SimRenderMain");

    Render::GLContext glCtx{};
    if (!glCtx.initialize(static_cast<uint32_t>(windowWidth), static_cast<uint32_t>(windowHeight),
                          "Hard Deck")) {
        return 1;
    }

    Render::CockpitMeshRenderer renderer{};
    if (!renderer.initialize()) {
        return 1;
    }

    Systems::Audio::SimAudio audio{};
    if (!audio.initialize()) {
        std::fprintf(stderr, "Warning: Failed to initialize audio system\n");
    }

    Combat::WeaponsSystem weapons{};
    weapons.reset(Core::Math::Vec3{0.0, 0.0, -initAlt}, initTas);

    std::thread physicsThread(physicsThreadFunc);
    std::thread systemsThread(systemsThreadFunc);

    Core::StateInterpolator<Core::Math::SimulationState> stateInterpolator{};
    Core::Physics::ControlInputs pilotControls{};
    pilotControls.throttle_norm = initThrottle;
    Core::Math::Vec3 pilotHeadOffset{0.0, 0.0, 0.0};
    int frameCount = 0;

    // Flight control state tracking with auto-centering springs
    bool keyW = false, keyS = false, keyA = false, keyD = false;
    bool keyQ = false, keyE = false, keyUp = false, keyDown = false;
    bool keySpace = false, mouseLeftDown = false;
    bool mouseFlightMode = true;
    bool sasActive = true;             // Fly-By-Wire Stability Augmentation System
    bool autoLevelActive = false;      // Wings-Level / Emergency Recovery
    bool showHudOverlay = true;        // Avionics top ribbon
    double stickPitchTarget = 0.0;
    double stickRollTarget = 0.0;
    double pitchTrim = -0.005; // Level cruise trim for 185 m/s at 3500m
    bool weaponsResetRequested = false;

    SDL_SetWindowRelativeMouseMode(glCtx.getWindow(), true);

    double lastFrameTime = getMonotonicSeconds();

    SDL_Event event{};
    while (g_arena.running.load(std::memory_order_relaxed)) {
        double curTime = getMonotonicSeconds();
        double frameDt = std::clamp(curTime - lastFrameTime, 0.001, 0.050);
        lastFrameTime = curTime;

        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_EVENT_QUIT) {
                g_arena.running.store(false, std::memory_order_relaxed);
            } else if (event.type == SDL_EVENT_WINDOW_RESIZED || event.type == SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED) {
                glCtx.setDimensions(event.window.data1, event.window.data2);
            } else if (event.type == SDL_EVENT_KEY_DOWN) {
                if (event.key.repeat == 0) {
                    switch (event.key.key) {
                        case SDLK_ESCAPE: g_arena.running.store(false, std::memory_order_relaxed); break;
                        case SDLK_TAB:
                            mouseFlightMode = !mouseFlightMode;
                            break;
                        case SDLK_F:
                            sasActive = !sasActive;
                            break;
                        case SDLK_Z:
                            autoLevelActive = true;
                            stickPitchTarget = 0.0;
                            stickRollTarget = 0.0;
                            break;
                        case SDLK_H:
                            showHudOverlay = !showHudOverlay;
                            break;
                        case SDLK_W: keyW = true; break;
                        case SDLK_S: keyS = true; break;
                        case SDLK_A: keyA = true; break;
                        case SDLK_D: keyD = true; break;
                        case SDLK_Q: keyQ = true; break;
                        case SDLK_E: keyE = true; break;
                        case SDLK_UP:   keyUp = true; break;
                        case SDLK_DOWN: keyDown = true; break;
                        case SDLK_LEFTBRACKET:  pitchTrim = std::clamp(pitchTrim + 0.005, -0.10, 0.10); break; // Trim down
                        case SDLK_RIGHTBRACKET: pitchTrim = std::clamp(pitchTrim - 0.005, -0.10, 0.10); break; // Trim up
                        case SDLK_BACKSPACE:    pitchTrim = -0.005; stickPitchTarget = 0.0; stickRollTarget = 0.0; break;
                        case SDLK_SPACE: keySpace = true; break;
                        case SDLK_C:
                            g_arena.horizonCageRequest.store(true, std::memory_order_relaxed);
                            stickPitchTarget = 0.0;
                            stickRollTarget = 0.0;
                            break;
                        case SDLK_R:
                            weaponsResetRequested = true; // applied below with the render-thread state
                            break;
                        case SDLK_J:
                            // Jet fuel starter: toggles; cuts out automatically above 50% N2
                            g_arena.starterEngaged.store(!g_arena.starterEngaged.load(std::memory_order_relaxed),
                                                         std::memory_order_relaxed);
                            break;
                        default: break;
                    }
                }
            } else if (event.type == SDL_EVENT_KEY_UP) {
                switch (event.key.key) {
                    case SDLK_W: keyW = false; break;
                    case SDLK_S: keyS = false; break;
                    case SDLK_A: keyA = false; break;
                    case SDLK_D: keyD = false; break;
                    case SDLK_Q: keyQ = false; break;
                    case SDLK_E: keyE = false; break;
                    case SDLK_UP:   keyUp = false; break;
                    case SDLK_DOWN: keyDown = false; break;
                    case SDLK_SPACE: keySpace = false; break;
                    case SDLK_C:    g_arena.horizonCageRequest.store(false, std::memory_order_relaxed); break;
                    default: break;
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN) {
                if (event.button.button == SDL_BUTTON_LEFT) {
                    mouseLeftDown = true;
                } else if (event.button.button == SDL_BUTTON_RIGHT) {
                    // Right click engages auto-level recovery and centers virtual stick
                    autoLevelActive = true;
                    stickPitchTarget = 0.0;
                    stickRollTarget = 0.0;
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_UP) {
                if (event.button.button == SDL_BUTTON_LEFT) {
                    mouseLeftDown = false;
                }
            } else if (event.type == SDL_EVENT_MOUSE_WHEEL) {
                // Mouse wheel notches throttle up or down
                pilotControls.throttle_norm = std::clamp(
                    pilotControls.throttle_norm + static_cast<double>(event.wheel.y) * 0.05,
                    0.0, 1.0
                );
            } else if (event.type == SDL_EVENT_MOUSE_MOTION) {
                if (mouseFlightMode) {
                    // Flight stick pitch & roll steering:
                    // Yrel: moving mouse forward pushes stick down (pitch down); moving back pulls stick (pitch up)
                    // Note: negative elevator deflection produces POSITIVE pitching moment (nose up)!
                    if (std::abs(event.motion.xrel) > 2 || std::abs(event.motion.yrel) > 2) {
                        autoLevelActive = false;
                    }
                    stickPitchTarget = std::clamp(stickPitchTarget - event.motion.yrel * 0.0016, -0.42, 0.42);
                    stickRollTarget  = std::clamp(stickRollTarget  + event.motion.xrel * 0.0018, -0.38, 0.38);
                } else {
                    // Head movement to verify optical sight collimation & lens barrel clipping
                    pilotHeadOffset.x = std::clamp(pilotHeadOffset.x + event.motion.xrel * 0.0004, -0.09, 0.09);
                    pilotHeadOffset.y = std::clamp(pilotHeadOffset.y - event.motion.yrel * 0.0004, -0.06, 0.06);
                }
            }
        }

        // Keyboard dynamics for stick & rudder with authentic deflection signs:
        if (keyS) {
            stickPitchTarget = -0.36; // Stick AFT -> Pitch UP
            autoLevelActive = false;
        } else if (keyW) {
            stickPitchTarget = 0.36;  // Stick FWD -> Pitch DOWN
            autoLevelActive = false;
        } else {
            // Gentle natural centering spring
            stickPitchTarget *= (1.0 - std::min(1.0, 1.2 * frameDt));
        }

        if (keyD) {
            stickRollTarget = 0.34; // Bank RIGHT
            autoLevelActive = false;
        } else if (keyA) {
            stickRollTarget = -0.34; // Bank LEFT
            autoLevelActive = false;
        } else {
            // Gentle natural centering spring
            stickRollTarget *= (1.0 - std::min(1.0, 1.2 * frameDt));
        }

        double targetRud = 0.0;
        if (keyE) {
            targetRud = 0.22;
        } else if (keyQ) {
            targetRud = -0.22;
        }

        // Smooth throttle control with Up / Down buttons
        if (keyUp) {
            pilotControls.throttle_norm = std::clamp(pilotControls.throttle_norm + 0.45 * frameDt, 0.0, 1.0);
        }
        if (keyDown) {
            pilotControls.throttle_norm = std::clamp(pilotControls.throttle_norm - 0.45 * frameDt, 0.0, 1.0);
        }

        // Interpolate physics state for FLCS and rendering
        stateInterpolator.pushSnapshot(g_arena.physicsToRenderBuffer.consume());
        // Render one physics step in the past so there is always a newer snapshot to blend towards.
        Core::Math::SimulationState renderSim = stateInterpolator.interpolate(getMonotonicSeconds() - DT_PHYSICS);
        if (weaponsResetRequested) {
            weapons.reset(renderSim.ned_position, initTas);
            weaponsResetRequested = false;
        }
        const auto& panelSnapshot = g_arena.systemsToRenderBuffer.consume();

        // Stability Augmentation System (FLCS / FBW)
        Core::Math::Vec3 simEuler = renderSim.attitude.toEulerAngles();
        double rollAngle = simEuler.x;
        double pitchAngle = simEuler.y;
        double p = renderSim.angular_velocity.x;
        double q = renderSim.angular_velocity.y;
        double r = renderSim.angular_velocity.z;

        double elevCmd = 0.0;
        double ailCmd  = 0.0;
        double rudCmd  = 0.0;

        if (autoLevelActive) {
            // Auto-Level Mode: Recover straight and level flight
            double p_target = std::clamp(-rollAngle * 3.5, -2.0, 2.0);
            ailCmd = std::clamp((p_target - p) * 0.28, -0.38, 0.38);

            double q_target = std::clamp((0.025 - pitchAngle) * 2.5, -0.8, 0.8);
            elevCmd = std::clamp(-(q_target - q) * 0.30 + pitchTrim, -0.42, 0.42);

            rudCmd = std::clamp(-1.2 * renderSim.beta - 0.35 * r, -0.35, 0.35);
        } else if (sasActive) {
            // 1. Roll Axis: Roll rate damper + Bank hold / auto-centering
            if (std::abs(stickRollTarget) < 0.02) {
                double bankRestore = (std::abs(rollAngle) < 0.18) ? (-0.35 * rollAngle) : 0.0;
                ailCmd = std::clamp(-0.28 * p + bankRestore, -0.38, 0.38);
            } else {
                double p_cmd = stickRollTarget * 2.8;
                ailCmd = std::clamp(stickRollTarget * 0.32 + (p_cmd - p) * 0.14, -0.38, 0.38);
            }

            // 2. Pitch Axis: 1.0G Load factor hold + Pitch rate damper (q -> 0)
            if (std::abs(stickPitchTarget) < 0.02) {
                double targetG = 1.0 / std::max(0.35, std::cos(rollAngle));
                double gErr = renderSim.g_load - targetG;
                double gComp = std::clamp(gErr * 0.07, -0.16, 0.16);
                elevCmd = std::clamp(pitchTrim + gComp + 0.30 * q, -0.42, 0.42);
            } else {
                double q_cmd = -stickPitchTarget * 0.70;
                elevCmd = std::clamp(stickPitchTarget * 0.38 - (q_cmd - q) * 0.22 + pitchTrim, -0.42, 0.42);
            }

            // 3. Yaw Axis: Turn coordination & Yaw damper
            double r_coord = (Core::Math::G0 * std::sin(rollAngle)) / std::max(50.0, renderSim.tas);
            rudCmd = std::clamp(targetRud * 0.38 - 1.25 * renderSim.beta - 0.45 * (r - r_coord), -0.42, 0.42);
        } else {
            // Raw Manual Mode (SAS OFF)
            elevCmd = std::clamp(stickPitchTarget + pitchTrim, -0.42, 0.42);
            ailCmd  = std::clamp(stickRollTarget, -0.38, 0.38);
            rudCmd  = std::clamp(targetRud, -0.42, 0.42);
        }

        // Smooth flight control surface actuator tracking
        pilotControls.elevator_rad += (elevCmd - pilotControls.elevator_rad) * std::clamp(14.0 * frameDt, 0.0, 1.0);
        pilotControls.aileron_rad  += (ailCmd  - pilotControls.aileron_rad)  * std::clamp(14.0 * frameDt, 0.0, 1.0);
        pilotControls.rudder_rad   += (rudCmd  - pilotControls.rudder_rad)   * std::clamp(14.0 * frameDt, 0.0, 1.0);

        // Send effective flight controls to SPSC buffers
        Core::Physics::ControlInputs cmdPublished = pilotControls;
        g_arena.physicsControlsBuffer.publish(cmdPublished);
        g_arena.systemsControlsBuffer.publish(cmdPublished);

        // Step combat weapons system (20mm autocannon & AI target drone)
        if (climbTest && frameCount >= 2 && frameCount <= 80) {
            keyS = true;
        }
        if (bankTest && frameCount >= 2 && frameCount <= 80) {
            keyD = true;
        }
        if (levelTest) {
            if (frameCount >= 2 && frameCount <= 25) {
                keyD = true;
            } else if (frameCount == 26) {
                keyD = false;
                autoLevelActive = true;
            }
        }
        if (fireTest && frameCount >= 2 && frameCount <= 40) {
            keySpace = true;
        }
        bool triggerActive = keySpace || mouseLeftDown;
        weapons.step(frameDt, triggerActive, renderSim);
        Combat::WeaponsRenderSnapshot weaponsSnap = weapons.getSnapshot();
        g_arena.latestGunRecoilN.store(weaponsSnap.gunRecoilForceN, std::memory_order_relaxed);

        if (weapons.isFiring()) {
            audio.triggerGunshot();
        }

        // Update real-time procedural audio telemetry
        Systems::Audio::AudioTelemetry audioTelem{};
        audioTelem.n2_pct = static_cast<float>(g_arena.latestN2.load(std::memory_order_relaxed));
        audioTelem.dynamic_pressure = static_cast<float>(renderSim.dynamic_pressure);
        audioTelem.sigma_stall = static_cast<float>(0.5 * (1.0 + std::tanh(18.5 * (std::abs(renderSim.alpha) - 0.314159))));
        audioTelem.stall_horn = panelSnapshot.stall_warning_horn;
        audioTelem.gun_firing = weapons.isFiring();
        audioTelem.master_caution = panelSnapshot.master_caution_lamp;
        audioTelem.g_load = static_cast<float>(renderSim.g_load);
        audio.updateTelemetry(audioTelem);

        // Render frame with Reverse-Z occlusion
        glCtx.beginFrameReverseZ();
        float aspect = static_cast<float>(glCtx.getWidth()) / static_cast<float>(glCtx.getHeight());

        Render::FlightHudTelemetry hudTelem{};
        hudTelem.sasActive = sasActive;
        hudTelem.autoLevelActive = autoLevelActive;
        hudTelem.showHud = showHudOverlay;
        hudTelem.throttlePct = static_cast<float>(pilotControls.throttle_norm * 100.0);
        hudTelem.stickPitch = static_cast<float>(pilotControls.elevator_rad);
        hudTelem.stickRoll = static_cast<float>(pilotControls.aileron_rad);
        hudTelem.rudder = static_cast<float>(pilotControls.rudder_rad);
        hudTelem.pitchTrim = static_cast<float>(pitchTrim);
        hudTelem.n1Pct = static_cast<float>(g_arena.latestN1.load(std::memory_order_relaxed));
        hudTelem.n2Pct = static_cast<float>(g_arena.latestN2.load(std::memory_order_relaxed));
        hudTelem.egtC = static_cast<float>(g_arena.latestEgt.load(std::memory_order_relaxed));
        hudTelem.fuelKg = static_cast<float>(g_arena.latestFuel.load(std::memory_order_relaxed));
        hudTelem.hydAPsi = static_cast<float>(g_arena.latestHydA.load(std::memory_order_relaxed));
        hudTelem.hydBPsi = static_cast<float>(g_arena.latestHydB.load(std::memory_order_relaxed));
        hudTelem.dcVolts = static_cast<float>(g_arena.latestMainDcVolts.load(std::memory_order_relaxed));

        renderer.renderCockpitAndInstruments(renderSim, panelSnapshot, weaponsSnap, pilotHeadOffset, aspect, hudTelem);

        frameCount++;
        if (exitAfterFrames > 0 && frameCount >= exitAfterFrames) {
            if (!screenshotPath.empty()) {
                saveScreenshotTGA(screenshotPath.c_str(), glCtx.getWidth(), glCtx.getHeight());
            }
            g_arena.running.store(false, std::memory_order_relaxed);
        }

        glCtx.swapBuffers();
    }

    physicsThread.join();
    systemsThread.join();
    return 0;
}
