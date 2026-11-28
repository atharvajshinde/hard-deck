#include "core/MathTypes.hpp"
#include "core/RingBuffer.hpp"
#include "sim/InputRecording.hpp"
#include "sim/InputScript.hpp"
#include "sim/SimThread.hpp"
#include "sim/SimWorld.hpp"
#include "input/SdlInputDevices.hpp"
#include "input/SimFrameAdapter.hpp"
#include "audio/SimAudio.hpp"
#include "render/GLContext.hpp"
#include "render/GpuTimer.hpp"
#include "render/CockpitMeshRenderer.hpp"
#include "render/HeadLook.hpp"
#include "avionics/CautionPanel.hpp"
#include "avionics/HudSymbology.hpp"
#include "render/ShaderLibrary.hpp"

#include <pthread.h>
#include <algorithm>
#include <cstdint>
#include <memory>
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

bool g_pinCores = false; // opt-in via --pin-cores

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

// Hands-off pilot: SAS on, trimmed, throttle from the config.
Sim::PilotInputFrame defaultFrame(const Sim::SimConfig& cfg) noexcept {
    Sim::PilotInputFrame f{};
    f.throttle = Sim::Aircraft::startThrottle(cfg);
    return f;
}

// Deterministic, faster-than-real-time run with no window or audio. Uses the same TickDriver as
// the real-time SimThread. Runs `durationS` of sim time, or a whole replay if one is loaded.
// Returns a process exit code: 0 ok, 2 log file error, 3 non-finite state.
int runHeadless(Sim::SimWorld& world, Sim::TickDriver& driver, double durationS, const std::string& logPath) {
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

    const Sim::PilotInputFrame live = defaultFrame(world.config());
    const uint64_t maxTicks = driver.replaying()
        ? UINT64_MAX
        : static_cast<uint64_t>(std::llround(durationS * Sim::SIM_RATE_HZ));
    int exitCode = 0;
    for (uint64_t i = 0; i < maxTicks; ++i) {
        if (!driver.tick(live)) {
            break; // replay exhausted
        }
        const Core::Math::SimulationState s = world.playerState();
        if (!stateIsFinite(s)) {
            std::fprintf(stderr, "Non-finite simulation state at t=%.4f s\n", s.sim_time);
            exitCode = 3;
            break;
        }
        if (log) {
            const Sim::AircraftTelemetry tm = world.player().telemetry();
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
                tm.n1_pct, tm.n2_pct, tm.egt_c, tm.fuel_kg, tm.hyd_a_psi, tm.hyd_b_psi,
                tm.dc_volts, tm.elev_rad, tm.ail_rad, tm.rud_rad);
        }
    }

    if (log) {
        std::fclose(log);
    }
    const Core::Math::SimulationState s = world.playerState();
    std::printf("headless: ticks=%llu t=%.3f s alt=%.1f m tas=%.2f m/s mach=%.3f fuel=%.1f kg status=%s\n",
                static_cast<unsigned long long>(world.tick()), s.sim_time, -s.ned_position.z, s.tas,
                s.mach, world.player().telemetry().fuel_kg, exitCode == 0 ? "ok" : "FAILED");
    return exitCode;
}

void printUsage() {
    std::printf(
        "Usage: harddeck [options]\n"
        "  --alt=M --tas=MS --fuel=KG --qnh=PA     Initial conditions\n"
        "  --throttle=0..1                         Initial throttle (default: trimmed)\n"
        "  --pitot-heat=0|1 --cold-dark=0|1        Systems configuration\n"
        "  --width=PX --height=PX                  Window size (default 1920x1080)\n"
        "  --perf                                  GPU/CPU frame times in the window title and on stdout\n"
        "  --pin-cores                             Pin the sim thread to core 0\n"
        "  --shader-dir=DIR                        Load GLSL from DIR instead of embedded copies\n"
        "  --view-yaw=DEG --view-pitch=DEG         Initial free-look head angles\n"
        "  --screenshot=FILE.tga --exit-after=N    Capture frame N and quit\n"
        "  --exit-at-time=S                        ...or the first frame at sim time >= S seconds\n"
        "  --headless --duration=S [--log=F.csv]   Deterministic run without window/audio\n"
        "  --record=F.hdrec                        Record per-tick pilot input\n"
        "  --replay=F.hdrec                        Replay a recording (initial conditions from file)\n"
        "  --script=climb|bank|level|fire|maneuver Scripted inputs (also --climb-test etc.)\n");
}

} // anonymous namespace

int main(int argc, char* argv[]) {
    Sim::SimConfig cfg{};
    std::string screenshotPath{};
    int exitAfterFrames = -1;
    double exitAtSimTime = -1.0;
    Sim::InputScript script = Sim::InputScript::None;
    bool headless = false;
    bool showPerf = false;
    double headlessDuration = 60.0;
    std::string headlessLog{};
    std::string recordPath{};
    std::string replayPath{};
    int windowWidth = 1920;
    int windowHeight = 1080;
    Render::HeadLook look{};

    for (int i = 1; i < argc; ++i) {
        std::string_view arg = argv[i];
        try {
            if (arg.rfind("--alt=", 0) == 0) {
                cfg.altitude_m = std::stod(std::string(arg.substr(6)));
            } else if (arg.rfind("--tas=", 0) == 0) {
                cfg.tas_ms = std::stod(std::string(arg.substr(6)));
            } else if (arg.rfind("--fuel=", 0) == 0) {
                cfg.fuel_kg = std::stod(std::string(arg.substr(7)));
            } else if (arg.rfind("--qnh=", 0) == 0) {
                cfg.qnh_pa = std::stod(std::string(arg.substr(6)));
            } else if (arg.rfind("--pitot-heat=", 0) == 0) {
                cfg.pitotHeat = (std::stoi(std::string(arg.substr(13))) != 0) ? 1 : 0;
            } else if (arg.rfind("--cold-dark=", 0) == 0) {
                cfg.coldAndDark = (std::stoi(std::string(arg.substr(12))) != 0) ? 1 : 0;
            } else if (arg.rfind("--screenshot=", 0) == 0) {
                screenshotPath = std::string(arg.substr(13));
            } else if (arg.rfind("--exit-after=", 0) == 0) {
                exitAfterFrames = std::stoi(std::string(arg.substr(13)));
            } else if (arg.rfind("--exit-at-time=", 0) == 0) {
                exitAtSimTime = std::stod(std::string(arg.substr(15)));
            } else if (arg == "--perf") {
                showPerf = true;
            } else if (arg == "--fire-test") {
                script = Sim::InputScript::Fire;
            } else if (arg == "--climb-test") {
                script = Sim::InputScript::Climb;
            } else if (arg == "--bank-test") {
                script = Sim::InputScript::Bank;
            } else if (arg == "--level-test") {
                script = Sim::InputScript::Level;
            } else if (arg.rfind("--script=", 0) == 0) {
                if (!Sim::parseInputScript(arg.substr(9), script)) {
                    std::fprintf(stderr, "Unknown script: %.*s\n",
                                 static_cast<int>(arg.size() - 9), arg.data() + 9);
                    return 1;
                }
            } else if (arg.rfind("--record=", 0) == 0) {
                recordPath = std::string(arg.substr(9));
            } else if (arg.rfind("--replay=", 0) == 0) {
                replayPath = std::string(arg.substr(9));
            } else if (arg == "--headless") {
                headless = true;
            } else if (arg.rfind("--duration=", 0) == 0) {
                headlessDuration = std::stod(std::string(arg.substr(11)));
            } else if (arg.rfind("--log=", 0) == 0) {
                headlessLog = std::string(arg.substr(6));
            } else if (arg.rfind("--throttle=", 0) == 0) {
                cfg.throttle = std::clamp(std::stod(std::string(arg.substr(11))), 0.0, 1.0);
            } else if (arg.rfind("--width=", 0) == 0) {
                windowWidth = std::max(320, std::stoi(std::string(arg.substr(8))));
            } else if (arg.rfind("--height=", 0) == 0) {
                windowHeight = std::max(240, std::stoi(std::string(arg.substr(9))));
            } else if (arg.rfind("--view-yaw=", 0) == 0) {
                look.yaw = std::clamp(std::stod(std::string(arg.substr(11))) * Core::Math::DEG2RAD,
                                      -Render::HeadLook::YAW_LIMIT, Render::HeadLook::YAW_LIMIT);
            } else if (arg.rfind("--view-pitch=", 0) == 0) {
                look.pitch = std::clamp(std::stod(std::string(arg.substr(13))) * Core::Math::DEG2RAD,
                                        Render::HeadLook::PITCH_MIN, Render::HeadLook::PITCH_MAX);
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

    // Replay: initial conditions come from the recording, live input and scripts are ignored.
    std::unique_ptr<Sim::InputReplayer> replayer{};
    if (!replayPath.empty()) {
        replayer = std::make_unique<Sim::InputReplayer>();
        if (!replayer->load(replayPath)) {
            std::fprintf(stderr, "Cannot replay %s: %s\n", replayPath.c_str(), replayer->error().c_str());
            return 1;
        }
        cfg = replayer->config();
    }
    std::unique_ptr<Sim::InputRecorder> recorder{};
    if (!recordPath.empty()) {
        recorder = std::make_unique<Sim::InputRecorder>();
        if (!recorder->open(recordPath, cfg)) {
            std::fprintf(stderr, "Cannot open recording %s\n", recordPath.c_str());
            return 2;
        }
    }

    auto world = std::make_unique<Sim::SimWorld>(cfg);
    Sim::TickDriver driver(*world, recorder.get(), replayer.get(), script);

    if (headless) {
        return runHeadless(*world, driver, headlessDuration, headlessLog);
    }

    pthread_setname_np(pthread_self(), "SimRenderMain");

    Render::GLContext glCtx{};
    if (!glCtx.initialize(static_cast<uint32_t>(windowWidth), static_cast<uint32_t>(windowHeight),
                          "Hard Deck")) {
        return 1;
    }

    Render::CockpitMeshRenderer renderer{};
    if (!renderer.initialize()) {
        return 1;
    }

    Render::GpuTimer gpuTimer{};
    if (showPerf) (void)gpuTimer.initialize();
    double lastPerfTime = Sim::SimThread::monotonicSeconds();
    double perfAccum = 0.0;
    int perfFrames = 0;

    Systems::Audio::SimAudio audio{};
    if (!audio.initialize()) {
        std::fprintf(stderr, "Warning: Failed to initialize audio system\n");
    }

    Input::SdlInputDevices input{};
    {
        std::string err;
        if (!input.init(err)) std::fprintf(stderr, "Warning: %s (keyboard/mouse only)\n", err.c_str());
    }
    input.mapper().virtualStick().setThrottle(static_cast<float>(Sim::Aircraft::startThrottle(cfg)));
    Input::SimControlLatch controls{};

    auto simThread = std::make_unique<Sim::SimThread>(driver, *world);
    {
        Sim::PilotInputFrame initial = defaultFrame(cfg);
        initial.pitchTrim = controls.pitchTrim;
        simThread->submitInput(initial);
    }
    simThread->start(g_pinCores);

    Core::StateInterpolator<Core::Math::SimulationState> stateInterpolator{};
    bool showHelp = true;
    const double lookBaseYaw = look.yaw;
    const double lookBasePitch = look.pitch;
    // HUD symbol list and caution logic run on the render thread from sim snapshots (display only).
    const Avionics::HudSymbology hudSymbology{};
    auto hudFrame = std::make_unique<Avionics::HudFrame>();
    Avionics::CautionPanel cautions{};
    int frameCount = 0;
    bool running = true;

    SDL_SetWindowRelativeMouseMode(glCtx.getWindow(), true);
    double lastFrameTime = Sim::SimThread::monotonicSeconds();

    SDL_Event event{};
    while (running) {
        const double curTime = Sim::SimThread::monotonicSeconds();
        const double frameDt = std::clamp(curTime - lastFrameTime, 0.001, 0.050);
        lastFrameTime = curTime;

        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_EVENT_QUIT) {
                running = false;
            } else if (event.type == SDL_EVENT_WINDOW_RESIZED || event.type == SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED) {
                glCtx.setDimensions(event.window.data1, event.window.data2);
            } else if (event.type == SDL_EVENT_KEY_DOWN && event.key.repeat == 0 && event.key.key == SDLK_M) {
                cautions.resetMasterCaution(); // display-only, stays on the render thread
            }
            input.handleEvent(event);
        }

        const Input::PilotInputFrame in = input.sample(static_cast<float>(frameDt));
        using Input::PilotAction;
        if (in.wasPressed(PilotAction::Quit)) running = false;
        if (in.wasPressed(PilotAction::HudToggle)) showHelp = !showHelp;
        const Sim::PilotInputFrame simIn = Input::toSimFrame(in, controls, frameDt);
        // Engaging auto-level, caging or resetting trim also centres the virtual stick (as in M0).
        if (in.wasPressed(PilotAction::AutoLevel) || in.wasPressed(PilotAction::HorizonCage) ||
            in.wasPressed(PilotAction::TrimReset)) {
            input.mapper().virtualStick().centreStick();
        }
        if (const uint32_t edges = simIn.buttons & Sim::Buttons::EdgeMask) simThread->pressEdge(edges);
        Sim::PilotInputFrame held = simIn;
        held.buttons &= Sim::Buttons::HeldMask;
        simThread->submitInput(held);
        // Head look comes from the input layer (mouse-look mode / hat); --look-yaw/--look-pitch offset it.
        look.yaw = std::clamp(lookBaseYaw + static_cast<double>(in.headYaw),
                              -Render::HeadLook::YAW_LIMIT, Render::HeadLook::YAW_LIMIT);
        look.pitch = std::clamp(lookBasePitch + static_cast<double>(in.headPitch),
                                Render::HeadLook::PITCH_MIN, Render::HeadLook::PITCH_MAX);

        // Interpolate between the two newest ticks, one tick in the past (deterministic sim time).
        const Sim::TimedSnapshot& snap = simThread->latest();
        stateInterpolator.pushSnapshot(snap.world.player);
        const double now = Sim::SimThread::monotonicSeconds();
        const double renderSimTime = snap.world.player.sim_time + (now - snap.wallTime) - Sim::SIM_DT;
        const Core::Math::SimulationState renderSim = stateInterpolator.interpolate(renderSimTime);
        const auto& panelSnapshot = snap.world.panel;
        const auto& weaponsSnap = snap.world.weapons;
        const Sim::AircraftTelemetry& tm = snap.world.telemetry;
        const Sim::PilotInputFrame& used = snap.world.input;

        if (weaponsSnap.cannonFiring) {
            audio.triggerGunshot();
        }

        Systems::Audio::AudioTelemetry audioTelem{};
        audioTelem.n2_pct = static_cast<float>(tm.n2_pct);
        audioTelem.dynamic_pressure = static_cast<float>(renderSim.dynamic_pressure);
        audioTelem.sigma_stall = static_cast<float>(0.5 * (1.0 + std::tanh(18.5 * (std::abs(renderSim.alpha) - 0.314159))));
        audioTelem.stall_horn = panelSnapshot.stall_warning_horn;
        audioTelem.gun_firing = weaponsSnap.cannonFiring;
        audioTelem.master_caution = panelSnapshot.master_caution_lamp;
        audioTelem.g_load = static_cast<float>(renderSim.g_load);
        audio.updateTelemetry(audioTelem);

        glCtx.beginFrameReverseZ();
        if (showPerf) gpuTimer.begin();
        const float aspect = static_cast<float>(glCtx.getWidth()) / static_cast<float>(glCtx.getHeight());

        Render::FlightHudTelemetry hudTelem{};
        hudTelem.sasActive = used.has(Sim::Buttons::SasOn);
        hudTelem.autoLevelActive = used.has(Sim::Buttons::AutoLevel);
        hudTelem.showHelp = showHelp;
        hudTelem.throttlePct = static_cast<float>(used.throttle * 100.0);
        hudTelem.stickPitch = static_cast<float>(tm.elev_rad);
        hudTelem.stickRoll = static_cast<float>(tm.ail_rad);
        hudTelem.rudder = static_cast<float>(tm.rud_rad);
        hudTelem.pitchTrim = static_cast<float>(used.pitchTrim);
        hudTelem.n1Pct = static_cast<float>(tm.n1_pct);
        hudTelem.n2Pct = static_cast<float>(tm.n2_pct);
        hudTelem.egtC = static_cast<float>(tm.egt_c);
        hudTelem.fuelKg = static_cast<float>(tm.fuel_kg);
        hudTelem.hydAPsi = static_cast<float>(tm.hyd_a_psi);
        hudTelem.hydBPsi = static_cast<float>(tm.hyd_b_psi);
        hudTelem.dcVolts = static_cast<float>(tm.dc_volts);

        Avionics::HudInputs hudIn{};
        hudIn.state = renderSim;
        hudIn.qnhPa = cfg.qnh_pa;
        hudIn.roundsRemaining = weaponsSnap.ammoRemaining;
        hudIn.sasOn = hudTelem.sasActive;
        hudIn.autoLevel = hudTelem.autoLevelActive;
        hudIn.targetValid = !weaponsSnap.drone.isDestroyed;
        hudIn.targetNED = weaponsSnap.drone.pos;
        hudIn.targetVelNED = weaponsSnap.drone.vel;
        hudSymbology.build(hudIn, *hudFrame);

        Avionics::CautionInputs cautionIn{};
        cautionIn.n2Pct = tm.n2_pct;
        cautionIn.egtC = tm.egt_c;
        cautionIn.fuelKg = tm.fuel_kg;
        cautionIn.hydAPsi = tm.hyd_a_psi;
        cautionIn.hydBPsi = tm.hyd_b_psi;
        cautionIn.dcVolts = tm.dc_volts;
        cautionIn.alphaRad = renderSim.alpha;
        cautionIn.sasOn = hudTelem.sasActive;
        cautions.update(cautionIn);

        renderer.renderCockpitAndInstruments(renderSim, panelSnapshot, weaponsSnap, look, aspect, hudTelem,
                                             *hudFrame, cautions);
        if (showPerf) {
            gpuTimer.end();
            const double now = Sim::SimThread::monotonicSeconds();
            perfAccum += now - lastPerfTime;
            lastPerfTime = now;
            if (++perfFrames >= 60) {
                char title[128];
                std::snprintf(title, sizeof title, "Hard Deck | %.1f fps | frame %.2f ms | GPU %.2f ms",
                              perfFrames / perfAccum, 1000.0 * perfAccum / perfFrames, gpuTimer.smoothedMs());
                SDL_SetWindowTitle(glCtx.getWindow(), title);
                std::printf("perf: %s\n", title);
                perfAccum = 0.0;
                perfFrames = 0;
            }
        }

        frameCount++;
        const bool exitByTime = exitAtSimTime >= 0.0 && renderSim.sim_time >= exitAtSimTime;
        if ((exitAfterFrames > 0 && frameCount >= exitAfterFrames) || exitByTime) {
            if (!screenshotPath.empty()) {
                saveScreenshotTGA(screenshotPath.c_str(), glCtx.getWidth(), glCtx.getHeight());
            }
            running = false;
        }
        if (simThread->replayFinished()) {
            std::printf("replay finished\n");
            running = false;
        }

        glCtx.swapBuffers();
    }

    simThread->stop();
    return 0;
}
