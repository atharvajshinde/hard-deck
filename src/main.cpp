#include "core/MathTypes.hpp"
#include "core/RingBuffer.hpp"
#include "sim/InputRecording.hpp"
#include "sim/InputScript.hpp"
#include "sim/SimThread.hpp"
#include "sim/SimWorld.hpp"
#include "audio/SimAudio.hpp"
#include "render/GLContext.hpp"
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
    f.throttle = cfg.throttle;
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
        "  --throttle=0..1                         Initial throttle (default 0.75)\n"
        "  --pitot-heat=0|1 --cold-dark=0|1        Systems configuration\n"
        "  --width=PX --height=PX                  Window size (default 1920x1080)\n"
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

// Virtual stick built from keyboard and mouse. Placeholder until the M1b input layer.
struct KeyboardPilot {
    bool keyW = false, keyS = false, keyA = false, keyD = false;
    bool keyQ = false, keyE = false, keyUp = false, keyDown = false;
    bool keySpace = false, keyC = false, mouseLeftDown = false;
    bool mouseFlightMode = true;
    bool sasActive = true;
    bool autoLevelActive = false;
    double stickPitchTarget = 0.0; // rad-equivalent, M0 scale
    double stickRollTarget = 0.0;
    double pitchTrim = -0.005;     // level cruise trim for 185 m/s at 3500 m
    double throttle = 0.75;

    void centreStick() noexcept { stickPitchTarget = 0.0; stickRollTarget = 0.0; }

    void update(double frameDt) noexcept {
        if (keyS)      { stickPitchTarget = -0.36; autoLevelActive = false; }
        else if (keyW) { stickPitchTarget = 0.36;  autoLevelActive = false; }
        else           { stickPitchTarget *= (1.0 - std::min(1.0, 1.2 * frameDt)); }
        if (keyD)      { stickRollTarget = 0.34;  autoLevelActive = false; }
        else if (keyA) { stickRollTarget = -0.34; autoLevelActive = false; }
        else           { stickRollTarget *= (1.0 - std::min(1.0, 1.2 * frameDt)); }
        if (keyUp)   throttle = std::clamp(throttle + 0.45 * frameDt, 0.0, 1.0);
        if (keyDown) throttle = std::clamp(throttle - 0.45 * frameDt, 0.0, 1.0);
    }

    [[nodiscard]] Sim::PilotInputFrame frame() const noexcept {
        Sim::PilotInputFrame f{};
        f.stickPitch = stickPitchTarget / Sim::Flcs::STICK_PITCH_FULL_RAD;
        f.stickRoll = stickRollTarget / Sim::Flcs::STICK_ROLL_FULL_RAD;
        f.rudder = (keyE ? 0.22 : keyQ ? -0.22 : 0.0) / Sim::Flcs::RUDDER_FULL_RAD;
        f.throttle = throttle;
        f.pitchTrim = pitchTrim;
        f.buttons = 0;
        if (keySpace || mouseLeftDown) f.buttons |= Sim::Buttons::Trigger;
        if (keyC)            f.buttons |= Sim::Buttons::CageKnob;
        if (sasActive)       f.buttons |= Sim::Buttons::SasOn;
        if (autoLevelActive) f.buttons |= Sim::Buttons::AutoLevel;
        return f;
    }
};

} // anonymous namespace

int main(int argc, char* argv[]) {
    Sim::SimConfig cfg{};
    std::string screenshotPath{};
    int exitAfterFrames = -1;
    double exitAtSimTime = -1.0;
    Sim::InputScript script = Sim::InputScript::None;
    bool headless = false;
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

    Systems::Audio::SimAudio audio{};
    if (!audio.initialize()) {
        std::fprintf(stderr, "Warning: Failed to initialize audio system\n");
    }

    KeyboardPilot pilot{};
    pilot.throttle = cfg.throttle;

    auto simThread = std::make_unique<Sim::SimThread>(driver, *world);
    simThread->submitInput(pilot.frame());
    simThread->start(g_pinCores);

    Core::StateInterpolator<Core::Math::SimulationState> stateInterpolator{};
    bool showHelp = true;
    bool middleLookHeld = false;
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
            } else if (event.type == SDL_EVENT_KEY_DOWN) {
                if (event.key.repeat == 0) {
                    switch (event.key.key) {
                        case SDLK_ESCAPE: running = false; break;
                        case SDLK_TAB:
                            pilot.mouseFlightMode = !pilot.mouseFlightMode;
                            if (pilot.mouseFlightMode) look.recentre();
                            break;
                        case SDLK_V: look.recentre(); break;
                        case SDLK_M: cautions.resetMasterCaution(); break;
                        case SDLK_F: pilot.sasActive = !pilot.sasActive; break;
                        case SDLK_Z: pilot.autoLevelActive = true; pilot.centreStick(); break;
                        case SDLK_H: showHelp = !showHelp; break;
                        case SDLK_W: pilot.keyW = true; break;
                        case SDLK_S: pilot.keyS = true; break;
                        case SDLK_A: pilot.keyA = true; break;
                        case SDLK_D: pilot.keyD = true; break;
                        case SDLK_Q: pilot.keyQ = true; break;
                        case SDLK_E: pilot.keyE = true; break;
                        case SDLK_UP:   pilot.keyUp = true; break;
                        case SDLK_DOWN: pilot.keyDown = true; break;
                        case SDLK_LEFTBRACKET:  pilot.pitchTrim = std::clamp(pilot.pitchTrim + 0.005, -0.10, 0.10); break;
                        case SDLK_RIGHTBRACKET: pilot.pitchTrim = std::clamp(pilot.pitchTrim - 0.005, -0.10, 0.10); break;
                        case SDLK_BACKSPACE:    pilot.pitchTrim = -0.005; pilot.centreStick(); break;
                        case SDLK_SPACE: pilot.keySpace = true; break;
                        case SDLK_C: pilot.keyC = true; pilot.centreStick(); break;
                        case SDLK_R: simThread->pressEdge(Sim::Buttons::WeaponsReset); break;
                        case SDLK_J: simThread->pressEdge(Sim::Buttons::StarterToggle); break;
                        default: break;
                    }
                }
            } else if (event.type == SDL_EVENT_KEY_UP) {
                switch (event.key.key) {
                    case SDLK_W: pilot.keyW = false; break;
                    case SDLK_S: pilot.keyS = false; break;
                    case SDLK_A: pilot.keyA = false; break;
                    case SDLK_D: pilot.keyD = false; break;
                    case SDLK_Q: pilot.keyQ = false; break;
                    case SDLK_E: pilot.keyE = false; break;
                    case SDLK_UP:   pilot.keyUp = false; break;
                    case SDLK_DOWN: pilot.keyDown = false; break;
                    case SDLK_SPACE: pilot.keySpace = false; break;
                    case SDLK_C:    pilot.keyC = false; break;
                    default: break;
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN) {
                if (event.button.button == SDL_BUTTON_LEFT) {
                    pilot.mouseLeftDown = true;
                } else if (event.button.button == SDL_BUTTON_RIGHT) {
                    pilot.autoLevelActive = true;
                    pilot.centreStick();
                } else if (event.button.button == SDL_BUTTON_MIDDLE) {
                    middleLookHeld = true;
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_UP) {
                if (event.button.button == SDL_BUTTON_LEFT) {
                    pilot.mouseLeftDown = false;
                } else if (event.button.button == SDL_BUTTON_MIDDLE) {
                    middleLookHeld = false;
                    if (pilot.mouseFlightMode) look.recentre();
                }
            } else if (event.type == SDL_EVENT_MOUSE_WHEEL) {
                pilot.throttle = std::clamp(pilot.throttle + static_cast<double>(event.wheel.y) * 0.05, 0.0, 1.0);
            } else if (event.type == SDL_EVENT_MOUSE_MOTION) {
                if (!pilot.mouseFlightMode || middleLookHeld) {
                    look.applyMouse(event.motion.xrel, event.motion.yrel);
                } else {
                    if (std::abs(event.motion.xrel) > 2 || std::abs(event.motion.yrel) > 2) {
                        pilot.autoLevelActive = false;
                    }
                    pilot.stickPitchTarget = std::clamp(pilot.stickPitchTarget - event.motion.yrel * 0.0016, -0.42, 0.42);
                    pilot.stickRollTarget  = std::clamp(pilot.stickRollTarget  + event.motion.xrel * 0.0018, -0.38, 0.38);
                }
            }
        }

        pilot.update(frameDt);
        look.update(frameDt);
        simThread->submitInput(pilot.frame());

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
