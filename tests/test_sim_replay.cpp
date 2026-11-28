#include "sim/InputRecording.hpp"
#include "sim/InputScript.hpp"
#include "sim/SimThread.hpp"
#include "sim/SimWorld.hpp"
#include <catch2/catch_test_macros.hpp>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>

namespace {

using Sim::PilotInputFrame;
using Sim::SimConfig;
using Sim::SimWorld;

constexpr uint64_t TICKS = 45 * 120; // covers every event in the maneuver script

bool sameBytes(const Core::Math::SimulationState& a, const Core::Math::SimulationState& b) {
    return std::memcmp(&a, &b, sizeof(a)) == 0;
}

std::string tempPath(const char* name) {
    return (std::filesystem::temp_directory_path() / name).string();
}

PilotInputFrame scripted(uint64_t tick) {
    PilotInputFrame f{};
    Sim::applyInputScript(Sim::InputScript::Maneuver, tick, f);
    return f;
}

} // namespace

TEST_CASE("SimWorld is bit-for-bit deterministic for identical input", "[sim][determinism]") {
    auto a = std::make_unique<SimWorld>(SimConfig{});
    auto b = std::make_unique<SimWorld>(SimConfig{});
    for (uint64_t t = 0; t < TICKS; ++t) {
        const PilotInputFrame f = scripted(t);
        a->step(f);
        b->step(f);
        REQUIRE(sameBytes(a->playerState(), b->playerState()));
    }
    CHECK(a->tick() == TICKS);
    CHECK(a->simTime() == static_cast<double>(TICKS) * Sim::SIM_DT);
}

TEST_CASE("Recorded input replays bit-for-bit", "[sim][replay]") {
    const std::string path = tempPath("harddeck_test_replay.hdrec");
    SimConfig cfg{};
    cfg.altitude_m = 5000.0;
    cfg.tas_ms = 210.0;
    cfg.throttle = 0.9;

    std::vector<Core::Math::SimulationState> trace;
    trace.reserve(TICKS);
    {
        auto world = std::make_unique<SimWorld>(cfg);
        Sim::InputRecorder rec;
        REQUIRE(rec.open(path, cfg));
        Sim::TickDriver driver(*world, &rec, nullptr, Sim::InputScript::Maneuver);
        PilotInputFrame live{};
        live.throttle = cfg.throttle;
        for (uint64_t t = 0; t < TICKS; ++t) {
            REQUIRE(driver.tick(live));
            trace.push_back(world->playerState());
        }
        CHECK(rec.framesWritten() == TICKS);
    }

    Sim::InputReplayer rep;
    REQUIRE(rep.load(path));
    CHECK(rep.frameCount() == TICKS);
    CHECK(std::memcmp(&rep.config(), &cfg, sizeof(cfg)) == 0);

    auto world = std::make_unique<SimWorld>(rep.config());
    Sim::TickDriver driver(*world, nullptr, &rep, Sim::InputScript::None);
    PilotInputFrame ignored{}; // live input must be ignored during replay
    ignored.stickPitch = 1.0;
    for (uint64_t t = 0; t < TICKS; ++t) {
        REQUIRE(driver.tick(ignored));
        REQUIRE(sameBytes(world->playerState(), trace[t]));
    }
    CHECK_FALSE(driver.tick(ignored)); // exhausted
    CHECK(world->tick() == TICKS);
    std::filesystem::remove(path);
}

TEST_CASE("Replayer rejects foreign or incompatible files", "[sim][replay]") {
    const std::string path = tempPath("harddeck_test_bad.hdrec");
    SECTION("wrong magic") {
        std::FILE* f = std::fopen(path.c_str(), "wb");
        const char junk[128] = "not a recording";
        std::fwrite(junk, sizeof(junk), 1, f);
        std::fclose(f);
    }
    SECTION("version mismatch") {
        Sim::RecordingHeader h{};
        h.version = 999;
        std::FILE* f = std::fopen(path.c_str(), "wb");
        std::fwrite(&h, sizeof(h), 1, f);
        std::fclose(f);
    }
    SECTION("frame size mismatch") {
        Sim::RecordingHeader h{};
        h.frameSize = 40;
        std::FILE* f = std::fopen(path.c_str(), "wb");
        std::fwrite(&h, sizeof(h), 1, f);
        std::fclose(f);
    }
    Sim::InputReplayer rep;
    CHECK_FALSE(rep.load(path));
    CHECK_FALSE(rep.error().empty());
    std::filesystem::remove(path);

    CHECK_FALSE(rep.load(tempPath("harddeck_does_not_exist.hdrec")));
}

TEST_CASE("Edge buttons act on exactly one tick", "[sim][input]") {
    // Two StarterToggle edges cancel; one leaves the starter engaged (cold engine never cuts out).
    SimConfig cfg{};
    cfg.coldAndDark = 1;
    auto world = std::make_unique<SimWorld>(cfg);
    PilotInputFrame f{};
    f.buttons |= Sim::Buttons::StarterToggle;
    world->step(f);
    CHECK(world->player().telemetry().starterEngaged);
    f.buttons &= ~Sim::Buttons::StarterToggle;
    for (int i = 0; i < 10; ++i) world->step(f);
    CHECK(world->player().telemetry().starterEngaged); // held bit off: state persists, no re-toggle
}

TEST_CASE("SimThread delivers every edge press to the sim", "[sim][thread]") {
    SimConfig cfg{};
    cfg.coldAndDark = 1;
    auto world = std::make_unique<SimWorld>(cfg);
    Sim::TickDriver driver(*world, nullptr, nullptr, Sim::InputScript::None);
    auto thread = std::make_unique<Sim::SimThread>(driver, *world);
    thread->submitInput(PilotInputFrame{});
    thread->start(false);
    thread->pressEdge(Sim::Buttons::StarterToggle); // one press, possibly between ticks
    uint64_t seen = 0;
    while (seen < 30) {
        seen = thread->latest().world.tick;
    }
    const bool engaged = thread->latest().world.telemetry.starterEngaged;
    thread->stop();
    CHECK(engaged);
}
