#pragma once
#include "core/RingBuffer.hpp"
#include "sim/InputRecording.hpp"
#include "sim/InputScript.hpp"
#include "sim/PilotInputFrame.hpp"
#include "sim/SimWorld.hpp"
#include <atomic>
#include <thread>

namespace Sim {

// Picks the frame for each tick (replay, or live input + script), records it, steps the world.
// Shared by the real-time thread and headless mode so both run exactly the same code.
class TickDriver {
public:
    TickDriver(SimWorld& world, InputRecorder* recorder, InputReplayer* replayer, InputScript script) noexcept
        : m_world(world), m_recorder(recorder), m_replayer(replayer), m_script(script) {}

    // Returns false (without stepping) once a replay has run out of frames.
    bool tick(const PilotInputFrame& live) noexcept;
    [[nodiscard]] bool replaying() const noexcept { return m_replayer != nullptr; }

private:
    SimWorld& m_world;
    InputRecorder* m_recorder;
    InputReplayer* m_replayer;
    InputScript m_script;
};

struct TimedSnapshot {
    WorldSnapshot world{};
    double wallTime{0.0}; // CLOCK_MONOTONIC seconds when published (render-side timing only)
};

// The single fixed-rate 120 Hz simulation thread. The render thread talks to it only through
// submitInput()/pressEdge() and the snapshot TripleBuffer; it never touches SimWorld.
class SimThread {
public:
    explicit SimThread(TickDriver& driver, SimWorld& world) noexcept : m_driver(driver), m_world(world) {}
    SimThread(const SimThread&) = delete;
    SimThread& operator=(const SimThread&) = delete;
    ~SimThread() { stop(); }

    void start(bool pinToCore0);
    void stop() noexcept;

    // Render thread: latest continuous input (held bits included). Latest value wins.
    void submitInput(const PilotInputFrame& frame) noexcept { m_input.publish(frame); }
    // Render thread: one-shot edge bits; each press reaches exactly one tick.
    void pressEdge(uint32_t edgeBits) noexcept {
        m_edges.fetch_or(edgeBits & Buttons::EdgeMask, std::memory_order_relaxed);
    }

    // Render thread (single consumer)
    [[nodiscard]] const TimedSnapshot& latest() noexcept { return m_out.consume(); }
    [[nodiscard]] bool replayFinished() const noexcept { return m_replayDone.load(std::memory_order_relaxed); }

    [[nodiscard]] static double monotonicSeconds() noexcept;

private:
    void run(bool pin) noexcept;

    TickDriver& m_driver;
    SimWorld& m_world;
    std::thread m_thread{};
    Core::TripleBuffer<PilotInputFrame> m_input{};
    Core::TripleBuffer<TimedSnapshot> m_out{};
    TimedSnapshot m_scratch{};
    alignas(64) std::atomic<uint32_t> m_edges{0};
    alignas(64) std::atomic<bool> m_running{false};
    alignas(64) std::atomic<bool> m_replayDone{false};
};

} // namespace Sim
