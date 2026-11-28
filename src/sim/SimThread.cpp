#include "sim/SimThread.hpp"
#include <pthread.h>
#include <sched.h>
#include <time.h>

namespace Sim {

bool TickDriver::tick(const PilotInputFrame& live) noexcept {
    PilotInputFrame frame{};
    if (m_replayer) {
        if (m_replayer->finished()) {
            return false;
        }
        frame = m_replayer->next();
    } else {
        frame = live;
        applyInputScript(m_script, m_world.tick(), frame);
    }
    if (m_recorder) {
        m_recorder->write(frame);
    }
    m_world.step(frame);
    return true;
}

double SimThread::monotonicSeconds() noexcept {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

void SimThread::start(bool pinToCore0) {
    if (m_running.exchange(true)) {
        return;
    }
    // Publish the initial state so the renderer has something before the first tick.
    m_world.fillSnapshot(m_scratch.world);
    m_scratch.wallTime = monotonicSeconds();
    m_out.publish(m_scratch);
    m_thread = std::thread([this, pinToCore0] { run(pinToCore0); });
}

void SimThread::stop() noexcept {
    m_running.store(false, std::memory_order_relaxed);
    if (m_thread.joinable()) {
        m_thread.join();
    }
}

void SimThread::run(bool pin) noexcept {
    pthread_t self = pthread_self();
    pthread_setname_np(self, "SimCore120Hz");
    if (pin) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(0, &set);
        pthread_setaffinity_np(self, sizeof(set), &set);
    }

    struct timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    while (m_running.load(std::memory_order_relaxed)) {
        PilotInputFrame live = m_input.consume();
        live.buttons = (live.buttons & Buttons::HeldMask) |
                       m_edges.exchange(0, std::memory_order_relaxed);
        if (m_driver.tick(live)) {
            m_world.fillSnapshot(m_scratch.world);
            m_scratch.wallTime = monotonicSeconds();
            m_out.publish(m_scratch);
        } else {
            m_replayDone.store(true, std::memory_order_relaxed);
        }

        next.tv_nsec += SIM_STEP_NS;
        while (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec += 1;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
    }
}

} // namespace Sim
