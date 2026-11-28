#pragma once
#include <atomic>
#include <array>
#include <cstdint>
#include <cstddef>
#include <algorithm>
#include "core/MathTypes.hpp"

namespace Core {

/**
 * Lock-Free Cache-Aligned Triple Buffer for Wait-Free Inter-Thread State Transfer.
 * Guarantees zero allocation and zero mutex contention between 240 Hz Physics,
 * 60 Hz Systems, and Variable Refresh Rate Render threads.
 */
template <typename T>
class alignas(64) TripleBuffer {
public:
    TripleBuffer() noexcept {
        m_buffers[0] = T{};
        m_buffers[1] = T{};
        m_buffers[2] = T{};
    }

    TripleBuffer(const TripleBuffer&) = delete;
    TripleBuffer& operator=(const TripleBuffer&) = delete;

    // Producer writes into the current back buffer and atomically swaps with the middle buffer
    void publish(const T& state) noexcept {
        m_buffers[m_writeIdx] = state;
        uint8_t prevMiddle = m_sharedState.exchange(
            static_cast<uint8_t>(m_writeIdx | DIRTY_BIT),
            std::memory_order_acq_rel
        );
        m_writeIdx = static_cast<uint8_t>(prevMiddle & INDEX_MASK);
    }

    // Consumer acquires the latest published buffer if dirty, returning a const reference
    [[nodiscard]] const T& consume() noexcept {
        uint8_t currentShared = m_sharedState.load(std::memory_order_acquire);
        if (currentShared & DIRTY_BIT) {
            uint8_t prevShared = m_sharedState.exchange(
                m_readIdx,
                std::memory_order_acq_rel
            );
            m_readIdx = static_cast<uint8_t>(prevShared & INDEX_MASK);
        }
        return m_buffers[m_readIdx];
    }

private:
    static constexpr uint8_t INDEX_MASK = 0x03;
    static constexpr uint8_t DIRTY_BIT  = 0x80;

    struct alignas(64) AlignedSlot {
        T data{};
        AlignedSlot& operator=(const T& rhs) noexcept { data = rhs; return *this; }
        operator const T&() const noexcept { return data; }
    };

    std::array<AlignedSlot, 3> m_buffers{};
    alignas(64) std::atomic<uint8_t> m_sharedState{1};
    alignas(64) uint8_t m_writeIdx{0};
    alignas(64) uint8_t m_readIdx{2};
};

/**
 * Dual-Snapshot Interpolator for smooth VSync rendering between 240 Hz physics frames.
 */
template <typename StateT>
class alignas(64) StateInterpolator {
public:
    void pushSnapshot(const StateT& latest) noexcept {
        if (m_curr.sim_time <= 1e-7) {
            m_prev = latest;
            m_curr = latest;
            return;
        }
        if (latest.sim_time > m_curr.sim_time) {
            m_prev = m_curr;
            m_curr = latest;
        }
    }

    [[nodiscard]] StateT interpolate(double renderTime) const noexcept {
        double dt = m_curr.sim_time - m_prev.sim_time;
        if (dt <= 1e-7) {
            return m_curr;
        }
        double alpha = std::clamp((renderTime - m_prev.sim_time) / dt, 0.0, 1.0);
        StateT out = m_curr;
        out.body_velocity    = Math::Vec3::lerp(m_prev.body_velocity, m_curr.body_velocity, alpha);
        out.angular_velocity = Math::Vec3::lerp(m_prev.angular_velocity, m_curr.angular_velocity, alpha);
        out.ned_position     = Math::Vec3::lerp(m_prev.ned_position, m_curr.ned_position, alpha);
        out.accelerations    = Math::Vec3::lerp(m_prev.accelerations, m_curr.accelerations, alpha);
        out.attitude         = Math::Quat::nlerp(m_prev.attitude, m_curr.attitude, alpha);
        out.alpha            = m_prev.alpha + alpha * (m_curr.alpha - m_prev.alpha);
        out.beta             = m_prev.beta + alpha * (m_curr.beta - m_prev.beta);
        out.tas              = m_prev.tas + alpha * (m_curr.tas - m_prev.tas);
        out.mach             = m_prev.mach + alpha * (m_curr.mach - m_prev.mach);
        out.g_load           = m_prev.g_load + alpha * (m_curr.g_load - m_prev.g_load);
        return out;
    }

private:
    StateT m_prev{};
    StateT m_curr{};
};

} // namespace Core
