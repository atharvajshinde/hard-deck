#pragma once
#include <epoxy/gl.h>
#include <array>

namespace Render {

// GL_TIME_ELAPSED query ring. Results are read a few frames late so the CPU never stalls on the GPU.
class GpuTimer {
public:
    GpuTimer() noexcept = default;
    ~GpuTimer() noexcept;
    GpuTimer(const GpuTimer&) = delete;
    GpuTimer& operator=(const GpuTimer&) = delete;

    [[nodiscard]] bool initialize() noexcept;
    void begin() noexcept;
    void end() noexcept;
    // Most recent completed GPU frame time in milliseconds (0 until the first result lands).
    [[nodiscard]] double lastMs() const noexcept { return m_lastMs; }
    // Exponentially smoothed GPU frame time in milliseconds.
    [[nodiscard]] double smoothedMs() const noexcept { return m_smoothMs; }

private:
    static constexpr int kRing = 4;
    std::array<GLuint, kRing> m_queries{};
    std::array<bool, kRing> m_pending{};
    int m_index{0};
    bool m_ready{false};
    double m_lastMs{0.0};
    double m_smoothMs{0.0};
};

} // namespace Render
