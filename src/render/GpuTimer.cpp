#include "render/GpuTimer.hpp"

namespace Render {

GpuTimer::~GpuTimer() noexcept {
    if (m_ready) glDeleteQueries(kRing, m_queries.data());
}

bool GpuTimer::initialize() noexcept {
    glGenQueries(kRing, m_queries.data());
    m_pending.fill(false);
    m_ready = true;
    return true;
}

void GpuTimer::begin() noexcept {
    if (!m_ready) return;
    // Collect the oldest outstanding result (the slot we are about to reuse).
    if (m_pending[m_index]) {
        GLint available = 0;
        glGetQueryObjectiv(m_queries[m_index], GL_QUERY_RESULT_AVAILABLE, &available);
        if (available) {
            GLuint64 ns = 0;
            glGetQueryObjectui64v(m_queries[m_index], GL_QUERY_RESULT, &ns);
            m_lastMs = static_cast<double>(ns) * 1e-6;
            m_smoothMs = (m_smoothMs == 0.0) ? m_lastMs : m_smoothMs + 0.05 * (m_lastMs - m_smoothMs);
        }
        m_pending[m_index] = false;
    }
    glBeginQuery(GL_TIME_ELAPSED, m_queries[m_index]);
}

void GpuTimer::end() noexcept {
    if (!m_ready) return;
    glEndQuery(GL_TIME_ELAPSED);
    m_pending[m_index] = true;
    m_index = (m_index + 1) % kRing;
}

} // namespace Render
