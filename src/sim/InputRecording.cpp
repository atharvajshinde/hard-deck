#include "sim/InputRecording.hpp"
#include <cstring>

namespace Sim {

bool InputRecorder::open(const std::string& path, const SimConfig& cfg) {
    close();
    m_file = std::fopen(path.c_str(), "wb");
    if (!m_file) {
        return false;
    }
    std::setvbuf(m_file, m_buffer, _IOFBF, sizeof(m_buffer));
    RecordingHeader h{};
    h.config = cfg;
    if (std::fwrite(&h, sizeof(h), 1, m_file) != 1) {
        close();
        return false;
    }
    m_frames = 0;
    return true;
}

void InputRecorder::write(const PilotInputFrame& frame) noexcept {
    if (m_file && std::fwrite(&frame, sizeof(frame), 1, m_file) == 1) {
        ++m_frames;
    }
}

void InputRecorder::close() noexcept {
    if (m_file) {
        std::fclose(m_file);
        m_file = nullptr;
    }
}

bool InputReplayer::load(const std::string& path) {
    m_frames.clear();
    m_pos = 0;
    m_error.clear();

    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) {
        m_error = "cannot open " + path;
        return false;
    }
    RecordingHeader h{};
    const RecordingHeader expected{};
    bool ok = std::fread(&h, sizeof(h), 1, f) == 1;
    if (!ok) {
        m_error = "truncated header";
    } else if (std::memcmp(h.magic, expected.magic, sizeof(h.magic)) != 0) {
        m_error = "not a Hard Deck recording";
        ok = false;
    } else if (h.version != expected.version || h.frameSize != expected.frameSize ||
               h.configSize != expected.configSize || h.tickRateHz != expected.tickRateHz) {
        m_error = "incompatible recording (version/layout/tick rate mismatch)";
        ok = false;
    }
    if (ok) {
        PilotInputFrame frame{};
        while (std::fread(&frame, sizeof(frame), 1, f) == 1) {
            m_frames.push_back(frame);
        }
        m_header = h;
    }
    std::fclose(f);
    return ok;
}

} // namespace Sim
