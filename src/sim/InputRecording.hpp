#pragma once
#include "sim/PilotInputFrame.hpp"
#include "sim/SimConfig.hpp"
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace Sim {

// .hdrec layout (little-endian host order; native-only format):
//   RecordingHeader, then PilotInputFrame[frameCount] until EOF.
struct RecordingHeader {
    char magic[8]{'H', 'D', 'R', 'E', 'C', '0', '0', '1'};
    uint32_t version{1};
    uint32_t frameSize{static_cast<uint32_t>(sizeof(PilotInputFrame))};
    uint32_t configSize{static_cast<uint32_t>(sizeof(SimConfig))};
    uint32_t tickRateHz{static_cast<uint32_t>(SIM_RATE_HZ)};
    SimConfig config{};
};

// Appends one frame per tick. No heap allocation after open(): stdio uses a fixed member buffer.
class InputRecorder {
public:
    InputRecorder() = default;
    InputRecorder(const InputRecorder&) = delete;
    InputRecorder& operator=(const InputRecorder&) = delete;
    ~InputRecorder() { close(); }

    bool open(const std::string& path, const SimConfig& cfg);
    void write(const PilotInputFrame& frame) noexcept;
    void close() noexcept;
    [[nodiscard]] bool isOpen() const noexcept { return m_file != nullptr; }
    [[nodiscard]] uint64_t framesWritten() const noexcept { return m_frames; }

private:
    std::FILE* m_file{nullptr};
    uint64_t m_frames{0};
    char m_buffer[1 << 16]{};
};

// Loads a whole recording up front; next() is allocation-free.
class InputReplayer {
public:
    // Returns false and sets error() on I/O failure or a header mismatch.
    bool load(const std::string& path);

    [[nodiscard]] const SimConfig& config() const noexcept { return m_header.config; }
    [[nodiscard]] size_t frameCount() const noexcept { return m_frames.size(); }
    [[nodiscard]] bool finished() const noexcept { return m_pos >= m_frames.size(); }
    [[nodiscard]] const PilotInputFrame& next() noexcept { return m_frames[m_pos++]; }
    [[nodiscard]] const std::string& error() const noexcept { return m_error; }

private:
    RecordingHeader m_header{};
    std::vector<PilotInputFrame> m_frames{};
    size_t m_pos{0};
    std::string m_error{};
};

} // namespace Sim
