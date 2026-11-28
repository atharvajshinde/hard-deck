#pragma once
#include "core/RingBuffer.hpp"
#include <SDL3/SDL.h>
#include <atomic>
#include <cstdint>

namespace Systems::Audio {

struct alignas(64) AudioTelemetry {
    float n2_pct{78.0f};
    float dynamic_pressure{15000.0f};
    float sigma_stall{0.0f};
    bool stall_horn{false};
    bool gun_firing{false};
    bool master_caution{false};
    float g_load{1.0f};
};

class SimAudio {
public:
    SimAudio() noexcept = default;
    ~SimAudio() noexcept;

    SimAudio(const SimAudio&) = delete;
    SimAudio& operator=(const SimAudio&) = delete;

    [[nodiscard]] bool initialize() noexcept;
    void updateTelemetry(const AudioTelemetry& telem) noexcept;
    void triggerGunshot() noexcept;

private:
    static void SDLCALL audioCallback(void* userdata, SDL_AudioStream* stream, int additional_amount, int total_amount) noexcept;

    SDL_AudioStream* m_stream{nullptr};
    // Written by the game thread, read by SDL's audio thread: never share a plain struct.
    Core::TripleBuffer<AudioTelemetry> m_telemBuffer{};
    std::atomic<bool> m_gunshotPending{false};
    AudioTelemetry m_telem{}; // audio-thread-local copy, refreshed once per callback

    // Synthesis phase accumulators
    float m_turbinePhase1{0.0f};
    float m_turbinePhase2{0.0f};
    float m_turbinePhase3{0.0f};
    float m_hornPhase{0.0f};
    float m_hornTimer{0.0f};
    float m_buffetPhase{0.0f};
    float m_windFilter{0.0f};
    float m_gunCooldown{0.0f};
    uint32_t m_noiseSeed{0x12345678};

    [[nodiscard]] float nextNoise() noexcept {
        m_noiseSeed = m_noiseSeed * 1664525u + 1013904223u;
        return (static_cast<float>(m_noiseSeed & 0x00FFFFFF) / 8388608.0f) - 1.0f;
    }
};

} // namespace Systems::Audio

