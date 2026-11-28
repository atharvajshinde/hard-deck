#include "audio/SimAudio.hpp"
#include <cmath>
#include <algorithm>
#include <array>

namespace Systems::Audio {

namespace {
constexpr float PI_F = 3.14159265358979323846f;
constexpr float TWO_PI_F = 2.0f * PI_F;
constexpr float SAMPLE_RATE = 48000.0f;
constexpr float INV_SAMPLE_RATE = 1.0f / SAMPLE_RATE;
} // namespace

SimAudio::~SimAudio() noexcept {
    if (m_stream) {
        SDL_DestroyAudioStream(m_stream);
        m_stream = nullptr;
    }
}

bool SimAudio::initialize() noexcept {
    SDL_AudioSpec spec{};
    spec.format = SDL_AUDIO_F32;
    spec.channels = 2;
    spec.freq = static_cast<int>(SAMPLE_RATE);

    m_stream = SDL_OpenAudioDeviceStream(
        SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK,
        &spec,
        audioCallback,
        this
    );

    if (!m_stream) {
        return false;
    }

    return SDL_ResumeAudioStreamDevice(m_stream);
}

void SimAudio::updateTelemetry(const AudioTelemetry& telem) noexcept {
    m_telemBuffer.publish(telem);
}

void SimAudio::triggerGunshot() noexcept {
    m_gunshotPending.store(true, std::memory_order_release);
}

void SDLCALL SimAudio::audioCallback(
    void* userdata,
    SDL_AudioStream* stream,
    int additional_amount,
    [[maybe_unused]] int total_amount
) noexcept {
    auto* self = static_cast<SimAudio*>(userdata);
    if (!self || additional_amount <= 0) {
        return;
    }

    constexpr int CHUNK_FRAMES = 256;
    std::array<float, CHUNK_FRAMES * 2> buffer{};

    // Everything below runs on SDL's audio thread and only touches audio-thread state.
    self->m_telem = self->m_telemBuffer.consume();
    if (self->m_gunshotPending.exchange(false, std::memory_order_acq_rel)) {
        self->m_gunCooldown = 0.06f; // guarantee at least one gunshot cycle
    }

    int bytesRemaining = additional_amount;
    while (bytesRemaining > 0) {
        int framesThisChunk = std::min(CHUNK_FRAMES, static_cast<int>(bytesRemaining / (2 * sizeof(float))));
        if (framesThisChunk <= 0) {
            break;
        }

        const float n2 = std::clamp(self->m_telem.n2_pct, 0.0f, 115.0f);
        const float q = std::max(0.0f, self->m_telem.dynamic_pressure);
        const float g = self->m_telem.g_load;
        const bool hornActive = self->m_telem.stall_horn || (self->m_telem.sigma_stall > 0.35f);
        const bool gunActive = self->m_telem.gun_firing;

        // 1. Turbine Spool Whine Frequencies (Twin-Spool Compressor & Turbine Blade passing)
        const float fTurbine1 = 120.0f + n2 * 22.0f;
        const float fTurbine2 = fTurbine1 * 2.85f;
        const float fTurbine3 = fTurbine1 * 4.65f;
        const float turbineVol = std::clamp(n2 / 100.0f, 0.12f, 1.0f) * 0.22f;

        // 2. Wind Rush Level (Dynamic Pressure)
        const float qNorm = std::clamp(q / 30000.0f, 0.0f, 1.5f);
        const float windVol = std::sqrt(qNorm) * 0.18f;
        const float windCutoff = std::clamp(0.03f + 0.22f * qNorm, 0.03f, 0.45f);

        // 3. High-G Buffet Rumble
        const float excessG = std::max(0.0f, std::abs(g) - 3.2f);
        const float buffetVol = std::min(0.35f, excessG * 0.08f + self->m_telem.sigma_stall * 0.20f);

        for (int i = 0; i < framesThisChunk; ++i) {
            // Turbine whine oscillators
            self->m_turbinePhase1 += TWO_PI_F * fTurbine1 * INV_SAMPLE_RATE;
            if (self->m_turbinePhase1 >= TWO_PI_F) self->m_turbinePhase1 -= TWO_PI_F;

            self->m_turbinePhase2 += TWO_PI_F * fTurbine2 * INV_SAMPLE_RATE;
            if (self->m_turbinePhase2 >= TWO_PI_F) self->m_turbinePhase2 -= TWO_PI_F;

            self->m_turbinePhase3 += TWO_PI_F * fTurbine3 * INV_SAMPLE_RATE;
            if (self->m_turbinePhase3 >= TWO_PI_F) self->m_turbinePhase3 -= TWO_PI_F;

            float turbine = (std::sin(self->m_turbinePhase1) * 0.60f +
                             std::sin(self->m_turbinePhase2) * 0.30f +
                             std::sin(self->m_turbinePhase3) * 0.15f) * turbineVol;

            // Wind rush (filtered noise)
            float noise = self->nextNoise();
            self->m_windFilter += windCutoff * (noise - self->m_windFilter);
            float wind = self->m_windFilter * windVol;

            // High-G Airframe Buffet
            float buffet = 0.0f;
            if (buffetVol > 0.001f) {
                self->m_buffetPhase += TWO_PI_F * 32.0f * INV_SAMPLE_RATE;
                if (self->m_buffetPhase >= TWO_PI_F) self->m_buffetPhase -= TWO_PI_F;
                buffet = (std::sin(self->m_buffetPhase) * 0.7f + self->nextNoise() * 0.3f) * buffetVol;
            }

            // Stall Horn (Pulsed 820 Hz warning buzzer)
            float horn = 0.0f;
            if (hornActive) {
                self->m_hornTimer += INV_SAMPLE_RATE;
                if (self->m_hornTimer >= 0.25f) self->m_hornTimer -= 0.25f;

                if (self->m_hornTimer < 0.16f) { // 160ms on, 90ms off
                    self->m_hornPhase += TWO_PI_F * 820.0f * INV_SAMPLE_RATE;
                    if (self->m_hornPhase >= TWO_PI_F) self->m_hornPhase -= TWO_PI_F;
                    horn = (self->m_hornPhase < PI_F ? 0.20f : -0.20f); // Square wave buzzer
                }
            }

            // 20mm Autocannon Report (16.6 Hz cyclic rate)
            float gun = 0.0f;
            if (gunActive || self->m_gunCooldown > 0.0f) {
                self->m_gunCooldown -= INV_SAMPLE_RATE;
                if (self->m_gunCooldown <= 0.0f && gunActive) {
                    self->m_gunCooldown = 0.060f; // 1000 rounds/min
                }

                float gunPhase = 1.0f - std::clamp(self->m_gunCooldown / 0.060f, 0.0f, 1.0f);
                if (gunPhase < 0.35f) { // Active muzzle blast window
                    float thump = std::sin(gunPhase * TWO_PI_F * 8.0f) * (1.0f - gunPhase * 2.8f);
                    float crack = self->nextNoise() * (1.0f - gunPhase * 2.8f);
                    gun = (thump * 0.45f + crack * 0.35f);
                }
            }

            // Stereo mixdown with subtle binaural width
            float mixedL = turbine * 0.95f + wind * 1.05f + buffet + horn + gun * 1.0f;
            float mixedR = turbine * 1.05f + wind * 0.95f + buffet + horn + gun * 0.95f;

            // Soft-saturation / mastering limiter
            buffer[static_cast<size_t>(i * 2 + 0)] = std::tanh(mixedL * 0.85f);
            buffer[static_cast<size_t>(i * 2 + 1)] = std::tanh(mixedR * 0.85f);
        }

        int chunkBytes = framesThisChunk * static_cast<int>(2 * sizeof(float));
        SDL_PutAudioStreamData(stream, buffer.data(), chunkBytes);
        bytesRemaining -= chunkBytes;
    }
}

} // namespace Systems::Audio
