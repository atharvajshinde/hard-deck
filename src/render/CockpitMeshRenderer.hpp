#pragma once
#include "core/MathTypes.hpp"
#include "systems/PhysicalInstruments.hpp"
#include "render/OpticalReflectorSight.hpp"
#include "render/FontAtlasData.hpp"
#include "combat/WeaponsSystem.hpp"
#include <epoxy/gl.h>
#include <array>
#include <string_view>

namespace Render {

struct TextVertex {
    float px, py, pz;
    float u, v;
    float r, g, b, a;
    float mode; // 0.0 = 3D (cockpit space), 1.0 = 2D (screen space NDC)
};

struct FlightHudTelemetry {
    bool sasActive{true};
    bool autoLevelActive{false};
    bool showHud{true};
    float throttlePct{75.0f};
    float stickPitch{0.0f};
    float stickRoll{0.0f};
    float rudder{0.0f};
    float pitchTrim{0.0f};
    float n1Pct{82.0f};
    float n2Pct{78.0f};
    float egtC{640.0f};
    float fuelKg{2450.0f};
    float hydAPsi{3000.0f};
    float hydBPsi{3000.0f};
    float dcVolts{28.4f};
};

struct CockpitVertex {
    float px, py, pz;
    float nx, ny, nz;
    float u, v;
    float metallic, roughness, emissionMask, ao;
};

struct alignas(16) PerFrameUBOData {
    Core::Math::Mat4f viewProj{};                              // 64 bytes (offset 0)
    Core::Math::Mat4f bodyToWorld{};                           // 64 bytes (offset 64)
    float cameraPos[4]{0.0f, 0.24f, 0.15f, 1.0f};             // 16 bytes (offset 128)
    float sunDir[4]{0.35f, 0.82f, 0.45f, 0.0f};               // 16 bytes (offset 144) - sun in cockpit/body frame
    float backlightColor[4]{1.0f, 0.58f, 0.22f, 0.85f};       // 16 bytes (offset 160)
    float lensApertureCenter[4]{0.0f, 0.085f, -0.470f, 0.095f};// 16 bytes (offset 176)
    float boresightDir[4]{0.0f, -0.012f, -1.0f, 1000.0f};     // 16 bytes (offset 192)
    float filamentColor[4]{1.0f, 0.78f, 0.35f, 1.0f};         // 16 bytes (offset 208)
    float worldParams[4]{0.0f, 0.0f, 0.0f, 0.0f};             // 16 bytes (offset 224)
    float sunDirNED[4]{0.55f, 0.40f, -0.73f, 0.0f};           // 16 bytes (offset 240) - sun in fixed NED Earth frame
    float droneParams[4]{0.0f, 0.0f, 0.0f, 0.0f};             // 16 bytes (offset 256) - hit flash, health, etc.
    float playerPosNED[4]{0.0f, 0.0f, 0.0f, 0.0f};            // 16 bytes (offset 272) - player X_North, Y_East, Z_Down, speed
};

struct alignas(64) InstrumentTransformUBOData {
    std::array<Core::Math::Mat4f, Systems::Avionics::MAX_COCKPIT_NEEDLES + 16> matrices{};
};

class CockpitMeshRenderer {
public:
    CockpitMeshRenderer() noexcept = default;
    ~CockpitMeshRenderer() noexcept;

    CockpitMeshRenderer(const CockpitMeshRenderer&) = delete;
    CockpitMeshRenderer& operator=(const CockpitMeshRenderer&) = delete;

    [[nodiscard]] bool initialize() noexcept;

    void renderCockpitAndInstruments(
        const Core::Math::SimulationState& sim,
        const Systems::Avionics::CockpitPanelSnapshot& panel,
        const Combat::WeaponsRenderSnapshot& weapons,
        const Core::Math::Vec3& pilotHeadOffset,
        float aspect,
        const FlightHudTelemetry& hud = {}
    ) noexcept;

private:
    void buildProceduralCockpitGeometry() noexcept;
    void buildProceduralDroneGeometry() noexcept;

    GLuint m_cockpitVAO{0};
    GLuint m_cockpitVBO{0};
    GLuint m_cockpitIBO{0};
    GLsizei m_cockpitIndexCount{0};

    GLuint m_needleVAO{0};
    GLuint m_needleVBO{0};
    GLuint m_needleIBO{0};
    GLsizei m_needleIndexCount{0};

    GLuint m_sightVAO{0};
    GLuint m_sightVBO{0};
    GLuint m_sightIBO{0};
    GLsizei m_sightIndexCount{0};

    GLuint m_worldVAO{0};

    // Drone 3D geometry
    GLuint m_droneVAO{0};
    GLuint m_droneVBO{0};
    GLuint m_droneIBO{0};
    GLsizei m_droneIndexCount{0};

    // Dynamic Tracer & Particle stream buffers
    GLuint m_tracerVAO{0};
    GLuint m_tracerVBO{0};

    GLuint m_particleVAO{0};
    GLuint m_particleVBO{0};

    GLuint m_perFrameUBO{0};
    PerFrameUBOData* m_mappedPerFrameUBO{nullptr};

    GLuint m_instrumentUBO{0};
    InstrumentTransformUBOData* m_mappedInstrumentUBO{nullptr};

    GLuint m_cockpitProg{0};
    GLuint m_needleProg{0};
    GLuint m_sightProg{0};
    GLuint m_worldProg{0};
    GLuint m_droneProg{0};
    GLuint m_tracerProg{0};
    GLuint m_particleProg{0};
    GLuint m_textProg{0};

    GLuint m_textVAO{0};
    GLuint m_textVBO{0};
    GLuint m_fontTexture{0};

    std::array<Core::Math::Vec3, Systems::Avionics::MAX_COCKPIT_NEEDLES> m_dialCenters{};
};

} // namespace Render