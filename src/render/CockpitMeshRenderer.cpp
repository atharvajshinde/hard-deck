#include "render/CockpitMeshRenderer.hpp"
#include "render/GlyphAtlas.hpp"
#include "render/ShaderPipeline.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>
#include <array>

namespace Render {

// GLSL sources live in data/shaders/ and are embedded at build time (see ShaderLibrary).

CockpitMeshRenderer::~CockpitMeshRenderer() noexcept {
    if (m_perFrameUBO) {
        glUnmapNamedBuffer(m_perFrameUBO);
        glDeleteBuffers(1, &m_perFrameUBO);
    }
    if (m_instrumentUBO) {
        glUnmapNamedBuffer(m_instrumentUBO);
        glDeleteBuffers(1, &m_instrumentUBO);
    }
    if (m_cockpitVBO) glDeleteBuffers(1, &m_cockpitVBO);
    if (m_cockpitIBO) glDeleteBuffers(1, &m_cockpitIBO);
    if (m_cockpitVAO) glDeleteVertexArrays(1, &m_cockpitVAO);
    if (m_needleVBO) glDeleteBuffers(1, &m_needleVBO);
    if (m_needleIBO) glDeleteBuffers(1, &m_needleIBO);
    if (m_needleVAO) glDeleteVertexArrays(1, &m_needleVAO);
    if (m_combinerVBO) glDeleteBuffers(1, &m_combinerVBO);
    if (m_combinerIBO) glDeleteBuffers(1, &m_combinerIBO);
    if (m_combinerVAO) glDeleteVertexArrays(1, &m_combinerVAO);
    if (m_worldVAO) glDeleteVertexArrays(1, &m_worldVAO);
    if (m_droneVBO) glDeleteBuffers(1, &m_droneVBO);
    if (m_droneIBO) glDeleteBuffers(1, &m_droneIBO);
    if (m_droneVAO) glDeleteVertexArrays(1, &m_droneVAO);
    if (m_tracerVBO) glDeleteBuffers(1, &m_tracerVBO);
    if (m_tracerVAO) glDeleteVertexArrays(1, &m_tracerVAO);
    if (m_particleVBO) glDeleteBuffers(1, &m_particleVBO);
    if (m_particleVAO) glDeleteVertexArrays(1, &m_particleVAO);
    if (m_cockpitProg) glDeleteProgram(m_cockpitProg);
    if (m_needleProg) glDeleteProgram(m_needleProg);
    if (m_combinerProg) glDeleteProgram(m_combinerProg);
    if (m_worldProg) glDeleteProgram(m_worldProg);
    if (m_droneProg) glDeleteProgram(m_droneProg);
    if (m_tracerProg) glDeleteProgram(m_tracerProg);
    if (m_particleProg) glDeleteProgram(m_particleProg);
    if (m_textVBO) glDeleteBuffers(1, &m_textVBO);
    if (m_textVAO) glDeleteVertexArrays(1, &m_textVAO);
    if (m_textProg) glDeleteProgram(m_textProg);
    if (m_fontTexture) glDeleteTextures(1, &m_fontTexture);
}

bool CockpitMeshRenderer::initialize() noexcept {
    m_cockpitProg = ShaderPipeline::createProgram(
        "cockpit.vert", "cockpit.frag"
    );
    m_needleProg = ShaderPipeline::createProgram(
        "needle.vert", "needle.frag"
    );
    m_combinerProg = ShaderPipeline::createProgram(
        "combiner.vert", "combiner.frag"
    );
    m_worldProg = ShaderPipeline::createProgram(
        "world.vert", "world.frag"
    );
    m_droneProg = ShaderPipeline::createProgram(
        "drone.vert", "drone.frag"
    );
    m_tracerProg = ShaderPipeline::createProgram(
        "tracer.vert", "tracer.frag"
    );
    m_particleProg = ShaderPipeline::createProgram(
        "tracer.vert", "tracer.frag"
    );
    m_textProg = ShaderPipeline::createProgram(
        "text.vert", "text.frag"
    );

    if (!m_cockpitProg || !m_needleProg || !m_combinerProg || !m_worldProg || !m_droneProg || !m_tracerProg || !m_particleProg || !m_textProg) {
        return false;
    }

    glUniformBlockBinding(m_textProg, glGetUniformBlockIndex(m_textProg, "PerFrameData"), 0);

    glCreateVertexArrays(1, &m_worldVAO);

    GLbitfield mapFlags = GL_MAP_WRITE_BIT | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT;

    glCreateBuffers(1, &m_perFrameUBO);
    glNamedBufferStorage(m_perFrameUBO, sizeof(PerFrameUBOData), nullptr, mapFlags | GL_DYNAMIC_STORAGE_BIT);
    m_mappedPerFrameUBO = static_cast<PerFrameUBOData*>(
        glMapNamedBufferRange(m_perFrameUBO, 0, sizeof(PerFrameUBOData), mapFlags)
    );
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, m_perFrameUBO);

    if (m_mappedPerFrameUBO) {
        *m_mappedPerFrameUBO = PerFrameUBOData{};
    }

    glCreateBuffers(1, &m_instrumentUBO);
    glNamedBufferStorage(m_instrumentUBO, sizeof(InstrumentTransformUBOData), nullptr, mapFlags | GL_DYNAMIC_STORAGE_BIT);
    m_mappedInstrumentUBO = static_cast<InstrumentTransformUBOData*>(
        glMapNamedBufferRange(m_instrumentUBO, 0, sizeof(InstrumentTransformUBOData), mapFlags)
    );
    glBindBufferBase(GL_UNIFORM_BUFFER, 1, m_instrumentUBO);

    // Dynamic Tracer buffer setup (65536 bytes)
    glCreateVertexArrays(1, &m_tracerVAO);
    glCreateBuffers(1, &m_tracerVBO);
    glNamedBufferStorage(m_tracerVBO, 65536, nullptr, GL_DYNAMIC_STORAGE_BIT);

    glVertexArrayVertexBuffer(m_tracerVAO, 0, m_tracerVBO, 0, 7 * sizeof(float));
    glEnableVertexArrayAttrib(m_tracerVAO, 0);
    glVertexArrayAttribFormat(m_tracerVAO, 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(m_tracerVAO, 0, 0);

    glEnableVertexArrayAttrib(m_tracerVAO, 1);
    glVertexArrayAttribFormat(m_tracerVAO, 1, 4, GL_FLOAT, GL_FALSE, 3 * sizeof(float));
    glVertexArrayAttribBinding(m_tracerVAO, 1, 0);

    // Dynamic Particle buffer setup (65536 bytes)
    glCreateVertexArrays(1, &m_particleVAO);
    glCreateBuffers(1, &m_particleVBO);
    glNamedBufferStorage(m_particleVBO, 65536, nullptr, GL_DYNAMIC_STORAGE_BIT);

    glVertexArrayVertexBuffer(m_particleVAO, 0, m_particleVBO, 0, 7 * sizeof(float));
    glEnableVertexArrayAttrib(m_particleVAO, 0);
    glVertexArrayAttribFormat(m_particleVAO, 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(m_particleVAO, 0, 0);

    glEnableVertexArrayAttrib(m_particleVAO, 1);
    glVertexArrayAttribFormat(m_particleVAO, 1, 4, GL_FLOAT, GL_FALSE, 3 * sizeof(float));
    glVertexArrayAttribBinding(m_particleVAO, 0, 0);

    // Font Texture Atlas setup (512x256 R8)
    glCreateTextures(GL_TEXTURE_2D, 1, &m_fontTexture);
    glTextureStorage2D(m_fontTexture, 1, GL_R8, FONT_ATLAS_WIDTH, FONT_ATLAS_HEIGHT);
    std::vector<uint8_t> r8Pixels(FONT_ATLAS_WIDTH * FONT_ATLAS_HEIGHT, 0);
    for (size_t y = 0; y < FONT_ATLAS_HEIGHT; ++y) {
        size_t glY = (FONT_ATLAS_HEIGHT - 1) - y;
        for (size_t x = 0; x < FONT_ATLAS_WIDTH; ++x) {
            size_t byteIdx = y * (FONT_ATLAS_WIDTH / 8) + (x / 8);
            uint8_t b = FONT_ATLAS_BITMAP[byteIdx];
            bool bitSet = (b & (1 << (7 - (x % 8)))) != 0;
            r8Pixels[glY * FONT_ATLAS_WIDTH + x] = bitSet ? 255 : 0;
        }
    }
    glTextureSubImage2D(m_fontTexture, 0, 0, 0, FONT_ATLAS_WIDTH, FONT_ATLAS_HEIGHT, GL_RED, GL_UNSIGNED_BYTE, r8Pixels.data());
    glTextureParameteri(m_fontTexture, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTextureParameteri(m_fontTexture, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(m_fontTexture, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(m_fontTexture, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    // Dynamic Text VAO & VBO setup (16384 vertices * 40 bytes = 655360 bytes)
    constexpr size_t MAX_TEXT_VERTS = 16384;
    glCreateVertexArrays(1, &m_textVAO);
    glCreateBuffers(1, &m_textVBO);
    glNamedBufferStorage(m_textVBO, MAX_TEXT_VERTS * sizeof(TextVertex), nullptr, GL_DYNAMIC_STORAGE_BIT);

    glVertexArrayVertexBuffer(m_textVAO, 0, m_textVBO, 0, sizeof(TextVertex));

    glEnableVertexArrayAttrib(m_textVAO, 0);
    glVertexArrayAttribFormat(m_textVAO, 0, 3, GL_FLOAT, GL_FALSE, offsetof(TextVertex, px));
    glVertexArrayAttribBinding(m_textVAO, 0, 0);

    glEnableVertexArrayAttrib(m_textVAO, 1);
    glVertexArrayAttribFormat(m_textVAO, 1, 2, GL_FLOAT, GL_FALSE, offsetof(TextVertex, u));
    glVertexArrayAttribBinding(m_textVAO, 1, 0);

    glEnableVertexArrayAttrib(m_textVAO, 2);
    glVertexArrayAttribFormat(m_textVAO, 2, 4, GL_FLOAT, GL_FALSE, offsetof(TextVertex, r));
    glVertexArrayAttribBinding(m_textVAO, 2, 0);

    glEnableVertexArrayAttrib(m_textVAO, 3);
    glVertexArrayAttribFormat(m_textVAO, 3, 1, GL_FLOAT, GL_FALSE, offsetof(TextVertex, mode));
    glVertexArrayAttribBinding(m_textVAO, 3, 0);

    buildProceduralCockpitGeometry();
    buildProceduralDroneGeometry();

    if (!m_hud.initialize(m_fontTexture)) {
        return false;
    }

    return (m_mappedPerFrameUBO != nullptr && m_mappedInstrumentUBO != nullptr);
}

namespace {

constexpr float PANEL_Z = -0.560f;
constexpr float GAUGE_R = 0.040f;   // half-size of a gauge quad (face radius = 0.82 * GAUGE_R)
constexpr float ROW_TOP_Y = -0.020f;
constexpr float ROW_BOT_Y = -0.105f;

// F-16-flavoured layout: standby flight instruments centre-top, engine gauges left, fuel and
// hydraulics right, caution panel centre-bottom (below the standby ADI).
constexpr std::array<GaugeLayout, GAUGE_COUNT> kGauges{{
    {GaugeId::Ftit,       -0.33f, ROW_TOP_Y, "FTIT"},
    {GaugeId::Rpm,        -0.22f, ROW_TOP_Y, "RPM"},
    {GaugeId::Asi,        -0.11f, ROW_TOP_Y, "AIRSPEED"},
    {GaugeId::StandbyAdi,  0.00f, ROW_TOP_Y, "STBY ADI"},
    {GaugeId::Altimeter,   0.11f, ROW_TOP_Y, "ALT"},
    {GaugeId::Vvi,         0.22f, ROW_TOP_Y, "VVI"},
    {GaugeId::Fuel,        0.33f, ROW_TOP_Y, "FUEL"},
    {GaugeId::Elec,       -0.33f, ROW_BOT_Y, "DC VOLTS"},
    {GaugeId::Fan,        -0.22f, ROW_BOT_Y, "FAN N1"},
    {GaugeId::HydA,        0.22f, ROW_BOT_Y, "HYD A"},
    {GaugeId::HydB,        0.33f, ROW_BOT_Y, "HYD B"},
}};

[[nodiscard]] const GaugeLayout& gauge(GaugeId id) noexcept {
    for (const auto& g : kGauges) {
        if (g.id == id) return g;
    }
    return kGauges[0];
}

// Caution panel: 4 x 2 annunciators below the standby ADI.
constexpr float CAUTION_X0 = -0.136f, CAUTION_Y1 = -0.072f;
constexpr float CAUTION_W = 0.064f, CAUTION_H = 0.030f, CAUTION_GAP = 0.0040f;
constexpr int CAUTION_COLS = 4;

} // namespace

void CockpitMeshRenderer::buildProceduralCockpitGeometry() noexcept {
    constexpr size_t MAX_VERTS = 2048;
    constexpr size_t MAX_INDICES = 4096;
    std::array<CockpitVertex, MAX_VERTS> verts{};
    std::array<uint32_t, MAX_INDICES> indices{};
    size_t vCount = 0;
    size_t iCount = 0;

    auto addQuad = [&](Core::Math::Vec3 p0, Core::Math::Vec3 p1, Core::Math::Vec3 p2, Core::Math::Vec3 p3,
                       float metal, float rough, float isGauge, float ao) {
        Core::Math::Vec3 n = (p1 - p0).cross(p2 - p0).normalized();
        uint32_t base = static_cast<uint32_t>(vCount);
        verts[vCount++] = {static_cast<float>(p0.x), static_cast<float>(p0.y), static_cast<float>(p0.z),
                           static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z),
                           0.0f, 0.0f, metal, rough, isGauge, ao};
        verts[vCount++] = {static_cast<float>(p1.x), static_cast<float>(p1.y), static_cast<float>(p1.z),
                           static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z),
                           1.0f, 0.0f, metal, rough, isGauge, ao};
        verts[vCount++] = {static_cast<float>(p2.x), static_cast<float>(p2.y), static_cast<float>(p2.z),
                           static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z),
                           1.0f, 1.0f, metal, rough, isGauge, ao};
        verts[vCount++] = {static_cast<float>(p3.x), static_cast<float>(p3.y), static_cast<float>(p3.z),
                           static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z),
                           0.0f, 1.0f, metal, rough, isGauge, ao};
        indices[iCount++] = base + 0; indices[iCount++] = base + 1; indices[iCount++] = base + 2;
        indices[iCount++] = base + 0; indices[iCount++] = base + 2; indices[iCount++] = base + 3;
    };

    // 1. Main Instrument Panel Backing (lower console)
    addQuad({-0.52, -0.38, -0.56}, { 0.52, -0.38, -0.56}, { 0.52, 0.04, -0.56}, {-0.52, 0.04, -0.56}, 0.2f, 0.75f, 0.0f, 0.90f);

    // 2. Glare-shield coaming brow (low profile, sloping down to panel)
    addQuad({-0.48, 0.04, -0.56}, { 0.48, 0.04, -0.56}, { 0.42, 0.07, -0.40}, {-0.42, 0.07, -0.40}, 0.1f, 0.90f, 0.0f, 0.75f);

    // 3. Padded leather brow lip
    addQuad({-0.42, 0.07, -0.40}, { 0.42, 0.07, -0.40}, { 0.42, 0.05, -0.39}, {-0.42, 0.05, -0.39}, 0.05f, 0.95f, 0.0f, 0.80f);

    // 4. Side consoles and cockpit tub
    addQuad({-0.58, -0.38,  0.35}, {-0.48, -0.38, -0.56}, {-0.44, -0.06, -0.56}, {-0.52, -0.06,  0.35}, 0.25f, 0.70f, 0.0f, 0.85f);
    addQuad({ 0.48, -0.38, -0.56}, { 0.58, -0.38,  0.35}, { 0.52, -0.06,  0.35}, { 0.44, -0.06, -0.56}, 0.25f, 0.70f, 0.0f, 0.85f);

    // 5. Cockpit floor
    addQuad({-0.48, -0.38,  0.35}, { 0.48, -0.38,  0.35}, { 0.48, -0.38, -0.56}, {-0.48, -0.38, -0.56}, 0.3f, 0.80f, 0.0f, 0.70f);

    // 6. Canopy side sill rails (frameless bubble canopy peripheral surround)
    addQuad({-0.52, -0.06,  0.35}, {-0.44, -0.06, -0.56}, {-0.46, -0.02, -0.56}, {-0.54, -0.02,  0.35}, 0.3f, 0.60f, 0.0f, 0.85f);
    addQuad({ 0.44, -0.06, -0.56}, { 0.52, -0.06,  0.35}, { 0.54, -0.02,  0.35}, { 0.46, -0.02, -0.56}, 0.3f, 0.60f, 0.0f, 0.85f);

    // 7. HUD pedestal on the glare shield centreline, and the combiner frame posts.
    addQuad({-0.135, 0.050, -0.430}, { 0.135, 0.050, -0.430}, { 0.135, 0.080, -0.430}, {-0.135, 0.080, -0.430}, 0.35f, 0.55f, 0.0f, 0.90f);
    addQuad({-0.135, 0.080, -0.430}, { 0.135, 0.080, -0.430}, { 0.135, 0.080, -0.470}, {-0.135, 0.080, -0.470}, 0.35f, 0.60f, 0.0f, 0.85f);
    for (double x : {-static_cast<double>(CombinerGeometry::X_HALF) - 0.004, static_cast<double>(CombinerGeometry::X_HALF) + 0.004}) {
        addQuad({x - 0.004, CombinerGeometry::BOTTOM_Y, CombinerGeometry::BOTTOM_Z},
                {x + 0.004, CombinerGeometry::BOTTOM_Y, CombinerGeometry::BOTTOM_Z},
                {x + 0.004, CombinerGeometry::TOP_Y, CombinerGeometry::TOP_Z},
                {x - 0.004, CombinerGeometry::TOP_Y, CombinerGeometry::TOP_Z}, 0.6f, 0.35f, 0.0f, 0.95f);
    }

    // 8. Instrument faces.
    for (const auto& g : kGauges) {
        const double r = GAUGE_R;
        const double cx = g.x, cy = g.y, cz = PANEL_Z + 0.002;
        addQuad({cx - r, cy - r, cz}, {cx + r, cy - r, cz}, {cx + r, cy + r, cz}, {cx - r, cy + r, cz},
                0.15f, 0.35f, static_cast<float>(g.id), 1.0f);
    }

    // 9. Caution panel and lamp housings (dark recessed plates; lamps are drawn in the text pass).
    {
        const double x0 = CAUTION_X0 - 0.006, x1 = -CAUTION_X0 + 0.006;
        const double y1 = CAUTION_Y1 + 0.006, y0 = CAUTION_Y1 - 2.0 * CAUTION_H - CAUTION_GAP - 0.006;
        addQuad({x0, y0, PANEL_Z + 0.001}, {x1, y0, PANEL_Z + 0.001}, {x1, y1, PANEL_Z + 0.001}, {x0, y1, PANEL_Z + 0.001},
                0.1f, 0.9f, 0.0f, 0.55f);
    }

    m_cockpitIndexCount = static_cast<GLsizei>(iCount);

    auto setupVAO = [](GLuint& vao, GLuint& vbo, GLuint& ibo,
                       const CockpitVertex* vData, size_t vNum,
                       const uint32_t* iData, size_t iNum) {
        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &vbo);
        glCreateBuffers(1, &ibo);

        glNamedBufferStorage(vbo, static_cast<GLsizeiptr>(vNum * sizeof(CockpitVertex)), vData, 0);
        glNamedBufferStorage(ibo, static_cast<GLsizeiptr>(iNum * sizeof(uint32_t)), iData, 0);

        glVertexArrayVertexBuffer(vao, 0, vbo, 0, sizeof(CockpitVertex));
        glVertexArrayElementBuffer(vao, ibo);

        glEnableVertexArrayAttrib(vao, 0);
        glVertexArrayAttribFormat(vao, 0, 3, GL_FLOAT, GL_FALSE, offsetof(CockpitVertex, px));
        glVertexArrayAttribBinding(vao, 0, 0);

        glEnableVertexArrayAttrib(vao, 1);
        glVertexArrayAttribFormat(vao, 1, 3, GL_FLOAT, GL_FALSE, offsetof(CockpitVertex, nx));
        glVertexArrayAttribBinding(vao, 1, 0);

        glEnableVertexArrayAttrib(vao, 2);
        glVertexArrayAttribFormat(vao, 2, 2, GL_FLOAT, GL_FALSE, offsetof(CockpitVertex, u));
        glVertexArrayAttribBinding(vao, 2, 0);

        glEnableVertexArrayAttrib(vao, 3);
        glVertexArrayAttribFormat(vao, 3, 4, GL_FLOAT, GL_FALSE, offsetof(CockpitVertex, metallic));
        glVertexArrayAttribBinding(vao, 3, 0);
    };

    setupVAO(m_cockpitVAO, m_cockpitVBO, m_cockpitIBO, verts.data(), vCount, indices.data(), iCount);

    // High-visibility tapered needle geometry
    std::array<CockpitVertex, 6> needleVerts{{
        {-0.0016f, -0.007f, 0.004f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.2f, 0.3f, 1.0f, 1.0f},
        { 0.0016f, -0.007f, 0.004f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.2f, 0.3f, 1.0f, 1.0f},
        { 0.0018f,  0.010f, 0.004f, 0.0f, 0.0f, 1.0f, 1.0f, 0.5f, 0.2f, 0.3f, 1.0f, 1.0f},
        {-0.0018f,  0.010f, 0.004f, 0.0f, 0.0f, 1.0f, 0.0f, 0.5f, 0.2f, 0.3f, 1.0f, 1.0f},
        { 0.0008f,  0.033f, 0.004f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0.2f, 0.3f, 1.0f, 1.0f},
        {-0.0008f,  0.033f, 0.004f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.2f, 0.3f, 1.0f, 1.0f}
    }};
    std::array<uint32_t, 12> needleIdx{
        0, 1, 2, 0, 2, 3,
        3, 2, 4, 3, 4, 5
    };
    m_needleIndexCount = 12;
    setupVAO(m_needleVAO, m_needleVBO, m_needleIBO, needleVerts.data(), needleVerts.size(), needleIdx.data(), needleIdx.size());

    // HUD combiner glass (see CombinerGeometry; the HUD fragment shader masks against the same quad).
    constexpr float CX = CombinerGeometry::X_HALF;
    std::array<CockpitVertex, 4> combinerVerts{{
        {-CX, CombinerGeometry::BOTTOM_Y, CombinerGeometry::BOTTOM_Z, 0.0f, 0.27f, 0.96f, 0.0f, 0.0f, 0.0f, 0.05f, 0.0f, 1.0f},
        { CX, CombinerGeometry::BOTTOM_Y, CombinerGeometry::BOTTOM_Z, 0.0f, 0.27f, 0.96f, 1.0f, 0.0f, 0.0f, 0.05f, 0.0f, 1.0f},
        { CX, CombinerGeometry::TOP_Y,    CombinerGeometry::TOP_Z,    0.0f, 0.27f, 0.96f, 1.0f, 1.0f, 0.0f, 0.05f, 0.0f, 1.0f},
        {-CX, CombinerGeometry::TOP_Y,    CombinerGeometry::TOP_Z,    0.0f, 0.27f, 0.96f, 0.0f, 1.0f, 0.0f, 0.05f, 0.0f, 1.0f}
    }};
    std::array<uint32_t, 6> quadIdx{0, 1, 2, 0, 2, 3};
    m_combinerIndexCount = 6;
    setupVAO(m_combinerVAO, m_combinerVBO, m_combinerIBO, combinerVerts.data(), combinerVerts.size(), quadIdx.data(), quadIdx.size());
}

void CockpitMeshRenderer::buildProceduralDroneGeometry() noexcept {
    struct DroneVertex {
        float px, py, pz;
        float nx, ny, nz;
        float u, v;
    };

    std::vector<DroneVertex> dVerts;
    std::vector<uint32_t> dIndices;

    auto addTri = [&](DroneVertex v0, DroneVertex v1, DroneVertex v2) {
        Core::Math::Vec3 p0{v0.px, v0.py, v0.pz};
        Core::Math::Vec3 p1{v1.px, v1.py, v1.pz};
        Core::Math::Vec3 p2{v2.px, v2.py, v2.pz};
        Core::Math::Vec3 n = (p1 - p0).cross(p2 - p0).normalized();
        v0.nx = v1.nx = v2.nx = static_cast<float>(n.x);
        v0.ny = v1.ny = v2.ny = static_cast<float>(n.y);
        v0.nz = v1.nz = v2.nz = static_cast<float>(n.z);
        uint32_t base = static_cast<uint32_t>(dVerts.size());
        dVerts.push_back(v0);
        dVerts.push_back(v1);
        dVerts.push_back(v2);
        dIndices.push_back(base + 0);
        dIndices.push_back(base + 1);
        dIndices.push_back(base + 2);
    };

    // Nose Cone (Forward is along -Z in camera/cockpit space)
    addTri({0.0f, 0.0f, -4.5f, 0,0,0, 0.5f, 0.5f}, {0.6f, -0.4f, -1.5f, 0,0,0, 1.0f, 0.5f}, {-0.6f, -0.4f, -1.5f, 0,0,0, 0.0f, 0.5f});
    addTri({0.0f, 0.0f, -4.5f, 0,0,0, 0.5f, 0.5f}, {0.0f, 0.6f, -1.5f, 0,0,0, 0.5f, 1.0f}, {0.6f, -0.4f, -1.5f, 0,0,0, 1.0f, 0.5f});
    addTri({0.0f, 0.0f, -4.5f, 0,0,0, 0.5f, 0.5f}, {-0.6f, -0.4f, -1.5f, 0,0,0, 0.0f, 0.5f}, {0.0f, 0.6f, -1.5f, 0,0,0, 0.5f, 1.0f});

    // Fuselage Box
    addTri({-0.6f, -0.4f, -1.5f, 0,0,0, 0,0}, {0.5f, -0.4f, 3.5f, 0,0,0, 0,0}, {0.6f, -0.4f, -1.5f, 0,0,0, 0,0});
    addTri({-0.6f, -0.4f, -1.5f, 0,0,0, 0,0}, {-0.5f, -0.4f, 3.5f, 0,0,0, 0,0}, {0.5f, -0.4f, 3.5f, 0,0,0, 0,0});

    addTri({0.0f, 0.6f, -1.5f, 0,0,0, 0,0}, {0.5f, -0.4f, 3.5f, 0,0,0, 0,0}, {0.6f, -0.4f, -1.5f, 0,0,0, 0,0});
    addTri({0.0f, 0.6f, -1.5f, 0,0,0, 0,0}, {0.0f, 0.5f, 3.5f, 0,0,0, 0,0}, {0.5f, -0.4f, 3.5f, 0,0,0, 0,0});

    addTri({0.0f, 0.6f, -1.5f, 0,0,0, 0,0}, {-0.5f, -0.4f, 3.5f, 0,0,0, 0,0}, {0.0f, 0.5f, 3.5f, 0,0,0, 0,0});
    addTri({0.0f, 0.6f, -1.5f, 0,0,0, 0,0}, {-0.6f, -0.4f, -1.5f, 0,0,0, 0,0}, {-0.5f, -0.4f, 3.5f, 0,0,0, 0,0});

    // Swept Delta Wings (Span ~7.6m) with Day-Glo Red wingtips
    // Left Wing
    addTri({-0.6f, -0.1f, -1.0f, 0,0,0, 0.5f, 0.5f}, {-0.5f, -0.1f, 2.8f, 0,0,0, 0.5f, 0.5f}, {-3.8f, -0.1f, 1.8f, 0,0,0, 0.0f, 0.1f});
    addTri({-0.6f, -0.1f, -1.0f, 0,0,0, 0.5f, 0.5f}, {-3.8f, -0.1f, 1.8f, 0,0,0, 0.0f, 0.1f}, {-0.5f, -0.1f, 2.8f, 0,0,0, 0.5f, 0.5f});

    // Right Wing
    addTri({0.6f, -0.1f, -1.0f, 0,0,0, 0.5f, 0.5f}, {3.8f, -0.1f, 1.8f, 0,0,0, 0.0f, 0.1f}, {0.5f, -0.1f, 2.8f, 0,0,0, 0.5f, 0.5f});
    addTri({0.6f, -0.1f, -1.0f, 0,0,0, 0.5f, 0.5f}, {0.5f, -0.1f, 2.8f, 0,0,0, 0.5f, 0.5f}, {3.8f, -0.1f, 1.8f, 0,0,0, 0.0f, 0.1f});

    // Twin Angled Vertical Stabilizers
    addTri({-0.35f, 0.4f, 1.8f, 0,0,0, 0,0}, {-0.30f, 0.4f, 3.4f, 0,0,0, 0,0}, {-0.65f, 1.6f, 3.2f, 0,0,0, 0,0});
    addTri({0.35f, 0.4f, 1.8f, 0,0,0, 0,0}, {0.65f, 1.6f, 3.2f, 0,0,0, 0,0}, {0.30f, 0.4f, 3.4f, 0,0,0, 0,0});

    // Rear Afterburner Plume Disc (glowing hot exhaust)
    addTri({-0.45f, -0.3f, 3.6f, 0,0,0, 0.95f, 0.0f}, {0.0f, 0.4f, 3.6f, 0,0,0, 0.95f, 0.0f}, {0.45f, -0.3f, 3.6f, 0,0,0, 0.95f, 0.0f});

    m_droneIndexCount = static_cast<GLsizei>(dIndices.size());

    glCreateVertexArrays(1, &m_droneVAO);
    glCreateBuffers(1, &m_droneVBO);
    glCreateBuffers(1, &m_droneIBO);

    glNamedBufferStorage(m_droneVBO, static_cast<GLsizeiptr>(dVerts.size() * sizeof(DroneVertex)), dVerts.data(), 0);
    glNamedBufferStorage(m_droneIBO, static_cast<GLsizeiptr>(dIndices.size() * sizeof(uint32_t)), dIndices.data(), 0);

    glVertexArrayVertexBuffer(m_droneVAO, 0, m_droneVBO, 0, sizeof(DroneVertex));
    glVertexArrayElementBuffer(m_droneVAO, m_droneIBO);

    glEnableVertexArrayAttrib(m_droneVAO, 0);
    glVertexArrayAttribFormat(m_droneVAO, 0, 3, GL_FLOAT, GL_FALSE, offsetof(DroneVertex, px));
    glVertexArrayAttribBinding(m_droneVAO, 0, 0);

    glEnableVertexArrayAttrib(m_droneVAO, 1);
    glVertexArrayAttribFormat(m_droneVAO, 1, 3, GL_FLOAT, GL_FALSE, offsetof(DroneVertex, nx));
    glVertexArrayAttribBinding(m_droneVAO, 1, 0);

    glEnableVertexArrayAttrib(m_droneVAO, 2);
    glVertexArrayAttribFormat(m_droneVAO, 2, 2, GL_FLOAT, GL_FALSE, offsetof(DroneVertex, u));
    glVertexArrayAttribBinding(m_droneVAO, 2, 0);
}

namespace {

template <size_t N>
inline void addBox2D(
    std::array<TextVertex, N>& buf, size_t& vCount,
    float x0, float y0, float x1, float y1,
    float r, float g, float b, float a, float z = 0.999f
) noexcept {
    if (vCount + 6 > N) return;
    buf[vCount++] = {x0, y1, z, -1.0f, -1.0f, r, g, b, a, 1.0f};
    buf[vCount++] = {x0, y0, z, -1.0f, -1.0f, r, g, b, a, 1.0f};
    buf[vCount++] = {x1, y1, z, -1.0f, -1.0f, r, g, b, a, 1.0f};
    buf[vCount++] = {x1, y1, z, -1.0f, -1.0f, r, g, b, a, 1.0f};
    buf[vCount++] = {x0, y0, z, -1.0f, -1.0f, r, g, b, a, 1.0f};
    buf[vCount++] = {x1, y0, z, -1.0f, -1.0f, r, g, b, a, 1.0f};
}

// Screen-space text; capH is the capital height in NDC (y), aspect corrects the width.
template <size_t N>
inline void addText2D(
    std::array<TextVertex, N>& buf, size_t& vCount,
    float startX, float capBottomY, float capH, float aspect,
    std::string_view text,
    float r, float g, float b, float a, float z = 0.999f
) noexcept {
    const float adv = GlyphMetrics::ADVANCE * capH / aspect;
    const float w = GlyphMetrics::WIDTH * capH / aspect;
    const float top = capBottomY + capH + GlyphMetrics::ABOVE_CAP * capH;
    const float bottom = top - GlyphMetrics::HEIGHT * capH;
    float x = startX;
    for (char ch : text) {
        if (vCount + 6 > N) break;
        if (ch != ' ') {
            const GlyphBox gb = GlyphMetrics::box(ch);
            buf[vCount++] = {x, top, z, gb.u0, gb.v0, r, g, b, a, 1.0f};
            buf[vCount++] = {x, bottom, z, gb.u0, gb.v1, r, g, b, a, 1.0f};
            buf[vCount++] = {x + w, top, z, gb.u1, gb.v0, r, g, b, a, 1.0f};
            buf[vCount++] = {x + w, top, z, gb.u1, gb.v0, r, g, b, a, 1.0f};
            buf[vCount++] = {x, bottom, z, gb.u0, gb.v1, r, g, b, a, 1.0f};
            buf[vCount++] = {x + w, bottom, z, gb.u1, gb.v1, r, g, b, a, 1.0f};
        }
        x += adv;
    }
}

// Flat box on a panel plane z = const (cockpit space), drawn with the text program.
template <size_t N>
inline void addBox3D(
    std::array<TextVertex, N>& buf, size_t& vCount,
    float x0, float y0, float x1, float y1, float z,
    float r, float g, float b, float a
) noexcept {
    if (vCount + 6 > N) return;
    buf[vCount++] = {x0, y1, z, -1.0f, -1.0f, r, g, b, a, 0.0f};
    buf[vCount++] = {x0, y0, z, -1.0f, -1.0f, r, g, b, a, 0.0f};
    buf[vCount++] = {x1, y1, z, -1.0f, -1.0f, r, g, b, a, 0.0f};
    buf[vCount++] = {x1, y1, z, -1.0f, -1.0f, r, g, b, a, 0.0f};
    buf[vCount++] = {x0, y0, z, -1.0f, -1.0f, r, g, b, a, 0.0f};
    buf[vCount++] = {x1, y0, z, -1.0f, -1.0f, r, g, b, a, 0.0f};
}

// Text centred on (cx, cy) on a panel plane z = const; capH = capital height (m).
template <size_t N>
inline void addLabel3D(
    std::array<TextVertex, N>& buf, size_t& vCount,
    float cx, float cy, float z, float capH,
    std::string_view text,
    float r, float g, float b, float a
) noexcept {
    const float adv = GlyphMetrics::ADVANCE * capH;
    const float w = GlyphMetrics::WIDTH * capH;
    const float top = cy + 0.5f * capH + GlyphMetrics::ABOVE_CAP * capH;
    const float bottom = top - GlyphMetrics::HEIGHT * capH;
    float x = cx - 0.5f * adv * static_cast<float>(text.size());
    for (char ch : text) {
        if (vCount + 6 > N) break;
        if (ch != ' ') {
            const GlyphBox gb = GlyphMetrics::box(ch);
            buf[vCount++] = {x, top, z, gb.u0, gb.v0, r, g, b, a, 0.0f};
            buf[vCount++] = {x, bottom, z, gb.u0, gb.v1, r, g, b, a, 0.0f};
            buf[vCount++] = {x + w, top, z, gb.u1, gb.v0, r, g, b, a, 0.0f};
            buf[vCount++] = {x + w, top, z, gb.u1, gb.v0, r, g, b, a, 0.0f};
            buf[vCount++] = {x, bottom, z, gb.u0, gb.v1, r, g, b, a, 0.0f};
            buf[vCount++] = {x + w, bottom, z, gb.u1, gb.v1, r, g, b, a, 0.0f};
        }
        x += adv;
    }
}

} // anonymous namespace

void CockpitMeshRenderer::renderCockpitAndInstruments(
    const Core::Math::SimulationState& sim,
    const Systems::Avionics::CockpitPanelSnapshot& panel,
    const Combat::WeaponsRenderSnapshot& weapons,
    const HeadLook& look,
    float aspect,
    const FlightHudTelemetry& hud,
    const Avionics::HudFrame& hudFrame,
    const Avionics::CautionPanel& cautions
) noexcept {
    // Design eye position, above the glare shield; free-look rotates the view about it.
    const Core::Math::Vec3 eye{0.0, 0.22, 0.12};
    const Core::Math::Vec3 camFwd = look.forward();
    const Core::Math::Vec3 camUp = look.up();
    const Core::Math::Vec3 camRight = camFwd.cross(camUp).normalized();
    Core::Math::Mat4f view = Core::Math::Mat4f::lookAt(eye, eye + camFwd, camUp);
    const float fovY = static_cast<float>(FOV_Y_DEG * Core::Math::DEG2RAD);
    Core::Math::Mat4f proj = Core::Math::Mat4f::perspectiveReverseZ(fovY, aspect, 0.05f);

    // Fixed Sun Vector in NED Earth frame (anchored in South-East sky)
    Core::Math::Vec3 sunNED{0.55, 0.40, -0.73};
    sunNED = sunNED.normalized();

    // Sunlight transformed into cockpit body coordinates
    Core::Math::Vec3 sunCockpit = sim.attitude.conjugateRotate(sunNED);

    // Light direction vector L in cockpit OpenGL space (+X=right, +Y=up, -Z=forward)
    Core::Math::Vec3 sunLightGL{
        static_cast<double>(sunCockpit.y),
        static_cast<double>(-sunCockpit.z),
        static_cast<double>(sunCockpit.x)
    };
    sunLightGL = sunLightGL.normalized();

    PerFrameUBOData& ubo = *m_mappedPerFrameUBO;
    ubo.viewProj = proj * view;
    ubo.bodyToWorld = Core::Math::Mat4f::fromQuat(sim.attitude);

    auto set4 = [](float (&dst)[4], const Core::Math::Vec3& v, float w) {
        dst[0] = static_cast<float>(v.x);
        dst[1] = static_cast<float>(v.y);
        dst[2] = static_cast<float>(v.z);
        dst[3] = w;
    };
    set4(ubo.cameraPos, eye, aspect);
    set4(ubo.sunDir, sunLightGL, 0.0f);
    set4(ubo.sunDirNED, sunNED, 0.0f);
    set4(ubo.camRight, camRight, 0.0f);
    set4(ubo.camUp, camUp, 0.0f);
    set4(ubo.camFwd, camFwd, std::tan(0.5f * fovY));
    ubo.standby[0] = panel.horizon_pitch_rad;
    ubo.standby[1] = panel.horizon_roll_rad;

    ubo.backlightColor[0] = 1.0f;
    ubo.backlightColor[1] = 0.65f;
    ubo.backlightColor[2] = 0.28f;
    ubo.backlightColor[3] = std::max(panel.panel_backlight_intensity, 0.70f);

    Core::Math::Vec3 euler = sim.attitude.toEulerAngles();
    ubo.worldParams[0] = static_cast<float>(euler.y); // pitch
    ubo.worldParams[1] = static_cast<float>(euler.x); // roll
    ubo.worldParams[2] = static_cast<float>(euler.z); // yaw
    ubo.worldParams[3] = static_cast<float>(-sim.ned_position.z); // altitude MSL

    ubo.droneParams[0] = weapons.drone.hitFlashTimer;
    ubo.droneParams[1] = weapons.drone.health / 100.0f;
    ubo.droneParams[2] = weapons.drone.isDestroyed ? 1.0f : 0.0f;
    ubo.droneParams[3] = 0.0f;

    ubo.playerPosNED[0] = static_cast<float>(sim.ned_position.x);
    ubo.playerPosNED[1] = static_cast<float>(sim.ned_position.y);
    ubo.playerPosNED[2] = static_cast<float>(sim.ned_position.z);
    ubo.playerPosNED[3] = static_cast<float>(sim.tas);

    // Needle instances (see needle.frag: instance 1 is the yellow Mach pointer).
    // Needle angles come from the second-order needle physics in PhysicalInstruments.
    struct NeedleSlot { GaugeId gauge; int needle; float scale; };
    constexpr std::array<NeedleSlot, 13> kNeedles{{
        {GaugeId::Asi, 0, 0.95f}, {GaugeId::Asi, 1, 0.70f},
        {GaugeId::Altimeter, 2, 0.95f}, {GaugeId::Altimeter, 3, 0.68f}, {GaugeId::Altimeter, 4, 0.45f},
        {GaugeId::Vvi, 5, 0.95f}, {GaugeId::Rpm, 10, 0.95f}, {GaugeId::Ftit, 11, 0.95f},
        {GaugeId::Fuel, 14, 0.95f}, {GaugeId::HydA, 12, 0.95f}, {GaugeId::HydB, 13, 0.95f},
        {GaugeId::Elec, 15, 0.95f}, {GaugeId::Fan, 9, 0.95f},
    }};
    for (std::size_t i = 0; i < kNeedles.size(); ++i) {
        const auto& n = kNeedles[i];
        const GaugeLayout& g = gauge(n.gauge);
        m_mappedInstrumentUBO->matrices[i] = Core::Math::Mat4f::fromTranslationRotationScale(
            g.x, g.y, PANEL_Z + 0.001f * static_cast<float>(i % 3),
            // Needle angles are clockwise-positive; a +z rotation is counter-clockwise.
            -panel.needle_angles_rad[static_cast<std::size_t>(n.needle)], 0.0f, 0.0f, 1.0f,
            n.scale, n.scale, 1.0f);
    }
    const GLsizei needleInstances = static_cast<GLsizei>(kNeedles.size());

    // 1. FIRST DRAW PASS: Opaque Cockpit Shell into Reverse-Z buffer (Early-Z occluder)
    glUseProgram(m_cockpitProg);
    glBindVertexArray(m_cockpitVAO);
    glDrawElements(GL_TRIANGLES, m_cockpitIndexCount, GL_UNSIGNED_INT, nullptr);

    // 2. SECOND DRAW PASS: Physical Instrument Needles (Instanced Draw)
    glUseProgram(m_needleProg);
    glBindVertexArray(m_needleVAO);
    glDrawElementsInstanced(
        GL_TRIANGLES,
        m_needleIndexCount,
        GL_UNSIGNED_INT,
        nullptr,
        needleInstances
    );

    // 3. THIRD DRAW PASS: Outside World (Sky Dome, Atmospheric Horizon, Terrain & Runway)
    glUseProgram(m_worldProg);
    glBindVertexArray(m_worldVAO);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    // 4. FOURTH DRAW PASS: 3D Target Drone with Exact 3D Orientation
    if (!weapons.drone.isDestroyed) {
        Core::Math::Vec3 relNED = weapons.drone.pos - sim.ned_position;
        Core::Math::Vec3 relBody = sim.attitude.conjugateRotate(relNED);

        // Cockpit coordinates (+X=right, +Y=up, -Z=forward)
        Core::Math::Vec3 dronePosCam = eye + Core::Math::Vec3{relBody.y, -relBody.z, -relBody.x};

        // Full 3D orientation transformation:
        Core::Math::Quat qPlayerInv{sim.attitude.w, -sim.attitude.x, -sim.attitude.y, -sim.attitude.z};
        Core::Math::Quat qRel = qPlayerInv * weapons.drone.attitude;

        // Convert drone body axes into cockpit axes
        Core::Math::Vec3 dFwdBody = qRel.rotate(Core::Math::Vec3{1.0, 0.0, 0.0});
        Core::Math::Vec3 dRightBody = qRel.rotate(Core::Math::Vec3{0.0, 1.0, 0.0});
        Core::Math::Vec3 dDownBody = qRel.rotate(Core::Math::Vec3{0.0, 0.0, 1.0});

        Core::Math::Vec3 dRightCam{ dRightBody.y, -dRightBody.z, -dRightBody.x };
        Core::Math::Vec3 dUpCam{   -dDownBody.y,   dDownBody.z,   dDownBody.x };
        Core::Math::Vec3 dFwdCam{   dFwdBody.y,   -dFwdBody.z,   -dFwdBody.x };

        Core::Math::Mat4f droneModel = Core::Math::Mat4f::identity();
        droneModel.m[0] = static_cast<float>(dRightCam.x);
        droneModel.m[1] = static_cast<float>(dRightCam.y);
        droneModel.m[2] = static_cast<float>(dRightCam.z);

        droneModel.m[4] = static_cast<float>(dUpCam.x);
        droneModel.m[5] = static_cast<float>(dUpCam.y);
        droneModel.m[6] = static_cast<float>(dUpCam.z);

        droneModel.m[8]  = static_cast<float>(-dFwdCam.x);
        droneModel.m[9]  = static_cast<float>(-dFwdCam.y);
        droneModel.m[10] = static_cast<float>(-dFwdCam.z);

        droneModel.m[12] = static_cast<float>(dronePosCam.x);
        droneModel.m[13] = static_cast<float>(dronePosCam.y);
        droneModel.m[14] = static_cast<float>(dronePosCam.z);

        glUseProgram(m_droneProg);
        GLint locModel = glGetUniformLocation(m_droneProg, "uDroneModel");
        if (locModel >= 0) {
            glUniformMatrix4fv(locModel, 1, GL_FALSE, droneModel.m.data());
        }
        glBindVertexArray(m_droneVAO);
        glDrawElements(GL_TRIANGLES, m_droneIndexCount, GL_UNSIGNED_INT, nullptr);
    }

    // 5. FIFTH DRAW PASS: 20mm Tracer Rounds (Glowing Additive Billboard Streaks, Zero Heap Allocation)
    if (weapons.activeTracerCount > 0) {
        std::array<float, Combat::MAX_TRACERS * 6 * 7> tracerVertData;
        size_t vIdx = 0;

        for (size_t i = 0; i < weapons.activeTracerCount && (vIdx + 42) <= tracerVertData.size(); ++i) {
            const auto& t = weapons.tracers[i];
            Core::Math::Vec3 headNED{t.px, t.py, t.pz};
            Core::Math::Vec3 velNED{t.vx, t.vy, t.vz};
            double speed = velNED.length();
            if (speed < 1.0) speed = 1000.0;
            Core::Math::Vec3 tailNED = headNED - (velNED / speed) * 5.5;

            Core::Math::Vec3 headBody = sim.attitude.conjugateRotate(headNED - sim.ned_position);
            Core::Math::Vec3 tailBody = sim.attitude.conjugateRotate(tailNED - sim.ned_position);

            Core::Math::Vec3 headCam = eye + Core::Math::Vec3{headBody.y, -headBody.z, -headBody.x};
            Core::Math::Vec3 tailCam = eye + Core::Math::Vec3{tailBody.y, -tailBody.z, -tailBody.x};

            Core::Math::Vec3 streakDir = (headCam - tailCam).normalized();
            Core::Math::Vec3 viewDir = (headCam - eye).normalized();
            Core::Math::Vec3 side = streakDir.cross(viewDir).normalized() * 0.35;

            Core::Math::Vec3 v0 = headCam + side;
            Core::Math::Vec3 v1 = headCam - side;
            Core::Math::Vec3 v2 = tailCam - side;
            Core::Math::Vec3 v3 = tailCam + side;

            auto pushV = [&](const Core::Math::Vec3& p, float r, float g, float b, float a) {
                tracerVertData[vIdx++] = static_cast<float>(p.x);
                tracerVertData[vIdx++] = static_cast<float>(p.y);
                tracerVertData[vIdx++] = static_cast<float>(p.z);
                tracerVertData[vIdx++] = r;
                tracerVertData[vIdx++] = g;
                tracerVertData[vIdx++] = b;
                tracerVertData[vIdx++] = a;
            };

            // Triangle 1: v0, v1, v2
            pushV(v0, 1.0f, 1.0f, 0.90f, 1.0f);
            pushV(v1, 1.0f, 1.0f, 0.90f, 1.0f);
            pushV(v2, 1.0f, 0.35f, 0.05f, 0.85f);

            // Triangle 2: v0, v2, v3
            pushV(v0, 1.0f, 1.0f, 0.90f, 1.0f);
            pushV(v2, 1.0f, 0.35f, 0.05f, 0.85f);
            pushV(v3, 1.0f, 0.35f, 0.05f, 0.85f);
        }

        if (vIdx > 0) {
            glNamedBufferSubData(
                m_tracerVBO, 0,
                static_cast<GLsizeiptr>(vIdx * sizeof(float)),
                tracerVertData.data()
            );

            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE);
            glDepthMask(GL_FALSE);
            glDisable(GL_CULL_FACE);

            glUseProgram(m_tracerProg);
            glBindVertexArray(m_tracerVAO);
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vIdx / 7));

            glEnable(GL_CULL_FACE);
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }

    // 5b. Explosion Fireball & Spark Particles
    if (weapons.activeParticleCount > 0) {
        std::array<float, Combat::MAX_EXPLOSION_PARTICLES * 6 * 7> particleVertData;
        size_t pIdx = 0;

        for (size_t i = 0; i < weapons.activeParticleCount && (pIdx + 42) <= particleVertData.size(); ++i) {
            const auto& p = weapons.particles[i];
            Core::Math::Vec3 posNED{p.px, p.py, p.pz};
            Core::Math::Vec3 posBody = sim.attitude.conjugateRotate(posNED - sim.ned_position);
            Core::Math::Vec3 posCam = eye + Core::Math::Vec3{posBody.y, -posBody.z, -posBody.x};

            float s = p.scale;
            float a = p.alpha;
            float r = 1.0f;
            float g = 0.55f * a + 0.25f;
            float b = 0.08f * a;

            // Camera-facing quad billboard
            Core::Math::Vec3 v0 = posCam + Core::Math::Vec3{-s, -s, 0.0};
            Core::Math::Vec3 v1 = posCam + Core::Math::Vec3{ s, -s, 0.0};
            Core::Math::Vec3 v2 = posCam + Core::Math::Vec3{ s,  s, 0.0};
            Core::Math::Vec3 v3 = posCam + Core::Math::Vec3{-s,  s, 0.0};

            auto pushP = [&](const Core::Math::Vec3& pt) {
                particleVertData[pIdx++] = static_cast<float>(pt.x);
                particleVertData[pIdx++] = static_cast<float>(pt.y);
                particleVertData[pIdx++] = static_cast<float>(pt.z);
                particleVertData[pIdx++] = r;
                particleVertData[pIdx++] = g;
                particleVertData[pIdx++] = b;
                particleVertData[pIdx++] = a;
            };

            pushP(v0); pushP(v1); pushP(v2);
            pushP(v0); pushP(v2); pushP(v3);
        }

        if (pIdx > 0) {
            glNamedBufferSubData(
                m_particleVBO, 0,
                static_cast<GLsizeiptr>(pIdx * sizeof(float)),
                particleVertData.data()
            );

            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE);
            glDepthMask(GL_FALSE);
            glDisable(GL_CULL_FACE);

            glUseProgram(m_particleProg);
            glBindVertexArray(m_particleVAO);
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(pIdx / 7));

            glEnable(GL_CULL_FACE);
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }

    // 6. HUD combiner glass, then the collimated HUD symbology (additive, masked to the glass).
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glUseProgram(m_combinerProg);
    glBindVertexArray(m_combinerVAO);
    glDrawElements(GL_TRIANGLES, m_combinerIndexCount, GL_UNSIGNED_INT, nullptr);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    // HUD power: symbol brightness follows the DC bus (dark below ~18 V, full above 24 V).
    const float hudBrightness = std::clamp((panel.sight_filament_voltage - 18.0f) / 6.0f, 0.0f, 1.0f);
    m_hud.draw(hudFrame, eye, hudBrightness);

    // 7. Panel placards, digital readouts, annunciator lamps (3D) and the key help strip (2D).
    constexpr size_t MAX_TEXT_VERTS = 16384;
    static std::array<TextVertex, MAX_TEXT_VERTS> s_textVerts;
    size_t vCountTotal = 0;

    const float labelZ = PANEL_Z + 0.0035f;
    char valBuf[32];
    auto gaugeText = [&](GaugeId id, const char* value) {
        const GaugeLayout& g = gauge(id);
        addLabel3D(s_textVerts, vCountTotal, g.x, g.y + 0.0135f, labelZ, 0.0036f, g.label, 0.92f, 0.92f, 0.88f, 0.95f);
        if (value) {
            addLabel3D(s_textVerts, vCountTotal, g.x, g.y - 0.0150f, labelZ, 0.0040f, value, 0.45f, 1.0f, 0.70f, 1.0f);
        }
    };
    const auto& ro = hudFrame.readouts;
    std::snprintf(valBuf, sizeof(valBuf), "%3.0f", static_cast<double>(hud.egtC));      gaugeText(GaugeId::Ftit, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%3.0f%%", static_cast<double>(hud.n2Pct));   gaugeText(GaugeId::Rpm, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%3.0f", ro.casKt);                            gaugeText(GaugeId::Asi, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%5.0f", ro.baroAltFt);                        gaugeText(GaugeId::Altimeter, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%+5.0f", ro.vviFpm);                          gaugeText(GaugeId::Vvi, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.0fLB", static_cast<double>(hud.fuelKg) * 2.20462); gaugeText(GaugeId::Fuel, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.1f", static_cast<double>(hud.dcVolts));   gaugeText(GaugeId::Elec, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%3.0f%%", static_cast<double>(hud.n1Pct));   gaugeText(GaugeId::Fan, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.0f", static_cast<double>(hud.hydAPsi));   gaugeText(GaugeId::HydA, valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.0f", static_cast<double>(hud.hydBPsi));   gaugeText(GaugeId::HydB, valBuf);

    // Annunciator lamp: lit = bright lens with dark legend, unlit = dim lens with faint legend.
    const float lampZ = PANEL_Z + 0.0030f;
    auto lamp = [&](float x0, float y0, float x1, float y1, std::string_view line1, std::string_view line2,
                    bool lit, float lr, float lg, float lb) {
        if (lit) {
            addBox3D(s_textVerts, vCountTotal, x0, y0, x1, y1, lampZ, lr, lg, lb, 1.0f);
        } else {
            addBox3D(s_textVerts, vCountTotal, x0, y0, x1, y1, lampZ, lr * 0.12f, lg * 0.12f, lb * 0.12f + 0.02f, 1.0f);
        }
        const float tr = lit ? 0.10f : lr * 0.38f, tg = lit ? 0.07f : lg * 0.38f, tb = lit ? 0.03f : lb * 0.38f;
        const float cx = 0.5f * (x0 + x1), cy = 0.5f * (y0 + y1);
        const float cap = 0.0052f;
        if (line2.empty()) {
            addLabel3D(s_textVerts, vCountTotal, cx, cy, lampZ + 0.0005f, cap, line1, tr, tg, tb, 1.0f);
        } else {
            addLabel3D(s_textVerts, vCountTotal, cx, cy + 0.0048f, lampZ + 0.0005f, cap, line1, tr, tg, tb, 1.0f);
            addLabel3D(s_textVerts, vCountTotal, cx, cy - 0.0048f, lampZ + 0.0005f, cap, line2, tr, tg, tb, 1.0f);
        }
    };
    constexpr float AMBER_R = 1.0f, AMBER_G = 0.66f, AMBER_B = 0.08f;
    constexpr float RED_R = 1.0f, RED_G = 0.10f, RED_B = 0.06f;
    for (std::size_t i = 0; i < Avionics::CAUTION_COUNT; ++i) {
        const auto c = static_cast<Avionics::Caution>(i);
        const int col = static_cast<int>(i) % CAUTION_COLS;
        const int row = static_cast<int>(i) / CAUTION_COLS;
        const float x0 = CAUTION_X0 + static_cast<float>(col) * (CAUTION_W + CAUTION_GAP);
        const float y1 = CAUTION_Y1 - static_cast<float>(row) * (CAUTION_H + CAUTION_GAP);
        lamp(x0, y1 - CAUTION_H, x0 + CAUTION_W, y1, Avionics::cautionLabel(c), {}, cautions.caution(c),
             AMBER_R, AMBER_G, AMBER_B);
    }
    lamp(-0.475f, ROW_TOP_Y - 0.018f, -0.405f, ROW_TOP_Y + 0.018f, "MASTER", "CAUTION",
         cautions.masterCaution(), AMBER_R, AMBER_G, AMBER_B);
    // WARN plus the individual warning lights stacked above it (the side console hides y < -0.06).
    lamp(0.405f, ROW_TOP_Y - 0.018f, 0.475f, ROW_TOP_Y + 0.018f, "WARN", {}, cautions.anyWarning(),
         RED_R, RED_G, RED_B);
    for (std::size_t i = 0; i < Avionics::WARNING_COUNT; ++i) {
        const auto w = static_cast<Avionics::Warning>(i);
        const float y0 = ROW_TOP_Y + 0.020f + static_cast<float>(i) * 0.019f;
        lamp(0.405f, y0, 0.475f, y0 + 0.016f, Avionics::warningLabel(w), {}, cautions.warning(w),
             RED_R, RED_G, RED_B);
    }

    const size_t vCount3D = vCountTotal;

    if (hud.showHelp) {
        const float capH = 0.022f;
        addBox2D(s_textVerts, vCountTotal, -1.0f, 0.955f, 1.0f, 1.0f, 0.02f, 0.03f, 0.04f, 0.70f);
        addText2D(s_textVerts, vCountTotal, -0.985f, 0.967f, capH, aspect,
                  "MOUSE STEER | TAB FREE-LOOK (MMB HOLD) | V CENTRE VIEW | WHEEL/ARROWS THROTTLE | "
                  "SPACE/LMB FIRE | F SAS | Z/RMB AUTO-LVL | M RESET CAUTION | H HIDE HELP",
                  0.80f, 0.86f, 0.92f, 0.90f);
    }
    const size_t vCount2D = vCountTotal - vCount3D;

    if (vCountTotal > 0) {
        glNamedBufferSubData(
            m_textVBO, 0,
            static_cast<GLsizeiptr>(vCountTotal * sizeof(TextVertex)),
            s_textVerts.data()
        );

        glBindTextureUnit(0, m_fontTexture);
        glUseProgram(m_textProg);
        glBindVertexArray(m_textVAO);

        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDisable(GL_CULL_FACE);

        if (vCount3D > 0) {
            glEnable(GL_DEPTH_TEST);
            glDepthFunc(GL_GREATER);
            glDepthMask(GL_FALSE);
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vCount3D));
        }
        if (vCount2D > 0) {
            glDisable(GL_DEPTH_TEST);
            glDrawArrays(GL_TRIANGLES, static_cast<GLsizei>(vCount3D), static_cast<GLsizei>(vCount2D));
        }

        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glEnable(GL_CULL_FACE);
        glDisable(GL_BLEND);
    }
}

} // namespace Render
