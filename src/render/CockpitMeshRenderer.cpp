#include "render/CockpitMeshRenderer.hpp"
#include "render/ShaderPipeline.hpp"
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
    if (m_sightVBO) glDeleteBuffers(1, &m_sightVBO);
    if (m_sightIBO) glDeleteBuffers(1, &m_sightIBO);
    if (m_sightVAO) glDeleteVertexArrays(1, &m_sightVAO);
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
    if (m_sightProg) glDeleteProgram(m_sightProg);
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
    m_sightProg = ShaderPipeline::createProgram(
        "sight.vert", "sight.frag"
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

    if (!m_cockpitProg || !m_needleProg || !m_sightProg || !m_worldProg || !m_droneProg || !m_tracerProg || !m_particleProg || !m_textProg) {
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

    return (m_mappedPerFrameUBO != nullptr && m_mappedInstrumentUBO != nullptr);
}

void CockpitMeshRenderer::buildProceduralCockpitGeometry() noexcept {
    // 32 Instruments arranged in the lower console (4 rows x 8 columns)
    // Centered well below the forward view so the pilot has a panoramic view of the sky & horizon
    for (size_t i = 0; i < Systems::Avionics::MAX_COCKPIT_NEEDLES; ++i) {
        size_t row = i / 8;
        size_t col = i % 8;
        double cx = -0.315 + static_cast<double>(col) * 0.090;
        double cy = -0.020 - static_cast<double>(row) * 0.082;
        double cz = -0.550;
        m_dialCenters[i] = Core::Math::Vec3{cx, cy, cz};
    }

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

    // 7. Reflector Sight Pedestal on glare shield centerline
    addQuad({-0.070, 0.050, -0.440}, { 0.070, 0.050, -0.440}, { 0.070, 0.110, -0.440}, {-0.070, 0.110, -0.440}, 0.35f, 0.55f, 0.0f, 0.95f);

    // 8. 32 Individual Gauge Faces
    for (size_t i = 0; i < Systems::Avionics::MAX_COCKPIT_NEEDLES; ++i) {
        Core::Math::Vec3 c = m_dialCenters[i];
        double r = 0.038;
        float gaugeTag = static_cast<float>(i + 1);
        addQuad({c.x - r, c.y - r, c.z + 0.002},
                {c.x + r, c.y - r, c.z + 0.002},
                {c.x + r, c.y + r, c.z + 0.002},
                {c.x - r, c.y + r, c.z + 0.002},
                0.15f, 0.35f, gaugeTag, 1.0f);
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

    // Optical Reflector Sight Glass: Mounted on top of glare shield, centered at eye level
    std::array<CockpitVertex, 4> sightVerts{{
        {-0.080f, 0.110f, -0.435f, 0.0f, 0.707f, 0.707f, 0.0f, 0.0f, 0.0f, 0.05f, 1.0f, 1.0f},
        { 0.080f, 0.110f, -0.435f, 0.0f, 0.707f, 0.707f, 1.0f, 0.0f, 0.0f, 0.05f, 1.0f, 1.0f},
        { 0.080f, 0.270f, -0.505f, 0.0f, 0.707f, 0.707f, 1.0f, 1.0f, 0.0f, 0.05f, 1.0f, 1.0f},
        {-0.080f, 0.270f, -0.505f, 0.0f, 0.707f, 0.707f, 0.0f, 1.0f, 0.0f, 0.05f, 1.0f, 1.0f}
    }};
    std::array<uint32_t, 6> quadIdx{0, 1, 2, 0, 2, 3};
    m_sightIndexCount = 6;
    setupVAO(m_sightVAO, m_sightVBO, m_sightIBO, sightVerts.data(), sightVerts.size(), quadIdx.data(), quadIdx.size());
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

inline void getGlyphUV(char c, float& u0, float& v0, float& u1, float& v1) noexcept {
    int idx = static_cast<int>(c) - 32;
    if (idx < 0 || idx >= 96) idx = 0;
    int col = idx % 16;
    int row = idx / 16;
    float gx = static_cast<float>(col * 32);
    float gy = static_cast<float>(row * 36);

    u0 = gx / 512.0f;
    u1 = (gx + 32.0f) / 512.0f;
    v0 = (256.0f - gy) / 256.0f;
    v1 = (256.0f - (gy + 36.0f)) / 256.0f;
}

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

template <size_t N>
inline void addText2D(
    std::array<TextVertex, N>& buf, size_t& vCount,
    float startX, float startY, float charW, float charH,
    std::string_view text,
    float r, float g, float b, float a, float z = 0.999f
) noexcept {
    float curX = startX;
    for (char ch : text) {
        if (vCount + 6 > N) break;
        if (ch == ' ') {
            curX += charW;
            continue;
        }
        float u0, v0, u1, v1;
        getGlyphUV(ch, u0, v0, u1, v1);
        float x0 = curX;
        float x1 = curX + charW;
        float y0 = startY;
        float y1 = startY + charH;

        buf[vCount++] = {x0, y1, z, u0, v0, r, g, b, a, 1.0f};
        buf[vCount++] = {x0, y0, z, u0, v1, r, g, b, a, 1.0f};
        buf[vCount++] = {x1, y1, z, u1, v0, r, g, b, a, 1.0f};

        buf[vCount++] = {x1, y1, z, u1, v0, r, g, b, a, 1.0f};
        buf[vCount++] = {x0, y0, z, u0, v1, r, g, b, a, 1.0f};
        buf[vCount++] = {x1, y0, z, u1, v1, r, g, b, a, 1.0f};

        curX += charW;
    }
}

template <size_t N>
inline void addText3D(
    std::array<TextVertex, N>& buf, size_t& vCount,
    const Core::Math::Vec3& origin,
    const Core::Math::Vec3& rightDir,
    const Core::Math::Vec3& upDir,
    float charW, float charH,
    std::string_view text,
    float r, float g, float b, float a
) noexcept {
    for (size_t i = 0; i < text.size(); ++i) {
        char ch = text[i];
        if (vCount + 6 > N) break;
        if (ch == ' ') continue;
        float u0, v0, u1, v1;
        getGlyphUV(ch, u0, v0, u1, v1);

        Core::Math::Vec3 p0 = origin + rightDir * (static_cast<double>(i) * charW) + upDir * charH;
        Core::Math::Vec3 p1 = origin + rightDir * (static_cast<double>(i + 1) * charW) + upDir * charH;
        Core::Math::Vec3 p2 = origin + rightDir * (static_cast<double>(i + 1) * charW);
        Core::Math::Vec3 p3 = origin + rightDir * (static_cast<double>(i) * charW);

        buf[vCount++] = {static_cast<float>(p0.x), static_cast<float>(p0.y), static_cast<float>(p0.z), u0, v0, r, g, b, a, 0.0f};
        buf[vCount++] = {static_cast<float>(p3.x), static_cast<float>(p3.y), static_cast<float>(p3.z), u0, v1, r, g, b, a, 0.0f};
        buf[vCount++] = {static_cast<float>(p1.x), static_cast<float>(p1.y), static_cast<float>(p1.z), u1, v0, r, g, b, a, 0.0f};

        buf[vCount++] = {static_cast<float>(p1.x), static_cast<float>(p1.y), static_cast<float>(p1.z), u1, v0, r, g, b, a, 0.0f};
        buf[vCount++] = {static_cast<float>(p3.x), static_cast<float>(p3.y), static_cast<float>(p3.z), u0, v1, r, g, b, a, 0.0f};
        buf[vCount++] = {static_cast<float>(p2.x), static_cast<float>(p2.y), static_cast<float>(p2.z), u1, v1, r, g, b, a, 0.0f};
    }
}

} // anonymous namespace

void CockpitMeshRenderer::renderCockpitAndInstruments(
    const Core::Math::SimulationState& sim,
    const Systems::Avionics::CockpitPanelSnapshot& panel,
    const Combat::WeaponsRenderSnapshot& weapons,
    const Core::Math::Vec3& pilotHeadOffset,
    float aspect,
    const FlightHudTelemetry& hud
) noexcept {
    // Combat Fighter Eye Position: Elevated above the glare shield for expansive forward visibility
    Core::Math::Vec3 eye = Core::Math::Vec3{0.0, 0.22, 0.12} + pilotHeadOffset;
    Core::Math::Vec3 target = eye + Core::Math::Vec3{0.0, -0.04, -1.0};
    Core::Math::Mat4f view = Core::Math::Mat4f::lookAt(eye, target, Core::Math::Vec3{0.0, 1.0, 0.0});
    Core::Math::Mat4f proj = Core::Math::Mat4f::perspectiveReverseZ(
        static_cast<float>(55.0 * Core::Math::DEG2RAD), aspect, 0.05f
    );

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

    // Update persistent mapped PerFrame UBO
    m_mappedPerFrameUBO->viewProj = proj * view;
    m_mappedPerFrameUBO->bodyToWorld = Core::Math::Mat4f::fromQuat(sim.attitude);

    m_mappedPerFrameUBO->cameraPos[0] = static_cast<float>(eye.x);
    m_mappedPerFrameUBO->cameraPos[1] = static_cast<float>(eye.y);
    m_mappedPerFrameUBO->cameraPos[2] = static_cast<float>(eye.z);
    m_mappedPerFrameUBO->cameraPos[3] = aspect;

    m_mappedPerFrameUBO->sunDir[0] = static_cast<float>(sunLightGL.x);
    m_mappedPerFrameUBO->sunDir[1] = static_cast<float>(sunLightGL.y);
    m_mappedPerFrameUBO->sunDir[2] = static_cast<float>(sunLightGL.z);
    m_mappedPerFrameUBO->sunDir[3] = 0.0f;

    m_mappedPerFrameUBO->sunDirNED[0] = static_cast<float>(sunNED.x);
    m_mappedPerFrameUBO->sunDirNED[1] = static_cast<float>(sunNED.y);
    m_mappedPerFrameUBO->sunDirNED[2] = static_cast<float>(sunNED.z);
    m_mappedPerFrameUBO->sunDirNED[3] = 0.0f;

    m_mappedPerFrameUBO->backlightColor[0] = 1.0f;
    m_mappedPerFrameUBO->backlightColor[1] = 0.65f;
    m_mappedPerFrameUBO->backlightColor[2] = 0.28f;
    m_mappedPerFrameUBO->backlightColor[3] = std::max(panel.panel_backlight_intensity, 0.70f);

    auto sight = OpticalReflectorSight::computeSightState(sim, panel.sight_filament_voltage, 0.95f);
    std::memcpy(m_mappedPerFrameUBO->lensApertureCenter, sight.lensApertureCenter, sizeof(float) * 4);
    std::memcpy(m_mappedPerFrameUBO->boresightDir, sight.boresightDir, sizeof(float) * 4);
    std::memcpy(m_mappedPerFrameUBO->filamentColor, sight.filamentColor, sizeof(float) * 4);

    Core::Math::Vec3 euler = sim.attitude.toEulerAngles();
    m_mappedPerFrameUBO->worldParams[0] = static_cast<float>(euler.y); // pitch
    m_mappedPerFrameUBO->worldParams[1] = static_cast<float>(euler.x); // roll
    m_mappedPerFrameUBO->worldParams[2] = static_cast<float>(euler.z); // yaw
    m_mappedPerFrameUBO->worldParams[3] = static_cast<float>(-sim.ned_position.z); // altitude MSL

    m_mappedPerFrameUBO->droneParams[0] = weapons.drone.hitFlashTimer;
    m_mappedPerFrameUBO->droneParams[1] = weapons.drone.health / 100.0f;
    m_mappedPerFrameUBO->droneParams[2] = weapons.drone.isDestroyed ? 1.0f : 0.0f;
    m_mappedPerFrameUBO->droneParams[3] = 0.0f;

    m_mappedPerFrameUBO->playerPosNED[0] = static_cast<float>(sim.ned_position.x);
    m_mappedPerFrameUBO->playerPosNED[1] = static_cast<float>(sim.ned_position.y);
    m_mappedPerFrameUBO->playerPosNED[2] = static_cast<float>(sim.ned_position.z);
    m_mappedPerFrameUBO->playerPosNED[3] = static_cast<float>(sim.tas);

    // Distribute physical needles correctly across dial centers:
    // Dial 0: Airspeed & Mach (needles 0 and 1)
    {
        const auto& c = m_dialCenters[0];
        m_mappedInstrumentUBO->matrices[0] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[0], 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f
        );
        m_mappedInstrumentUBO->matrices[1] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z + 0.001),
            -panel.needle_angles_rad[1], 0.0f, 0.0f, 1.0f, 0.72f, 0.72f, 1.0f
        );
    }

    // Dial 1: 3-pointer Altimeter (needles 2, 3, 4)
    {
        const auto& c = m_dialCenters[1];
        m_mappedInstrumentUBO->matrices[2] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[2], 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f
        );
        m_mappedInstrumentUBO->matrices[3] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z + 0.001),
            -panel.needle_angles_rad[3], 0.0f, 0.0f, 1.0f, 0.70f, 0.70f, 1.0f
        );
        m_mappedInstrumentUBO->matrices[4] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z + 0.002),
            -panel.needle_angles_rad[4], 0.0f, 0.0f, 1.0f, 0.45f, 0.45f, 1.0f
        );
    }

    // Dial 2: ATTITUDE INDICATOR (Artificial Horizon Ball, no needles here)
    m_mappedInstrumentUBO->matrices[5] = Core::Math::Mat4f::fromTranslationRotationScale(
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f
    );

    // Dial 3: Vertical Speed Indicator (needle 5)
    {
        const auto& c = m_dialCenters[3];
        m_mappedInstrumentUBO->matrices[6] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[5], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 4: Turn & Slip (needle 6)
    {
        const auto& c = m_dialCenters[4];
        m_mappedInstrumentUBO->matrices[7] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[6], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 5: Compass Heading (needle 18)
    {
        const auto& c = m_dialCenters[5];
        m_mappedInstrumentUBO->matrices[8] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[18], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 6: Tachometer N1 & N2 (needles 9, 10)
    {
        const auto& c = m_dialCenters[6];
        m_mappedInstrumentUBO->matrices[9] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[9], 0.0f, 0.0f, 1.0f, 0.95f, 0.95f, 1.0f
        );
        m_mappedInstrumentUBO->matrices[10] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z + 0.001),
            -panel.needle_angles_rad[10], 0.0f, 0.0f, 1.0f, 0.75f, 0.75f, 1.0f
        );
    }

    // Dial 7: EGT (needle 11)
    {
        const auto& c = m_dialCenters[7];
        m_mappedInstrumentUBO->matrices[11] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[11], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 8: Accelerometer / G-Meter (needle 8)
    {
        const auto& c = m_dialCenters[8];
        m_mappedInstrumentUBO->matrices[12] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[8], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 9: AoA (needle 7)
    {
        const auto& c = m_dialCenters[9];
        m_mappedInstrumentUBO->matrices[13] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[7], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 10 & 11: Hydraulic System A and B (needles 12, 13)
    {
        const auto& c10 = m_dialCenters[10];
        m_mappedInstrumentUBO->matrices[14] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c10.x), static_cast<float>(c10.y), static_cast<float>(c10.z),
            -panel.needle_angles_rad[12], 0.0f, 0.0f, 1.0f
        );
        const auto& c11 = m_dialCenters[11];
        m_mappedInstrumentUBO->matrices[15] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c11.x), static_cast<float>(c11.y), static_cast<float>(c11.z),
            -panel.needle_angles_rad[13], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 12: Fuel Quantity (needle 14)
    {
        const auto& c = m_dialCenters[12];
        m_mappedInstrumentUBO->matrices[16] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[14], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 13 & 14: Voltmeters (needles 15, 16)
    {
        const auto& c13 = m_dialCenters[13];
        m_mappedInstrumentUBO->matrices[17] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c13.x), static_cast<float>(c13.y), static_cast<float>(c13.z),
            -panel.needle_angles_rad[15], 0.0f, 0.0f, 1.0f
        );
        const auto& c14 = m_dialCenters[14];
        m_mappedInstrumentUBO->matrices[18] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c14.x), static_cast<float>(c14.y), static_cast<float>(c14.z),
            -panel.needle_angles_rad[16], 0.0f, 0.0f, 1.0f
        );
    }

    // Dial 15: Suction (needle 17)
    {
        const auto& c = m_dialCenters[15];
        m_mappedInstrumentUBO->matrices[19] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[17], 0.0f, 0.0f, 1.0f
        );
    }

    // Remaining dials 16-31
    for (size_t i = 16; i < Systems::Avionics::MAX_COCKPIT_NEEDLES; ++i) {
        const auto& c = m_dialCenters[i];
        m_mappedInstrumentUBO->matrices[4 + i] = Core::Math::Mat4f::fromTranslationRotationScale(
            static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
            -panel.needle_angles_rad[i], 0.0f, 0.0f, 1.0f
        );
    }

    // Inclinometer Slip Ball instance at Dial 4
    {
        const auto& c = m_dialCenters[4];
        float ballX = static_cast<float>(c.x) + panel.slip_ball_offset_norm * 0.016f;
        float ballY = static_cast<float>(c.y) - 0.018f;
        float ballZ = static_cast<float>(c.z) + 0.003f;
        m_mappedInstrumentUBO->matrices[32] = Core::Math::Mat4f::fromTranslationRotationScale(
            ballX, ballY, ballZ, 0.0f, 0.0f, 0.0f, 1.0f, 0.22f, 0.22f, 0.22f
        );
    }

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
        static_cast<GLsizei>(Systems::Avionics::MAX_COCKPIT_NEEDLES + 1)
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

    // 6. SIXTH DRAW PASS: Semi-reflective Optical Gun Sight
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);

    glUseProgram(m_sightProg);
    glBindVertexArray(m_sightVAO);
    glDrawElements(GL_TRIANGLES, m_sightIndexCount, GL_UNSIGNED_INT, nullptr);

    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    // 7. SEVENTH & EIGHTH DRAW PASS: 3D Cockpit Placards & 2D Tactical Avionics HUD Overlay
    constexpr size_t MAX_TEXT_VERTS = 16384;
    static std::array<TextVertex, MAX_TEXT_VERTS> s_textVerts;
    size_t vCountTotal = 0;
    size_t vCount3D = 0;
    size_t vCount2D = 0;

    // --- Part A: 3D Text in Cockpit Space (Mode 0.0) ---
    // 1. Tactical HUD Text Collimated on the Reflector Sight Glass (Z ~ -0.470)
    double tasKnots = sim.tas * 1.943844;
    double machVal  = sim.mach;
    double altFt    = -sim.ned_position.z * 3.28084;
    euler = sim.attitude.toEulerAngles();
    double hdgDeg   = std::fmod(euler.z * Core::Math::RAD2DEG + 360.0, 360.0);
    double pitchDeg = euler.y * Core::Math::RAD2DEG;
    double rollDeg  = euler.x * Core::Math::RAD2DEG;

    Core::Math::Vec3 vNED = sim.attitude.rotate(sim.body_velocity);
    double vviFpm = -vNED.z * 196.85; // m/s to ft/min
    double gLoad = sim.g_load;
    double alphaDeg = sim.alpha * Core::Math::RAD2DEG;
    double betaDeg = sim.beta * Core::Math::RAD2DEG;

    char strBuf[64];
    Core::Math::Vec3 rightDir{1.0, 0.0, 0.0};
    Core::Math::Vec3 upGlass{0.0, 0.915, -0.403}; // Unit vector up tilted sight glass

    // Speed on left side of sight reticle
    std::snprintf(strBuf, sizeof(strBuf), "SPD %3.0f", tasKnots);
    addText3D(s_textVerts, vCountTotal, {-0.068, 0.188, -0.470}, rightDir, upGlass, 0.0042f, 0.0055f, strBuf, 0.25f, 1.0f, 0.40f, 0.95f);

    // Altitude on right side of sight reticle
    std::snprintf(strBuf, sizeof(strBuf), "ALT %4.0f", altFt);
    addText3D(s_textVerts, vCountTotal, {0.022, 0.188, -0.470}, rightDir, upGlass, 0.0042f, 0.0055f, strBuf, 0.25f, 1.0f, 0.40f, 0.95f);

    // Heading top of reticle
    std::snprintf(strBuf, sizeof(strBuf), "HDG %03.0f", hdgDeg);
    addText3D(s_textVerts, vCountTotal, {-0.026, 0.245, -0.495}, rightDir, upGlass, 0.0042f, 0.0055f, strBuf, 0.25f, 1.0f, 0.40f, 0.95f);

    // G-load and Ammo bottom of reticle
    std::snprintf(strBuf, sizeof(strBuf), "G%3.1f  %3dRDS", gLoad, weapons.ammoRemaining);
    addText3D(s_textVerts, vCountTotal, {-0.048, 0.138, -0.448}, rightDir, upGlass, 0.0042f, 0.0055f, strBuf, 0.25f, 1.0f, 0.40f, 0.95f);

    // Target drone distance
    double tgtDist = (weapons.drone.pos - sim.ned_position).length();
    if (!weapons.drone.isDestroyed) {
        std::snprintf(strBuf, sizeof(strBuf), "TGT %4.0fM", tgtDist);
        addText3D(s_textVerts, vCountTotal, {-0.032, 0.122, -0.440}, rightDir, upGlass, 0.0040f, 0.0050f, strBuf, 1.0f, 0.35f, 0.20f, 0.95f);
    } else {
        addText3D(s_textVerts, vCountTotal, {-0.038, 0.122, -0.440}, rightDir, upGlass, 0.0040f, 0.0050f, "DESTROYED", 1.0f, 0.85f, 0.10f, 0.95f);
    }

    // Flight mode on sight glass
    if (hud.autoLevelActive) {
        addText3D(s_textVerts, vCountTotal, {-0.024, 0.228, -0.487}, rightDir, upGlass, 0.0038f, 0.0048f, "AUTO-LVL", 0.3f, 0.9f, 1.0f, 0.95f);
    } else if (hud.sasActive) {
        addText3D(s_textVerts, vCountTotal, {-0.015, 0.228, -0.487}, rightDir, upGlass, 0.0038f, 0.0048f, "SAS", 0.25f, 1.0f, 0.40f, 0.85f);
    } else {
        addText3D(s_textVerts, vCountTotal, {-0.015, 0.228, -0.487}, rightDir, upGlass, 0.0038f, 0.0048f, "RAW", 1.0f, 0.65f, 0.15f, 0.85f);
    }

    // 2. 3D Engraved Nameplates & Numeric Readouts on Physical Cockpit Instruments (4x8 Panel)
    Core::Math::Vec3 upPanel{0.0, 1.0, 0.0};

    auto formatDial = [&](size_t idx, const char* name, const char* valStr) {
        if (idx >= m_dialCenters.size()) return;
        const auto& c = m_dialCenters[idx];
        float cz = static_cast<float>(c.z) + 0.003f;

        // Label above center: inside the gauge dial face
        size_t lenName = std::strlen(name);
        float wName = 0.0038f;
        float hName = 0.0048f;
        float xName = static_cast<float>(c.x) - (lenName * wName * 0.5f);
        float yName = static_cast<float>(c.y) + 0.016f;
        addText3D(s_textVerts, vCountTotal, {xName, yName, cz}, rightDir, upPanel, wName, hName, name, 0.95f, 0.95f, 0.90f, 0.95f);

        // Numeric value below center
        size_t lenVal = std::strlen(valStr);
        float wVal = 0.0042f;
        float hVal = 0.0055f;
        float xVal = static_cast<float>(c.x) - (lenVal * wVal * 0.5f);
        float yVal = static_cast<float>(c.y) - 0.022f;
        addText3D(s_textVerts, vCountTotal, {xVal, yVal, cz}, rightDir, upPanel, wVal, hVal, valStr, 0.40f, 1.0f, 0.75f, 1.0f);
    };

    char valBuf[32];
    // Row 0
    std::snprintf(valBuf, sizeof(valBuf), "%3.0fKTS", tasKnots); formatDial(0, "AIRSPEED", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "M%4.2f", machVal);   formatDial(1, "MACH NO", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%5.0fFT", altFt);    formatDial(2, "ALTIMETER", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "P%+02.0f R%+02.0f", pitchDeg, rollDeg); formatDial(3, "HORIZON", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%+4.0fFPM", vviFpm); formatDial(4, "VERT SPD", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%+3.1fDEG", betaDeg);formatDial(5, "TURN/SLIP", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%03.0fDEG", hdgDeg); formatDial(6, "HEADING", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%3.1f G", gLoad);    formatDial(7, "G-METER", valBuf);

    // Row 1
    std::snprintf(valBuf, sizeof(valBuf), "%2.0f%%", hud.n1Pct); formatDial(8, "RPM N1", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%2.0f%%", hud.n2Pct); formatDial(9, "RPM N2", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%3.0f*C", hud.egtC);  formatDial(10, "EGT TEMP", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.0fPSI", hud.hydAPsi); formatDial(11, "HYD A", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.0fPSI", hud.hydBPsi); formatDial(12, "HYD B", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.0fKG", hud.fuelKg);   formatDial(13, "FUEL QTY", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "%4.1fV", hud.dcVolts);   formatDial(14, "DC VOLTS", valBuf);
    std::snprintf(valBuf, sizeof(valBuf), "115V");                  formatDial(15, "AC VOLTS", valBuf);

    // Row 2
    formatDial(16, "SUCTION", "4.8IN");
    formatDial(17, "CABIN ALT", "8000FT");
    formatDial(18, "OIL PRESS", "55PSI");
    formatDial(19, "OIL TEMP", "82*C");
    formatDial(20, "OXYGEN", "100%");
    formatDial(21, "BRAKES", "2800P");
    formatDial(22, "CANOPY", "LOCKED");
    formatDial(23, "GEAR", "UP");

    // Row 3
    std::snprintf(valBuf, sizeof(valBuf), "%3dRDS", weapons.ammoRemaining); formatDial(24, "GUN AMMO", valBuf);
    formatDial(25, "FLCS", hud.sasActive ? "SAS ON" : "RAW");
    std::snprintf(valBuf, sizeof(valBuf), "%+3.1f*", hud.pitchTrim * Core::Math::RAD2DEG); formatDial(26, "TRIM", valBuf);
    formatDial(27, "LEVEL", hud.autoLevelActive ? "ACTIVE" : "READY");
    std::snprintf(valBuf, sizeof(valBuf), "%5.0fFT", altFt); formatDial(28, "RDR ALT", valBuf);
    formatDial(29, "IFF", "7700");
    formatDial(30, "COMM", "121.5");
    formatDial(31, "CAUTION", panel.master_caution_lamp ? "WARN" : "NORM");

    // Placard banner on coaming brow above primary dials:
    const char* browPlacards[8] = {
        "AIRSPEED", "MACH", "ALTIMETER", "HORIZON", "VERT SPD", "TURN/SLIP", "HEADING", "G-LOAD"
    };
    for (size_t col = 0; col < 8; ++col) {
        const auto& c = m_dialCenters[col];
        const char* pText = browPlacards[col];
        size_t pLen = std::strlen(pText);
        float pW = 0.0036f;
        float pH = 0.0048f;
        float pX = static_cast<float>(c.x) - (pLen * pW * 0.5f);
        float pY = 0.038f;
        float pZ = -0.555f;
        addText3D(s_textVerts, vCountTotal, {pX, pY, pZ}, rightDir, upPanel, pW, pH, pText, 0.85f, 0.90f, 0.95f, 0.90f);
    }

    vCount3D = vCountTotal;

    // --- Part B: 2D Screen Space Overlay Pass (Mode 1.0) ---
    if (hud.showHud) {
        // Semi-transparent background box across top
        addBox2D(s_textVerts, vCountTotal, -1.0f, 0.770f, 1.0f, 1.0f, 0.04f, 0.06f, 0.08f, 0.88f);
        // Neon boundary separator line
        addBox2D(s_textVerts, vCountTotal, -1.0f, 0.766f, 1.0f, 0.770f, 0.20f, 0.85f, 0.60f, 0.90f);

        float charH_ndc = 0.038f;
        float charW_ndc = charH_ndc * (32.0f / 36.0f) / aspect;

        // Line 1: Primary Flight Data (Emerald Green)
        char line1[128];
        std::snprintf(line1, sizeof(line1),
            "TAS: %3.0f KTS | MACH: %4.2f | ALT: %5.0f FT | HDG: %03.0f* | VVI: %+4.0f FPM | G: %+3.1f | AOA: %+3.1f*",
            tasKnots, machVal, altFt, hdgDeg, vviFpm, gLoad, alphaDeg
        );
        addText2D(s_textVerts, vCountTotal, -0.96f, 0.942f, charW_ndc, charH_ndc, line1, 0.35f, 1.0f, 0.45f, 1.0f);

        // Line 2: Engine & Subsystems (Amber)
        char line2[128];
        std::snprintf(line2, sizeof(line2),
            "THR: %3.0f%% | N1: %2.0f%% | N2: %2.0f%% | EGT: %3.0f*C | FUEL: %4.0f KG | HYD: %4.0f PSI | AMMO: %3d RDS",
            hud.throttlePct, hud.n1Pct, hud.n2Pct, hud.egtC, hud.fuelKg, hud.hydAPsi, weapons.ammoRemaining
        );
        addText2D(s_textVerts, vCountTotal, -0.96f, 0.890f, charW_ndc, charH_ndc, line2, 1.0f, 0.82f, 0.25f, 1.0f);

        // Line 3: Flight Control System & Tactical Target Status (Cyan)
        char line3[128];
        std::snprintf(line3, sizeof(line3),
            "FLCS: [%s] | LEVEL: [%s] | TRIM: %+3.1f* | TGT: %4.0fM [%s]",
            hud.sasActive ? "SAS ACTIVE (1.0G HOLD)" : "RAW MANUAL (6-DOF)",
            hud.autoLevelActive ? "RECOVERING" : "READY [Z/RMB]",
            hud.pitchTrim * Core::Math::RAD2DEG,
            tgtDist,
            weapons.drone.isDestroyed ? "DESTROYED" : "LOCKED"
        );
        addText2D(s_textVerts, vCountTotal, -0.96f, 0.838f, charW_ndc, charH_ndc, line3, 0.35f, 0.90f, 1.0f, 1.0f);

        // Line 4: Controls Quick-Reference Guide (Subtle Silver)
        const char* line4 = "[MOUSE]: STEER | [UP/DN / WHEEL]: THROTTLE | [Z/RMB]: AUTO-LEVEL | [F]: SAS TOGGLE | [SPACE/LMB]: FIRE | [H]: HIDE HUD";
        addText2D(s_textVerts, vCountTotal, -0.96f, 0.788f, charW_ndc * 0.88f, charH_ndc * 0.88f, line4, 0.75f, 0.82f, 0.90f, 0.85f);
    }

    vCount2D = vCountTotal - vCount3D;

    // Stream vertex buffer to GPU and render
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

        // Draw 3D Text Pass
        if (vCount3D > 0) {
            glEnable(GL_DEPTH_TEST);
            glDepthFunc(GL_GREATER);
            glDepthMask(GL_FALSE);
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vCount3D));
        }

        // Draw 2D Overlay Pass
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
