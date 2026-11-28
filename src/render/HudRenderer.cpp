#include "render/HudRenderer.hpp"
#include "render/GlyphAtlas.hpp"
#include "render/ShaderPipeline.hpp"
#include <cmath>
#include <cstddef>
#include <cstring>

namespace Render {

HudRenderer::~HudRenderer() noexcept {
    if (m_vbo) glDeleteBuffers(1, &m_vbo);
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
    if (m_prog) glDeleteProgram(m_prog);
}

bool HudRenderer::initialize(GLuint fontTexture) noexcept {
    m_font = fontTexture;
    m_prog = ShaderPipeline::createProgram("hud.vert", "hud.frag");
    if (!m_prog) return false;
    m_locEye = glGetUniformLocation(m_prog, "uEye");
    m_locOrigin = glGetUniformLocation(m_prog, "uCombinerOrigin");
    m_locEdgeU = glGetUniformLocation(m_prog, "uCombinerU");
    m_locEdgeV = glGetUniformLocation(m_prog, "uCombinerV");
    m_locColor = glGetUniformLocation(m_prog, "uHudColor");

    m_verts = std::make_unique<std::array<Vertex, MAX_VERTS>>();

    glCreateVertexArrays(1, &m_vao);
    glCreateBuffers(1, &m_vbo);
    glNamedBufferStorage(m_vbo, sizeof(Vertex) * MAX_VERTS, nullptr, GL_DYNAMIC_STORAGE_BIT);
    glVertexArrayVertexBuffer(m_vao, 0, m_vbo, 0, sizeof(Vertex));
    glEnableVertexArrayAttrib(m_vao, 0);
    glVertexArrayAttribFormat(m_vao, 0, 3, GL_FLOAT, GL_FALSE, offsetof(Vertex, x));
    glVertexArrayAttribBinding(m_vao, 0, 0);
    glEnableVertexArrayAttrib(m_vao, 1);
    glVertexArrayAttribFormat(m_vao, 1, 2, GL_FLOAT, GL_FALSE, offsetof(Vertex, u));
    glVertexArrayAttribBinding(m_vao, 1, 0);
    glEnableVertexArrayAttrib(m_vao, 2);
    glVertexArrayAttribFormat(m_vao, 2, 1, GL_FLOAT, GL_FALSE, offsetof(Vertex, kind));
    glVertexArrayAttribBinding(m_vao, 2, 0);
    return true;
}

// Corners in HUD units (hu, hv) -> cockpit positions along body-fixed directions from the eye.
// Order: 0 = bottom-left, 1 = bottom-right, 2 = top-right, 3 = top-left.
void HudRenderer::pushQuad(const Core::Math::Vec3& eye, const float (&hu)[4], const float (&hv)[4],
                           const float (&tu)[4], const float (&tv)[4], float kind) noexcept {
    if (m_count + 6 > MAX_VERTS) return;
    Vertex c[4];
    for (int i = 0; i < 4; ++i) {
        c[i] = Vertex{static_cast<float>(eye.x) + HUD_DISTANCE * hu[i],
                      static_cast<float>(eye.y) + HUD_DISTANCE * hv[i],
                      static_cast<float>(eye.z) - HUD_DISTANCE,
                      tu[i], tv[i], kind};
    }
    auto& v = *m_verts;
    v[m_count++] = c[0]; v[m_count++] = c[1]; v[m_count++] = c[2];
    v[m_count++] = c[0]; v[m_count++] = c[2]; v[m_count++] = c[3];
}

void HudRenderer::draw(const Avionics::HudFrame& frame, const Core::Math::Vec3& eye, float brightness) noexcept {
    if (!m_prog || brightness <= 0.0f) return;
    m_count = 0;

    // Lines: quads extended by half a width at each end so joints close.
    const float hw = 0.5f * LINE_WIDTH;
    for (std::size_t i = 0; i < frame.lineCount; ++i) {
        const auto& l = frame.lines[i];
        float du = l.b.u - l.a.u, dv = l.b.v - l.a.v;
        const float len = std::sqrt(du * du + dv * dv);
        if (len < 1e-7f) { du = 1.0f; dv = 0.0f; } else { du /= len; dv /= len; }
        const float nu = -dv * hw, nv = du * hw;   // normal
        const float eu = du * hw, ev = dv * hw;    // end extension
        const float hu[4] = {l.a.u - eu - nu, l.b.u + eu - nu, l.b.u + eu + nu, l.a.u - eu + nu};
        const float hv[4] = {l.a.v - ev - nv, l.b.v + ev - nv, l.b.v + ev + nv, l.a.v - ev + nv};
        const float tu[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        const float tv[4] = {-1.0f, -1.0f, 1.0f, 1.0f};
        pushQuad(eye, hu, hv, tu, tv, 0.0f);
    }

    for (std::size_t i = 0; i < frame.textCount; ++i) {
        const auto& t = frame.texts[i];
        const std::size_t n = std::strlen(t.str.data());
        const float h = t.height;
        const float adv = GlyphMetrics::ADVANCE * h;
        const float width = adv * static_cast<float>(n);
        float x = t.pos.u;
        if (t.align == Avionics::HudAlign::Center) x -= 0.5f * width;
        if (t.align == Avionics::HudAlign::Right) x -= width;
        const float top = t.pos.v + 0.5f * h + GlyphMetrics::ABOVE_CAP * h;
        const float bottom = top - GlyphMetrics::HEIGHT * h;
        for (std::size_t k = 0; k < n; ++k, x += adv) {
            const char ch = t.str[k];
            if (ch == ' ') continue;
            const GlyphBox g = GlyphMetrics::box(ch);
            const float x1 = x + GlyphMetrics::WIDTH * h;
            const float hu[4] = {x, x1, x1, x};
            const float hv[4] = {bottom, bottom, top, top};
            const float tu[4] = {g.u0, g.u1, g.u1, g.u0};
            const float tv[4] = {g.v1, g.v1, g.v0, g.v0};
            pushQuad(eye, hu, hv, tu, tv, 1.0f);
        }
    }
    if (m_count == 0) return;

    glNamedBufferSubData(m_vbo, 0, static_cast<GLsizeiptr>(m_count * sizeof(Vertex)), m_verts->data());

    glUseProgram(m_prog);
    glUniform3f(m_locEye, static_cast<float>(eye.x), static_cast<float>(eye.y), static_cast<float>(eye.z));
    glUniform3f(m_locOrigin, -CombinerGeometry::X_HALF, CombinerGeometry::BOTTOM_Y, CombinerGeometry::BOTTOM_Z);
    glUniform3f(m_locEdgeU, 2.0f * CombinerGeometry::X_HALF, 0.0f, 0.0f);
    glUniform3f(m_locEdgeV, 0.0f, CombinerGeometry::TOP_Y - CombinerGeometry::BOTTOM_Y,
                CombinerGeometry::TOP_Z - CombinerGeometry::BOTTOM_Z);
    // P43-like green phosphor; additive, so it brightens whatever is behind the glass.
    glUniform4f(m_locColor, 0.30f * brightness, 1.0f * brightness, 0.45f * brightness, brightness);
    glBindTextureUnit(0, m_font);
    glBindVertexArray(m_vao);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_count));
    glDisable(GL_BLEND);
    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
}

} // namespace Render
