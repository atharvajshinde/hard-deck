#pragma once
#include "avionics/HudSymbology.hpp"
#include "core/MathTypes.hpp"
#include <epoxy/gl.h>
#include <array>
#include <memory>

namespace Render {

// Combiner glass in cockpit/GL coordinates (+x right, +y up, -z forward). Sized so that, from
// the design eye (0, 0.22, 0.12), it covers the HUD symbol field in avionics/HudLayout.
struct CombinerGeometry {
    static constexpr float X_HALF = 0.125f;
    static constexpr float BOTTOM_Y = 0.080f, BOTTOM_Z = -0.440f;
    static constexpr float TOP_Y = 0.294f, TOP_Z = -0.500f;
};

/**
 * Draws an Avionics::HudFrame collimated: every symbol is placed along its body-fixed direction
 * from the pilot's actual eye, far out (HUD_DISTANCE), so it overlays the world at infinity and
 * does not swim with head motion. The fragment shader keeps only rays that pass through the
 * combiner glass, the same exit-pupil trick the old reflector sight used.
 */
class HudRenderer {
public:
    HudRenderer() noexcept = default;
    ~HudRenderer() noexcept;
    HudRenderer(const HudRenderer&) = delete;
    HudRenderer& operator=(const HudRenderer&) = delete;

    [[nodiscard]] bool initialize(GLuint fontTexture) noexcept;

    // brightness in [0, 1]; 0 = HUD unpowered.
    void draw(const Avionics::HudFrame& frame, const Core::Math::Vec3& eye, float brightness) noexcept;

private:
    struct Vertex {
        float x, y, z;
        float u, v;
        float kind; // 0 = line (v = across-line coordinate in [-1, 1]), 1 = glyph
    };
    static constexpr std::size_t MAX_VERTS = 24576;
    static constexpr float HUD_DISTANCE = 40.0f;  // m; far enough that parallax is < 0.1 mrad
    static constexpr float LINE_WIDTH = 0.0019f;  // HUD units (~1.9 mrad)

    void pushQuad(const Core::Math::Vec3& eye, const float (&hu)[4], const float (&hv)[4],
                  const float (&tu)[4], const float (&tv)[4], float kind) noexcept;

    std::unique_ptr<std::array<Vertex, MAX_VERTS>> m_verts{};
    std::size_t m_count{0};

    GLuint m_prog{0};
    GLuint m_vao{0};
    GLuint m_vbo{0};
    GLuint m_font{0};
    GLint m_locEye{-1}, m_locOrigin{-1}, m_locEdgeU{-1}, m_locEdgeV{-1}, m_locColor{-1};
};

} // namespace Render
