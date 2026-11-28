#pragma once
#include "render/FontAtlasData.hpp"

namespace Render {

/**
 * Tight glyph boxes inside the 32x36 font-atlas cells. Every printable glyph sits inside
 * columns [9, 22) and rows [16, 36) of its cell; capitals and digits fill rows [18, 32), so the
 * cap height is 14 px. Callers size text by cap height and get proportional spacing.
 */
struct GlyphBox {
    float u0, v0, u1, v1; // texture coords: (u0,v0) top-left, (u1,v1) bottom-right
};

struct GlyphMetrics {
    static constexpr float CROP_X0 = 9.0f, CROP_X1 = 22.0f;
    static constexpr float CROP_Y0 = 16.0f, CROP_Y1 = 36.0f;
    static constexpr float CAP_TOP = 18.0f, CAP_PX = 14.0f;

    // Quad size and placement relative to cap height h.
    static constexpr float WIDTH = (CROP_X1 - CROP_X0) / CAP_PX;          // quad width / h
    static constexpr float ADVANCE = WIDTH;                               // monospaced
    static constexpr float HEIGHT = (CROP_Y1 - CROP_Y0) / CAP_PX;         // quad height / h
    static constexpr float ABOVE_CAP = (CAP_TOP - CROP_Y0) / CAP_PX;      // crop top above cap top / h

    [[nodiscard]] static GlyphBox box(char c) noexcept {
        int idx = static_cast<int>(c) - 32;
        if (idx < 0 || idx >= 96) idx = 0;
        const float gx = static_cast<float>((idx % 16) * static_cast<int>(FONT_CELL_W));
        const float gy = static_cast<float>((idx / 16) * static_cast<int>(FONT_CELL_H));
        const float w = static_cast<float>(FONT_ATLAS_WIDTH);
        const float h = static_cast<float>(FONT_ATLAS_HEIGHT);
        // The atlas is uploaded bottom-up, so texture v = 1 - row / height.
        return {(gx + CROP_X0) / w, 1.0f - (gy + CROP_Y0) / h,
                (gx + CROP_X1) / w, 1.0f - (gy + CROP_Y1) / h};
    }
};

} // namespace Render
