#pragma once
#include <cstddef>
#include <string>
#include <string_view>

namespace Render {

struct EmbeddedShader {
    const char* name;
    const char* source;
};

namespace EmbeddedShaderData {
extern const EmbeddedShader kShaders[];
extern const std::size_t kShaderCount;
} // namespace EmbeddedShaderData

/**
 * GLSL source lookup. Sources live in data/shaders/ and are embedded into the binary at
 * build time. Setting an override directory (--shader-dir=… or $HARDDECK_SHADER_DIR)
 * loads them from disk instead, so shaders can be edited without recompiling.
 */
class ShaderLibrary {
public:
    static void setOverrideDirectory(std::string dir);

    // Returns the GLSL source for e.g. "cockpit.vert", or an empty view if unknown.
    [[nodiscard]] static std::string_view get(std::string_view name);
};

} // namespace Render
