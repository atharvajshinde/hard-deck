#pragma once
#include "render/ShaderLibrary.hpp"
#include <epoxy/gl.h>
#include <cstdio>
#include <string_view>

namespace Render {

class ShaderPipeline {
public:
    // Returns 0 (and logs) on failure.
    [[nodiscard]] static GLuint compileStage(GLenum stage, std::string_view source, std::string_view label) noexcept {
        if (source.empty()) {
            return 0;
        }
        GLuint shader = glCreateShader(stage);
        const char* src = source.data();
        const GLint len = static_cast<GLint>(source.size());
        glShaderSource(shader, 1, &src, &len);
        glCompileShader(shader);

        GLint status = GL_FALSE;
        glGetShaderiv(shader, GL_COMPILE_STATUS, &status);
        if (status != GL_TRUE) {
            char log[2048]{};
            glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
            std::fprintf(stderr, "Shader compilation failed (%.*s):\n%s\n",
                         static_cast<int>(label.size()), label.data(), log);
            glDeleteShader(shader);
            return 0;
        }
        return shader;
    }

    // Builds a program from two named sources in the ShaderLibrary (e.g. "cockpit.vert").
    // Returns 0 (and logs) on failure.
    [[nodiscard]] static GLuint createProgram(std::string_view vertName, std::string_view fragName) noexcept {
        GLuint vs = compileStage(GL_VERTEX_SHADER, ShaderLibrary::get(vertName), vertName);
        GLuint fs = compileStage(GL_FRAGMENT_SHADER, ShaderLibrary::get(fragName), fragName);
        if (!vs || !fs) {
            if (vs) glDeleteShader(vs);
            if (fs) glDeleteShader(fs);
            return 0;
        }

        GLuint prog = glCreateProgram();
        glAttachShader(prog, vs);
        glAttachShader(prog, fs);
        glLinkProgram(prog);
        glDeleteShader(vs);
        glDeleteShader(fs);

        GLint status = GL_FALSE;
        glGetProgramiv(prog, GL_LINK_STATUS, &status);
        if (status != GL_TRUE) {
            char log[2048]{};
            glGetProgramInfoLog(prog, sizeof(log), nullptr, log);
            std::fprintf(stderr, "Program link failed (%.*s + %.*s):\n%s\n",
                         static_cast<int>(vertName.size()), vertName.data(),
                         static_cast<int>(fragName.size()), fragName.data(), log);
            glDeleteProgram(prog);
            return 0;
        }
        return prog;
    }
};

} // namespace Render
