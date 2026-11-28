#pragma once
#include <SDL3/SDL.h>
#include <epoxy/gl.h>
#include <cstdint>

namespace Render {

class GLContext {
public:
    GLContext() noexcept = default;
    ~GLContext() noexcept;

    GLContext(const GLContext&) = delete;
    GLContext& operator=(const GLContext&) = delete;

    [[nodiscard]] bool initialize(uint32_t width, uint32_t height, const char* title) noexcept;
    void setDimensions(uint32_t width, uint32_t height) noexcept;
    void beginFrameReverseZ() const noexcept;
    void swapBuffers() const noexcept;

    [[nodiscard]] SDL_Window* getWindow() const noexcept { return m_window; }
    [[nodiscard]] uint32_t getWidth() const noexcept { return m_width; }
    [[nodiscard]] uint32_t getHeight() const noexcept { return m_height; }

private:
    SDL_Window* m_window{nullptr};
    SDL_GLContext m_glContext{nullptr};
    uint32_t m_width{2560};
    uint32_t m_height{1440};
};

} // namespace Render

