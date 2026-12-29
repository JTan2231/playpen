#pragma once

#include <cstdint>

namespace graphics {

// Drag distances in screen pixels, zoom in wheel clicks (positive zooms in).
struct ViewInput {
    int orbitX = 0, orbitY = 0, panX = 0, panY = 0, zoom = 0;
    bool reset = false, redraw = false, swapViews = false, toggleMap = false, togglePoints = false;

    static constexpr int step = 24;
    bool key(unsigned character);
};

// Local presentation of a fixed-size, row-major 0x00RRGGBB framebuffer.
class Window {
public:
    Window() = default;
    ~Window();
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    bool open(int width, int height, const char* title);
    // Collect changes since the last call. Returns false on quit or disconnect.
    bool poll(ViewInput& input);
    bool present(const std::uint32_t* pixels);

private:
#if defined(__linux__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    bool initialize(int width, int height, const char* title);
    int socket_ = -1;
    unsigned width_ = 0, height_ = 0, rows_ = 0;
    std::uint32_t window_ = 0, pixmap_ = 0, gc_ = 0, protocols_ = 0, close_ = 0;
    std::uint32_t keys_[256]{};
    int mouseX_ = 0, mouseY_ = 0;
#elif defined(__APPLE__)
    struct MacWindow;
    MacWindow* mac_ = nullptr;
#endif
};

} // namespace graphics
