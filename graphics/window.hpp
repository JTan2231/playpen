#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

namespace graphics {

enum class ApartmentKey { launch, next, deselect, left, right, up, down, rotate, resetDrone, resetApartment };

// Drag distances in screen pixels, zoom in wheel clicks (positive zooms in).
struct ViewInput {
    int orbitX = 0, orbitY = 0, panX = 0, panY = 0, zoom = 0;
    int preset = 0;
    bool reset = false, redraw = false, swapViews = false, toggleMap = false, togglePoints = false;
    std::vector<ApartmentKey> apartmentKeys; // Preserve the order of selection and edits.

    static constexpr int step = 24;
    enum : unsigned { left = 0xff51, up, right, down }; // X11 arrow keysyms
    bool key(unsigned character, bool shift = false, bool control = false);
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
    struct HeldKey {
        unsigned code, repeat;
        std::chrono::steady_clock::time_point next;
    };
    std::vector<HeldKey> held_;
    bool keyDown(ViewInput& input, unsigned code, unsigned character, bool shift, bool control);
    void keyUp(unsigned code);
    void repeatKeys(ViewInput& input);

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
