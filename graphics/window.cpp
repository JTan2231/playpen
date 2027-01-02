#include "window.hpp"
#include <algorithm>

namespace graphics {

bool ViewInput::key(unsigned character, bool shift, bool control) {
    if (character >= '1' && character <= '9') preset = int(character - '0');
    switch (character) {
        case 'q': case 'Q': return false;
        case 27: apartmentKeys.push_back(ApartmentKey::deselect); break;
        case '\t': apartmentKeys.push_back(ApartmentKey::next); break;
        case 'l': case 'L': apartmentKeys.push_back(ApartmentKey::launch); break;
        case left: orbitX -= step; apartmentKeys.push_back(ApartmentKey::left); break;
        case right: orbitX += step; apartmentKeys.push_back(ApartmentKey::right); break;
        case up: orbitY -= step; apartmentKeys.push_back(ApartmentKey::up); break;
        case down: orbitY += step; apartmentKeys.push_back(ApartmentKey::down); break;
        case 'r': case 'R':
            if (shift) {
                apartmentKeys.push_back(control ? ApartmentKey::resetApartment : ApartmentKey::resetDrone);
            } else if (!control) {
                apartmentKeys.push_back(ApartmentKey::rotate);
                orbitX = orbitY = panX = panY = zoom = 0;
                reset = true;
            }
            break;
        case 'a': case 'A': panX -= step; break;
        case 'd': case 'D': panX += step; break;
        case 'w': case 'W': panY -= step; break;
        case 's': case 'S': panY += step; break;
        case 'g': case 'G': swapViews = !swapViews; break;
        case 'm': case 'M': toggleMap = !toggleMap; break;
        case 'p': case 'P': togglePoints = !togglePoints; break;
        case '+': case '=': ++zoom; break;
        case '-': --zoom; break;
    }
    return true;
}

// Repeat held edits independently of OS repeat settings. A tap still produces
// one step even when press and release both arrive in a single poll.
bool Window::keyDown(ViewInput& input, unsigned code, unsigned character, bool shift, bool control) {
    const bool r = character == 'r' || character == 'R';
    if (r || (character >= ViewInput::left && character <= ViewInput::down)) {
        for (const auto& key : held_) if (key.code == code) return true;
        const unsigned repeat = r && (shift || control) ? 0 : character;
        held_.push_back({code, repeat, std::chrono::steady_clock::now() + std::chrono::milliseconds(160)});
    }
    return input.key(character, shift, control);
}

void Window::keyUp(unsigned code) {
    held_.erase(std::remove_if(held_.begin(), held_.end(),
                [code](const HeldKey& key) { return key.code == code; }), held_.end());
}

void Window::repeatKeys(ViewInput& input) {
    const auto now = std::chrono::steady_clock::now();
    for (auto& key : held_) {
        if (!key.repeat || now < key.next) continue;
        input.key(key.repeat);
        key.next = now + std::chrono::milliseconds(30);
    }
}

} // namespace graphics

#if defined(__linux__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__

#include <cstdlib>
#include <cstring>
#include <fstream>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace graphics {
namespace {

using Word = std::uint32_t;

// X11 core requests are measured in 4-byte words, including padded data.
constexpr Word pack(Word lo, Word hi) { return lo | (hi << 16); }

bool writeAll(int fd, const void* data, std::size_t size) {
    auto bytes = static_cast<const char*>(data);
    while (size) {
        auto sent = send(fd, bytes, size, MSG_NOSIGNAL);
        if (sent <= 0) return false;
        bytes += sent;
        size -= sent;
    }
    return true;
}

bool readAll(int fd, void* data, std::size_t size) {
    return recv(fd, data, size, MSG_WAITALL) == static_cast<ssize_t>(size);
}

template<std::size_t N>
bool request(int fd, const Word (&fields)[N], const void* data = nullptr, std::size_t size = 0) {
    Word header[N];
    std::copy_n(fields, N, header);
    auto words = (size + 3) / 4;
    header[0] = pack(header[0], Word(N + words));
    const Word zero = 0;
    return writeAll(fd, header, sizeof header) && writeAll(fd, data, size)
        && writeAll(fd, &zero, 4 * words - size);
}

// Xauthority uses big-endian length-prefixed strings, regardless of host.
std::string cookie(const std::string& display) {
    const char* path = std::getenv("XAUTHORITY");
    const char* home = std::getenv("HOME");
    if (!path && !home) return {};
    std::ifstream file(path ? path : std::string(home) + "/.Xauthority", std::ios::binary);
    auto number = [&] {
        unsigned char b[2]{};
        file.read(reinterpret_cast<char*>(b), 2);
        return b[0] * 256 + b[1];
    };
    auto field = [&] {
        std::string s(number(), '\0');
        file.read(s.data(), s.size());
        return s;
    };
    char host[256]{};
    gethostname(host, sizeof host - 1);
    while (file) {
        int family = number();
        auto address = field(), id = field(), name = field(), key = field();
        if (file && ((family == 256 && address == host) || family == 65535)
            && (id.empty() || id == display) && name == "MIT-MAGIC-COOKIE-1" && key.size() == 16)
            return key;
    }
    return {};
}

Word atom(int fd, const char* name) {
    Word reply[8], size = Word(std::strlen(name));
    if (!request(fd, {16, size}, name, size)
        || !readAll(fd, reply, sizeof reply) || (reply[0] & 255) != 1) return 0;
    return reply[2];
}

} // namespace

Window::~Window() {
    if (socket_ >= 0) ::close(socket_);
}

bool Window::open(int width, int height, const char* title) {
    if (socket_ >= 0 || width <= 0 || height <= 0 || width > 32767 || height > 32767
        || !title || std::strlen(title) > 65535) return false;
    socket_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (socket_ < 0) return false;
    if (initialize(width, height, title)) return true;
    ::close(socket_);
    socket_ = -1;
    return false;
}

bool Window::initialize(int width, int height, const char* title) {
    const char* display = std::getenv("DISPLAY");
    if (!display || display[0] != ':') return false;
    std::string id(display + 1);
    if (id.size() > 2 && id.substr(id.size() - 2) == ".0") id.resize(id.size() - 2);
    if (id.empty() || id.size() > 5 || id.find_first_not_of("0123456789") != id.npos) return false;

    int fd = socket_;
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    auto path = "/tmp/.X11-unix/X" + id;
    path.copy(address.sun_path, sizeof address.sun_path - 1);
    timeval timeout{2, 0};
    ucred peer{};
    socklen_t len = sizeof peer;
    if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof timeout)
        || setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof timeout)
        || connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof address)
        || getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &peer, &len)
        || (peer.uid != 0 && peer.uid != getuid())) return false;

    // Negotiate X11 version 11.0, little-endian. The server assigns resource IDs.
    auto key = cookie(id);
    const char auth[20] = "MIT-MAGIC-COOKIE-1";
    Word hello[]{pack('l', 11), pack(0, key.empty() ? 0 : 18), Word(key.size())};
    Word prefix[2];
    if (!writeAll(fd, hello, sizeof hello)
        || (!key.empty() && (!writeAll(fd, auth, sizeof auth) || !writeAll(fd, key.data(), key.size())))
        || !readAll(fd, prefix, sizeof prefix) || (prefix[0] & 255) != 1) return false;

    std::vector<Word> setup(prefix[1] >> 16);
    if (setup.size() < 8 || !readAll(fd, setup.data(), setup.size() * 4)) return false;
    unsigned formats = 8 + ((setup[4] & 65535) + 3) / 4;
    unsigned screen = formats + 2 * ((setup[5] >> 8) & 255);
    if (screen + 10 > setup.size() || !(setup[5] & 255) || (setup[5] & 0xff0000)
        || ((setup[screen + 9] >> 16) & 255) != 24 || (setup[2] & 3) != 3) return false;
    bool rgb = false;
    for (unsigned i = formats; i < screen; i += 2)
        if ((setup[i] & 65535) == (24 | (32 << 8))) rgb = true;
    unsigned maxWords = setup[4] >> 16;
    width_ = width;
    height_ = height;
    if (!rgb || maxWords < 6 + width_) return false;
    rows_ = (maxWords - 6) / width_;

    // GetKeyboardMapping identifies the keys on the current layout.
    Word first = (setup[6] >> 16) & 255, last = setup[6] >> 24;
    Word reply[8];
    if (last < first || !request(fd, {101, first | ((last - first + 1) << 8)})
        || !readAll(fd, reply, sizeof reply) || (reply[0] & 255) != 1) return false;
    Word stride = (reply[0] >> 8) & 255;
    if (!stride || reply[1] != stride * (last - first + 1)) return false;
    std::vector<Word> keys(reply[1]);
    if (!readAll(fd, keys.data(), keys.size() * 4)) return false;
    for (Word k = first; k <= last; ++k) keys_[k] = keys[(k - first) * stride];

    window_ = setup[1];
    pixmap_ = window_ + 1;
    gc_ = window_ + 2;
    protocols_ = atom(fd, "WM_PROTOCOLS");
    close_ = atom(fd, "WM_DELETE_WINDOW");
    Word size = pack(width_, height_), titleLen = Word(std::strlen(title));
    Word hints[18]{(1 << 4) | (1 << 5), 0, 0, 0, 0, width_, height_, width_, height_};
    // Key and button presses/releases, ButtonMotion, Exposure, StructureNotify, FocusChange.
    constexpr Word events = 15 | (1 << 13) | (1 << 15) | (1 << 17) | (1 << 21);
    return protocols_ && close_
        && request(fd, {1, window_, setup[screen], 0, size, pack(0, 1), 0, 1 << 11, events})
        && request(fd, {53 | (24 << 8), pixmap_, window_, size}) // CreatePixmap
        && request(fd, {55, gc_, window_, 1 << 16, 0}) // CreateGC, no GraphicsExpose
        && request(fd, {18, window_, 39, 31, 8, titleLen}, title, titleLen) // WM_NAME
        && request(fd, {18, window_, 40, 41, 32, 18}, hints, sizeof hints) // WM_NORMAL_HINTS
        && request(fd, {18, window_, protocols_, 4, 32, 1}, &close_, sizeof close_)
        && request(fd, {8, window_}); // MapWindow
}

bool Window::poll(ViewInput& input) {
    constexpr Word keyPress = 2, keyRelease = 3, buttonPress = 4, buttonRelease = 5, motion = 6;
    input = {};
    if (socket_ < 0) return false;
    pollfd pending{socket_, POLLIN, 0};
    while (::poll(&pending, 1, 0) > 0) {
        Word event[8];
        if (!readAll(socket_, event, sizeof event)) return false;
        const Word type = event[0] & 127, detail = (event[0] >> 8) & 255;
        if (type == 0 || type == 17
            || (type == 33 && event[2] == protocols_ && event[3] == close_)) return false;
        if (type == 10) held_.clear(); // FocusOut
        if (type == 12) input.redraw = true; // Expose
        if (type == keyPress) {
            Word key = keys_[detail];
            switch (key) {
                case 0xff09: key = '\t'; break;
                case 0xff1b: key = 27; break;
                case 0xffab: key = '+'; break; // Keypad +
                case 0xffad: key = '-'; break; // Keypad -
            }
            if (!keyDown(input, detail, key, event[7] & 1, event[7] & 4)) return false;
        } else if (type == keyRelease) {
            // Core X11 auto-repeat sends a release and press with the same timestamp.
            Word next[2];
            if (recv(socket_, next, sizeof next, MSG_PEEK | MSG_DONTWAIT) == sizeof next
                && (next[0] & 0xffff) == (keyPress | (detail << 8)) && next[1] == event[1]) continue;
            keyUp(detail);
        } else if (type == buttonPress && (detail == 4 || detail == 5)) {
            input.zoom += detail == 4 ? 1 : -1;
        } else if (type == motion || ((type == buttonPress || type == buttonRelease) && detail <= 3)) {
            // Button press establishes the anchor. Motion and release carry
            // the buttons held before the event and signed window coordinates.
            const int x = std::int16_t(event[6]), y = std::int16_t(event[6] >> 16);
            const Word buttons = type == buttonPress ? 0 : event[7];
            if (buttons & (1 << 8)) {
                input.orbitX += x - mouseX_;
                input.orbitY += y - mouseY_;
            } else if (buttons & ((1 << 9) | (1 << 10))) {
                input.panX += x - mouseX_;
                input.panY += y - mouseY_;
            }
            mouseX_ = x;
            mouseY_ = y;
        }
    }
    repeatKeys(input);
    input.redraw = input.redraw || input.reset || input.orbitX || input.orbitY
                   || input.panX || input.panY || input.zoom;
    return true;
}

bool Window::present(const std::uint32_t* pixels) {
    if (!pixels || socket_ < 0) return false;
    // PutImage in strips within the server's request limit, then one CopyArea.
    for (unsigned y = 0; y < height_; y += rows_) {
        unsigned h = std::min(rows_, height_ - y);
        if (!request(socket_, {72 | (2 << 8), pixmap_, gc_, pack(width_, h), pack(0, y), 24 << 8},
                     pixels + y * width_, h * width_ * 4)) return false;
    }
    return request(socket_, {62, pixmap_, window_, gc_, 0, 0, pack(width_, height_)});
}

} // namespace graphics

#elif !defined(__APPLE__)

namespace graphics {
Window::~Window() = default;
bool Window::open(int, int, const char*) { return false; }
bool Window::poll(ViewInput&) { return false; }
bool Window::present(const std::uint32_t*) { return false; }
} // namespace graphics

#endif
