#pragma once

#include <cstddef>

namespace net {

// One full-duplex TCP connection between two nodes on this machine.
// Both ends run on the simulation thread. Each transfer completes before
// returning, so a copied robot can start with an independent connection.
class WifiLink {
public:
    WifiLink();
    WifiLink(const WifiLink&) : WifiLink() {}
    WifiLink(WifiLink&& other) noexcept;
    WifiLink& operator=(WifiLink other) noexcept;

    void upload(const void* source, void* destination, std::size_t size);
    void reply(const void* source, void* destination, std::size_t size);

private:
    struct Socket {
        int fd = -1;
        Socket() = default;
        Socket(const Socket&) = delete;
        Socket& operator=(const Socket&) = delete;
        void open(int descriptor, const char* operation);
        ~Socket();
    };
    Socket quad, host;
};

} // namespace net
