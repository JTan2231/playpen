#include "wifi.hpp"
#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>
#include <utility>

namespace net {
namespace {

template<class T>
T checked(T result, const char* operation) {
    if (result < 0) throw std::system_error(errno, std::generic_category(), operation);
    return result;
}

sockaddr_in localAddress(int fd) {
    sockaddr_in address{};
    socklen_t size = sizeof address;
    checked(::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size), "Wi-Fi getsockname");
    return address;
}

// A frame can exceed both socket buffers. Send only what the kernel
// accepts without blocking, then drain those bytes before sending more.
void transfer(int from, int to, const void* source, void* destination, std::size_t size) {
#ifdef SO_NOSIGPIPE
    constexpr int flags = MSG_DONTWAIT;
#else
    constexpr int flags = MSG_DONTWAIT | MSG_NOSIGNAL;
#endif
    auto out = static_cast<const char*>(source);
    auto in = static_cast<char*>(destination);
    while (size) {
        // On macOS a large send can wait for the peer even with MSG_DONTWAIT.
        // Both sockets run on this thread, so drain the frame in small chunks.
        constexpr std::size_t chunk = 32*1024;
        auto sent = ::send(from, out, std::min(size,chunk), flags);
        if (sent < 0 && errno == EINTR) continue;
        if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            pollfd pending{from, POLLOUT, 0};
            if (::poll(&pending, 1, -1) < 0 && errno != EINTR)
                throw std::system_error(errno, std::generic_category(), "Wi-Fi poll");
            continue;
        }
        if (!checked(sent, "Wi-Fi send")) throw std::runtime_error("Wi-Fi connection closed during send");
        out += sent;
        size -= sent;
        while (sent) {
            const auto received = ::recv(to, in, sent, 0);
            if (received < 0 && errno == EINTR) continue;
            if (!checked(received, "Wi-Fi recv")) throw std::runtime_error("Wi-Fi connection closed during receive");
            in += received;
            sent -= received;
        }
    }
}

} // namespace

void WifiLink::Socket::open(int descriptor, const char* operation) {
    fd = checked(descriptor, operation);
    checked(::fcntl(fd, F_SETFD, FD_CLOEXEC), "Wi-Fi close-on-exec");
}

WifiLink::Socket::~Socket() {
    if (fd >= 0) ::close(fd);
}

WifiLink::WifiLink() {
    Socket listener;
    listener.open(::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP), "Wi-Fi socket");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    checked(::bind(listener.fd, reinterpret_cast<sockaddr*>(&address), sizeof address), "Wi-Fi bind");
    checked(::listen(listener.fd, 1), "Wi-Fi listen");
    address = localAddress(listener.fd);

    quad.open(::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP), "Wi-Fi socket");
    checked(::connect(quad.fd, reinterpret_cast<sockaddr*>(&address), sizeof address), "Wi-Fi connect");
    sockaddr_in peer{};
    socklen_t size = sizeof peer;
    host.open(::accept(listener.fd, reinterpret_cast<sockaddr*>(&peer), &size), "Wi-Fi accept");
    const auto client = localAddress(quad.fd);
    if (peer.sin_addr.s_addr != client.sin_addr.s_addr || peer.sin_port != client.sin_port)
        throw std::runtime_error("Unexpected Wi-Fi peer");

    const int enabled = 1;
    for (int fd : {quad.fd, host.fd}) {
#ifdef SO_NOSIGPIPE
        checked(::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &enabled, sizeof enabled), "Wi-Fi SO_NOSIGPIPE");
#endif
        checked(::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof enabled), "Wi-Fi TCP_NODELAY");
    }
}

WifiLink::WifiLink(WifiLink&& other) noexcept {
    quad.fd = std::exchange(other.quad.fd, -1);
    host.fd = std::exchange(other.host.fd, -1);
}

WifiLink& WifiLink::operator=(WifiLink other) noexcept {
    std::swap(quad.fd, other.quad.fd);
    std::swap(host.fd, other.host.fd);
    return *this;
}

void WifiLink::upload(const void* source, void* destination, std::size_t size) {
    transfer(quad.fd, host.fd, source, destination, size);
}

void WifiLink::reply(const void* source, void* destination, std::size_t size) {
    transfer(host.fd, quad.fd, source, destination, size);
}

} // namespace net
