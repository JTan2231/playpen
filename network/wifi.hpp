#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <utility>

namespace net {

// One direction of an ordered link. Scale the timeline by bits per second
// so messages can share a tick without rounding every transmission up.
template<class Message>
class WifiLink {
public:
    WifiLink(int hz, int mbps) : hz(hz), bitsPerSecond(1000000LL * mbps) {
        if (hz <= 0 || mbps <= 0) throw std::invalid_argument("invalid Wi-Fi rate");
    }

    bool busy(int tick) const { return available > tick * bitsPerSecond; }
    int idleTick() const { return int((available + bitsPerSecond - 1) / bitsPerSecond); }

    void send(int tick, std::size_t bytes, Message message) {
        available = std::max(available, tick * bitsPerSecond) + std::int64_t(bytes) * 8 * hz;
        queue.push_back({available, std::move(message)});
    }

    template<class Receive>
    void deliver(int tick, Receive receive) {
        while (!queue.empty() && queue.front().ready <= tick * bitsPerSecond) {
            receive(queue.front().message);
            queue.pop_front();
        }
    }

private:
    struct Transmission {
        std::int64_t ready;
        Message message;
    };
    int hz;
    std::int64_t bitsPerSecond, available = 0;
    std::deque<Transmission> queue;
};

} // namespace net
