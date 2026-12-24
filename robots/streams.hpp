#pragma once

#include "../physics/world.hpp"
#include <any>
#include <cstddef>
#include <deque>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

namespace robots {

enum class SensorFault { none, noise, spikes, bias, offline };

// Only sources see this snapshot. dt is the duration of one physics tick.
struct SensorInput {
    const sim::World& world;
    std::size_t body;
    int tick;
    double dt;
    SensorFault fault = SensorFault::none;
};

// A name identifies one stream on one robot. T defines its payload format.
template<class T>
struct Stream {
    std::string name;
};

template<class T>
struct Sample {
    int tick;
    T value;
};

template<class T>
using History = std::deque<Sample<T>>;

class Streams {
public:
    // Sources live with their buffers. Copying a robot copies its sensor state.
    template<class T, class Source>
    void add(const Stream<T>& stream, int period, Source source, std::size_t keep = 1) {
        if (period <= 0 || !keep) throw std::invalid_argument("invalid stream period or capacity");
        auto capture = [source = std::move(source), keep](const SensorInput& input,
                                                          std::any& buffer) mutable {
            auto& samples = std::any_cast<History<T>&>(buffer);
            if (!samples.empty() && input.tick <= samples.back().tick) return;
            samples.push_back({input.tick, source(input)});
            if (samples.size() > keep) samples.pop_front();
        };
        if (!entries.emplace(stream.name, Entry{period, History<T>{}, std::move(capture)}).second)
            throw std::invalid_argument("duplicate stream: " + stream.name);
    }

    void sample(const SensorInput& input) {
        // Always seed streams on tick zero. An outage keeps the last
        // actual samples, including their capture times.
        if (input.tick && input.fault == SensorFault::offline) return;
        for (auto& pair : entries) {
            auto& e = pair.second;
            if (input.tick % e.period == 0) e.capture(input, e.buffer);
        }
    }

    template<class T>
    bool has(const Stream<T>& stream) const {
        return entries.count(stream.name) != 0;
    }

    template<class T>
    const History<T>& history(const Stream<T>& stream) const {
        return std::any_cast<const History<T>&>(entries.at(stream.name).buffer);
    }

    template<class T>
    const Sample<T>& latest(const Stream<T>& stream) const {
        const auto& samples = history(stream);
        if (samples.empty()) throw std::out_of_range("empty stream: " + stream.name);
        return samples.back();
    }

private:
    struct Entry {
        int period;
        std::any buffer;
        std::function<void(const SensorInput&, std::any&)> capture;
    };
    std::map<std::string, Entry> entries;
};

} // namespace robots
