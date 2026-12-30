#pragma once

#include <algorithm>
#include <stdexcept>

namespace robots {

// LAVA II 1S LiHV. Resistance includes the BT2.0 lead and is estimated.
class Battery {
public:
    static constexpr double capacityAh = 0.280, resistance = 0.030;
    static constexpr double nominalVoltage = 3.8, fullVoltage = 4.35, cutoff = 3.0;
    static constexpr double capacityCoulombs = capacityAh * 3600;
    static constexpr double maxCurrent = 95 * capacityAh;

    explicit Battery(double initialCharge = 1) : coulombs(initialCharge * capacityCoulombs) {
        if (!(initialCharge >= 0 && initialCharge <= 1))
            throw std::invalid_argument("battery charge must be between 0 and 1");
        terminal = powered() ? openCircuit() : 0;
    }

    bool powered() const { return coulombs > 0 && !tripped; }
    double charge() const { return coulombs / capacityCoulombs; }
    double voltage() const { return terminal; }
    double current() const { return amps; }
    double watts() const { return terminal * amps; }
    double usedWh() const { return delivered / 3600; }
    double peakWatts() const { return peakPower; }
    double peakCurrent() const { return peakAmps; }

    struct Supply {
        double voltage, fraction; // A pack can empty partway through a tick.
    };

    // Evaluate all loads at the same terminal voltage. The callback is a
    // pure demand curve in watts. Drain charge once per physics tick.
    template<class Load>
    Supply supply(double dt, const Load& demand) {
        if (!powered()) return {};
        const double open = openCircuit();
        const double limit = std::min(maxCurrent,(open-cutoff)/resistance);
        double low = open - resistance * limit, high = open;
        if (demand(low) > low * limit) {
            tripped = true;
            terminal = amps = 0;
            return {};
        }
        // V = Voc - R I, I = P(V) / V. On this pack's rated current
        // interval, available power decreases monotonically with voltage.
        for (int i = 0; i < 24; ++i) {
            const double v = (low + high) / 2;
            if (demand(v) > v * (open - v) / resistance) high = v;
            else low = v;
        }
        terminal = low;
        amps = demand(terminal) / terminal;
        peakPower = std::max(peakPower,watts());
        peakAmps = std::max(peakAmps,amps);
        const double needed = amps * dt;
        const double drawn = std::min(coulombs,needed);
        delivered += terminal * drawn;
        coulombs -= drawn;
        if (powered()) return {terminal,1};
        terminal = amps = 0;
        return {low,drawn / needed};
    }

private:
    double coulombs, terminal, amps = 0, delivered = 0;
    double peakPower = 0, peakAmps = 0;
    bool tripped = false;

    // Approximate open-circuit voltages at 0%, 20%, 80% and 100%
    // are 3.20, 3.65, 3.95 and 4.35 V respectively.
    double openCircuit() const {
        const double soc = charge();
        if (soc < 0.2) return 3.2 + 2.25 * soc;
        if (soc > 0.8) return fullVoltage - 2 * (1 - soc);
        return nominalVoltage + 0.5 * (soc - 0.5);
    }
};

} // namespace robots
