#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace traybot::twist {
// Local pipe only, same host and ABI. Both processes use CLOCK_MONOTONIC.
inline std::int64_t now() {
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}
struct Packet {
    std::int64_t issued{}, expires{};
    double forward{}, yaw{};
    bool active(std::int64_t t, std::int64_t since) const {
        return issued > since && issued <= t && t < expires && expires - issued <= 750000 &&
               std::isfinite(forward) && std::isfinite(yaw);
    }
};
struct Keyboard {
    Packet last{};
    void receive(double speed, double turn, std::int64_t t) {
        if (!std::isfinite(speed) || !std::isfinite(turn)) {
            last = {};
            return;
        }
        // A terminal sends no key-up. Allow time for the first repeat only.
        bool repeated = last.active(t, 0) && (last.forward || last.yaw);
        last = {t, t + (repeated ? 250000 : 750000), speed, turn};
    }
};
} // namespace traybot::twist
