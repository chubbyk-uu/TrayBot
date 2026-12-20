#pragma once
#include "tb/session.hpp"
namespace traybot {
static_assert(Clock::is_steady);
// Pacing is deliberately independent from the civil clock and from GUI frames.
class Pacer {
    Clock::time_point due = Clock::now();
    double rate;

  public:
    double sleepSeconds{};
    explicit Pacer(double x) : rate(x) {}
    void reset(double newRate) noexcept {
        rate = newRate;
        due = Clock::now();
    }
    void advance(Us interval) {
        if (rate == 0)
            return;
        due += std::chrono::nanoseconds(std::llround(1000 * interval / rate));
        auto t = Clock::now();
        if (t < due) {
            std::this_thread::sleep_until(due);
            sleepSeconds += micros(t, Clock::now()) * 1e-6;
        } else if (t - due > std::chrono::milliseconds(100))
            due = t;
    }
};
struct InputLog {
    struct Entry {
        Us tick;
        Command command;
    };
    std::vector<Entry> commands;
    bool overflow = false;
    explicit InputLog(Us duration) { commands.reserve(1024 + duration / 1000); }
    void record(Us t, Command c) noexcept {
        if (commands.size() < commands.capacity())
            commands.push_back({t, c});
        else
            overflow = true;
    }
    void save(const fs::path &dir) const;
    void load(const fs::path &dir);
};
} // namespace traybot
