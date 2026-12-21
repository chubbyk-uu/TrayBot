#pragma once
#include "tb/eval.hpp"
namespace traybot {
enum class Action { Input, Pause, Step, Rate, Reset, Quit, Takeover };
struct Command {
    Us wall_us{};
    Action action{};
    MotionCommand motion{};
    double speed{};
};
struct Device {
    double forward{}, left{};
    bool connected{};
};
MotionCommand mapDevice(Device, const Params &) noexcept;
struct Session : Sink {
    Params p;
    Ring<Snapshot> frames{4096};
    Ring<Command> commands{256};
    std::atomic<bool> finished{}, stop{}, paused{}, accepting{}, completed{};
    std::atomic<size_t> drops{}, commandDrops{};
    std::atomic<double> factor{1};
    std::atomic<Us> time{};
    Clock::time_point origin = Clock::now();
    size_t skipped{};
    explicit Session(const Params &params) : p(params) {}
    void write(const Frame &f) noexcept override {
        time.store(f.t + f.dt);
        if (!frames.push(snapshot(f, p)))
            ++drops;
    }
    void send(Action act, MotionCommand cmd = {}, double speed = 0) noexcept {
        if (act == Action::Input && (!accepting.load() || paused.load()))
            return;
        if (!commands.push(Command{Us(micros(origin, Clock::now())), act, cmd, speed}))
            ++commandDrops;
    }
};
class Player {
    std::ifstream file;
    size_t n = 0;

  public:
    explicit Player(const fs::path &);
    size_t size() const { return n; }
    Snapshot read(size_t);
};
} // namespace traybot
