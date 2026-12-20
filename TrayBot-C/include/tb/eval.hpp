#pragma once
#include "tb/experiment.hpp"
#include <atomic>
#include <fstream>
#include <thread>

namespace traybot {
template <class T> class Ring {
    std::vector<T> data;
    alignas(64) std::atomic<size_t> head{}, tail{};

  public:
    explicit Ring(size_t capacity) : data(capacity + 1) {}
    bool push(const T &value) noexcept {
        auto h = head.load(std::memory_order_relaxed), next = (h + 1) % data.size();
        if (next == tail.load(std::memory_order_acquire))
            return false;
        data[h] = value;
        head.store(next, std::memory_order_release);
        return true;
    }
    bool pop(T &value) noexcept {
        auto t = tail.load(std::memory_order_relaxed);
        if (t == head.load(std::memory_order_acquire))
            return false;
        value = data[t];
        tail.store((t + 1) % data.size(), std::memory_order_release);
        return true;
    }
};
// Fixed-order, timestamped samples with no object pointers or padding from mjData.
struct Snapshot {
    double t{};
    std::array<double, 18> qpos{};
    std::array<double, 16> qvel{};
    std::array<double, 4> torque{}, capacity{};
    Vec2 ball{}, measured{}, estimated{}, angle{}, absolute{};
    double pitch{}, speed{}, yaw{}, speedCmd{}, yawCmd{}, age{}, valid{}, flags{};
    std::array<double, 10> mask{};
};
static_assert(std::is_trivially_copyable_v<Snapshot>);
Snapshot snapshot(const Frame &, const Params &) noexcept;
struct Recorder : Sink {
    Recorder(const fs::path &, const Params &, size_t capacity = 16384);
    ~Recorder();
    Recorder(const Recorder &) = delete;
    void write(const Frame &) noexcept override;
    void close(End end = End::None, Us time = 0);
    void event(Us time, const std::string &code, const std::string &detail);
    size_t drops{}, written{};
    bool failed{};

  private:
    Params params;
    Ring<Frame> ring;
    std::atomic<bool> done{};
    std::ofstream telemetry, events, replay, curtain, plans;
    std::thread worker;
    void consume();
};
struct Moments {
    double sum{}, squares{}, maximum{};
    size_t n{};
    void add(double val) noexcept {
        sum += val;
        squares += val * val;
        maximum = std::max(maximum, std::abs(val));
        ++n;
    }
    double rms() const { return n ? std::sqrt(squares / n) : 0; }
    double mean() const { return n ? sum / n : 0; }
};
struct Evaluation : Sink {
    Params p;
    Scenario sc;
    Sink *log = nullptr, *display = nullptr;
    Cost cost{};
    Moments pitch, speed, rad, velocityError, yawError, stop, tilt, slip, angleError, raw[2],
        estimate[2], estSpeed[2];
    Moments torque[4], request[4], envelope[10];
    std::array<int, 10> exceed{};
    std::array<double, 4> minReserve{4, 4, 4, 4};
    Us firstInside = -1, settled = -1, firstExceed = -1, firstSaturation = -1;
    std::array<unsigned, 8> solutions{};
    std::array<double, 8> slack{};
    Moments steps, residuals;
    int samples{}, saturated{}, degraded{}, limited{};
    double previousForward{}, previousYaw{};
    double maxGyroResidual{}, maxTravel{}, lastPeakTorque{};
    Evaluation(const Params &par, Scenario s) : p(par), sc(s) {}
    void write(const Frame &) noexcept override;
    Json metrics(const Environment &) const;
};
Json performance(const std::vector<TimeSample> &times);
std::string digest(const fs::path &file);
} // namespace traybot
