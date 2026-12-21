#pragma once
#include "tb/experiment.hpp"
#include "tb/road.hpp"
#include <atomic>
#include <fstream>
#include <optional>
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
    static constexpr unsigned guarded = 1u << 10; // bits 0..9 are Budget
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
    // A full 16 s verification run must fit even if the writer is
    // descheduled. Longer interactive sessions still use bounded buffering.
    static constexpr size_t bufferSize(Us dt) { return size_t((16384000 + dt - 1) / dt); }
    Recorder(const fs::path &, const Params &, size_t capacity);
    ~Recorder();
    Recorder(const Recorder &) = delete;
    void write(const Frame &) noexcept override;
    void close(End end = End::None, Us time = 0);
    static constexpr std::string_view planHeader =
        "t_us,source_us,status,solve_us,iterations,residual,objective,blend,accel,yaw_cmd,nx,ny,"
        "ball_slack_m,speed_slack_mps,angle_slack_rad,rate_slack_radps,accel_slack_mps2,torque_"
        "slack_Nm,jerk_slack_mps3,angular_slack_radps2,"
        "v_10,w_10,pitch_10,qp_10,qr_10,bx_10,by_10,v_400,w_400,pitch_400,qp_400,qr_400,bx_400,by_"
        "400,turnaround_us,submitted";
    size_t drops{}, written{};
    bool failed{};

  private:
    Params params;
    Ring<Frame> ring;
    std::atomic<bool> done{};
    std::ofstream telemetry, events, replay, curtain, plans;
    std::thread worker;
    void event(Us time, const std::string &code, const std::string &detail);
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
struct RoadScore {
    Road road;
    Us entry = -1, exit = -1, peakAt = -1, peakTiltAt = -1;
    Us inside15{}, inside30{}, elapsed{}, recovery = -1, backInside = -1;
    Moments finalSecond;
    double highSpeed{}, lowSpeed{};
    double entrySpeed{}, maxX{}, maxY{}, high{}, low{}, roll{}, clearance{}, peak{}, lean{};
    std::array<Us, 3> unload{}, longest{}, current{};
    Vec2 peakNormal{}, closest{100, 100};
    Moments speedError, yawError, ball;
    double priorSpeed{}, priorYaw{};
    Moments reversal, pushBall;
    Us pushingUntil = -1, pushStable = -1, pushRecovery = -1, brakeBegin = -1, brakeEnd = -1;
    double pushPitch{}, brakeDistance{}, firstStopDistance{}, brakeSpeed{};
    Vec2 impulse{}, previousPosition{};
    double speedMin = 100, speedMax = -100;
    bool offMap{};
    void observe(const Frame &, const Params &, Us duration = 16000000) noexcept;
    Json result() const;
};
struct Evaluation : Sink {
    Params p;
    Scenario sc;
    Sink *log = nullptr, *display = nullptr;
    Cost cost{};
    std::optional<RoadScore> road;
    Moments pitch, speed, rad, velocityError, yawError, stop, tilt, slip, angleError, raw[2],
        estimate[2], estSpeed[2];
    Moments torque[4], request[4], envelope[10];
    Moments contactSlip;
    double drivePeak{}, brakePeak{}, netBrakePeak{};
    std::array<int, 10> exceed{};
    std::array<double, 4> minReserve;
    Us firstInside = -1, settled = -1, firstExceed = -1, firstSaturation = -1;
    Us violation = -1;
    const char *violationMetric = nullptr;
    std::array<unsigned, 8> solutions{};
    std::array<double, 8> slack{};
    Moments steps, residuals;
    Vec2 envOrigin{};
    std::array<int, 5> radialBins{};
    int samples{}, saturated{}, degraded{}, limited{}, guarded{};
    double previousForward{}, previousYaw{};
    double maxGyroResidual{}, maxTravel{}, lastPeakTorque{};
    Evaluation(const Params &par, Scenario s)
        : p(par), sc(s),
          minReserve{par.wheel.limit, par.wheel.limit, par.gimbal.limit, par.gimbal.limit} {}
    void write(const Frame &) noexcept override;
    Json metrics(const Environment &) const;
};
Json performance(const std::vector<TimeSample> &times);
std::string digest(const fs::path &file);
} // namespace traybot
