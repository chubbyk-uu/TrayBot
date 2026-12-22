#include "high.hpp"
#include "e6.hpp"
#include "online.hpp"

namespace traybot::rl::high {
namespace on = student::online;
// E6 telemetry 0:22, request/filtered 22:28, MPC action/status 28:35,
// limited 35:39, encoder/IMU 39:47, joint states 47:81, lever and timing 81:88.
constexpr int cols = 88, rowSize = inputs + on::priv + 12 + on::costs + 1;
struct Log final : Sink {
    e6::Record common;
    on::Monitor monitor;
    Preference request{}, filtered{};
    double *dst{};
    double infer{}, control{};
    explicit Log(const Params &p, double retention, Road road, double *record)
        : monitor(p, retention, nullptr), dst(record) {
        common.road = road;
    }
    void write(const Frame &f) noexcept override {
        monitor.write(f);
        monitor.cost[12] = std::max(monitor.cost[12], float(eigen(f.truth.ball).norm()));
        if (!dst)
            return;
        common.at = dst;
        common.write(f);
        auto *q = common.at;
        auto add = [&](const auto &x) { q = std::copy(x.begin(), x.end(), q); };
        add(request);
        add(filtered);
        auto &p = f.info.prediction;
        add(p.action);
        *q++ = double(p.status);
        *q++ = double(p.sample);
        *q++ = double(p.submitted);
        add(values(f.limited));
        add(f.obs.sensors.wheels.rate);
        add(f.obs.sensors.body.gyro);
        add(f.obs.sensors.body.specific_force);
        add(f.qpos);
        add(f.qvel);
        *q++ = f.truth.wheelX[0];
        *q++ = f.truth.wheelX[1];
        *q++ = f.obs.forward_mps;
        *q++ = infer;
        *q++ = control;
        *q++ = p.solveUs;
        *q++ = 0.; // sense + estimate + control, filled after env.step
        dst += cols;
    }
};

py::tuple sample(const std::string &root, const std::string &cases, int hz, const std::string &mode,
                 const Array &weights, const Array &noise, double sigma, double smooth, int jobs,
                 bool record, bool stand, int secondsTotal) {
    const auto specs = Json::parse(cases);
    const int n = int(specs.size());
    require(n > 0 && n <= 24 && jobs > 0 && jobs <= 24 && (hz == 25 || hz == 50 || hz == 100),
            "invalid high-level batch");
    require(secondsTotal == 16 || (secondsTotal == 128 && stand && n == 1), "invalid duration");
    const bool policy = mode == "active" || mode == "gated";
    require(policy || mode == "native" || mode == "probe" || mode == "pulse", "invalid mode");
    const bool half = specs.at(0).value("half", false);
    const int length = secondsTotal * hz, interval = 1000 / hz,
              steps = secondsTotal * (half ? 2000 : 1000);
    require(noise.ndim() == 3 && noise.shape(0) == n && noise.shape(1) == length &&
                noise.shape(2) == 15 && sigma >= 0 && sigma <= 1 && smooth >= 0 && smooth < 1,
            "invalid noise");
    Policy net;
    if (policy) {
        require(weights.ndim() == 1 && weights.size() == Policy::size, "invalid network");
        std::copy_n(weights.data(), Policy::size, net.weights.begin());
        for (float w : net.weights)
            require(std::isfinite(w), "non-finite weight");
    }
    Array data({n, length, rowSize});
    py::array_t<double> traces({record ? n : 0, steps, cols});
    auto *dst = data.mutable_data();
    auto *trace = traces.mutable_data();
    std::fill_n(dst, data.size(), 0.f);
    const auto *random = noise.data();
    auto rows = parallelTrials(root, specs, jobs, [&](const Trial &trial, int i) {
        auto d = trial.design;
        const auto &s = specs.at(i);
        auto sc = trial.sc;
        auto road = Road::load(d.config.at("road"));
        if (stand) {
            require(road.kind == "flat" && sc.yaw == 0, "invalid stand");
            sc.speed = 0;
            sc.stress = false;
            d.config.erase("road");
        }
        sc.duration = Us(secondsTotal) * 1000000;
        auto p = d.controllerParams();
        p.enhanced = p.adaptive = p.recovery = true;
        require(p.rate.dt == (half ? 500 : 1000) && p.rate.motor == 1000 && p.rate.inner == 2000 &&
                    p.rate.outer == 10000 && p.wheel.limit == 8 && p.gimbal.limit == 4,
                "D250 or timing");
        const double load =
            d.config.contains("challenge") ? d.config.at("challenge").value("payload_kg", 0.) : 0.;
        Model model(d, Fixture::Free);
        int phase = s.value("phase_ms", 0);
        require(phase >= 0 && phase < 40 && (!phase || model.pulse.enabled()), "pulse phase");
        model.pulse.onset += phase * 1000;
        Environment env(model, false, PhysicsStep::ReuseForward);
        Evaluation score(p, sc);
        if (!stand)
            score.road.emplace().road = road;
        Log log(p, model.gimbalRetention, road, record ? trace + i * steps * cols : nullptr);
        score.log = &log;
        env.sink = &score;
        Predictive ctrl(p, sc.stage,
                        MpcSettings{.stress = sc.stress, .brake = sc.maneuver == Maneuver::Brake});
        ctrl.reset(env.reset(p, sc).metadata);
        const auto pulse = s.value("test_bias", Preference{});
        const int begin = s.value("test_ms", 5000), duration = s.value("test_duration", 250);
        Signals signals;
        int ms = 0, decisions = 0;
        while (env.end == End::None) {
            const auto &o = env.observation();
            const auto due = p.rate.at(o.now_us);
            const auto start = Clock::now();
            if (due.imu_encoder)
                signals.sense(o, p.r);
            log.infer = 0;
            if (ms % interval == 0) {
                const auto k = i * length + decisions++;
                float *row = dst + k * rowSize;
                const auto *eps = random + k * 15;
                const auto x = signals.features(o, p, d.mode == "linear_density", ctrl.preference());
                std::copy(x.begin(), x.end(), row);
                auto *a = row + inputs + on::priv;
                if (policy) {
                    const auto before = Clock::now();
                    const auto mu = net.mean(x);
                    log.infer = micros(before, Clock::now());
                    // Exogenous matrix, fixed per block. Independent innovations preserve
                    // a nonsingular conditional Gaussian for every PPO decision.
                    const float norm = std::sqrt(1 + x[39] * x[39] + x[40] * x[40] + x[41] * x[41]);
                    for (int j = 0; j < 3; j++) {
                        const auto *b = eps + 3 + 4 * j;
                        const float shift = float(smooth * sigma) *
                                            (b[0] + b[1] * x[39] + b[2] * x[40] + b[3] * x[41]) / norm;
                        const float raw =
                            mu[j] + shift + float(sigma * std::sqrt(1 - smooth * smooth)) * eps[j];
                        require(std::isfinite(raw), "invalid action");
                        const float action = std::tanh(raw) * (mode == "gated" ? x[41] : 1.f);
                        log.request[j] = MpcBias::maximum[j] * action;
                        a[j] = mu[j];
                        a[3 + j] = shift;
                        a[6 + j] = raw;
                        a[9 + j] = action;
                    }
                }
                if (mode == "probe")
                    log.request = signals.probe(o);
                if (mode == "pulse")
                    log.request = (ms >= begin && ms < begin + duration) ? pulse : Preference{};
                if (mode != "native")
                    ctrl.prefer(log.request);
                log.monitor.cost = a + 12;
                log.monitor.cost[on::costs] = float(std::abs(env.last().truth.x - log.monitor.path.x));
            }
            auto cmd = ctrl.update(o, due);
            log.control = micros(start, Clock::now());
            log.filtered = ctrl.preference();
            if (ms % interval == 0) {
                auto *priv = dst + (i * length + decisions - 1) * rowSize + inputs;
                on::critic(priv, env.last().truth, road, d, load, double(ms) / (1000 * secondsTotal),
                           score.rad.maximum, log.monitor.path);
            }
            log.monitor.base = cmd;
            env.step(cmd, int(p.rate.motor / p.rate.dt), ctrl.info);
            if (record) {
                const auto index = size_t(ms * (half ? 2 : 1));
                const auto &timing = env.times[index];
                trace[(size_t(i) * steps + index) * cols + cols - 1] =
                    timing.sense + timing.estimate + log.control;
            }
            ms++;
        }
        auto r = score.metrics(env);
        r["decisions"] = decisions;
        if (record)
            std::fill(log.dst, trace + (i + 1) * steps * cols, 0.);
        return r;
    });
    return py::make_tuple(Json(rows).dump(), data, traces);
}
} // namespace traybot::rl::high
namespace traybot::rl {
void bindHigh(py::module_ &m) {
    m.def("high", &high::sample);
    m.attr("high_size") = high::Policy::size;
}
} // namespace traybot::rl
