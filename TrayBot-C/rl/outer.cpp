#include "outer.hpp"
#include "e6.hpp"
#include "online.hpp"

namespace traybot::rl::outer {
namespace on = student::online;
// E6 telemetry 0:22, raw delivery/valid/reserved 22:28, MPC action/status 28:35,
// limited 35:39, encoder/IMU 39:47, joint states 47:81, lever and timing 81:88.
constexpr int cols = 88, rowSize = inputs + on::priv + 12 + on::costs + 2;
struct Log final : Sink {
    e6::Record common;
    on::Monitor monitor;
    OuterMove delivered{};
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
        add(delivered.delta);
        *q++ = delivered.valid;
        *q++ = 0;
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
                 const Array &weights, const Array &noise, int jobs, bool record, bool stand,
                 int secondsTotal) {
    const auto specs = Json::parse(cases);
    const int n = int(specs.size());
    require(n > 0 && n <= 24 && jobs > 0 && jobs <= 24 && (hz == 50 || hz == 100),
            "invalid high-level batch");
    require(secondsTotal == 16 || (secondsTotal == 128 && stand && n == 1), "invalid duration");
    const bool policy = mode == "policy";
    require(policy || mode == "hold", "invalid mode");
    const bool half = specs.at(0).value("half", false);
    const int length = secondsTotal * hz, interval = 1000 / hz,
              steps = secondsTotal * (half ? 2000 : 1000);
    require(noise.ndim() == 3 && noise.shape(0) == n && noise.shape(1) == length && noise.shape(2) == 4,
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
        const auto fixture = s.value("test", std::string("road"));
        const bool flat = stand || fixture != "road";
        if (flat) {
            require(road.kind == "flat" &&
                        (stand || fixture == "stand" || fixture == "M3" || fixture == "M4"),
                    "invalid fixture");
            d.config.erase("road");
            if (fixture == "M4") {
                sc.stage = Stage::M4;
                perturb(sc, d);
            }
            if (stand || fixture == "stand") {
                sc.speed = 0;
                sc.stress = false;
            }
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
        Environment env(model, false, PhysicsStep::ReuseForward);
        Evaluation score(p, sc);
        if (!flat)
            score.road.emplace().road = road;
        Log log(p, model.gimbalRetention, road, record ? trace + i * steps * cols : nullptr);
        score.log = &log;
        env.sink = &score;
        const MpcSettings settings{.stress = sc.stress, .brake = sc.maneuver == Maneuver::Brake};
        Driver ctrl(p, sc.stage, settings, policy ? &net : nullptr, hz, d.mode == "linear_density");
        auto meta = env.reset(p, sc).metadata;
        ctrl.reset(meta);
        std::unique_ptr<Predictive> shadow;
        if (!policy) {
            shadow = std::make_unique<Predictive>(p, sc.stage, settings);
            shadow->reset(meta);
        }
        int ms = 0, decisions = 0;
        float *label = nullptr;
        while (env.end == End::None) {
            const auto &o = env.observation();
            const auto due = p.rate.at(o.now_us);
            if (shadow) {
                shadow->update(o, due);
                ctrl.teacher = shadow->delivered();
            }
            bool sample = ms % interval == 0;
            if (sample)
                std::copy_n(random + 4 * (i * length + decisions), 4, ctrl.noise.begin());
            const auto start = Clock::now();
            auto cmd = ctrl.update(o, due);
            log.control = micros(start, Clock::now());
            log.infer = ctrl.inference;
            log.delivered = ctrl.delivered();
            if (shadow && ms >= 10 && (ms - 10) % interval == 0 && log.delivered.valid &&
                shadow->info.prediction.sample == o.now_us - 10000) {
                for (int j = 0; j < 4; j++)
                    label[96 + j] = float(clip(log.delivered.delta[j] / caps[j], 1.));
                label[114] = 1;
            }
            if (sample) {
                label = dst + (i * length + decisions++) * rowSize;
                std::copy(ctrl.x.begin(), ctrl.x.end(), label);
                std::copy(ctrl.mu.begin(), ctrl.mu.end(), label + 88);
                for (int j = 0; j < 4; j++) {
                    label[92 + j] = ctrl.raw[j];
                    if (policy)
                        label[96 + j] = std::tanh(ctrl.raw[j]);
                }
                log.monitor.cost = label + 100;
                label[113] = float(std::abs(env.last().truth.x - log.monitor.path.x));
            }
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
        r["speed"] = sc.speed;
        r["yaw"] = sc.yaw;
        r["decisions"] = decisions;
        if (record)
            std::fill(log.dst, trace + (i + 1) * steps * cols, 0.);
        return r;
    });
    return py::make_tuple(Json(rows).dump(), data, traces);
}
} // namespace traybot::rl::outer
namespace traybot::rl {
void bindOuter(py::module_ &m) {
    m.def("outer", &outer::sample);
    m.attr("outer_size") = outer::Policy::size;
}
} // namespace traybot::rl
