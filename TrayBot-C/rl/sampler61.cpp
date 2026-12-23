#include "e6.hpp"
#include "online.hpp"
#include "outer61.hpp"

namespace traybot::rl::v61 {
namespace on = student::online;
// 22 E6 metrics, four delivered moves, validity, inference, update,
// complete cycle, limited torque. Sample rows extend V6's 115 columns.
constexpr int cols = 34, rowSize = 115 + inputs - 48;
struct Log final : Sink {
    e6::Record common;
    on::Monitor monitor;
    OuterMove delivered{};
    double *dst{};
    bool manual{};
    MotionCommand shaped{};
    double infer{}, control{};
    explicit Log(const Params &p, double retention, Road road, double *record)
        : monitor(p, retention, nullptr), dst(record) {
        common.road = road;
    }
    void write(const Frame &f) noexcept override {
        if (manual) {
            Frame graded = f;
            graded.obs.reference = shaped;
            monitor.write(graded);
        } else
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
        *q++ = infer;
        *q++ = control;
        *q++ = 0;
        add(values(f.limited));
        dst += cols;
    }
};

py::tuple sample(const std::string &root, const std::string &cases, int hz, const Array &weights,
                 const Array &noise, int jobs, bool record,
                 const py::array_t<double, py::array::c_style> &commands) {
    constexpr int secondsTotal = 16;
    const auto specs = Json::parse(cases);
    const int n = int(specs.size());
    require(n > 0 && n <= 24 && jobs > 0 && jobs <= 24 && (hz == 50 || hz == 100),
            "invalid high-level batch");
    require(commands.ndim() == 3 && commands.shape(0) == n && commands.shape(1) == 1600 &&
                commands.shape(2) == 2,
            "command shape");
    const auto *cmds = commands.data();
    const bool half = specs.at(0).value("half", false);
    const int length = secondsTotal * hz, interval = 1000 / hz,
              steps = secondsTotal * (half ? 2000 : 1000);
    require(noise.ndim() == 3 && noise.shape(0) == n && noise.shape(1) == length && noise.shape(2) == 4,
            "invalid noise");
    Policy net;
    {
        require(weights.ndim() == 1 && weights.size() == Policy::size, "invalid network");
        std::copy_n(weights.data(), Policy::size, net.weights.begin());
        for (float w : net.weights)
            require(std::isfinite(w), "non-finite weight");
    }
    for (auto v : std::span(noise.data(), noise.size()))
        require(std::isfinite(v), "nonfinite noise");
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
        const bool manual = fixture == "drive";
        const bool flat = fixture != "road";
        if (manual) {
            auto cfg = d.config;
            cfg["drive_profile"] = s.value("sport", false) ? "sport" : "standard";
            d = assemble(cfg, readJson(fs::path(root) / "boxes_mm.json"));
            sc.stage = Stage::Drive;
            sc.stress = false;
        }
        if (flat) {
            require(road.kind == "flat" &&
                        (manual || fixture == "stand" || fixture == "M3" || fixture == "M4"),
                    "invalid fixture");
            d.config.erase("road");
            if (fixture == "M4") {
                sc.stage = Stage::M4;
                perturb(sc, d);
            }
            if (manual || fixture == "stand") {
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
        Driver ctrl(p, sc.stage, settings, net, hz, d.mode == "linear_density");
        ctrl.reset(env.reset(p, sc).metadata);
        log.manual = manual;
        Shaper forward, turn;
        int ms = 0, decisions = 0;
        float *label = nullptr;
        while (env.end == End::None) {
            const auto &o = env.observation();
            const auto due = p.rate.at(o.now_us);
            if (manual && due.outer) {
                auto q = cmds + 2 * (i * 1600 + ms / 10);
                require(std::abs(q[0]) <= p.vNom && std::abs(q[1]) <= p.yawNom, "bad drive");
                env.setReference({q[0], q[1]});
                log.shaped = {forward.advance(q[0], p.vNom, p.aNom, p.jerk, .01, true),
                              turn.advance(q[1], p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
            }
            bool sample = ms % interval == 0;
            if (sample)
                std::copy_n(random + 4 * (i * length + decisions), 4, ctrl.noise.begin());
            const auto start = Clock::now();
            auto cmd = ctrl.update(o, due);
            log.control = micros(start, Clock::now());
            log.infer = ctrl.inference;
            log.delivered = ctrl.delivered();
            if (sample) {
                label = dst + (i * length + decisions++) * rowSize;
                std::copy_n(ctrl.x.begin(), 48, label);
                std::copy(ctrl.x.begin() + 48, ctrl.x.end(), label + 115);
                label[114] = manual ? float(log.shaped.forward_mps) : float(o.reference.forward_mps);
                std::copy(ctrl.mu.begin(), ctrl.mu.end(), label + 88);
                for (int j = 0; j < 4; j++) {
                    label[92 + j] = ctrl.raw[j];
                    label[96 + j] = ctrl.action[j];
                }
                log.monitor.cost = label + 100;
                label[113] = float(std::abs(env.last().truth.x - log.monitor.path.x));
            }
            if (ms % interval == 0) {
                auto *priv = dst + (i * length + decisions - 1) * rowSize + 48;
                on::critic(priv, env.last().truth, road, d, load, double(ms) / (1000 * secondsTotal),
                           score.rad.maximum, log.monitor.path);
            }
            log.monitor.base = cmd;
            env.step(cmd, int(p.rate.motor / p.rate.dt), ctrl.info);
            if (record) {
                const auto index = size_t(ms * (half ? 2 : 1));
                const auto &timing = env.times[index];
                trace[(size_t(i) * steps + index) * cols + 29] =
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
} // namespace traybot::rl::v61
namespace traybot::rl {
void bindV61(py::module_ &m) {
    m.def("v61", &v61::sample);
    m.attr("v61_size") = v61::Policy::size;
}
} // namespace traybot::rl
