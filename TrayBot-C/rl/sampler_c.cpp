#include "actor_c.hpp"
#include "trial.hpp"

namespace traybot::rl {
namespace c {
constexpr int privileged = 24, costs = 11, cols = count + privileged + 16 + costs;
constexpr int traceWidth = 1 + 7 * 4 + 18 + 16;
struct Settings {
    int period, length;
    bool shortTask, trim, baseline;
    Action limits;
    float blend, scale;
    bool gate, reuseForward;
};

// Read only the state at the start of the decision. The actor has already run.
void criticInput(float *out, const Truth &t, const Road &road, const Design &d, double load,
                 double elapsed, double peak) {
    const auto slope = road.kind == "uphill" ? 1. : road.kind == "downhill" ? -1. : 0.;
    const auto local = road.kind == "step" ? 1. : road.kind == "groove" || road.kind == "pit" ? -1. : 0.;
    const std::array<double, privileged> state{t.ball[0] / .05,
                                               t.ball[1] / .05,
                                               t.velocity[0] / .4,
                                               t.velocity[1] / .4,
                                               t.normal[0] / 100,
                                               t.normal[1] / 100,
                                               double(t.wheelTouch[0]),
                                               double(t.wheelTouch[1]),
                                               (road.start - t.x) / 3,
                                               (road.end() - t.x) / 3,
                                               road.amplitude / .05,
                                               road.grade * slope / 20,
                                               road.side == "left"    ? 1.
                                               : road.side == "right" ? -1.
                                                                      : 0.,
                                               local,
                                               double(road.sharp),
                                               d.muWheel,
                                               d.muBall,
                                               load,
                                               t.roll / .15,
                                               t.lean / .3,
                                               t.forward / 3,
                                               t.yaw / 2,
                                               elapsed,
                                               peak / .10};
    for (int j = 0; j < privileged; ++j)
        out[j] = float(std::clamp(state[j], -5., 5.));
}

struct Monitor final : Sink {
    const Params &p;
    const double retention;
    double *trace;
    MotorCommand base{};
    float *cost{};
    std::array<double, 4> delivered{}, baseClip{}, baseDrive{};
    explicit Monitor(const Params &params, double lag, double *log)
        : p(params), retention(lag), trace(log) {}
    void write(const Frame &f) noexcept override {
        const auto &t = f.truth;
        auto sq = [](double x) { return x * x; };
        const double dt = seconds(f.dt);
        const double v = std::abs(t.forward - f.obs.reference.forward_mps);
        const double r = std::hypot(t.ball[0], t.ball[1]);
        cost[0] += float(dt * v);
        cost[1] += float(dt * std::max(0., v - .07));
        cost[2] += float(dt * std::abs(t.yaw - f.obs.reference.yaw_radps));
        cost[3] += float(dt * r * r);
        cost[4] += float(dt * sq(std::max(0., r - .05)));
        cost[5] += float(dt * sq(t.lean));
        cost[6] += float(dt * eigen(t.velocity).squaredNorm());
        cost[8] += float(dt);
        if (p.rate.at(f.t).actuator) {
            const auto clipped = applyLimits(p, base, f.rates);
            baseClip = values(clipped);
            baseDrive = values(driveTorque(p, clipped, f.obs.previous_applied, f.rates, retention));
        }
        for (int i = 0; i < 4; ++i)
            delivered[i] += dt * sq(values(f.applied)[i] - baseDrive[i]);
        if (trace) {
            *trace++ = double(f.t);
            for (auto a : {values(base), baseClip, values(f.request), values(f.limited), baseDrive,
                           values(f.applied), f.rates})
                trace = std::copy(a.begin(), a.end(), trace);
            trace = std::copy(f.qpos.begin(), f.qpos.end(), trace);
            trace = std::copy(f.qvel.begin(), f.qvel.end(), trace);
        }
    }
};

Json sample(const Trial &trial, const Settings &cfg, const Policy &policy, const float *noise,
            float *row, double *trace) {
    auto sc = trial.sc;
    if (cfg.shortTask)
        sc.duration = 7000000;
    const auto &d = trial.design;
    auto p = d.controllerParams();
    p.enhanced = p.adaptive = p.recovery = true;
    require(sc.duration == cfg.length * cfg.period && cfg.period % p.rate.motor == 0,
            "invalid C schedule");
    Model model(d, Fixture::Free);
    Environment env(model, false, cfg.reuseForward ? PhysicsStep::ReuseForward : PhysicsStep::Full);
    Evaluation score(p, sc);
    auto &road = score.road.emplace().road;
    road = Road::load(d.config.at("road"));
    const double load =
        d.config.contains("challenge") ? d.config.at("challenge").value("payload_kg", 0.) : 0.;
    Monitor monitor(p, model.gimbalRetention, trace);
    score.log = &monitor;
    env.sink = &score;
    MpcSettings options;
    options.stress = sc.stress;
    options.brake = sc.maneuver == Maneuver::Brake;
    Predictive controller(p, sc.stage, options);
    controller.reset(env.reset(p, sc).metadata);
    Window state{};
    Action delta{};
    float multiplier = cfg.gate ? 0.f : cfg.scale;
    const float decay = float(std::exp(-seconds(cfg.period) / .120));
    int n = 0;
    while (env.end == End::None) {
        auto now = env.observation().now_us;
        if (n >= cfg.length || now != n * cfg.period)
            throw std::runtime_error("C decision clock mismatch");
        auto command = [&]() {
            const auto &o = env.observation();
            // The short training task removes the initial wait, retaining the jerk-limited ramp.
            if (cfg.shortTask)
                env.setReference(trajectory(p, sc, o.now_us + 1900000));
            return controller.update(o, p.rate.at(o.now_us));
        };
        auto u = command();
        append(state, p, env.observation(), u, delta);
        auto mu = cfg.baseline ? Action{} : policy.mean(state);
        if (cfg.gate && n + 1 >= frames)
            multiplier = std::max(innovation(state, p.r), multiplier * decay);
        const float gain = activity(state) * multiplier;
        std::copy(state.begin(), state.end(), row);
        const double peak = score.rad.maximum;
        criticInput(row + count, env.last().truth, road, d, load, double(now) / sc.duration, peak);
        auto *action = row + count + privileged;
        for (int i = 0; i < 4; ++i) {
            float raw = mu[i] + (noise ? noise[n * 4 + i] : 0.f);
            if (!std::isfinite(raw))
                throw std::runtime_error("invalid action");
            delta[i] += cfg.blend * (gain * cfg.limits[i] * std::tanh(raw) - delta[i]);
            action[i] = mu[i];
            action[4 + i] = raw;
            action[8 + i] = delta[i];
        }
        // Reference corrections start at the next inner tick. Never advance the controller twice.
        if (cfg.trim)
            controller.trayTrim = {delta[2], delta[3]};
        MotorCommand correction{delta[0], delta[1], cfg.trim ? 0. : delta[2], cfg.trim ? 0. : delta[3]};
        auto *cost = action + 16;
        monitor.cost = cost;
        monitor.delivered = {};
        cost[9] = gain;
        for (int t = 0; t < cfg.period && env.end == End::None; t += p.rate.motor) {
            if (t)
                u = command();
            monitor.base = u;
            env.step(u, int(p.rate.motor / p.rate.dt), controller.info,
                     cfg.baseline ? nullptr : &correction);
        }
        cost[7] = float(score.rad.maximum - peak);
        cost[10] = float(road.kind != "flat" && env.last().truth.x >= road.start - p.r &&
                         env.last().truth.x <= road.end() + p.r);
        for (int i = 0; i < 4; ++i)
            action[12 + i] = float(monitor.delivered[i] / cost[8]);
        ++n;
        row += cols;
    }
    auto result = score.metrics(env);
    if (cfg.shortTask)
        result["pass"] = nullptr; // Never count a shortened episode as an acceptance trial.
    result["decisions"] = n;
    result["terminated"] = env.end != End::Time;
    result["truncated"] = env.end == End::Time;
    return result;
}

py::tuple rolloutC(const std::string &root, const std::string &cases, const Array &weights,
                   const std::optional<Array> &noise, int jobs, bool baseline, bool record, int hz,
                   bool shortTask, bool trim, Action caps, float scale, bool gate,
                   bool reuseForward) {
    auto specs = Json::parse(cases);
    require(specs.is_array() && !specs.empty() && specs.size() <= 128 && jobs >= 1 && jobs <= 128,
            "invalid C batch");
    require(hz == 100 || hz == 200, "invalid frequency");
    require(scale >= 0 && scale <= 1 && (!gate || (hz == 100 && scale == 1)),
            "invalid residual gate or scale");
    require((!gate && scale == 1) || (!baseline && !noise && !shortTask),
            "residual gating requires deterministic policy evaluation");
    int n = int(specs.size()), length = (shortTask ? 7 : 16) * hz;
    require(!record || n == 1, "trace requires one case");
    require(weights.ndim() == 1 && weights.size() == Policy::size, "wrong C policy size");
    auto policy = std::make_unique<Policy>();
    std::copy_n(weights.data(), Policy::size, policy->weights.begin());
    for (auto x : policy->weights)
        if (!std::isfinite(x))
            throw std::invalid_argument("invalid weight");
    for (int i = 0; i < 4; ++i)
        require(caps[i] >= 0 && caps[i] <= (i < 2  ? 4.f
                                            : trim ? .05f
                                                   : 1.5f),
                "invalid residual authority");
    require(caps[0] == caps[1], "wheel limits must respect symmetry");
    require(!noise || (!baseline && noise->ndim() == 3 && noise->shape(0) == n &&
                       noise->shape(1) == length && noise->shape(2) == 4),
            "wrong noise dimensions");
    const auto *eps = noise ? noise->data() : nullptr;
    Settings settings{1000000 / hz, length, shortTask, trim, baseline, caps,
                      hz == 100 ? .8f : 1 - std::sqrt(.2f), scale, gate, reuseForward};
    Array batch({n, length, cols});
    auto *data = batch.mutable_data();
    std::fill_n(data, batch.size(), 0.f);
    py::array_t<double> trace({record ? (shortTask ? 14000 : 32000) : 0, traceWidth});
    double *log = record ? trace.mutable_data() : nullptr;
    auto reports = parallelTrials(root, specs, jobs, [&](const Trial &trial, int k) {
        return sample(trial, settings, *policy, eps ? eps + k * length * 4 : nullptr,
                      data + k * length * cols, log);
    });
    if (record)
        trace.resize({reports[0]["counts"]["physics"].get<int>(), traceWidth});
    return py::make_tuple(batch, Json(reports).dump(), trace);
}
} // namespace c
void bindC(py::module_ &module) {
    module.attr("c_channels") = c::channels;
    module.attr("c_inputs") = c::count;
    module.attr("c_sizes") = py::make_tuple(c::Policy::size, c::Policy::hidden, c::privileged);
    module.attr("c_swaps") = c::swaps;
    module.attr("c_odd") = c::extraOdd;
    module.def("c_roll", &c::roll);
    module.def("c_innovation", &c::innovation);
    module.def("rollout_c", &c::rolloutC, py::arg("root"), py::arg("cases"),
               py::arg("weights").noconvert(), py::arg("noise").noconvert(), py::arg("jobs"),
               py::arg("baseline"), py::arg("record"), py::arg("hz"), py::arg("short"), py::arg("trim"),
               py::arg("caps"), py::arg("scale") = 1.f, py::arg("gate") = false,
               py::arg("reuse_forward") = false);
}
} // namespace traybot::rl
