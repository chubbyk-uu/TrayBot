#include "actor.hpp"
#include "trial.hpp"
namespace py = pybind11;
namespace traybot::rl {
void bindHigh(py::module_ &);
void bindV61(py::module_ &);
void bindOuter(py::module_ &);
namespace {
constexpr int samples = 16000000 / period;
constexpr int columns = inputs + 12 + 8;

// Optional post-step diagnostics. These values never enter the policy features.
struct Trace final : Sink {
    static constexpr std::array names{"t_us",    "pivot_a",    "pivot_vx",  "pivot_vy",  "pitch",
                                      "roll",    "tray_pitch", "tray_roll", "forward",   "yaw",
                                      "x",       "ball_x",     "ball_y",    "ball_z",    "ball_vx",
                                      "ball_vy", "force",      "normal_L",  "normal_R",  "tau_L",
                                      "tau_R",   "tau_P",      "tau_T",     "wheel_L_x", "wheel_R_x"};
    using Row = std::array<double, names.size()>;
    std::vector<Row> rows;
    double arm{};
    void write(const Frame &f) noexcept override {
        const auto &t = f.truth;
        const auto &q = f.qpos;
        const Eigen::Quaterniond body(q[3], q[4], q[5], q[6]);
        const V3 v = xyz(f.qvel.data()) + body * xyz(f.qvel.data() + 3).cross(V3(0, 0, arm));
        rows.push_back({double(f.t + f.dt),
                        t.pivotAccel,
                        v.x(),
                        v.y(),
                        t.pitch,
                        t.roll,
                        t.absolute[0],
                        t.absolute[1],
                        t.forward,
                        t.yaw,
                        t.x,
                        t.ball[0],
                        t.ball[1],
                        t.ballHeight,
                        t.velocity[0],
                        t.velocity[1],
                        t.ballForce,
                        t.normal[0],
                        t.normal[1],
                        f.applied.left,
                        f.applied.right,
                        f.applied.pitch,
                        f.applied.roll,
                        t.wheelX[0],
                        t.wheelX[1]});
    }
};

// A row holds causal policy input, Gaussian mean, sampled latent action, applied
// residual request, then scoring-only cost integrals from the completed interval.
Json episode(const Trial &trial, const Actor &actor, const float *noise, float *row, bool baseline,
             Trace *trace) {
    const auto &sc = trial.sc;
    const auto &d = trial.design;
    auto p = d.controllerParams();
    p.enhanced = p.adaptive = p.recovery = true;
    require(sc.duration == samples * period && period % p.rate.motor == 0, "incompatible schedule");
    Model model(d, Fixture::Free);
    Environment env(model);
    Evaluation score(p, sc);
    if (trace) {
        trace->arm = p.hO - p.r;
        trace->rows.reserve(sc.duration / p.rate.dt);
        score.log = trace;
    }
    score.road.emplace().road = Road::load(d.config.at("road"));
    env.sink = &score;
    MpcSettings options;
    options.stress = sc.stress;
    options.brake = sc.maneuver == Maneuver::Brake;
    Predictive controller(p, sc.stage, options);
    controller.reset(env.reset(p, sc).metadata);
    Features state{};
    Action delta{};
    int count = 0;
    const int hold = int(p.rate.motor / p.rate.dt);
    while (env.end == End::None) {
        if (count >= samples || env.observation().now_us != count * period)
            throw std::runtime_error("decision clock mismatch");
        observe(state, env.observation());
        const auto mu = baseline ? Action{} : actor.mean(state);
        const float wheelGain = actor.wheelGain(env.observation(), p.jerk / p.g);
        std::copy(state.begin(), state.end(), row);
        for (int a = 0; a < 4; ++a) {
            float raw = mu[a] + (noise ? noise[4 * count + a] : 0.f);
            if (!std::isfinite(raw))
                throw std::runtime_error("non-finite policy output");
            const float limit = limits[a] * (a < 2 ? wheelGain : 1.f);
            delta[a] += blend * (limit * std::tanh(raw) - delta[a]);
            row[inputs + a] = mu[a];
            row[inputs + 4 + a] = raw;
            row[inputs + 8 + a] = delta[a];
        }
        auto *cost = row + inputs + 12;
        const double oldPeak = score.rad.maximum;
        for (Us t = 0; t < period && env.end == End::None; t += p.rate.motor) {
            StepResult result;
            if (baseline) {
                result = env.tick(controller);
            } else {
                const auto &obs = env.observation();
                auto command = controller.update(obs, p.rate.at(obs.now_us));
                result = env.step(add(command, delta), hold, controller.info);
            }
            const auto &c = result.cost;
            cost[0] += float(c.ball);
            cost[1] += float(c.ballSpeed);
            cost[2] += float(c.tilt);
            cost[3] += float(c.speed);
            cost[4] += float(c.yaw);
            cost[5] += float(c.torque);
            cost[6] += float(c.slew);
        }
        cost[7] = float(score.rad.maximum - oldPeak);
        ++count;
        row += columns;
    }
    auto result = score.metrics(env);
    result["decisions"] = count;
    result["terminated"] = env.end != End::Time;
    result["truncated"] = env.end == End::Time;
    return result;
}

py::tuple rollout(const std::string &root, const std::string &cases, const Array &weights,
                  const std::optional<Array> &noise, int jobs, bool baseline, bool record, bool mirror,
                  bool rateWeighted) {
    const auto specs = Json::parse(cases);
    require(specs.is_array() && !specs.empty() && specs.size() <= 128, "expected 1..128 cases");
    const int n = int(specs.size());
    require(!record || n == 1, "trace requires exactly one case");
    Trace trace;
    require(jobs >= 1 && jobs <= 128, "expected 1..128 workers");
    require(weights.ndim() == 1 && weights.size() == Actor::size, "wrong actor dimensions");
    Actor actor;
    actor.mirror = mirror;
    actor.rateWeighted = rateWeighted;
    std::copy_n(weights.data(), Actor::size, actor.weights.begin());
    for (float x : actor.weights)
        if (!std::isfinite(x))
            throw std::invalid_argument("non-finite actor weights");
    require(!noise || (!baseline && noise->ndim() == 3 && noise->shape(0) == n &&
                       noise->shape(1) == samples && noise->shape(2) == 4),
            "wrong exploration dimensions");
    const auto *eps = noise ? noise->data() : nullptr;
    Array batch({n, samples, columns});
    float *data = batch.mutable_data();
    std::fill_n(data, batch.size(), 0.f);
    auto reports = parallelTrials(root, specs, jobs, [&](const Trial &trial, int k) {
        return episode(trial, actor, eps ? eps + k * samples * 4 : nullptr, data + k * samples * columns,
                       baseline, record ? &trace : nullptr);
    });
    if (record) {
        py::dict result;
        for (size_t j = 0; j < trace.names.size(); ++j) {
            py::array_t<double> values(trace.rows.size());
            for (size_t i = 0; i < trace.rows.size(); ++i)
                values.mutable_at(i) = trace.rows[i][j];
            result[trace.names[j]] = values;
        }
        return py::make_tuple(batch, Json(reports).dump(), result);
    }
    return py::make_tuple(batch, Json(reports).dump());
}
} // namespace
} // namespace traybot::rl

PYBIND11_MODULE(traybot_rl, module) {
    using namespace traybot::rl;
    bindC(module);
    bindHold(module);
    bindStudent(module);
    bindHigh(module);
    bindOuter(module);
    bindV61(module);
    module.attr("inputs") = inputs;
    module.attr("width") = width;
    module.attr("odd") = odd;
    module.attr("samples") = samples;
    module.attr("parameters") = Actor::size;
    module.attr("hidden") = Actor::hidden;
    module.attr("latent") = Actor::latent;
    module.def("rollout", &rollout, py::arg("root"), py::arg("cases"), py::arg("weights").noconvert(),
               py::arg("noise").noconvert() = py::none(), py::arg("jobs") = 1,
               py::arg("baseline") = false, py::arg("record") = false, py::arg("mirror") = false,
               py::arg("rate_weighted") = false);
}
