#include "e6.hpp"
#include "v74.hpp"
namespace traybot::v72 {
using namespace rl;
using Matrix = py::array_t<float, py::array::c_style>;
constexpr int width = 32;
constexpr v7::Servo servo{1., 32., .9};
struct Record final : Sink {
    float *out{};
    Four goal{};
    bool detail{}, fusionTrace{};
    double alpha{};
    v75::Tracking joint{};
    double park{}, local{};
    void write(const Frame &f) noexcept override {
        auto &t = f.truth;
        std::array<double, width> x{t.forward,
                                    t.yaw,
                                    t.lean / deg,
                                    t.x,
                                    t.y,
                                    t.pitch,
                                    t.angle[0],
                                    t.angle[1],
                                    eigen(t.ball).norm() * 1000,
                                    f.obs.reference.forward_mps,
                                    f.obs.reference.yaw_radps,
                                    f.obs.sensors.body.specific_force[2],
                                    double(t.wheelTouch[0]),
                                    double(t.wheelTouch[1]),
                                    t.normal[0],
                                    t.normal[1],
                                    park,
                                    local,
                                    goal[0],
                                    goal[1],
                                    joint.goal[2],
                                    joint.goal[3],
                                    f.applied.left,
                                    f.applied.right,
                                    double(f.saturated(0) || f.saturated(1)),
                                    f.obs.forward_mps,
                                    f.obs.yaw_radps,
                                    double(f.obs.ball.last_measurement.valid),
                                    t.roll,
                                    f.rates[0],
                                    f.rates[1],
                                    t.bodyRate};
        out = std::copy(x.begin(), x.end(), out);
        if (detail) {
            // Analysis only, post-step data cannot flow back into the policy.
            for (double v :
                 {goal[2], goal[3], joint.rate[0], joint.rate[1], t.absolute[0], t.absolute[1],
                  t.ball[0], t.ball[1], t.velocity[0], t.velocity[1], f.applied.pitch, f.applied.roll,
                  f.obs.sensors.tray.specific_force[0], f.obs.sensors.tray.specific_force[1],
                  double(f.saturated(2)), double(f.saturated(3))})
                *out++ = v;
        }
        if (fusionTrace)
            *out++ = alpha;
    }
};
template <bool incremental>
py::tuple evaluate(const std::string &root, const std::string &json, const Array &weights, bool probe) {
    auto specs = Json::parse(json);
    int n = int(specs.size());
    v7::Net net{weights.data(), false};
    const int features = specs.at(0).value("features", -1);
    require(v74::valid(features) && weights.ndim() == 1 &&
                weights.size() == net.size() + (probe ? 0 : v74::weightOffset(features)) && n > 0 &&
                n <= 24,
            "V72 evaluation");
    int ms = specs[0].value("ms", 16000);
    bool half = specs[0].value("half", false);
    require(ms > 0 && ms <= 128000, "duration");
    const bool detail = specs[0].value("servo_trace", false);
    const bool fusionTrace = specs[0].value("fusion_trace", false);
    require(!fusionTrace || v75::fused(features), "expected fusion policy");
    const int stride = width + (detail ? 16 : 0) + int(fusionTrace);
    Matrix data({n, ms * (1 + int(half)), stride});
    auto ptr = data.mutable_data();
    std::fill_n(ptr, data.size(), 0.f);
    auto rows = parallelTrials(
        root, specs, 24,
        [&](const Trial &trial, int i) {
            auto s = specs.at(i);
            auto cfg = trial.design.config;
            auto r = Road::load(cfg.at("road"));
            auto sc = trial.sc;
            auto test = s.value("test", std::string("road"));
            require(half == s.value("half", false) && ms == s.value("ms", 16000), "mixed clocks");
            if (test != "road") {
                require((test == "M3" || test == "stand") && r.kind == "flat", "fixture");
                cfg.erase("road");
            }
            auto design = assemble(cfg, trial.design.envelopes, false);
            cfg.erase("challenge");
            auto p = assemble(cfg, trial.design.envelopes, false).p;
            p.enhanced = p.adaptive = true;
            sc.duration = Us(ms) * 1000;
            Model model(design, Fixture::Free);
            if (test == "stand") {
                sc.stage = Stage::Drive;
                sc.speed = 0;
                sc.tilt = deg * s.value("tilt", 0.);
                sc.offset = {s.value("dx", 0.), s.value("dy", 0.)};
                model.pulse.force = {s.value("fx", 0.), s.value("fy", 0.)};
                model.pulse.onset = Us(1000) * s.value("onset_ms", 5000);
            }
            Environment env(model, false, PhysicsStep::ReuseForward);
            Evaluation score(p, sc);
            if (test == "road")
                score.road.emplace().road = r;
            Record rec;
            rec.out = ptr + i * ms * (1 + int(half)) * stride;
            rec.detail = detail;
            rec.fusionTrace = fusionTrace;
            score.log = &rec;
            env.sink = &score;
            env.reset(p, sc);
            v7::Memory mem{};
            v74::Reference reference{};
            int flags = s.value("features", -1);
            require(flags == features && (flags < 0 || (incremental && !probe)),
                    "features require V7.4");
            auto mode = design.mode == "linear_density";
            int start = s.value("probe_ms", 0);
            double center = 0;
            for (int tick = 0; env.end == End::None; tick += 2) {
                auto &o = env.observation();
                reference.accumulate(o, flags);
                if (tick % 20 == 0) {
                    auto x = mem.sense(p, o, mode, false, incremental && !probe);
                    rec.park = mem.parked;
                    rec.local = x[150] * .15;
                    if (!probe) {
                        if (flags >= 0)
                            reference.sample(mem, x, o, o.reference, flags);
                        auto u = flags >= 0 ? reference.mean(net, flags)
                                            : mean(net, encode(mem, x, o), incremental);
                        rec.alpha = reference.fusion.alpha;
                        Four raw{u[0], u[1], u[2], u[3]};
                        rec.goal = incremental
                                       ? reference.target(flags, raw, o.sensors.wheels.rate, mem.last)
                                       : target(raw, mem.last);
                    } else if (tick < start) {
                        // Diagnostic only. Establish rolling conditions with the frozen V7.1 baseline.
                        auto u = net.mean(x);
                        rec.goal = v7::Servo::target({u[0], u[1], u[2], u[3]}, mem.last);
                    } else if constexpr (incremental) {
                        const bool pulse = tick - start < s.value("pulse_ms", 200);
                        rec.goal = v73::target({pulse ? s.value("common", 0.) : 0.,
                                                pulse ? s.value("diff", 0.) : 0., 0., 0.},
                                               o.sensors.wheels.rate, mem.last);
                    } else {
                        if (tick == start) {
                            auto &w = o.sensors.wheels;
                            center = 2 * std::atanh(clip((w.rate[0] + w.rate[1]) / 72., .98));
                        }
                        rec.goal = target({center + s.value("common", 0.), s.value("diff", 0.), 0, 0},
                                          mem.last);
                    }
                }
                env.step(v75::apply(servo, p, o, rec.goal, flags, &rec.joint),
                         int(p.rate.inner / p.rate.dt));
            }
            return score.metrics(env);
        },
        false);
    return py::make_tuple(Json(rows).dump(), data);
}
} // namespace traybot::v72
void bindV72(pybind11::module_ &m) {
    m.def("evaluate72", &traybot::v72::evaluate<false>);
    m.def("evaluate73", &traybot::v72::evaluate<true>);
    m.def("target73", [](const traybot::v7::Four &raw, const traybot::Vec2 &rates) {
        traybot::v7::Four last{};
        return traybot::v73::target(raw, rates, last);
    });
    m.def("pose73", [](double pitch, double roll, double rate) {
        traybot::v7::Memory mem{};
        traybot::Observation o{};
        o.pitch_rad = pitch;
        o.pitch_rate = rate;
        o.world_from_body = {std::cos(roll * .5), std::sin(roll * .5), 0., 0.};
        return mem.sense({}, o, false, false, true);
    });
    m.def("risk73", &traybot::v73::risk);
    m.def("resolve75", [](const traybot::v7::Four &goal, double pitch, const traybot::Quat &q,
                          const traybot::Vec3 &gyro) {
        traybot::Observation o{};
        o.pitch_rad = pitch;
        o.world_from_body = q;
        o.sensors.body.gyro = gyro;
        auto t = traybot::v75::resolve(o, goal);
        return pybind11::make_tuple(t.goal, t.rate);
    });
    m.def("combine75e",
          [](const traybot::v7::Four &base, const traybot::v7::Four &delta, const traybot::Vec2 &rates) {
              traybot::v7::Four last{};
              return traybot::v75e::combine(
                  {float(base[0]), float(base[1]), float(base[2]), float(base[3])}, delta, rates, last);
          });
    m.def(
        "gate75f",
        [](const std::vector<traybot::v72::Input> &samples, float scale, bool anticipate) {
            traybot::v75f::Fusion f;
            const float config[]{0, 1, scale};
            std::vector<double> out;
            for (const auto &x : samples)
                out.push_back(f.advance(x, config, anticipate));
            return out;
        },
        pybind11::arg("samples"), pybind11::arg("scale") = 0.f, pybind11::arg("anticipate") = false);
    m.attr("dim72") = traybot::v72::dim;
}
