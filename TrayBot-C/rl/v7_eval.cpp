#include "e6.hpp"
#include "v74.hpp"
#include "v76.hpp"

namespace traybot::v7 {
using namespace rl;
using Matrix = py::array_t<double, py::array::c_style>;
struct Driver {
    Net net;
    int features;
    v74::Reference ref{};
    Memory memory{};
    Four target{};
    MotorCommand held{};
    double inference{};
    MotorCommand update(const Params &p, const Observation &o, bool density, MotionCommand shaped) {
        inference = 0;
        ref.accumulate(o, features);
        if (o.now_us % 20000 == 0) {
            auto x = memory.sense(p, o, density, false, features >= -1);
            auto start = Clock::now();
            Eigen::Vector4f a;
            if (features >= 0) {
                ref.sample(memory, x, o, shaped, features);
                a = ref.mean(net, features);
            } else if (features == -1)
                a = v72::mean(net, v72::encode(memory, x, o), true);
            else
                a = net.mean(x);
            inference = micros(start, Clock::now());
            Four raw{a[0], a[1], a[2], a[3]};
            target = features >= -1 ? ref.target(features, raw, o.sensors.wheels.rate, memory.last)
                                    : Servo::target(raw, memory.last);
        }
        if (o.now_us % 2000 == 0)
            held = v75::apply(Servo{1., 32., .9}, p, o, target, features);
        return held;
    }
};
static py::tuple evaluate(const std::string &root, const std::string &cases, const Array &weights,
                          int jobs, const Matrix &stick, const Array *tray) {
    auto specs = Json::parse(cases);
    int n = int(specs.size());
    Net net{weights.data(), false};
    int features = n == 1 ? specs.at(0).value("drive_features", -2) : -2;
    if (!tray && features == -2)
        net.configure(weights.size());
    bool valid = tray ? !stick.size() && weights.ndim() == 1 && tray->ndim() == 1 &&
                            weights.size() == v76::Actor<false>::size &&
                            (tray->size() == v76::Actor<true>::size ||
                             tray->size() == v76::Actor<true>::splitSize)
                 : features == -2
                     ? (net.cruise || weights.size() == net.size())
                     : (v74::valid(features) && (stick.size() || v75::parallelHead(features)) &&
                        weights.size() == net.size() + v74::weightOffset(features));
    require(valid && n > 0 && n <= 24 && jobs > 0 && jobs <= 24, "V7 batch");
    bool manual = stick.size() > 0;
    require(!manual || (stick.ndim() == 2 && stick.shape(1) == 2 && stick.shape(0) <= 18000 && n == 1),
            "V7 manual");
    auto commands = stick.data();
    bool half = specs[0].value("half", false);
    int ticks = manual ? int(stick.shape(0)) * 10 : 16000;
    int steps = manual ? ticks : ticks * (half ? 2 : 1);
    Matrix data({n, steps, manual ? 28 : 22}), timing({n, manual ? 0 : ticks, 3});
    auto dst = data.mutable_data(), times = timing.mutable_data();
    std::fill_n(dst, data.size(), 0.);
    std::fill_n(times, timing.size(), 0.);
    auto rows = parallelTrials(
        root, specs, jobs,
        [&](const Trial &trial, int i) {
            auto d = trial.design;
            auto sc = trial.sc;
            auto &s = specs.at(i);
            auto road = Road::load(d.config.at("road"));
            auto fixture = s.value("test", std::string("road"));
            if (manual || fixture != "road") {
                require(road.kind == "flat", "flat fixture expected");
                d.config.erase("road");
                if (manual) {
                    d.config["drive_profile"] = s.value("sport", false) ? "sport" : "standard";
                    if (s.value("arena", false)) {
                        Road r;
                        r.kind = "arena";
                        r.configure(d.config.at("track"));
                        d.config["road"] = r.config();
                    }
                    d = assemble(d.config, d.envelopes, false);
                    sc.stage = Stage::Drive;
                    sc.maneuver = Maneuver::Straight;
                } else if (fixture == "M4") {
                    sc.stage = Stage::M4;
                    perturb(sc, d);
                } else
                    require(fixture == "M3" || fixture == "stand", "fixture");
                if (manual || fixture == "stand") {
                    sc.speed = 0;
                    sc.stress = false;
                }
            }
            sc.duration = Us(ticks) * 1000;
            auto cfg = d.config;
            cfg.erase("challenge");
            auto p = assemble(cfg, d.envelopes, false).p;
            p.enhanced = p.adaptive = true;
            require(p.rate.dt == (half ? 500 : 1000) && p.wheel.limit == 8 && p.gimbal.limit == 4,
                    "D250");
            Model model(d, Fixture::Free);
            Environment env(model, false, PhysicsStep::ReuseForward);
            Evaluation score(p, sc);
            e6::Record log;
            auto row = dst + i * steps * (manual ? 28 : 22);
            if (!manual) {
                if (fixture == "road")
                    score.road.emplace().road = road;
                log.at = row;
                log.road = road;
                score.log = &log;
            }
            env.sink = &score;
            Driver ctrl{net, features};
            v76::Policy policy{};
            v76::Actor<false> chassis{nullptr};
            v76::Actor<true> deck{nullptr};
            if (tray) {
                chassis = v76::Actor<false>::pure(weights.data(), int(weights.size()));
                deck = v76::Actor<true>::pure(tray->data(), int(tray->size()));
            }
            const bool density = d.mode == "linear_density";
            env.reset(p, sc);
            Shaper forward, turn;
            MotionCommand shaped{};
            for (int ms = 0; env.end == End::None; ms++) {
                if (manual && ms % 10 == 0) {
                    auto q = commands + 2 * (ms / 10);
                    require(std::abs(q[0]) <= p.vNom && std::abs(q[1]) <= p.yawNom, "stick");
                    env.setReference({q[0], q[1]});
                    shaped = {forward.advance(q[0], p.vNom, p.aNom, p.jerk, .01, true),
                              turn.advance(q[1], p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
                }
                auto start = Clock::now();
                const auto &o = env.observation();
                if (tray) {
                    ctrl.inference = 0;
                    if (ms % 20 == 0) {
                        auto begin = Clock::now();
                        ctrl.target = policy.decide(p, density, o, o.reference, chassis, deck).goal;
                        ctrl.inference = micros(begin, Clock::now());
                    }
                    if (ms % 2 == 0)
                        ctrl.held = v75::apply(v76::servo, p, o, ctrl.target, v75::world);
                }
                auto u = tray ? ctrl.held : ctrl.update(p, o, density, manual ? shaped : o.reference);
                auto elapsed = micros(start, Clock::now());
                env.step(u, int(1000 / p.rate.dt));
                if (manual) {
                    const auto &f = env.last();
                    const auto &v = f.truth;
                    for (auto a : {v.angle, v.ball, v.absolute})
                        row = std::copy(a.begin(), a.end(), row);
                    for (double a : {v.forward, v.yaw, shaped.forward_mps, shaped.yaw_radps, v.x, v.y,
                                     v.lean, v.pitch})
                        *row++ = a;
                    for (auto cmd : {f.applied, f.request})
                        for (double a : values(cmd))
                            *row++ = a;
                    for (double a : {f.obs.forward_mps, f.obs.pitch_rad, ctrl.memory.heading,
                                     double(ctrl.memory.parked)})
                        *row++ = a;
                    for (double a : f.obs.ball.xy)
                        *row++ = a;
                } else {
                    auto &t = env.times[ms * (half ? 2 : 1)];
                    auto q = times + (i * ticks + ms) * 3;
                    q[0] = ctrl.inference;
                    q[1] = elapsed;
                    q[2] = t.sense + t.estimate + elapsed;
                }
            }
            auto r = score.metrics(env);
            r["speed"] = sc.speed;
            r["yaw"] = sc.yaw;
            return r;
        },
        false);
    return py::make_tuple(Json(rows).dump(), data, timing);
}
} // namespace traybot::v7
void bindV7Eval(pybind11::module_ &m) {
    using namespace traybot::v7;
    m.def("evaluate", [](const std::string &root, const std::string &cases, const Array &weights,
                         int jobs, const Matrix &stick) {
        return evaluate(root, cases, weights, jobs, stick, nullptr);
    });
    m.def("evaluate76", [](const std::string &root, const std::string &cases, const Array &weights,
                           int jobs, const Array &tray) {
        return evaluate(root, cases, weights, jobs, Matrix(0), &tray);
    });
}
