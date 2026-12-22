#pragma once
#include "actor_c.hpp"
#include "student.hpp"
#include "trial.hpp"

namespace traybot::rl::e6 {
constexpr int cols = 22;
struct Record final : Sink {
    double *at{};
    double lastV{}, lastW{};
    Road road;
    void write(const Frame &f) noexcept override {
        const auto &v = f.truth;
        auto a = values(f.applied);
        double pos = 0, neg = 0;
        bool sat = false;
        for (int i = 0; i < 4; ++i) {
            sat |= f.saturated(i);
            double w = a[i] * f.rates[i] * seconds(f.dt);
            (w > 0 ? pos : neg) += w;
        }
        *at++ = 1000 * eigen(v.ball).norm();
        *at++ = lastV;
        *at++ = lastW;
        *at++ = v.lean / deg;
        *at++ = sat;
        at = std::copy(a.begin(), a.end(), at);
        *at++ = pos;
        *at++ = neg;
        *at++ = v.x;
        *at++ = v.y;
        for (int i = 0; i < 2; ++i)
            *at++ = std::hypot(v.wheelX[i] - road.targetCenter(i),
                               v.wheelY[i] - (i == 0 ? 1 : -1) * road.track / 2);
        *at++ = f.obs.reference.forward_mps;
        *at++ = f.obs.reference.yaw_radps;
        auto request = values(f.request);
        at = std::copy(request.begin(), request.end(), at);
        *at++ = v.pitch;
        lastV = v.forward;
        lastW = v.yaw;
    }
};

// Mirrors the frozen B-0250 trim and innovation-v1 gate in sampler_c.cpp.
struct Gate {
    c::Window history{};
    Action delta{};
    float multiplier{};
    int count{};
    MotorCommand wheel{};
    void update(Classical &ctrl, const c::Policy &net, const Params &p, const Observation &o,
                MotorCommand u, double *inference) {
        c::append(history, p, o, u, delta);
        const auto begin = inference ? Clock::now() : Clock::time_point{};
        const auto mean = net.mean(history);
        if (inference)
            *inference = micros(begin, Clock::now());
        if (++count >= c::frames)
            multiplier =
                std::max(c::innovation(history, p.r), multiplier * float(std::exp(-.010 / .120)));
        const float gain = c::activity(history) * multiplier;
        constexpr Action limits{2, 2, .03f, .03f};
        for (int i = 0; i < 4; i++)
            delta[i] += .8f * (gain * limits[i] * std::tanh(mean[i]) - delta[i]);
        ctrl.trayTrim = {delta[2], delta[3]};
        wheel = {delta[0], delta[1], 0, 0};
    }
};

inline py::tuple run(const std::string &root, const std::string &cases, const std::string &name,
                     const student::Policy *studentNet, const Array &weights, int jobs, int repeats,
                     bool bench) {
    auto specs = Json::parse(cases);
    const int n = int(specs.size());
    require(n > 0 && n <= 48 && jobs >= 1 && jobs <= 24 && repeats > 0 && repeats <= 10,
            "invalid E6 batch");
    const bool residual = name == "gate", teacher = name == "clip200", learned = studentNet != nullptr;
    require(learned || residual || teacher || name == "classical" || name == "mpc" || name == "mpc21",
            "invalid E6 arm");
    auto net = std::make_unique<c::Policy>();
    if (residual) {
        require(weights.ndim() == 1 && weights.size() == c::Policy::size, "invalid residual");
        std::copy_n(weights.data(), c::Policy::size, net->weights.begin());
    }
    const bool half = specs.at(0).value("half", false);
    const int capacity = (half ? 32000 : 16000) * repeats;
    py::array_t<double> data({n, capacity, cols}), times({bench ? n : 0, capacity, 5});
    auto *dst = data.mutable_data(), *timing = times.mutable_data();
    auto results = parallelTrials(root, specs, jobs, [&](const Trial &trial, int j) {
        auto d = trial.design;
        auto sc = trial.sc;
        auto &s = specs.at(j);
        auto road = Road::load(d.config.at("road"));
        const auto fixture = s.value("test", std::string("road"));
        bool flat = fixture != "road";
        if (flat) {
            require(road.kind == "flat" && (fixture == "M3" || fixture == "M4" || fixture == "stand"),
                    "invalid fixture");
            d.config.erase("road");
            if (fixture == "M4") {
                sc.stage = Stage::M4;
                perturb(sc, d);
            }
            if (fixture == "stand")
                sc.speed = 0;
        }
        sc.duration *= repeats;
        auto p = d.controllerParams();
        p.adaptive = true;
        p.recovery = !learned;
        p.enhanced = name != "classical" && name != "mpc";
        require(p.rate.dt == (half ? 500 : 1000) && p.rate.motor == 1000 && p.rate.inner == 2000 &&
                    p.rate.outer == 10000 && p.wheel.limit == 8 && p.gimbal.limit == 4,
                "E6 hardware or clock mismatch");
        Model model(d, Fixture::Free);
        Environment env(model, false, PhysicsStep::ReuseForward);
        Evaluation score(p, sc);
        Record log;
        log.at = dst + j * capacity * cols;
        log.road = road;
        score.log = &log;
        if (!flat)
            score.road.emplace().road = road;
        env.sink = &score;
        auto meta = env.reset(p, sc).metadata;
        std::unique_ptr<Classical> ctrl;
        std::optional<student::Driver> brain;
        if (learned) {
            brain.emplace(*studentNet, p, d.mode == "linear_density", true, 200);
            if (name == "student-quiet")
                brain->rest = student::RestFeedback::quiet();
        } else {
            if (name == "classical")
                ctrl = std::make_unique<Classical>(p, sc.stage, sc.mode);
            else
                ctrl = std::make_unique<Predictive>(
                    p, sc.stage,
                    MpcSettings{.stress = sc.stress, .brake = sc.maneuver == Maneuver::Brake});
            ctrl->reset(meta);
        }
        Gate gate;
        MotorCommand hold{};
        int ms = 0;
        while (env.end == End::None) {
            auto &o = env.observation();
            auto due = p.rate.at(o.now_us);
            if (repeats > 1) {
                const auto phase = o.now_us % 16000000;
                auto ref = trajectory(p, sc, phase - phase % p.rate.outer);
                if ((o.now_us / 16000000) % 2) {
                    if (!flat)
                        ref.forward_mps *= -1;
                    ref.yaw_radps *= -1;
                }
                env.setReference(ref);
            }
            double inference = 0;
            const auto start = Clock::now();
            auto u = learned ? brain->update(o) : ctrl->update(o, due);
            if (residual && due.outer)
                gate.update(*ctrl, *net, p, o, u, bench ? &inference : nullptr);
            bool pick = ms % 5 == 0;
            if (!teacher || pick)
                hold = u;
            const double us = micros(start, Clock::now());
            const auto prior = Clock::now();
            env.step(hold, int(p.rate.motor / p.rate.dt), ctrl ? ctrl->info : ControlInfo{},
                     residual ? &gate.wheel : nullptr);
            if (teacher && pick)
                hold = env.last().limited;
            if (bench) {
                auto &t = env.times[ms * (half ? 2 : 1)];
                auto *q = timing + (j * capacity + ms) * 5;
                q[0] = us;
                q[1] = t.sense + t.estimate + us;
                q[2] = micros(prior, Clock::now()) + us;
                q[3] = t.solve;
                q[4] = inference;
            }
            ++ms;
        }
        auto r = score.metrics(env);
        r["speed"] = sc.speed;
        r["yaw"] = sc.yaw;
        r["stress"] = sc.stress;
        r["height"] = d.config.at("tray_height_mm");
        r["mode"] = d.mode;
        r["latency_us"] = p.latency;
        r["offset"] = sc.offset;
        r["tilt"] = sc.tilt;
        return r;
    });
    return py::make_tuple(Json(results).dump(), data, times);
}
} // namespace traybot::rl::e6
