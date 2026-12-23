#include "v7.hpp"
#include "tb/experiment.hpp"
#include "trial.hpp"
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <thread>
namespace py = pybind11;
namespace traybot::v7 {
using Array = py::array_t<float, py::array::c_style | py::array::forcecast>;
constexpr int state = dim + priv, cols = 2 * state + 28;
Design plant(std::string root, bool half) {
    auto cfg = readJson(fs::path(root) / "traybot.json");
    selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
    if (half) {
        cfg["physics_dt"] = .0005;
        cfg["rates_hz"]["physics"] = 2000;
    }
    auto d = assemble(cfg, readJson(fs::path(root) / "boxes_mm.json"), false);
    auto &p = d.p;
    p.enhanced = p.adaptive = true;
    require(p.rate.inner == 2000 && p.rate.motor == 1000 && p.rate.imu == 2000 && p.wheel.limit == 8 &&
                p.gimbal.limit == 4,
            "timing or limits");
    return d;
}
struct Route {
    double x{}, y{}, yaw{};
    void integrate(MotionCommand ref, double dt) {
        yaw += dt * ref.yaw_radps;
        x += std::cos(yaw) * dt * ref.forward_mps;
        y += std::sin(yaw) * dt * ref.forward_mps;
    }
};
struct Meter final : Sink {
    double ball{}, peak{}, speed{}, yaw{}, tilt{}, distance{}, slew{}, energy{}, rim{}, time{},
        saturation{}, spin{}, tray{};
    Route *path{};
    MotionCommand manual{};
    bool drive{};
    double vibration{};
    void write(const Frame &f) noexcept override {
        const auto &t = f.truth;
        double dt = seconds(f.dt), b = eigen(t.ball).squaredNorm();
        time += dt;
        ball += dt * b;
        peak = std::max(peak, std::sqrt(b));
        auto ref = drive ? manual : f.obs.reference;
        speed += dt * std::abs(t.forward - ref.forward_mps);
        yaw += dt * std::abs(t.yaw - ref.yaw_radps);
        tilt += dt * t.lean * t.lean;
        if (path) {
            path->integrate(ref, dt);
            double dx = t.x - path->x, dy = t.y - path->y;
            distance += dt * (dx * dx + dy * dy);
            vibration += dt * (f.rates[2] * f.rates[2] + f.rates[3] * f.rates[3]);
        } else
            distance += dt * (t.x * t.x + t.y * t.y);
        spin += dt * t.bodyRate * t.bodyRate;
        tray += dt * eigen(t.absolute).squaredNorm();
        if (t.rim)
            rim += dt;
        auto u = values(f.applied), prev = values(f.obs.previous_applied);
        for (int k = 0; k < 4; k++) {
            energy += dt * std::abs(u[k] * f.rates[k]);
            if (f.t % 1000 == 0)
                slew += std::abs(u[k] - prev[k]) * .001;
            saturation += dt * .25 * f.saturated(k);
        }
    }
};
struct Lane {
    Model model;
    Environment env;
    Params p;
    Servo servo;
    Memory mem{};
    Input x{};
    Scenario sc{};
    int age{}, limit{};
    unsigned first, episode{};
    bool train;
    bool density{}, legacy{};
    int task{};
    bool trainDrive{}, vary{}, transient{};
    double frequency{};
    Route path{};
    Shaper forward{}, turn{};
    std::array<MotionCommand, 8> stick{};
    MotionCommand shaped{};
    bool manual() const { return task == 2 || task == 3; }
    void input() {
        if (!manual())
            return;
        int tick = int(env.observation().now_us / 10000);
        auto cmd = stick[std::min(tick / 200, 7)];
        if (transient && tick >= 150 && tick < 1200)
            cmd = stick[tick / 150];
        if (vary && tick >= 200 && tick < 1200) {
            const int i = tick / 200;
            cmd.forward_mps = stick[1].forward_mps;
            cmd.yaw_radps = stick[i].yaw_radps * std::sin(frequency * (tick - 200));
        }
        env.setReference(cmd);
        shaped = {forward.advance(cmd.forward_mps, p.vNom, p.aNom, p.jerk, .01, true),
                  turn.advance(cmd.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
    }
    Lane(const Design &d, Servo s, unsigned seed, bool training, bool reuse)
        : model(d, Fixture::Free),
          env(model, false, reuse ? PhysicsStep::ReuseForward : PhysicsStep::Full), p(d.p), servo(s),
          first(seed), train(training), density(d.mode == "linear_density") {}
    void reset(int length, const float *sample, float difficulty, bool soft) {
        age = 0;
        limit = length;
        mem = {};
        sc.stage = task == 1 || task == 4 ? Stage::M3 : Stage::Drive;
        path = {};
        forward = {};
        turn = {};
        // Sample the end observation normally before the rollout's own time limit.
        sc.duration = Us(length + 1) * 20000;
        sc.seed = first + episode++ * 24;
        if (train) {
            std::mt19937 rng(sc.seed);
            auto draw = [&]() { return std::uniform_real_distribution<>(-1, 1)(rng); };
            if (task == 1) {
                sc.speed = (.15 + 1.45 * (1 + draw())) * difficulty;
                if (episode % 6 == 0)
                    sc.speed = -.81 * sc.speed;
                sc.stress = std::abs(sc.speed) > p.vNom;
                sc.maneuver = episode % 3 == 0   ? Maneuver::Brake
                              : episode % 3 == 1 ? Maneuver::Slalom
                                                 : Maneuver::Turn;
                sc.yaw = sc.maneuver == Maneuver::Brake ? 0 : draw() * p.yawNom * difficulty;
            } else if (manual()) {
                for (int j = 1; j <= 5; j++)
                    stick[j] = {draw() * p.vNom * difficulty, draw() * p.yawNom * difficulty};
                if (transient) {
                    for (int j = 1; j < 8; j++) {
                        const double v = draw(), w = draw();
                        stick[j] = {std::copysign((.6 + .4 * std::abs(v)) * p.vNom, v), w * p.yawNom};
                        if (j % 3 == 0)
                            stick[j] = {};
                    }
                }
                if (vary) {
                    frequency = .015 + .045 * (1 + draw());
                    stick[1].forward_mps = std::copysign((.65 + .175 * (draw() + 1)) * p.vNom, draw());
                }
            } else if (!task) {
                sc.tilt = draw() * deg * (.5 + 1.5 * difficulty);
                sc.offset = {draw() * (.002 + .01 * difficulty), draw() * (.002 + .01 * difficulty)};
                model.pulse.onset = Us(1000 + int(600 * (draw() + 1))) * 1000;
                model.pulse.force = {draw() * 9 * difficulty, draw() * 5 * difficulty};
            }
        } else {
            sc.seed = unsigned(sample[0]) + 150000000;
            sc.tilt = sample[1] * deg;
            sc.offset = {sample[2], sample[3]};
            model.pulse.force = {sample[4], sample[5]};
            model.pulse.onset = Us(std::llround(sample[6] * 1000)) * 1000;
        }
        env.trainingContinueRim = train && soft;
        env.reset(p, sc);
        input();
        x = mem.sense(p, env.observation(), density, legacy);
    }
    void write(float *dest) const {
        dest = std::copy(x.begin(), x.end(), dest);
        auto &t = env.last().truth;
        std::array<double, priv> a{age ? t.pitch / .08 : sc.tilt / .08,
                                   t.forward / .6,
                                   t.yaw,
                                   (t.x - path.x) / .2,
                                   (t.y - path.y) / .2,
                                   (age ? t.ball[0] : sc.offset[0]) / .035,
                                   (age ? t.ball[1] : sc.offset[1]) / .035,
                                   t.velocity[0] / .35,
                                   t.velocity[1] / .35,
                                   t.normal[0] / 100,
                                   t.normal[1] / 100,
                                   t.roll / .1};
        for (double v : a)
            *dest++ = float(clip(v, 6.));
    }
    void step(Four goal, Meter &m) {
        env.sink = &m;
        if (task || trainDrive)
            m.path = &path;
        m.drive = manual();
        for (int i = 0; i < 10 && env.end == End::None; ++i) {
            const auto &obs = env.observation();
            const auto &s = obs.sensors;
            const auto u = servo.apply(p, s.wheels, s.gimbal, goal);
            m.manual = shaped;
            env.step(u, int(p.rate.inner / p.rate.dt));
            if (i % 5 == 4 && env.end == End::None)
                input();
        }
        env.sink = nullptr;
        require(env.end != End::Numeric, "numerical failure");
        age++;
    }
    bool advance(const Net &net, const float *noise, float *row) {
        write(row);
        auto start = Clock::now();
        auto mu = net.mean(x);
        double us = micros(start, Clock::now());
        float *q = row + 2 * state;
        Four raw{};
        for (int j = 0; j < 4; ++j) {
            q[j] = mu[j];
            q[j + 4] = mu[j] + noise[j];
            raw[j] = q[j + 4];
        }
        Meter m;
        Four goal = Servo::target(raw, mem.last);
        if (legacy)
            for (int j = 0; j < 4; ++j) {
                mem.last[j] = std::tanh(raw[j] * (j < 2 ? .22 : .14));
                goal[j] = mem.last[j] * (j < 2 ? 8. / servo.kv : .22);
            }
        step(goal, m);
        auto &t = env.last().truth;
        bool fail = env.end != End::None;
        if (!fail) {
            x = mem.sense(p, env.observation(), density, legacy);
            write(row + state);
        }
        double dt = m.time;
        std::array<double, 20> result{
            dt,          double(fail ? int(env.end) : age >= limit ? int(End::Time) : 0),
            m.ball / dt, m.peak,
            m.tilt / dt, m.speed / dt,
            m.yaw / dt,  m.distance / dt,
            m.slew / dt, m.energy / dt,
            m.rim / dt,  m.saturation / dt,
            m.spin / dt, m.tray / dt,
            t.x,         t.y,
            t.pitch,     t.angle[0],
            t.angle[1],  us};
        if (trainDrive)
            result[18] = m.vibration / dt;
        std::copy(result.begin(), result.end(), q + 8);
        return fail || age >= limit;
    }
};
struct Pool {
    std::vector<std::unique_ptr<Lane>> lanes;
    bool train;
    bool warm{};
    Pool(std::string root, int n, unsigned seed, bool half, bool training, bool reuse,
         std::array<double, 3> gains)
        : train(training) {
        require(n > 0 && n <= 24 && gains[0] > 0 && gains[1] > 0 && gains[2] > 0, "pool config");
        auto d = plant(root, half);
        for (int j = 0; j < n; j++)
            lanes.emplace_back(
                std::make_unique<Lane>(d, Servo{gains[0], gains[1], gains[2]}, seed + j, train, reuse));
    }
    void driving(const std::string &root) {
        require(train && lanes.size() == 24, "training pool required");
        auto cfg = readJson(fs::path(root) / "traybot.json");
        selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
        cfg["drive_profile"] = "sport";
        auto p = assemble(cfg, readJson(fs::path(root) / "boxes_mm.json"), false).p;
        p.enhanced = p.adaptive = true;
        for (auto &l : lanes)
            l->trainDrive = true;
        for (int i = 6; i < 24; i++) {
            auto &l = *lanes[i];
            l.task = i < 18 ? 1 : i < 22 ? 2 : 3;
            if (l.task == 3)
                l.p = p;
        }
    }
    void changing() {
        require(train && lanes.size() == 24 && lanes[18]->manual(), "driving pool");
        for (int i = 18; i < 24; ++i)
            lanes[i]->vary = true;
    }
    // Replace scripted flat lanes before the first rollout only. Lanes 0..3 stand,
    // 18..23 retain raw manual profiles. Nominal geometry never includes a hidden load.
    void terrain(const std::string &root, const std::string &json) {
        const auto specs = Json::parse(json);
        require(specs.size() == 14 && lanes.size() == 24 && train && lanes[18]->manual(),
                "terrain pool");
        rl::parallelTrials(
            root, specs, 14,
            [&](const rl::Trial &trial, int j) {
                auto &l = lanes[j + 4];
                require(l->limit == 0, "live road change");
                auto cfg = trial.design.config;
                cfg.erase("challenge");
                auto nominal = assemble(cfg, trial.design.envelopes, false);
                l = std::make_unique<Lane>(trial.design, l->servo, l->first, true, true);
                l->task = 4;
                l->trainDrive = true;
                l->sc = trial.sc;
                l->p = nominal.p;
                l->p.enhanced = l->p.adaptive = true;
                return Json();
            },
            false);
    }
    void transitions(const std::string &root, const std::string &json) {
        auto roads = Json::parse(json);
        require(roads.size() == 3, "paired roads");
        Json specs = Json::array();
        for (int i = 0; i < 14; i++)
            specs.push_back(roads.at(std::min(i / 2, 2)));
        terrain(root, specs.dump());
        for (int i = 10; i < 22; i++) {
            auto &l = lanes[i];
            auto &source = *lanes[i < 18 ? 18 : 22];
            auto d = plant(root, false);
            l = std::make_unique<Lane>(d, l->servo, l->first, true, true);
            l->p = source.p;
            l->task = source.task;
            l->trainDrive = true;
            l->transient = i < 14 || i >= 18;
            l->vary = !l->transient;
        }
        for (int i = 22; i < 24; i++)
            lanes[i]->vary = true;
    }
    Array rollout(Array weight, bool deep, Array noise, Array cases, int length, float difficulty,
                  bool soft) {
        Net net{weight.data(), deep, !deep && !train && weight.size() == 69508};
        bool paired = weight.ndim() == 2;
        if (paired)
            require(
                train && weight.shape(0) == 24 && lanes.size() == 24 &&
                    (weight.shape(1) == net.size() + 1 + Net::extra ||
                     weight.shape(1) == net.size() + 1 + Net::extra + Net::dynamic ||
                     weight.shape(1) == net.size() + 1 + Net::extra + Net::dynamic + Net::skipSize) &&
                    !soft,
                "paired lanes");
        net.configure(paired ? weight.shape(1) : weight.size());
        net.warm = warm;
        int width = paired ? int(weight.shape(1)) : 0;
        require(noise.ndim() == 3, "noise dims");
        int n = int(lanes.size()), steps = int(noise.shape(1));
        require(noise.ndim() == 3 && noise.shape(0) == n && noise.shape(2) == 4 && steps > 0 &&
                    length > 0 && cases.size() == n * 7 &&
                    (net.legacy || net.cruise || weight.size() == net.size()) && difficulty >= 0 &&
                    difficulty <= 1 && (!soft || train),
                "rollout shape");
        Array data({n, steps, cols});
        auto *out = data.mutable_data();
        std::fill_n(out, data.size(), 0.f);
        auto *rnd = noise.data();
        auto *cfg = cases.data();
        std::vector<std::exception_ptr> errors(n);
        {
            py::gil_scoped_release release;
            std::vector<std::jthread> workers;
            for (int j = 0; j < n; ++j)
                workers.emplace_back([&, j] {
                    try {
                        auto local = net;
                        auto &l = *lanes[j];
                        if (paired) {
                            local.weights += j * width;
                            local.configure(width);
                            l.limit = 0;
                            if (j % 2)
                                l.first = lanes[j - 1]->first;
                        }
                        l.legacy = net.legacy;
                        if (!train || !l.limit)
                            l.reset(length, cfg + j * 7, difficulty, soft);
                        if (!soft)
                            l.env.trainingContinueRim = false;
                        for (int k = 0; k < steps; ++k) {
                            auto i = j * steps + k;
                            if (l.advance(local, rnd + i * 4, out + i * cols)) {
                                if (!train || paired)
                                    break;
                                l.reset(length, nullptr, difficulty, soft);
                            }
                        }
                    } catch (...) {
                        errors[j] = std::current_exception();
                    }
                });
        }
        for (auto e : errors)
            if (e)
                std::rethrow_exception(e);
        return data;
    }
    py::tuple probe(std::array<float, 7> spec, Four goal, int ms, MotionCommand ref) {
        auto &l = *lanes[0];
        require(!train && ms > 0 && ms <= 2000, "probe mode");
        l.reset(ms, spec.data(), 0, false);
        auto &p = l.p;
        auto &e = l.env;
        e.setReference(ref);
        py::array_t<double> out({ms, 28});
        auto q = out.mutable_data();
        std::fill_n(q, out.size(), 0.);
        MotorCommand cmd{};
        int n = 0;
        for (; n < ms && e.end == End::None; ++n) {
            auto &s = e.observation().sensors;
            if (n % 2 == 0)
                cmd = l.servo.apply(p, s.wheels, s.gimbal, goal);
            e.step(cmd, 1000 / p.rate.dt);
            auto &f = e.last();
            auto add = [&](auto a) { q = std::copy(a.begin(), a.end(), q); };
            add(goal);
            add(values(cmd));
            add(values(f.limited));
            add(values(f.applied));
            for (auto axis : l.model.axes)
                *q++ = f.qvel[axis.v];
            add(f.truth.angle);
            add(f.truth.ball);
            add(f.truth.absolute);
            *q++ = f.truth.pitch;
            *q++ = f.truth.forward;
        }
        return py::make_tuple(out, n, reason(e.end), p.jointI, p.gimbal.armature, p.wheel.noLoad * rpm,
                              p.gimbal.noLoad * rpm, p.track, p.r);
    }
};
} // namespace traybot::v7
void bindV7Eval(py::module_ &);
PYBIND11_MODULE(v7_native, m) {
    bindV7Eval(m);
    using namespace traybot::v7;
    m.def("memory_test", []() {
        using namespace traybot;
        Params p{};
        p.r = .125;
        Observation o{};
        Memory m{};
        o.reference.forward_mps = 1;
        m.sense(p, o);
        o.sensors.wheels.angle = {2, 2};
        require(m.sense(p, o)[150] == 0, "moving origin");
        o.reference = {};
        o.sensors.wheels.angle = {3, 3};
        for (int i = 0; i < 10; ++i)
            m.sense(p, o);
        o.sensors.wheels.angle = {3.2, 3.2};
        o.yaw_radps = 2;
        for (int i = 0; i < 30; ++i)
            m.sense(p, o);
        auto x = m.sense(p, o);
        require(std::abs(x[150] - .025 / .15) < 1e-6 && x[151] == 1, "origin or heading");
        require(x[159] == 1 && mirror(mirror(x)) == x, "parked mirror");
        o.reference.forward_mps = 3.;
        o.forward_mps = 3.3;
        o.world_from_body = {std::cos(.05), std::sin(.05), 0, 0};
        o.sensors.body.gyro[0] = .2;
        o.sensors.body.specific_force[2] = p.g + 3;
        x = m.sense(p, o, true);
        require(x[150] == 0 && x[159] == 0 && x[158] == 1 && x[2] == 3.3f &&
                    std::abs(x[22] - .1 / .15) < 1.e-6 && x[23] == .2f && x[24] == .3f,
                "causal features");
        for (double speed : {-20., 0., 25.6})
            for (double sign : {-1., 1.}) {
                Four raw{sign * 60, sign * 60, sign * 60, sign * 60}, last;
                auto goal = Servo::target(raw, last);
                require(sign * (goal[0] - speed) > 8 && sign * goal[2] > .45 && std::abs(goal[2]) <= .48,
                        "bidirectional headroom");
            }
    });
    m.attr("dim") = dim;
    m.attr("priv") = priv;
    py::class_<Pool>(m, "Pool")
        .def(py::init<std::string, int, unsigned, bool, bool, bool, std::array<double, 3>>())
        .def("rollout", &Pool::rollout)
        .def("driving", &Pool::driving)
        .def("terrain", &Pool::terrain)
        .def("changing", &Pool::changing)
        .def("transitions", &Pool::transitions)
        .def_readwrite("warm", &Pool::warm)
        .def("probe", [](Pool &p, std::array<float, 7> s, Four g, int n, double v, double yaw) {
            return p.probe(s, g, n, {v, yaw});
        });
}
