#include "trial.hpp"
#include "v74.hpp"
#include <thread>
namespace traybot::v71 {
namespace py = pybind11;
using namespace v7;
using rl::Array;
constexpr int extraState = 36, state = dim + extraState, columns = 2 * state + 28;
constexpr Servo servo{1., 32., .9};
// The deployment evaluator expects the last linear layer in V7 units.
// Both paths run the same folded weights. PPO samples in pre-tanh units.
constexpr Four scale{18 / 1.76, 18 / 1.76, .24 / .0308, .24 / .0308};
enum class Task { Park, Track, Stick, Terrain };
struct Meter final : Sink {
    double x{}, y{}, heading{};
    MotionCommand shaped{};
    bool stick{}, split{}, incremental{};
    double risk{};
    std::array<double, 20> m{};
    void write(const Frame &f) noexcept override {
        auto &t = f.truth;
        const double dt = seconds(f.dt);
        auto ref = stick ? shaped : f.obs.reference;
        heading += dt * ref.yaw_radps;
        x += dt * ref.forward_mps * std::cos(heading);
        y += dt * ref.forward_mps * std::sin(heading);
        auto b = eigen(t.ball).squaredNorm();
        m[0] += dt;
        m[2] += dt * b;
        m[3] = std::max(m[3], std::sqrt(b));
        m[4] += dt * t.lean * t.lean;
        m[5] += dt * std::abs(t.forward - ref.forward_mps);
        m[6] += dt * std::abs(t.yaw - ref.yaw_radps);
        m[7] += dt * ((t.x - x) * (t.x - x) + (t.y - y) * (t.y - y));
        auto a = values(f.applied), prev = values(f.obs.previous_applied);
        for (int j = 0; j < 4; ++j) {
            if (f.t % 1000 == 0)
                m[8] += .001 * std::abs(a[j] - prev[j]);
            m[11] += .25 * dt * f.saturated(j);
        }
        m[10] += dt * t.rim;
        if (split)
            m[12] += dt * v72::tiltRate2(f);
        else
            m[12] += dt * t.bodyRate * t.bodyRate;
        if (incremental) {
            double rate = f.qvel[4] * std::cos(t.roll) - f.qvel[5] * std::sin(t.roll);
            risk += dt * v73::risk(t.pitch, rate, t.lean);
        }
        m[13] += dt * eigen(t.absolute).squaredNorm();
        m[18] += dt * (f.rates[2] * f.rates[2] + f.rates[3] * f.rates[3]);
    }
};

struct Lane {
    Model model;
    Environment env;
    Params p;
    Scenario sc;
    Road road;
    Task task;
    bool split{}, incremental{}, rotate{}, longPark{}, varyPush{};
    unsigned parks{};
    int features{-1}, seedStride{24};
    v74::Reference reference{};
    std::array<double, 20> cdf{};
    int cell{-1};
    void observe() {
        auto &o = env.observation();
        obs = mem.sense(p, o, density, false, incremental);
        if (features >= 0)
            reference.sample(mem, obs, o, meter.stick ? meter.shaped : o.reference, features);
    }
    Params standard{}, sport{};
    Four prevGoal{};
    bool density;
    int size() const { return split ? v74::width(features) + extraState : state; }
    double mu, payload;
    Memory mem{};
    Input obs{};
    Meter meter{};
    Shaper speed{}, turn{};
    std::array<MotionCommand, 8> commands{};
    unsigned seed, episode{};
    int age{}, limit{}, truncate{};
    Lane(const Design &d, const Params &nominal, const Scenario &trial, Road r, Task mode, bool reuse)
        : model(d, Fixture::Free),
          env(model, false, reuse ? PhysicsStep::ReuseForward : PhysicsStep::Full), p(nominal),
          sc(trial), road(std::move(r)), task(mode), density(d.mode == "linear_density"), mu(d.muWheel),
          payload(d.config.value("challenge", Json::object()).value("payload_kg", 0.)), seed(sc.seed) {
        p.enhanced = p.adaptive = true;
        require(p.rate.inner == 2000 && p.rate.motor == 1000 && p.wheel.limit == 8 &&
                    p.gimbal.limit == 4,
                "clock");
    }
    void command() {
        if (task != Task::Stick)
            return;
        auto a = commands[std::min<int>(7, env.observation().now_us / 2000000)];
        env.setReference(a);
        meter.shaped = {speed.advance(a.forward_mps, p.vNom, p.aNom, p.jerk, .01, true),
                        turn.advance(a.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
    }
    void reset(int stage, double level, int length, bool soft) {
        age = 0;
        // Training truncation only. Keep the original command timing and bootstrap the final
        // observation.
        limit = truncate ? std::min(length, truncate) : length;
        sc.duration = Us(length + 1) * 20000;
        sc.seed = seed + seedStride * episode++;
        reference = {};
        cell = -1;
        mem = {};
        meter = {};
        speed = {};
        turn = {};
        commands = {};
        std::mt19937 rng(sc.seed);
        auto u = [&]() { return std::uniform_real_distribution<>(0, 1)(rng); };
        auto sign = [&]() { return u() < .5 ? -1. : 1.; };
        double roll = 0;
        if (varyPush) {
            // Only during training: prevent learning time-to-impact from the start cue.
            model.pulse.onset = Us(4400 + rng() % 2201) * 1000;
        }
        if (incremental && rotate) {
            // Independently choose a task on this worker's fixed physical model.
            const double choice = u();
            task = choice < .22 ? Task::Park : choice < .66 ? Task::Track : Task::Stick;
            p = task == Task::Stick && u() < .5 ? sport : standard;
            sc.offset = {};
            sc.tilt = sc.yaw = 0;
            sc.stress = false;
            model.pulse = {};
            longPark = task == Task::Park && length == 800 && u() < .025;
            if (longPark) {
                limit = 4800;
                sc.duration = Us(limit + 1) * 20000;
            }
        }
        meter.incremental = incremental;
        prevGoal = {};
        sc.stage = task == Task::Track || task == Task::Terrain ? Stage::M3 : Stage::Drive;
        if (task == Task::Park) {
            sc.tilt = (2 * u() - 1) * deg * (.5 + 1.5 * level);
            sc.offset = {(2 * u() - 1) * (.002 + .01 * level), (2 * u() - 1) * (.002 + .01 * level)};
            if (incremental) {
                ++parks;
                if (longPark || u() < .5) {
                    sc.offset = {sign() * (.0005 + .0025 * u()), sign() * (.0005 + .0025 * u())};
                    roll = sign() * deg * (.025 + .125 * u());
                }
            }
            model.pulse.onset = 1000 * Us(1000 + 3000 * u());
            model.pulse.force =
                u() < .25 ? Vec2{} : Vec2{(2 * u() - 1) * 9 * level, (2 * u() - 1) * 5 * level};
        }
        if (!incremental && task == Task::Track) {
            double vmax = stage == 1 ? 1.2 * level : 1.2 + 1.8 * level;
            sc.speed = .1 + (vmax - .1) * u();
            if (stage > 1 && u() < .3)
                sc.speed = vmax;
            if (stage > 1 && u() < .17)
                sc.speed = -std::min(1.9, sc.speed);
            sc.stress = std::abs(sc.speed) > p.vNom;
            sc.maneuver = std::array{Maneuver::Straight, Maneuver::Slalom, Maneuver::Turn,
                                     Maneuver::Brake}[rng() % 4];
            sc.yaw = sc.maneuver == Maneuver::Slalom || sc.maneuver == Maneuver::Turn
                         ? sign() * .6 * (u() < .5 ? 1. : u()) * (stage == 1 ? level : 1.)
                         : 0.;
        }
        if (task == Task::Stick) {
            meter.stick = true;
            if (!incremental) {
                for (int i = 1; i <= 5; i++)
                    if (u() > .14)
                        commands[i] = {(2 * u() - 1) * p.vNom * level, (2 * u() - 1) * p.yawNom * level};
                if (stage == 1)
                    commands[0] = {u() * 1.2 * level, (2 * u() - 1) * .6 * level};
            }
        }
        if (split) {
            meter.split = true;
            if (task == Task::Track) {
                const double cap = stage == 1 ? 1.2 * level : 1.2 + 2.1 * level;
                const double v = u() < .25 ? cap : .12 + u() * (cap - .12);
                sc.speed = sign() * v;
                sc.stress = std::abs(sc.speed) > p.vNom;
                const double r = u();
                sc.maneuver = r < .4    ? Maneuver::Slalom
                              : r < .8  ? Maneuver::Turn
                              : r < .94 ? Maneuver::Brake
                                        : Maneuver::Straight;
                sc.yaw = r < .8 ? sign() * .6 * (u() < .55 ? 1. : u()) * (stage == 1 ? level : 1.) : 0.;
                if (stage == 2 && cdf.back() > 0) {
                    constexpr double edge[]{.12, .5, 1.2, 2., 2.6, 3.3};
                    cell = int(std::lower_bound(cdf.begin(), cdf.end(), u()) - cdf.begin());
                    int i = cell / 4, j = cell % 4;
                    sc.speed = sign() * (u() < .25 ? edge[i + 1] : std::lerp(edge[i], edge[i + 1], u()));
                    sc.stress = std::abs(sc.speed) > p.vNom;
                    sc.yaw = j ? sign() * (j == 3 && u() < .6 ? .6 : .2 * (j - 1 + u())) : 0;
                    sc.maneuver = j ? (u() < .5 ? Maneuver::Turn : Maneuver::Slalom)
                                    : (u() < .5 ? Maneuver::Straight : Maneuver::Brake);
                }
            } else if (task == Task::Stick) {
                const double vmax = incremental && stage == 1 ? 1.2 : p.vNom;
                const double wmax = incremental && stage == 1 ? .6 : p.yawNom;
                const bool pivot = u() < .16;
                const bool cruise = u() < .45;
                const double fwd = sign() * u() * vmax * level;
                for (int i = 0; i < 8; ++i) {
                    const bool stop = i == 7 || (i == 0 && episode % 2 == 0);
                    const double v = pivot ? 0. : cruise ? fwd : sign() * u() * vmax * level;
                    const double w = sign() * wmax * level * (.2 + .8 * u());
                    commands[i] = stop ? MotionCommand{} : MotionCommand{v, w};
                }
            }
        }
        env.trainingContinueRim = soft;
        env.reset(p, sc, roll);
        command();
        // Training only. Alternate cold starts and parking with an established
        // encoder origin. sense() captures the initial wheel angles in both.
        if (split && stage == 2 && task == Task::Park && (incremental ? parks : episode) % 2 == 0)
            mem.parked = true;
        observe();
    }
    void stateTo(float *dest) const {
        auto out = dest;
        if (features >= 0) {
            out = std::copy(reference.input.begin(), reference.input.end(), dest);
            if (v75::adaptive(features))
                out = std::copy(reference.adaptive.begin(), reference.adaptive.end(), out);
            if (features & v74::extended)
                out = std::copy(reference.tray.begin(), reference.tray.end(), out);
        } else if (split) {
            const auto x = v72::encode(mem, obs, env.observation());
            out = std::copy(x.begin(), x.end(), dest);
        } else
            out = std::copy(obs.begin(), obs.end(), dest);
        auto &t = env.last().truth;
        auto put = [&](double v) { *out++ = float(clip(v, 8)); };
        put((age ? t.pitch : sc.tilt) / .08);
        put(t.forward);
        put(t.yaw);
        put((t.x - meter.x) / .5);
        put((t.y - meter.y) / .5);
        for (int j = 0; j < 2; j++)
            put((age ? t.ball[j] : sc.offset[j]) / .035);
        for (double v : t.velocity)
            put(v / .35);
        for (double n : t.normal)
            put(n / 100.);
        put(t.roll / .1);
        put(mu);
        put(payload / 4.);
        for (double a : model.pulse.force)
            put(a * seconds(Pulse::duration) / 5.);
        put(model.pulse.enabled() ? seconds(model.pulse.onset - env.observation().now_us) : 0.);
        for (double a : t.push)
            put(a / 100.);
        put(meter.m[11]);
        // Sample along each wheel track, in the true travel frame. Critic only.
        double dx = age ? t.wheelY[0] - t.wheelY[1] : p.track, dy = age ? t.wheelX[1] - t.wheelX[0] : 0.;
        double norm = std::max(1.e-6, std::hypot(dx, dy));
        for (int j = 0; j < 2; j++) {
            auto height = [&](double d) {
                return road.height(t.wheelX[j] + dx * d / norm,
                                   (age ? t.wheelY[j] : (.5 - j) * p.track) + dy * d / norm);
            };
            for (double d : {0., .25, .6, 1.}) {
                put(height(d) / .25);
                put((height(d + .025) - height(d - .025)) / .05);
            }
        }
        require(out == dest + size(), "critic layout");
    }
    void advance(const Net &net, const float *noise, float *row) {
        stateTo(row);
        float *a = row + 2 * size();
        const auto mu0 = features >= 0 ? reference.mean(net, features)
                         : split ? v72::mean(net, v72::encode(mem, obs, env.observation()), incremental)
                                 : net.mean(obs);
        Four raw{}, old = mem.last;
        for (int j = 0; j < 4; ++j) {
            a[j] = split ? mu0[j] : float(mu0[j] / scale[j]);
            a[4 + j] = a[j] + noise[j];
            raw[j] = split ? a[4 + j] : mu0[j] + scale[j] * noise[j];
        }
        auto goal = incremental ? reference.target(features, raw, env.observation().sensors.wheels.rate,
                                                   mem.last)
                    : split     ? v72::target(raw, mem.last)
                                : Servo::target(raw, mem.last);
        auto &m = meter.m;
        m = {};
        meter.risk = 0;
        env.sink = &meter;
        for (int i = 0; i < 10 && env.end == End::None; ++i) {
            env.step(v75::apply(servo, p, env.observation(), goal, features),
                     int(p.rate.inner / p.rate.dt));
            reference.accumulate(env.observation(), features);
            if (i % 5 == 4 && env.end == End::None)
                command();
        }
        env.sink = nullptr;
        require(env.end != End::Numeric, "physics");
        ++age;
        for (int j : {2, 4, 5, 6, 7, 8, 10, 11, 12, 13, 18})
            m[j] /= m[0];
        for (int j = 0; j < 4; ++j)
            m[9] += .25 * std::pow(mem.last[j] - old[j], 2);
        auto &t = env.last().truth;
        m[14] = t.x;
        m[15] = t.y;
        m[16] = t.pitch;
        m[17] = t.angle[0];
        m[19] = t.forward;
        if (env.end == End::None) {
            observe();
            stateTo(row + size());
        }
        m[1] = env.end != End::None ? int(env.end) : age >= limit ? 1 : 0;
        auto *extra = std::copy(m.begin(), m.end(), a + 8);
        if (incremental) {
            // Offline diagnostics and cost only. The Actor and Critic slices end before these columns.
            extra[0] = meter.risk / m[0];
            extra[1] = task == Task::Stick && p.sportDrive ? 3 : int(task);
            extra[2] = longPark;
            extra[3] = .5 * (std::abs(goal[0] - prevGoal[0]) + std::abs(goal[1] - prevGoal[1]));
            if (features >= 0) {
                extra[4] = cell;
                extra[5] = (eigen(t.ball) + .22 * eigen(t.velocity)).norm();
                extra[6] = age;
                extra[7] = t.yaw;
            }
            prevGoal = goal;
        }
        if (m[1])
            limit = 0;
    }
};
struct Pool {
    std::vector<std::unique_ptr<Lane>> lanes;
    std::vector<int> order;
    Pool(const std::string &root, const std::string &json, bool reuse, bool split = false,
         bool incremental = false) {
        require(!incremental || split, "incremental requires common/differential actions");
        auto specs = Json::parse(json);
        require(specs.size() == 24 || (incremental && (specs.size() == 48 || specs.size() == 96)),
                "worker count");
        lanes.resize(specs.size());
        rl::parallelTrials(
            root, specs, 24,
            [&](const rl::Trial &trial, int j) {
                auto &s = specs.at(j);
                int mode = s.at("task");
                require(mode >= 0 && mode <= 3, "task");
                auto d = trial.design;
                auto cfg = d.config;
                auto r = Road::load(cfg.at("road"));
                if (mode != 3)
                    cfg.erase("road");
                if (s.value("sport", false))
                    cfg["drive_profile"] = "sport";
                d = assemble(cfg, d.envelopes, false);
                cfg.erase("challenge");
                auto nominal = assemble(cfg, d.envelopes, false);
                lanes[j] = std::make_unique<Lane>(d, nominal.p, trial.sc, r, Task(mode), reuse);
                lanes[j]->split = split;
                if (incremental) {
                    auto &l = *lanes[j];
                    l.incremental = true;
                    l.features = s.value("features", -1);
                    require(v74::valid(l.features) && l.features != v75f::flags,
                            "V7 training feature flags");
                    l.seedStride = s.value("seed_stride", 24);
                    require(l.features == specs.at(0).value("features", -1), "mixed V7 features");
                    l.rotate = s.value("rotate", false);
                    l.varyPush = s.value("vary_push", false);
                    require(!l.varyPush ||
                                (mode == 3 && v75::parallelHead(l.features) && l.model.pulse.enabled()),
                            "expected training pulse");
                    l.truncate = s.value("truncate_steps", 0);
                    require(l.truncate == 0 ||
                                (mode == 3 && v75::adaptive(l.features) && l.truncate > 0),
                            "only memory-based road training can truncate");
                    if (l.rotate) {
                        require(mode != 3 && !l.p.sportDrive, "rotate only standard flat training");
                        l.standard = l.p;
                        cfg["drive_profile"] = "sport";
                        l.sport = assemble(cfg, d.envelopes, false).p;
                        l.sport.enhanced = l.sport.adaptive = true;
                    }
                }
                return Json();
            },
            false);
        // Start expensive height fields first. Each lane still owns its state,
        // output slice, random stream and complete temporal sequence.
        for (int j = 0; j < int(lanes.size()); ++j)
            order.push_back(j);
        if (order.size() > 24) {
            auto cost = [&](int j) {
                const auto &l = *lanes[j];
                if (l.rotate || l.road.sharp)
                    return 0.;
                return 1. / (l.road.dx * l.road.dy);
            };
            std::stable_sort(order.begin(), order.end(),
                             [&](int a, int b) { return cost(a) > cost(b); });
        }
    }
    void curriculum(const std::array<double, 20> &cdf) {
        require(lanes[0]->features >= 0 && cdf[0] >= 0 && cdf.back() == 1. &&
                    std::is_sorted(cdf.begin(), cdf.end()),
                "bad curriculum");
        for (auto &l : lanes)
            l->cdf = cdf;
    }
    Array rollout(const Array &weights, const Array &noise, int stage, double level, int length,
                  bool soft) {
        Net net{weights.data(), false};
        require(weights.ndim() == 1 &&
                    weights.size() ==
                        net.size() + (lanes[0]->split ? v74::weightOffset(lanes[0]->features) : 0) &&
                    noise.ndim() == 3 && noise.shape(0) == int(lanes.size()) && noise.shape(2) == 4 &&
                    noise.shape(1) > 0 && length > 0 && level > 0 && level <= 1 && stage >= 1 &&
                    stage <= 3 && (!soft || stage == 1),
                "rollout");
        int n = int(noise.shape(1));
        const int stride = 2 * lanes[0]->size() + 28 +
                           (lanes[0]->features >= 0 ? 8
                            : lanes[0]->incremental ? 4
                                                    : 0);
        Array data({int(lanes.size()), n, stride});
        auto dst = data.mutable_data();
        auto z = noise.data();
        std::fill_n(dst, data.size(), 0.f);
        std::vector<std::exception_ptr> errors(lanes.size());
        std::atomic<int> next{0};
        {
            py::gil_scoped_release release;
            std::vector<std::jthread> threads;
            for (int worker = 0; worker < 24; ++worker)
                threads.emplace_back([&] {
                    for (int k; (k = next++) < int(order.size());) {
                        const int j = order[k];
                        try {
                            auto &l = *lanes[j];
                            for (int i = 0; i < n; ++i) {
                                if (!l.limit)
                                    l.reset(stage, level, length, soft);
                                auto k = j * n + i;
                                l.advance(net, z + 4 * k, dst + stride * k);
                            }
                        } catch (...) {
                            errors[j] = std::current_exception();
                        }
                    }
                });
        }
        for (auto e : errors)
            if (e)
                std::rethrow_exception(e);
        return data;
    }
};
} // namespace traybot::v71
void bindV72(pybind11::module_ &);
PYBIND11_MODULE(v71_native, m) {
    bindV72(m);
    using namespace traybot::v71;
    m.attr("state") = state;
    m.attr("scale") = scale;
    py::class_<Pool>(m, "Pool")
        .def(py::init<const std::string &, const std::string &, bool>())
        .def(py::init<const std::string &, const std::string &, bool, bool>())
        .def(py::init<const std::string &, const std::string &, bool, bool, bool>())
        .def("curriculum", &Pool::curriculum)
        .def("rollout", &Pool::rollout);
}
