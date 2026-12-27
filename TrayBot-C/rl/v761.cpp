// Fixed-ball training. A lane owns a fixed mechanical design for the entire run.
#include "trial.hpp"
#include "v76.hpp"
#include <thread>

namespace traybot::v761 {
using namespace rl;
using namespace v76;
constexpr int lanes = 48, state = dim<false> + 16, metrics = 17, stride = 2 * state + 4 + metrics;

struct Wave {
    double start{}, duration{}, pitch{}, roll{}, follow{};
    Pair goal(double t, MotionCommand ref, double dv) const {
        double pulse = 0;
        if (duration > 0 && t > start && t < start + duration)
            pulse = std::pow(std::sin(180 * deg * (t - start) / duration), 2);
        return {clip(pitch * pulse + follow * std::atan(dv / 9.81), .48),
                clip(roll * pulse - follow * std::atan(ref.forward_mps * ref.yaw_radps / 9.81), .48)};
    }
};

constexpr int extra = 20;

struct Course {
    Scenario scenario;
    Road road;
    Pulse impulse;
    double friction, kg;
    int length;
    bool vary, swing, activeDeck;
    void privileged(const Truth &t, float *out) const {
        for (auto name :
             {"flat", "step", "groove", "pit", "uphill", "downhill", "wave", "rough", "route"})
            *out++ = road.kind == name;
        for (double a : {friction, kg / 4., clip(road.start - t.x, 6.), clip(road.end() - t.x, 6.),
                         (road.kind == "uphill"     ? 1.
                          : road.kind == "downhill" ? -1.
                                                    : 0.) *
                             road.grade / 15.})
            *out++ = float(a);
        for (int j = 0; j < 2; ++j) {
            const double x = t.wheelX[j], y = t.wheelY[j], h = road.height(x, y);
            for (double dx : {.08, .3, .8})
                *out++ = float(clip((road.height(x + dx, y) - h) * 10., 5.));
        }
    }
};
struct Lane {
    std::optional<Course> course;
    Model model;
    Environment env;
    Params standard, sport, p;
    Scenario sc{};
    bool density;
    int dedicated{-1};
    unsigned seed, episode{}, parks{};
    int age{}, limit{}, task{};
    History<false> history{};
    DriveOptions options{};
    Input<false> obs{};
    Wave wave{};
    Pair target{};
    MotionCommand ref{};
    Shaper speed{}, turn{};
    std::array<MotionCommand, 8> commands{};
    double desiredX{}, desiredY{}, heading{};
    Lane(const Design &d, unsigned first)
        : model(d, Fixture::FixedBall), env(model, false, PhysicsStep::ReuseForward), standard(d.p),
          density(d.mode == "linear_density"), seed(first) {
        auto cfg = d.config;
        cfg["drive_profile"] = "sport";
        cfg.erase("challenge");
        sport = assemble(cfg, d.envelopes, false).p;
        if (d.config.contains("challenge")) {
            cfg.erase("drive_profile");
            standard = assemble(cfg, d.envelopes, false).p;
        }
        standard.enhanced = standard.adaptive = sport.enhanced = sport.adaptive = true;
    }
    void command() {
        if (task < 2 || course) {
            ref = env.observation().reference;
            return;
        }
        auto raw = commands[std::min(7, int(env.observation().now_us / 2000000))];
        env.setReference(raw);
        ref = {speed.advance(raw.forward_mps, p.vNom, p.aNom, p.jerk, .01, true),
               turn.advance(raw.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
    }
    void observe() {
        target = wave.goal(age * .02, ref, (ref.forward_mps - history.previous.forward_mps) / .02);
        obs = history.sample(p, density, env.observation(), ref, {}, options);
    }
    void reset(int batch) {
        age = 0;
        sc = {};
        sc.stage = Stage::ChassisTraining;
        sc.seed = seed + lanes * episode++;
        std::mt19937 rng(sc.seed);
        auto u = [&] { return std::uniform_real_distribution<double>(0., 1.)(rng); };
        auto sign = [&] { return u() < .5 ? -1. : 1.; };
        const double level = std::clamp((batch - 1250.) / 850., 0., 1.);
        const double warm = std::min(1., .20 + batch / 900.);
        const double vmax = warm * 1.2 + 2.1 * level;
        auto choice = u();
        task = choice < .24 ? 0 : choice < .70 ? 1 : choice < .87 || !level ? 2 : 3;
        if (dedicated >= 0) {
            if (dedicated == 0)
                task = 0;
            else if (task == 0)
                task = 1;
        }
        p = task == 3 ? sport : standard;
        model.pulse = {};
        history = {};
        speed = {};
        turn = {};
        commands = {};
        wave = {};
        desiredX = desiredY = heading = 0;
        limit = 800;
        if (course) {
            task = 4;
            p = standard;
            auto key = sc.seed;
            sc = course->scenario;
            sc.seed = key;
            sc.stage = Stage::ChassisTraining;
            model.pulse = course->impulse;
            limit = course->length;
            if (course->vary) {
                if (model.pulse.enabled()) {
                    model.pulse.onset = 1000 * Us(4300 + u() * 1100);
                    for (auto &q : model.pulse.force)
                        q *= .8 + .4 * u();
                }
                sc.speed = std::clamp(sc.speed * (.93 + .14 * u()), .3, 3.);
                sc.stress = sc.speed > p.vNom;
            }
        } else if (!task) {
            ++parks;
            sc.tilt = (2 * u() - 1) * deg * (.5 + 1.5 * warm);
            history.parked = parks % 2 == 0;
            if (u() < .7) {
                model.pulse.onset = 1000 * Us(1000 + u() * 3000);
                model.pulse.force = {(2 * u() - 1) * 9 * warm, (2 * u() - 1) * 5 * warm};
            }
            limit = batch < 1250 ? 300 : (u() < .025 ? 4800 : 800);
        } else if (task == 1) {
            constexpr double edges[]{.12, .5, 1.2, 2., 2.6, 3.3};
            int i = rng() % 5;
            double v = level == 1 ? std::lerp(edges[i], edges[i + 1], u()) : std::lerp(.12, vmax, u());
            if (u() < .25)
                v = level == 1 ? 3. : vmax;
            sc.speed = sign() * v;
            sc.stress = v > p.vNom;
            int j = rng() % 4;
            sc.yaw = j ? sign() * (j == 3 && u() < .65 ? .6 : .2 * (j - 1 + u())) * warm : 0;
            sc.maneuver = j ? (u() < .5 ? Maneuver::Turn : Maneuver::Slalom)
                            : (u() < .5 ? Maneuver::Straight : Maneuver::Brake);
        } else {
            auto maxV = std::min(vmax, p.vNom), maxW = std::lerp(.6 * warm, p.yawNom, level);
            bool pivot = u() < .12, cruise = u() < .38;
            double v = sign() * maxV * u();
            for (int i = 0; i < 7; ++i)
                if (i || u() < .65)
                    commands[i] = {pivot    ? 0.
                                   : cruise ? v
                                            : sign() * maxV * u(),
                                   sign() * maxW * (.2 + .8 * u())};
            if (batch < 500)
                limit = 300;
        }
        if (task && (!course || course->swing) && u() < .65) {
            double a = std::lerp(.4, 2. + 4 * level, u()) * deg;
            wave = {.25 + u() * (limit * .02 - .8), .36, sign() * a, sign() * a * .65, 0.};
            if (u() < .45)
                wave.roll = 0;
            if (u() < .5)
                std::swap(wave.pitch, wave.roll);
            if (level && u() < .55)
                wave.follow = level * (u() < .15 ? -1 : 1) * (.3 + .7 * u());
        }
        if (course && course->activeDeck && u() < .85) {
            // Independent of contact state. Cover the command-linked motion
            // and an unrelated turn of the tray during the approach.
            wave = {3.6 + 2.6 * u(), .28 + .32 * u(), sign() * (1 + 5 * u()) * deg,
                    sign() * (1 + 5 * u()) * deg, (u() < .35 ? -1 : 1) * (.5 + .5 * u())};
        }
        // Bootstrap at the actual observation before an episode truncation.
        sc.duration = Us(limit + 1) * period;
        env.reset(p, sc);
        command();
        observe();
    }
    void save(float *out) const {
        auto &t = env.last().truth;
        out = std::copy(obs.begin(), obs.end(), out);
        for (double a :
             {t.forward, t.yaw, t.pitch / .15, t.roll / .15, (t.x - desiredX) / .5,
              (t.y - desiredY) / .5, t.normal[0] / 100, t.normal[1] / 100, ref.forward_mps,
              ref.yaw_radps, target[0] / .2, target[1] / .2, model.pulse.force[0] / 10,
              model.pulse.force[1] / 10,
              model.pulse.enabled() ? seconds(model.pulse.onset - env.observation().now_us) : 0.,
              double(task)})
            *out++ = float(clip(a, 8));
    }
    void advance(Actor<false> net, const float *noise, float *row) {
        if (course)
            course->privileged(env.last().truth, row + stride);
        save(row);
        auto a = row + 2 * state;
        auto mu = driveMean(net,obs,p,history);
        for (int j = 0; j < 2; ++j) {
            a[j] = float(mu[j]);
            a[j + 2] = a[j] + noise[j];
        }
        auto rate = env.observation().sensors.wheels.rate;
        auto goal = wheelGoal(p, env.observation(), ref, options, {a[2], a[3]});
        goal[2] = target[0];
        goal[3] = target[1];
        auto prev = history.last;
        history.last = incremental(rate, goal);
        double slew = std::hypot(history.last[0] - prev[0], history.last[1] - prev[1]);
        auto start = env.observation().now_us;
        double speedError = 0, yawError = 0, sat = 0;
        int ticks = 0;
        for (int i = 0; i < 10 && env.end == End::None; ++i) {
            auto u = v75::apply(servo, p, env.observation(), goal, v75::world);
            env.step(u, int(p.rate.inner / p.rate.dt));
            auto &f = env.last();
            speedError += std::abs(f.truth.forward - ref.forward_mps);
            yawError += std::abs(f.truth.yaw - ref.yaw_radps);
            sat += f.saturated(0) || f.saturated(1);
            heading += .002 * ref.yaw_radps;
            desiredX += .002 * ref.forward_mps * std::cos(heading);
            desiredY += .002 * ref.forward_mps * std::sin(heading);
            ++ticks;
            if (i % 5 == 4 && env.end == End::None)
                command();
        }
        require(env.end != End::Numeric, "V7.6 invalid physics");
        ++age;
        auto &t = env.last().truth;
        int end = env.end != End::None ? int(env.end) : age >= limit ? 1 : 0;
        auto m = a + 4;
        for (double z :
             {seconds(env.observation().now_us - start), double(end), speedError / ticks,
              yawError / ticks,
              -(t.x - desiredX) * std::sin(heading) + (t.y - desiredY) * std::cos(heading), t.lean,
              obs[123] * .15, double(history.parked), sat / ticks, slew, double(age), double(task),
              t.forward, t.yaw, ref.forward_mps, ref.yaw_radps, double(sc.seed % lanes)})
            *m++ = float(z);
        if (env.end == End::None) {
            observe();
            save(row + state);
            if (course)
                course->privileged(t, row + stride + extra);
        }
        if (end)
            limit = 0;
    }
};

struct Pool {
    std::array<std::unique_ptr<Lane>, lanes> envs;
    int width = stride;
    Pool(const std::string &root, unsigned seed, const std::string &specs) {
        auto config = readJson(fs::path(root) / "traybot.json");
        selectHardware(config, readJson(fs::path(root) / "hardware.json"), "d250");
        auto boxes = readJson(fs::path(root) / "boxes_mm.json");
        auto plan = Json::parse(specs);
        require(plan.is_array() && plan.size() == lanes, "road lanes");
        width += 2 * extra;
        py::gil_scoped_release release;
        std::array<std::exception_ptr, lanes> errors{};
        std::atomic<int> next{};
        std::vector<std::jthread> workers;
        for (int i = 0; i < 12; ++i)
            workers.emplace_back([&] {
                for (int j; (j = next++) < lanes;) {
                    try {
                        const auto &s = std::as_const(plan).at(j);
                        require(!s.value("half", false), "1 ms training only");
                        if (s.value("rotate", false)) {
                            auto cfg = config;
                            cfg["tray_height_mm"] = s.at("height");
                            cfg["mast_mass_mode"] = s.at("mode");
                            envs[j] = std::make_unique<Lane>(assemble(cfg, boxes, false), seed + j);
                        } else {
                            Trial tr(config, boxes, s, config.at("track"), false);
                            auto &d = tr.design;
                            auto &l = envs[j] = std::make_unique<Lane>(d, seed + j);
                            l->course =
                                Course{tr.sc,
                                       Road::load(d.config.at("road")),
                                       l->model.pulse,
                                       d.muWheel,
                                       s.value("challenge", Json::object()).value("payload_kg", 0.),
                                       s.value("steps", 800),
                                       s.value("vary", true),
                                       s.value("swing", true),
                                       s.value("active_deck", false)};
                            require(l->course->length >= 100 && l->course->length <= 800, "road length");
                        }
                    } catch (...) {
                        errors[j] = std::current_exception();
                    }
                }
            });
        workers.clear();
        for (auto &e : errors)
            if (e)
                std::rethrow_exception(e);
    }
    Pool(const std::string &root, unsigned seed) {
        auto cfg = readJson(fs::path(root) / "traybot.json");
        selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
        auto boxes = readJson(fs::path(root) / "boxes_mm.json");
        for (int j = 0; j < lanes; ++j) {
            cfg["tray_height_mm"] = 630 + 100 * ((j % 10) / 2);
            cfg["mast_mass_mode"] = j % 2 ? "linear_density" : "fixed_mass";
            envs[j] = std::make_unique<Lane>(assemble(cfg, boxes, false), seed + j);
        }
    }
    void separateParking() {
        for (int j = 0; j < lanes; ++j) {
            auto &l = *envs[j];
            require(!l.episode && !l.course, "assign flat tasks before the first rollout");
            l.dedicated = j < 10 ? 0 : 1;
        }
    }
    Array rollout(int batch, const Array &w, const Array &noise) {
        require(w.ndim() == 1 && noise.ndim() == 3 && noise.shape(0) == lanes && noise.shape(2) == 2 &&
                    noise.shape(1) > 0 && noise.shape(1) <= 1024 && batch >= 0,
                "V7.6 shapes");
        int n = noise.shape(1);
        Array data({lanes, n, width});
        auto dst = data.mutable_data();
        auto z = noise.data();
        auto net = Actor<false>::parse(w.data(), int(w.size()));
        for (auto &env : envs) {
            require(!env->limit || env->options.flags == net.options.flags,
                    "cannot switch observation semantics during a rollout");
            env->options = net.options;
        }
        std::fill_n(dst, data.size(), 0.f);
        std::atomic<int> next{};
        std::array<std::exception_ptr, lanes> errors{};
        {
            py::gil_scoped_release release;
            std::vector<std::jthread> workers;
            for (int i = 0; i < 24; ++i)
                workers.emplace_back([&] {
                    for (int j; (j = next++) < lanes;) {
                        try {
                            Lane &l = *envs[j];
                            for (int k = 0; k < n; ++k) {
                                if (!l.limit)
                                    l.reset(batch);
                                int r = j * n + k;
                                l.advance(net, z + 2 * r, dst + width * r);
                            }
                        } catch (...) {
                            errors[j] = std::current_exception();
                        }
                    }
                });
        }
        for (auto &e : errors)
            if (e)
                std::rethrow_exception(e);
        return data;
    }
};
// Fixed and free ball diagnostics. Keep original half-open scoring windows, even
// for half steps. The manual trace has the same positions as v7_eval.cpp.
py::tuple evaluate(const std::string &root, const std::string &spec, const Array &weights,
                   const py::array_t<double, py::array::c_style> &commands, const Array *tray,
                   std::optional<unsigned> mpcMask = std::nullopt) {
    auto c = commands.unchecked<2>();
    const bool manual = c.shape(0) > 0;
    require(c.shape(1) == 2 && c.shape(0) <= 12800, "stick dimensions");
    require(weights.ndim() == 1, "chassis weights");
    auto s = Json::parse(spec);
    const bool freeBall = tray != nullptr || mpcMask.has_value();
    Actor<true> deck{nullptr};
    if (mpcMask) {
        require((*mpcMask & ~511u) == 0 && !tray && s.value("profile", "level") == "level",
                "invalid MPC regression");
    } else if (freeBall) {
        require((weights.size() == Actor<false>::size || weights.size() == Actor<false>::stopSize) &&
                    tray->ndim() == 1 &&
                    (tray->size() == Actor<true>::size || tray->size() == Actor<true>::splitSize) &&
                    s.value("profile", "level") == "level",
                "free ball requires two raw actors without external tray motion");
        deck = Actor<true>::pure(tray->data(), int(tray->size()));
    }
    Actor<false> net{nullptr};
    if (!mpcMask)
        net = (freeBall || s.value("pure", false))
                  ? Actor<false>::pure(weights.data(), int(weights.size()))
                  : Actor<false>::parse(weights.data(), int(weights.size()));
    auto profile = s.value("profile", "level");
    require(profile == "level" || profile == "pulse" || profile == "follow" || profile == "reverse",
            "deck profile");
    int ms = manual ? 10 * c.shape(0) : s.value("ms", 16000);
    require(ms >= 10 && ms <= 128000 &&
                ((!manual && s.value("test", "road") == "road") || s.at("kind") == "flat"),
            "fixed duration");
    const bool audit = s.value("audit", false);
    const int samplesPerMs = audit && s.value("half", false) ? 2 : 1;
    py::array_t<double> data({ms * samplesPerMs, audit ? 44 : 26});
    double *row = data.mutable_data();
    Json report;
    int n = 0;
    {
        py::gil_scoped_release release;
        auto cfg = readJson(fs::path(root) / "traybot.json");
        selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
        Trial trial(cfg, readJson(fs::path(root) / "boxes_mm.json"), s, cfg.at("track"), false);
        auto &d = trial.design;
        auto sc = trial.sc;
        auto fixture = s.value("test", "road");
        auto road = Road::load(d.config.at("road"));
        if (manual || fixture != "road") {
            require(manual || fixture == "M3" || fixture == "stand", "flat fixture");
            d.config.erase("road");
            if (manual || fixture == "stand") {
                sc.speed = sc.yaw = 0;
                sc.stress = false;
                sc.maneuver = Maneuver::Straight;
            }
            if (manual) {
                d.config["drive_profile"] = s.value("sport", false) ? "sport" : "standard";
                if (s.value("arena", false)) {
                    Road arena;
                    arena.kind = "arena";
                    arena.configure(d.config.at("track"));
                    d.config["road"] = arena.config();
                }
                d = assemble(d.config, d.envelopes, false);
            }
        }
        auto cfgNominal = d.config;
        cfgNominal.erase("challenge");
        auto p = assemble(cfgNominal, d.envelopes, mpcMask.has_value()).p;
        p.enhanced = p.adaptive = true;
        if (mpcMask) {
            p.recovery = true;
            p.v22.mask = *mpcMask;
        }
        sc.stage = !freeBall ? Stage::ChassisTraining
                             : (manual || fixture == "stand" ? Stage::Drive : Stage::M3);
        sc.duration = Us(ms) * 1000;
        Model model(d, freeBall ? Fixture::Free : Fixture::FixedBall);
        if (freeBall && fixture == "stand") {
            sc.tilt = deg * s.value("tilt", 0.);
            sc.offset = {s.value("dx", 0.), s.value("dy", 0.)};
            model.pulse.force = {s.value("fx", 0.), s.value("fy", 0.)};
            model.pulse.onset = Us(1000) * s.value("onset_ms", 5000);
        }
        if (s.contains("push")) {
            model.pulse.onset = 3000000;
            model.pulse.force = {s.at("push").get<double>(), 0.};
        }
        Environment env(model, false, PhysicsStep::ReuseForward);
        Evaluation score(p, sc);
        if (!manual && fixture == "road")
            score.road.emplace().road = road;
        env.sink = &score;
        std::optional<Predictive> ctrl;
        if (mpcMask) {
            ctrl.emplace(p, sc.stage,
                         MpcSettings{.stress = sc.stress, .brake = sc.maneuver == Maneuver::Brake});
            ctrl->reset(env.reset(p, sc).metadata);
        } else
            env.reset(p, sc);
        Policy policy{};
        MotionCommand ref{};
        Shaper speed{}, turn{};
        Decision a{};
        MotorCommand u{};
        Wave wave{};
        if (profile == "pulse")
            wave = {2.15, .36, 6 * deg, -3 * deg, 0.};
        if (profile == "follow" || profile == "reverse")
            wave.follow = profile == "follow" ? 1. : -1.;
        V3 previousVelocity = V3::Zero();
        while (env.end == End::None) {
            auto &o = env.observation();
            if (n % (10 * samplesPerMs) == 0) {
                if (manual) {
                    double v = c(n / (10 * samplesPerMs), 0), y = c(n / (10 * samplesPerMs), 1);
                    require(std::abs(v) <= p.vNom && std::abs(y) <= p.yawNom, "stick limits");
                    env.setReference({v, y});
                    ref = {speed.advance(v, p.vNom, p.aNom, p.jerk, .01, true),
                           turn.advance(y, p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
                } else
                    ref = o.reference;
            }
            if (ctrl) {
                // Preserve the 1 kHz controller clock when recording both half steps.
                auto due = p.rate.at(o.now_us);
                if (due.actuator) {
                    u = ctrl->update(o, due);
                    a.goal[2] = ctrl->info.angles[0];
                    a.goal[3] = ctrl->info.angles[1];
                }
                env.step(u, audit ? 1 : int(p.rate.motor / p.rate.dt), ctrl->info);
            } else {
                if (n % (20 * samplesPerMs) == 0) {
                    auto dv = (ref.forward_mps - policy.chassis.previous.forward_mps) / .02;
                    a = policy.decide(p, d.mode == "linear_density", o, ref, net, deck, {},
                                      wave.goal(n * .001 / samplesPerMs, ref, dv));
                }
                if (n % (2 * samplesPerMs) == 0)
                    u = v75::apply(servo, p, o, a.goal, v75::world);
                env.step(u, audit ? 1 : int(1000 / p.rate.dt));
            }
            const auto &f = env.last();
            const auto &v = f.truth;
            for (auto q : {v.angle, v.ball, v.absolute})
                row = std::copy(q.begin(), q.end(), row);
            for (double q :
                 {v.forward, v.yaw, ref.forward_mps, ref.yaw_radps, v.x, v.y, v.lean, v.pitch})
                *row++ = q;
            for (auto cmd : {f.applied, f.request})
                for (double q : values(cmd))
                    *row++ = q;
            for (double q :
                 {a.goal[2], a.goal[3], policy.chassis.heading, double(policy.chassis.parked)})
                *row++ = q;
            if (audit) {
                for (double q :
                     {v.roll, v.pivotAccel, v.bodyRate, v.normal[0], v.normal[1],
                      double(f.saturated(0) || f.saturated(1)), double(f.saturated(2) || f.saturated(3)),
                      p.gimbal.capacity(f.rates[2], values(f.request)[2]) -
                          std::abs(values(f.applied)[2]),
                      p.gimbal.capacity(f.rates[3], values(f.request)[3]) -
                          std::abs(values(f.applied)[3]),
                      f.obs.sensors.body.gyro[0], f.obs.sensors.body.gyro[1], v.push[0], v.push[1]})
                    *row++ = q;
                // Post-step kinematics of the deck center. Offline only.
                const auto &q = f.qpos;
                const auto &dq = f.qvel;
                M3 body = Eigen::Quaterniond(q[3], q[4], q[5], q[6]).toRotationMatrix();
                V3 normal = ry(v.angle[0]) * rx(v.angle[1]) * V3::UnitZ();
                V3 offset = V3::UnitZ() * (p.hO - p.r) + p.surface * normal;
                V3 relative = V3::UnitY() * dq[model.axes[2].v] +
                              ry(v.angle[0]) * V3::UnitX() * dq[model.axes[3].v];
                V3 velocity = V3(dq[0], dq[1], dq[2]) + body * (V3(dq[3], dq[4], dq[5]).cross(offset) +
                                                                p.surface * relative.cross(normal));
                V3 accel = (velocity - previousVelocity) / seconds(f.dt);
                previousVelocity = velocity;
                V3 effective = accel + p.g * V3::UnitZ();
                V3 local = body.transpose() * effective;
                for (double q0 : {accel[0], accel[1], accel[2], std::atan2(local.x(), local.z()),
                                  std::atan2(-local.y(), std::hypot(local.x(), local.z()))})
                    *row++ = q0;
            }
            ++n;
        }
        require(env.end != End::Numeric, "invalid chassis or tray dynamics");
        report = score.metrics(env);
    }
    return py::make_tuple(report.dump(), data[py::slice(0, n, 1)]);
}

// Offline chassis comparison only. Both policies drive the same fixed-ball
// fixture with the same exogenous deck reference. Never called from a rollout.
std::string fixedMpc(const std::string &root, const std::string &plan, int workers) {
    const auto cases = Json::parse(plan);
    require(cases.is_array() && !cases.empty() && cases.size() <= 192 && workers > 0,
            "fixed MPC plan");
    auto run = [&](const Trial &trial, int i) {
        const auto profile = cases.at(i).at("profile").get<std::string>();
        require(profile == "level" || profile == "follow", "fixed MPC deck");
        Wave wave{};
        wave.follow = profile == "follow" ? 1. : 0.;
        auto sc = trial.sc;
        sc.stage = Stage::ChassisTraining;
        auto p = trial.design.controllerParams();
        p.enhanced = p.adaptive = p.recovery = true;
        Model model(trial.design, Fixture::FixedBall);
        Environment env(model, false, PhysicsStep::ReuseForward);
        Evaluation score(p, sc);
        score.road.emplace().road = Road::load(trial.design.config.at("road"));
        env.sink = &score;
        Predictive ctrl(p, sc.stage, {false, sc.stress, sc.maneuver == Maneuver::Brake});
        ctrl.reset(env.reset(p, sc).metadata);
        double previous = 0;
        Pair target{};
        MotorCommand deck{};
        while (env.end == End::None) {
            const auto &o = env.observation();
            auto request = ctrl.update(o, p.rate.at(o.now_us));
            if (o.now_us % period == 0) {
                const double v = o.reference.forward_mps;
                target = wave.goal(seconds(o.now_us), o.reference, (v - previous) / .02);
                previous = v;
            }
            if (o.now_us % 2000 == 0)
                deck = v75::apply(servo, p, o, {0., 0., target[0], target[1]}, v75::world);
            request.pitch = deck.pitch;
            request.roll = deck.roll;
            env.step(request, int(p.rate.motor / p.rate.dt), ctrl.info);
        }
        require(env.end != End::Numeric, "invalid fixed MPC dynamics");
        return score.metrics(env);
    };
    return Json(parallelTrials(root, cases, workers, run)).dump();
}
} // namespace traybot::v761
void bindChassis(pybind11::module_ &m) {
    using namespace traybot::v761;
    using Commands = py::array_t<double, py::array::c_style>;
    m.def("fixed_eval", [](const std::string &root, const std::string &spec,
                           const Array &weights, const Commands &commands) {
        return evaluate(root, spec, weights, commands, nullptr);
    });
    m.def("free_eval", [](const std::string &root, const std::string &spec, const Array &weights,
                          const Commands &commands, const Array &tray) {
        return evaluate(root, spec, weights, commands, &tray);
    });
    m.def("fixed_mpc", fixedMpc);
    m.def("mpc_eval", [](const std::string &root, const std::string &spec,
                         const Commands &commands, unsigned mask) {
        return evaluate(root, spec, Array(0), commands, nullptr, mask);
    });
    m.attr("road_extra") = extra;
    m.attr("state") = state;
    py::class_<Pool>(m, "ChassisPool")
        .def(py::init<const std::string &, unsigned>())
        .def(py::init<const std::string &, unsigned, const std::string &>())
        .def("separate_parking", &Pool::separateParking)
        .def("rollout", &Pool::rollout);
}
