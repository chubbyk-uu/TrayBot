#include "tb/twist.hpp"
#include "tb/model.hpp"
#include "tb/session.hpp"
#include <gtest/gtest.h>
using namespace traybot;
TEST(Assembly, Load) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    for (auto f : {Fixture::Free, Fixture::Locked, Fixture::Base, Fixture::Slope}) {
        Model m(d, f);
        EXPECT_NO_THROW(m.verify(d));
    }
}
TEST(Assembly, Golden) {
    auto c = readJson("traybot.json");
    auto boxes = readJson("boxes_mm.json");
    auto cases = readJson("results/detail.json");
    for (auto &item : cases) {
        c["tray_height_mm"] = item.at("H_mm");
        c["mast_mass_mode"] = item.at("mode");
        Design d = assemble(c, boxes);
        auto v = d.summary();
        Model m(d, Fixture::Free);
        m.verify(d);
        auto compare = [&](auto &&self, const Json &a, const Json &b) -> void {
            if (a.is_number())
                EXPECT_NEAR(a.get<double>(), b.get<double>(), 1e-8 + 1e-6 * std::abs(b.get<double>()));
            else if (a.is_object()) {
                for (auto &[k, t] : a.items())
                    if (k != "residual")
                        self(self, t, b.at(k));
            } else if (a.is_array()) {
                ASSERT_EQ(a.size(), b.size());
                for (size_t i = 0; i < a.size(); ++i)
                    self(self, a.at(i), b.at(i));
            } else
                EXPECT_EQ(a, b);
        };
        compare(compare, v, item);
    }
}
TEST(Assembly, Physical) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    auto v = checkPhysics(d, Model(d, Fixture::Free));
    EXPECT_EQ(v["clearance"]["pairs"], 238);
    EXPECT_NEAR(v["clearance"]["bound_mm"].get<double>(), 4.2798030029, 1e-6);
    v["clearance"].erase("rows");
    EXPECT_TRUE(v.at("pass")) << v;
}
#include "tb/eval.hpp"
namespace {
Design nominal(bool half = false) {
    auto c = readJson("traybot.json");
    if (half) {
        c["physics_dt"] = .0005;
        c["rates_hz"]["physics"] = 2000;
    }
    return assemble(c, readJson("boxes_mm.json"));
}
struct Probe final : Controller {
    int calls = 0;
    void reset(const Reset &) noexcept override { calls = 0; }
    MotorCommand update(const Observation &, Due) noexcept override {
        calls++;
        return {.1, .2, .3, -.4};
    }
};
} // namespace
TEST(Experiment, HoldResetAndDelay) {
    for (bool half : {false, true}) {
        Design d = nominal(half);
        Model m(d, Fixture::Free);
        Environment e(m);
        Scenario sc;
        sc.duration = 1000000;
        auto initial = e.reset(d.p, sc);
        EXPECT_FALSE(initial.observation.ball.last_measurement.valid);
        EXPECT_EQ(initial.rates.dt, half ? 500 : 1000);
        EXPECT_EQ(initial.metadata.seed, sc.seed);
        EXPECT_THROW(e.step({}, 0), std::invalid_argument);
        int k = half ? 20 : 10;
        auto r = e.step({}, k / 2);
        EXPECT_EQ(r.observation.now_us, 5000);
        EXPECT_EQ(r.observation.ball.last_measurement.sample_us, 0);
        EXPECT_TRUE(r.observation.ball.last_measurement.valid);
        auto next = e.step({}, k / 2);
        EXPECT_EQ(next.observation.now_us, 10000);
        EXPECT_EQ(next.observation.ball.last_measurement.sample_us, 5000);
        auto tail = e.step({}, 2000);
        EXPECT_TRUE(tail.truncated());
        EXPECT_FALSE(tail.terminated());
        EXPECT_EQ(e.counts.steps, 100 * k);
        EXPECT_EQ(e.counts.motors, 1000);
        EXPECT_EQ(e.counts.imu, 500);
        EXPECT_EQ(e.counts.ir, 200);
        EXPECT_EQ(e.counts.arrivals, 199);
        EXPECT_EQ(e.counts.inner, 500);
        EXPECT_EQ(e.counts.outer, 100);
        Probe probe;
        probe.reset({});
        e.reset(d.p, sc);
        e.tick(probe);
        EXPECT_EQ(probe.calls, 1);
        const MotorCommand expected{.1, .2, .3, -.4};
        EXPECT_EQ(e.last().applied, expected);
        auto step = e.step({8, -8, 8, -8}, k);
        EXPECT_EQ(step.steps, k);
        EXPECT_EQ(probe.calls, 1);
        const MotorCommand limits{4, -4, 4, -4};
        EXPECT_EQ(e.last().applied, limits);
        auto clean = e.reset(d.p, sc).observation;
        EXPECT_EQ(clean.previous_applied, MotorCommand{});
        EXPECT_EQ(e.counts.steps, 0);
        EXPECT_FALSE(clean.ball.last_measurement.valid);
    }
}
TEST(Experiment, HalfStepHoldsControlDiagnostics) {
    Design d = nominal(true);
    Model m(d, Fixture::Free);
    Environment env(m);
    Scenario sc;
    env.reset(d.p, sc);
    Classical policy(d.p, sc.stage, sc.mode);
    policy.reset({});
    env.tick(policy, true);
    ASSERT_TRUE(env.last().info.degraded);
    env.tick(policy, true);
    EXPECT_TRUE(env.last().info.degraded);
    ControlInfo current;
    current.angles = {.03, -.01};
    current.demandV = 1.1;
    current.limited = true;
    current.prediction.status = SolveStatus::Solved;
    current.descentDrive = {1., 0.};
    env.step({.3, .1, 0., 0.}, 1, current);
    // With no motor update due, the incoming action and diagnostics must wait.
    env.step({}, 1, {});
    EXPECT_DOUBLE_EQ(env.last().applied.left, .3);
    EXPECT_TRUE(env.last().info.limited);
    EXPECT_EQ(env.last().info.angles, current.angles);
    EXPECT_EQ(env.last().info.demandV, current.demandV);
    EXPECT_EQ(env.last().info.prediction.status, SolveStatus::Solved);
    EXPECT_EQ(env.last().info.descentDrive, current.descentDrive);
    env.step({}, 1, {});
    EXPECT_FALSE(env.last().info.limited);
    EXPECT_EQ(env.last().info.angles, Vec2{});
}
TEST(Experiment, TruthIsolationAndDrop) {
    auto d = nominal();
    Model m(d, Fixture::Base);
    Environment e(m);
    Scenario sc;
    sc.stage = Stage::M2;
    sc.offset = {.06, 0};
    Classical a(d.p, sc.stage, sc.mode), b = a;
    a.reset({});
    b.reset({});
    e.reset(d.p, sc);
    for (int i = 0; i < 105; i++) {
        Observation obs = e.observation();
        auto tick = d.p.rate.at(obs.now_us);
        auto result = a.update(obs, tick);
        Frame hidden = e.last();
        hidden.truth.ball = {-.18, .1};
        hidden.qpos[0] = 1000;
        EXPECT_EQ(result, b.update(obs, tick));
        e.step(result, 1);
    }
    EXPECT_FALSE(a.info.degraded);
    sc.drop = 1;
    sc.offset = {0, -.05};
    a.reset({});
    e.reset(d.p, sc);
    for (int j = 0; j < 80; j++)
        e.tick(a);
    EXPECT_TRUE(a.info.degraded);
    EXPECT_FALSE(e.observation().ball.last_measurement.valid);
    EXPECT_EQ(e.counts.dropped, 17);
}
TEST(Experiment, FirstFailureWins) {
    auto d = nominal();
    Model m(d, Fixture::Base);
    Environment e(m);
    Scenario sc;
    sc.stage = Stage::M2;
    sc.offset = {.18, 0};
    sc.duration = 1000;
    e.reset(d.p, sc);
    auto r = e.step({}, 10);
    EXPECT_EQ(r.steps, 1);
    EXPECT_EQ(r.end, End::Rim);
    EXPECT_TRUE(r.terminated());
    EXPECT_FALSE(r.truncated());
}
TEST(Assembly, Seats) {
    auto d = nominal();
    Model m(d, Fixture::Base);
    auto a = m.data();
    m.reset(a.get(), d.p);
    for (int i = -40; i <= 40; i++) {
        a->qpos[m.axes[2].q] = i * .0001;
        mj_forward(m.m.get(), a.get());
        for (int k = 0; k < a->ncon; k++)
            EXPECT_TRUE(a->contact[k].geom[0] == m.deck || a->contact[k].geom[1] == m.deck);
    }
}
#include "tb/session.hpp"
TEST(Inputs, DeadzoneAndDisconnect) {
    auto p = nominal().p;
    auto cmd = mapDevice({1, -1, true}, p);
    EXPECT_EQ(cmd.forward_mps, p.vNom);
    EXPECT_EQ(cmd.yaw_radps, -p.yawNom);
    EXPECT_EQ(mapDevice({-.11, .1, true}, p).forward_mps, 0);
    EXPECT_EQ(mapDevice({1, 1, false}, p).yaw_radps, 0);
}
TEST(Ring, RecorderHoldsFullTrialWithoutConsumer) {
    for (Us dt : {500, 1000}) {
        Ring<Us> ring(Recorder::bufferSize(dt));
        for (Us t = 0; t < 16000000; t += dt)
            ASSERT_TRUE(ring.push(t));
        Us sample = -1;
        for (Us t = 0; t < 16000000; t += dt) {
            ASSERT_TRUE(ring.pop(sample));
            ASSERT_EQ(sample, t);
        }
        EXPECT_FALSE(ring.pop(sample));
    }
}
TEST(Ring, ConcurrentOwnedSnapshots) {
    Ring<Snapshot> ring(13);
    std::atomic<bool> corrupt = false;
    std::jthread producer([&] {
        for (int i = 0; i < 100000; i++) {
            Snapshot s;
            s.t = i;
            s.qpos.fill(i * 2);
            s.qvel.fill(-i);
            while (!ring.push(s))
                std::this_thread::yield();
            s.qpos.fill(-1);
        }
    });
    for (int i = 0; i < 100000; i++) {
        Snapshot s;
        while (!ring.pop(s))
            std::this_thread::yield();
        if (s.t != i || s.qpos[17] != 2 * i || s.qvel[15] != -i)
            corrupt = true;
    }
    producer.join();
    EXPECT_FALSE(corrupt);
}
TEST(Experiment, DifferentGeometrySameHistory) {
    auto d = nominal();
    auto &p = d.p;
    BallFilter a, b;
    Classical left(p, Stage::M2, Mode::ClosedLoop), right = left;
    Observation u, v;
    int nonzero = 0;
    // Hidden centers move differently inside the same quantization cell.
    for (Us t = 0; t < 500000; t += 1000) {
        if (t % 5000 == 0) {
            double center = std::round(std::sin(t * 1.e-5) * 15) * p.pitch;
            V3 x{center + .0002, .015, p.radius}, y{center - .0004, .0151, p.radius};
            Stamp stamp{t, t, true};
            auto f = intersect(p, x, stamp), g = intersect(p, y, stamp);
            ASSERT_NE(x, y);
            ASSERT_EQ(f.along_x, g.along_x);
            ASSERT_EQ(f.along_y, g.along_y);
            EstimateInfo one, two;
            a.ingest(p, f, t, one);
            b.ingest(p, g, t, two);
        }
        u.ball = a.predict(t);
        v.ball = b.predict(t);
        u.now_us = v.now_us = t;
        auto l = left.update(u, p.rate.at(t)), r = right.update(v, p.rate.at(t));
        nonzero += l.pitch != 0;
        ASSERT_EQ(l, r);
    }
    EXPECT_GT(nonzero, 100);
}
TEST(Experiment, AgeDegradesWithoutDisablingBalance) {
    auto d = nominal();
    auto &p = d.p;
    Classical policy(p, Stage::M3, Mode::ClosedLoop);
    Observation o;
    o.pitch_rad = 2 * deg;
    o.reference = {.6, .3};
    BallFilter filter;
    EstimateInfo info;
    auto b = intersect(p, {.04, 0, p.radius}, {0, 5000, true});
    filter.ingest(p, b, 5000, info);
    for (Us t = 10000; t <= 60000; t += 1000) {
        o.ball = filter.predict(t);
        o.now_us = t;
        auto m = policy.update(o, p.rate.at(t));
        if (t == 50000) {
            EXPECT_FALSE(policy.info.degraded);
        }
        if (t == 60000) {
            EXPECT_TRUE(policy.info.degraded);
            EXPECT_TRUE(policy.info.limited);
            EXPECT_GT(std::abs(m.left + m.right), .1);
        }
    }
}
TEST(Assembly, RejectBadInput) {
    auto c = readJson("traybot.json");
    auto boxes = readJson("boxes_mm.json");
    for (double h : {629., 1031., std::numeric_limits<double>::infinity(),
                     std::numeric_limits<double>::quiet_NaN()}) {
        auto input = c;
        input["tray_height_mm"] = h;
        EXPECT_ANY_THROW(assemble(input, boxes));
    }
    auto input = c;
    input["rates_hz"]["inner"] = 200;
    input["rates_hz"]["balance"] = 333;
    EXPECT_ANY_THROW(assemble(input, boxes));
    input = c;
    input["mast_mass_mode"] = "unknown";
    EXPECT_ANY_THROW(assemble(input, boxes));
}

TEST(Assembly, IndependentHeight) {
    auto c = readJson("traybot.json");
    c["tray_height_mm"] = 780;
    c["mast_mass_mode"] = "linear_density";
    auto boxes = readJson("boxes_mm.json");
    auto d = assemble(c, boxes);
    // Independent values from check_design.py (SciPy 1.17.0). Also checked without run/.
    EXPECT_NEAR(d.p.hO, .69, 1e-10);
    EXPECT_NEAR(d.mast, .28, 1e-10);
    EXPECT_NEAR(d.cg, .3396218181818182, 1e-9);
    EXPECT_NEAR(d.p.mass, 14.666666666666668, 1e-8);
    EXPECT_NEAR(d.p.inertia, 1.6527582111111114, 1e-9);
    EXPECT_NEAR(d.p.ml, 3.367786666666667, 1e-9);
    Gain gain;
    gain << -6.156067082001905, -65.881180922298, -11.571265859308856, -13.354764559805938;
    EXPECT_TRUE(gain.isApprox(d.p.lqr.K, 1e-7));
    Model m(d, Fixture::Free);
    EXPECT_NO_THROW(m.verify(d));
    c["tray_height_mm"] = 781.25;
    auto fractional = assemble(c, boxes);
    EXPECT_NEAR(fractional.p.hO, .69125, 1e-12);
    EXPECT_NEAR(fractional.mast, .28125, 1e-12);
    EXPECT_GT(fractional.p.inertia, d.p.inertia);
    EXPECT_LT(fractional.p.lqr.K[1], d.p.lqr.K[1]);
}

TEST(Assembly, HiddenAssistanceAndBadContactsRejected) {
    auto d = nominal();
    Model m(d, Fixture::Free);
    m.m->body_gravcomp[m.base] = .1;
    EXPECT_THROW(m.verify(d), std::runtime_error);
    m.m->body_gravcomp[m.base] = 0;
    m.m->pair_friction[0] *= .1;
    EXPECT_THROW(m.verify(d), std::runtime_error);
    Model bad(d, Fixture::Free);
    bad.m->geom_contype[bad.deck] = 0;
    EXPECT_THROW(bad.verify(d), std::runtime_error);
}

TEST(Experiment, SameSeedAfterReset) {
    auto d = nominal(true);
    auto &p = d.p;
    Model model(d, Fixture::Free);
    Environment env(model);
    Scenario s;
    s.duration = 2000000;
    s.seed = 14;
    s.tilt = -deg;
    s.offset = {.019, .013};
    s.drop = .09;
    s.jitter = 5000;
    s.edgeError = .05;
    Classical policy(p, s.stage, s.mode);
    std::vector<Snapshot> first;
    for (int pass = 0; pass < 2; pass++) {
        auto start = env.reset(p, s);
        policy.reset(start.metadata);
        Evaluation score(p, s);
        env.sink = &score;
        while (env.end == End::None) {
            auto r = env.tick(policy);
            ASSERT_EQ(r.steps, 2);
            auto snap = snapshot(env.last(), p);
            if (!pass)
                first.push_back(snap);
            else {
                auto i = env.counts.steps / 2 - 1;
                ASSERT_EQ(std::memcmp(&snap, &first.at(i), sizeof(Snapshot)), 0) << i;
            }
        }
        ASSERT_EQ(env.end, End::Time);
        EXPECT_GT(env.counts.dropped, 0);
        EXPECT_GT(env.counts.late, 0);
        EXPECT_EQ(score.raw[0].n, env.counts.arrivals - env.counts.late);
        EXPECT_EQ(score.raw[0].n, score.raw[1].n);
        EXPECT_EQ(env.counts.steps, 4000);
        env.sink = nullptr;
    }
}

TEST(Experiment, PartialAndCompleteLoss) {
    auto d = nominal();
    auto &p = d.p;
    BallFilter filter;
    EstimateInfo stats;
    auto b = intersect(p, {.012, .19, p.radius}, {0, 5000, true});
    ASSERT_EQ(filter.ingest(p, b, 5000, stats), Arrival::Invalid);
    Observation o;
    o.ball = filter.predict(10000);
    o.now_us = 10000;
    EXPECT_TRUE(o.ball.axis_valid[0]);
    EXPECT_FALSE(o.ball.axis_valid[1]);
    Classical cmd(p, Stage::M2, Mode::ClosedLoop);
    auto act = cmd.update(o, p.rate.at(o.now_us));
    EXPECT_TRUE(cmd.info.degraded);
    EXPECT_EQ(act, MotorCommand{});
    Model m(d, Fixture::Base);
    Environment env(m);
    Scenario s;
    s.stage = Stage::M2;
    s.drop = 1;
    s.duration = 100000;
    Evaluation score(p, s);
    env.sink = &score;
    cmd.reset(env.reset(p, s).metadata);
    while (env.end == End::None)
        env.tick(cmd);
    auto j = score.metrics(env);
    EXPECT_EQ(j.at("loss_fraction"), 1);
    EXPECT_TRUE(j["raw_rms_mm"][0].is_null());
    EXPECT_TRUE(j["estimate_rms_mm"][1].is_null());
    EXPECT_FALSE(j["pass"].get<bool>());
}
#include "tb/mpc.hpp"
TEST(Inputs, SportSpinCornerAndDisconnect) {
    auto config = readJson("traybot.json");
    auto boxes = readJson("boxes_mm.json");
    auto legacy = config;
    legacy.erase("sport_drive");
    auto standard = assemble(legacy, boxes).p;
    EXPECT_FALSE(standard.sportDrive);
    EXPECT_EQ(standard.yawAccel, 1.);
    EXPECT_EQ(standard.yawJerk, 4.);
    EXPECT_EQ(mapDevice({1, -1, true}, standard).yaw_radps, -.6);
    config["drive_profile"] = "sport";
    auto d = assemble(config, boxes);
    auto p = d.controllerParams();
    p.adaptive = p.recovery = true;
    ASSERT_TRUE(p.sportDrive);
    auto low = config;
    low["tray_height_mm"] = 630;
    auto shortMast = assemble(low, boxes).p;
    EXPECT_LT(shortMast.aNom, p.aNom);
    EXPECT_LT(shortMast.lateralAccel, p.lateralAccel);
    EXPECT_EQ(shortMast.yawNom, p.yawNom);
    Model m(d, Fixture::Free);
    Scenario sc;
    sc.stage = Stage::Drive;
    sc.duration = 16000000;
    for (int mpc : {0, 1, 2}) {
        p.enhanced = mpc == 2;
        SCOPED_TRACE(mpc);
        Environment env(m);
        Evaluation score(p, sc);
        env.sink = &score;
        std::unique_ptr<Classical> policy;
        if (mpc)
            policy = std::make_unique<Predictive>(p, sc.stage, MpcSettings{});
        else
            policy = std::make_unique<Classical>(p, sc.stage, sc.mode);
        auto reset = env.reset(p, sc).metadata;
        policy->reset(reset);
        while (env.end == End::None) {
            Us t = env.observation().now_us;
            if (p.rate.at(t).outer) {
                Device stick{t >= 4000000 ? 1. : 0., 0., t < 12000000};
                if ((t >= 1000000 && t < 3000000) || (t >= 8000000 && t < 10000000))
                    stick.left = 1.;
                if (t >= 10000000)
                    stick.left = -1.;
                env.setReference(mapDevice(stick, p));
            }
            env.tick(*policy, true);
            const auto &body = env.last().truth;
            if (t == 1600000) {
                EXPECT_NEAR(body.yaw, 2., .1);
            }
            if (t == 7800000) {
                EXPECT_NEAR(body.forward, 1.9, .1);
            }
            if (t == 9800000 || t == 11800000) {
                EXPECT_NEAR(body.yaw, t < 10000000 ? 1. : -1., .1);
            }
        }
        EXPECT_EQ(env.end, End::Time);
        EXPECT_LT(score.rad.maximum, .1);
        EXPECT_LT(score.rad.rms(), .03);
        EXPECT_LT(std::abs(env.last().truth.forward), .05);
        EXPECT_LT(std::abs(env.last().truth.yaw), .05);
        policy->reset(reset);
        EXPECT_EQ(policy->turnCorrection, Vec2{});
    }
}
TEST(Predictive, CommandAndEstimatorOnly) {
    auto d = nominal();
    auto &p = d.p;
    for (bool enhanced : {false, true}) {
        p.enhanced = enhanced;
        Predictive one(p, Stage::M2, {}), two(p, Stage::M2, {});
        one.reset({9, p.H});
        two.reset({9, p.H});
        Observation obs;
        obs.ball.xy = {.04, -.03};
        obs.ball.axis_valid = {true, true};
        bool responded = false;
        for (Us t = 0; t < 250000; t += 1000) {
            obs.now_us = t;
            if (t == 150000)
                obs.ball.axis_valid[1] = false;
            auto a = one.update(obs, p.rate.at(t)), b = two.update(obs, p.rate.at(t));
            EXPECT_EQ(a, b);
            if (t == 50000) {
                EXPECT_EQ(one.info.prediction.status, SolveStatus::Solved);
                EXPECT_EQ(one.info.prediction.sample, 40000);
                EXPECT_LT(one.info.prediction.action[2], 0);
                EXPECT_GT(one.info.prediction.action[3], 0);
                responded = true;
            }
            if (t >= 150000) {
                EXPECT_EQ(one.info.prediction.status, SolveStatus::Missing);
            }
        }
        EXPECT_TRUE(responded);
        one.reset({9, p.H});
        EXPECT_EQ(one.info.prediction.status, SolveStatus::Off);
    }
}
TEST(Predictive, LateAnswerKeepsOriginalDeliveryTickInReplay) {
    auto d = nominal();
    auto &p = d.p;
    std::array<DeadlineEvent, 5> events{};
    events[1].submitted = true;
    events[2] = {false, SolveStatus::Stale, true};
    events[3] = {true, SolveStatus::Stale, false};
    events[4].submitted = true;
    MpcSettings cfg;
    cfg.deadlines = events;
    Predictive control(p, Stage::M3, cfg);
    control.reset({1, p.H});
    Observation o;
    for (Us t = 0; t <= 40000; t += p.rate.motor) {
        o.now_us = t;
        o.ball.axis_valid = {t > 0, t > 0};
        control.update(o, p.rate.at(t));
        const auto &trace = control.info.prediction;
        if (t == 20000) {
            EXPECT_EQ(trace.status, SolveStatus::Stale);
            EXPECT_EQ(trace.sample, 0);
            EXPECT_FALSE(trace.submitted);
        } else if (t == 30000) {
            EXPECT_EQ(trace.status, SolveStatus::Stale);
            EXPECT_EQ(trace.sample, 10000);
            EXPECT_TRUE(trace.submitted);
        } else if (t == 40000) {
            EXPECT_EQ(trace.status, SolveStatus::Solved);
            EXPECT_EQ(trace.sample, 30000);
        }
    }
}
TEST(Predictive, TightDeadlineNeverBlocksBalance) {
    auto d = nominal();
    auto &p = d.p;
    MpcSettings cfg;
    cfg.paced = true;
    cfg.budget = 1;
    Predictive control(p, Stage::M3, cfg);
    control.reset({1, p.H});
    Observation obs;
    obs.ball.axis_valid = {true, true};
    obs.pitch_rad = .05;
    obs.ball.xy = {.05, 0};
    for (Us t = 0; t < 40000; t += 1000) {
        obs.now_us = t;
        auto torque = control.update(obs, p.rate.at(t));
        EXPECT_GT(std::abs(torque.left), .1);
        EXPECT_NE(control.info.prediction.status, SolveStatus::Solved);
        if (t == 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if (t == 10000) {
            EXPECT_TRUE(control.info.prediction.status == SolveStatus::Timeout ||
                        control.info.prediction.status == SolveStatus::Stale);
        }
    }
}
TEST(Experiment, GimbalLagUsesMotorClock) {
    for (bool half : {false, true}) {
        Design d = nominal(half);
        d.config["gimbal_tau_s"] = .005;
        Model m(d, Fixture::Free);
        Environment e(m);
        Scenario sc;
        sc.duration = 1000000;
        for (int trial = 0; trial < 2; ++trial) {
            e.reset(d.p, sc);
            for (int i = 0; i < (half ? 10 : 5); ++i) {
                e.step({.1, -.1, .5, -.5}, 1);
                const auto &f = e.last();
                int ticks = 1 + i / (half ? 2 : 1);
                EXPECT_DOUBLE_EQ(f.applied.left, .1);
                EXPECT_DOUBLE_EQ(f.applied.right, -.1);
                EXPECT_DOUBLE_EQ(f.limited.pitch, .5);
                EXPECT_NEAR(f.applied.pitch, .5 * (1 - std::exp(-.2 * ticks)), 1e-12);
                EXPECT_NEAR(f.applied.roll, -f.applied.pitch, 1e-12);
            }
        }
    }
}
TEST(Inputs, SportRecoveryLeavesSpeedRequestIntact) {
    auto config = readJson("traybot.json");
    config["drive_profile"] = "sport";
    auto p = assemble(config, readJson("boxes_mm.json")).controllerParams();
    p.enhanced = p.adaptive = p.recovery = true;
    Classical policy(p, Stage::Drive, Mode::ClosedLoop);
    policy.reset({0, p.H});
    Observation obs;
    obs.world_from_body = {1, 0, 0, 0};
    obs.ball.axis_valid = {true, true};
    obs.reference.forward_mps = p.vNom;
    for (Us t = 0; t <= 4000000; t += p.rate.inner) {
        obs.now_us = t;
        obs.sensors.body.specific_force[2] = t == 3000000 ? 7 * p.g : p.g;
        policy.update(obs, p.rate.at(t));
    }
    EXPECT_FALSE(policy.info.guarded);
    EXPECT_NEAR(policy.info.demandV, p.vNom, 1e-6);
    EXPECT_LT(policy.vibration, .01);
    for (Us t = 4002000; t < 5000000; t += p.rate.inner) {
        obs.now_us = t;
        obs.sensors.body.specific_force[2] = (t / 2000 % 2 == 0) ? 0 : 2 * p.g;
        policy.update(obs, p.rate.at(t));
    }
    EXPECT_GT(policy.vibration, .65);
    EXPECT_FALSE(policy.info.guarded);
    policy.course.error = .04;
    policy.lateralUntil = obs.now_us + 500000;
    obs.forward_mps = p.vNom;
    policy.recoverHeading(obs, 0);
    EXPECT_GT(policy.course.crossTrack, 0);
    EXPECT_GT(policy.course.activeUntil, obs.now_us);
    obs.reference.yaw_radps = .5;
    policy.recoverHeading(obs, 0);
    EXPECT_EQ(policy.course.crossTrack, 0);
    policy.reset({0, p.H});
    EXPECT_EQ(policy.course.crossTrack, 0);
    EXPECT_LT(policy.course.activeUntil, 0);
    EXPECT_EQ(policy.vibration, 0);
}
TEST(Inputs, SportShockHoldAndReset) {
    auto config = readJson("traybot.json");
    config["drive_profile"] = "sport";
    config["impact_guard"] = true;
    auto p = assemble(config, readJson("boxes_mm.json")).controllerParams();
    p.enhanced = p.adaptive = p.recovery = true;
    Classical policy(p, Stage::Drive, Mode::ClosedLoop);
    policy.reset({0, p.H});
    Observation obs;
    obs.world_from_body = {1, 0, 0, 0};
    obs.ball.axis_valid = {true, true};
    obs.reference.forward_mps = p.vNom;
    for (Us t = 0; t <= 12000000; t += p.rate.inner) {
        obs.now_us = t;
        obs.sensors.body.specific_force[2] = t == 3000000 ? 7 * p.g : p.g;
        policy.update(obs, p.rate.at(t));
        if (t == 2900000 || t == 12000000) {
            EXPECT_FALSE(policy.info.guarded);
        }
        if (t == 6000000) {
            EXPECT_TRUE(policy.info.guarded);
            EXPECT_NEAR(policy.info.demandV, p.standardSpeed, 1e-6);
        }
    }
    policy.reset({0, p.H});
    EXPECT_FALSE(policy.info.guarded);
    EXPECT_LT(policy.roughUntil, 0);
}
TEST(Inputs, ParkAfterDrive) {
    auto d = nominal();
    auto p = d.controllerParams();
    p.adaptive = p.recovery = p.enhanced = true;
    Model model(d, Fixture::Free);
    Scenario sc;
    sc.stage = Stage::Drive;
    sc.duration = 30000000;
    Environment env(model);
    Predictive policy(p, sc.stage, {});
    policy.reset(env.reset(p, sc).metadata);
    Moments angle, speed, ball;
    while (env.end == End::None) {
        Us t = env.observation().now_us;
        if (p.rate.at(t).outer)
            env.setReference({t >= 2000000 && t < 8000000 ? 1.2 : 0., 0.});
        env.tick(policy, true);
        if (t >= 20000000) {
            const auto &s = env.last().truth;
            angle.add(s.pitch / deg);
            speed.add(s.forward);
            ball.add(eigen(s.ball).norm());
        }
    }
    ASSERT_EQ(env.end, End::Time);
    ASSERT_GT(speed.n, 0);
    EXPECT_LT(angle.maximum, .03);
    EXPECT_LT(speed.rms(), .001);
    EXPECT_LT(ball.maximum, .003);
}
TEST(Assembly, HardwareVariantsKeepShaftAndRebuildPlant) {
    auto hardware = readJson("hardware.json");
    auto base = readJson("traybot.json");
    auto geom = readJson("boxes_mm.json");
    auto original = assemble(base, geom);
    for (auto name : {"d220", "d250", "d280"}) {
        auto c = base;
        selectHardware(c, hardware, name);
        EXPECT_THROW(selectHardware(c, hardware, name), std::runtime_error);
        for (int h : {630, 780, 1030}) {
            SCOPED_TRACE(name);
            SCOPED_TRACE(h);
            c["tray_height_mm"] = h;
            c["mast_mass_mode"] = "linear_density";
            auto d = assemble(c, geom);
            auto &p = d.p;
            const auto &axle = d.boxes.at("axle_case"), &pack = d.boxes.at("drive_pack");
            EXPECT_NEAR(axle.pos.z() + axle.size.z() / 2, pack.pos.z() - pack.size.z() / 2, 1e-12);
            EXPECT_NEAR(p.hO + axle.pos.z() - axle.size.z() / 2, p.r - .025, 1e-12);
            EXPECT_NEAR(p.wheelI, .5 * d.boxes.at("wheel_L").mass * p.r * p.r, 1e-12);
            EXPECT_NEAR(p.hO + p.surface, h * .001, 1e-12);
            EXPECT_FALSE(p.lqr.K.isApprox(original.p.lqr.K));
            double rating = hardware.at(name).at("wheel_motor").at("continuous");
            EXPECT_DOUBLE_EQ(p.wheel.limit, rating);
            EXPECT_DOUBLE_EQ(p.gimbal.limit, 4.);
            EXPECT_NEAR(p.wheel.capacity(370 / rpm, 9.), rating * .5, 1e-12);
            EXPECT_DOUBLE_EQ(p.wheel.capacity(425 / rpm, 9.), 0.);
            EXPECT_DOUBLE_EQ(p.wheel.capacity(425 / rpm, -9.), rating);
            Model m(d, Fixture::Free);
            m.verify(d);
            int id = index(m.m.get(), mjOBJ_GEOM, "axle_case");
            EXPECT_GT(m.m->geom_contype[id], 0);
            EXPECT_EQ(m.m->geom_bodyid[id], m.base);
        }
    }
    auto c = base;
    c["wheel_motor"]["continuous"] = 6.;
    EXPECT_THROW(assemble(c, geom), std::runtime_error);
    selectHardware(c, hardware, "d280");
    c["drive_pack"]["bottom_mm"] = 136;
    EXPECT_THROW(assemble(c, geom), std::runtime_error);
    EXPECT_THROW(selectHardware(base, Json{{"bad", {{"motion", 1}}}}, "bad"), std::runtime_error);
}
TEST(Assembly, DiagnosticDriveChangesOnlyTheSelectedCurve) {
    auto c = readJson("traybot.json");
    selectHardware(c, readJson("hardware.json"), "d250");
    c["wheel_motor"]["continuous"] = c["wheel_motor"]["peak"] = 6;
    auto geom = readJson("boxes_mm.json");
    auto ref = assemble(c, geom).p;
    c["drive_probe"] = "speed";
    EXPECT_THROW(assemble(c, geom), std::runtime_error);
    c["road"] = Json::object();
    for (std::string name : {"torque", "speed", "both"}) {
        c["drive_probe"] = name;
        auto p = assemble(c, geom).p;
        EXPECT_DOUBLE_EQ(p.wheel.limit, name == "speed" ? 6. : 8.);
        EXPECT_DOUBLE_EQ(p.wheel.knee, (name == "torque" ? 320. : 420.) / rpm);
        EXPECT_DOUBLE_EQ(p.wheel.noLoad, (name == "torque" ? 420. : 560.) / rpm);
        EXPECT_DOUBLE_EQ(p.wheel.armature, ref.wheel.armature);
        EXPECT_DOUBLE_EQ(p.gimbal.limit, ref.gimbal.limit);
        EXPECT_DOUBLE_EQ(p.mass, ref.mass);
        EXPECT_EQ(p.lqr.K, ref.lqr.K);
    }
}
TEST(Assembly, D250ContinuousWheelRatings) {
    auto c = readJson("traybot.json");
    selectHardware(c, readJson("hardware.json"), "d250");
    auto geom = readJson("boxes_mm.json");
    const auto ref = assemble(c, geom).p;
    for (double rating : {6., 7., 8.}) {
        c["wheel_motor"]["continuous"] = c["wheel_motor"]["peak"] = rating;
        auto d = assemble(c, geom);
        const auto &p = d.p;
        EXPECT_EQ(p.lqr.K, ref.lqr.K);
        EXPECT_DOUBLE_EQ(p.mass, ref.mass);
        EXPECT_DOUBLE_EQ(p.wheel.armature, ref.wheel.armature);
        EXPECT_DOUBLE_EQ(p.wheel.capacity(0, 12), rating);
        EXPECT_NEAR(p.wheel.capacity(370 / rpm, 12), rating * .5, 1e-12);
        EXPECT_DOUBLE_EQ(p.wheel.capacity(450 / rpm, -12), rating);
        EXPECT_DOUBLE_EQ(p.gimbal.limit, 4.);
        Model m(d, Fixture::Free);
        m.verify(d);
    }
    c["wheel_motor"]["continuous"] = c["wheel_motor"]["peak"] = 9;
    EXPECT_THROW(assemble(c, geom), std::runtime_error);
}

TEST(Experiment, FractionalDelayUsesTheMotorClock) {
    for (bool half : {false, true}) {
        auto d = nominal(half);
        d.p.enhanced = true;
        d.p.latency = 5500;
        Model m(d, Fixture::Free);
        Environment env(m);
        Scenario s;
        for (bool legacy : {false, true}) {
            s.legacySensors = legacy;
            env.reset(d.p, s);
            const Us dt = d.p.rate.dt;
            env.step({}, int(6000 / dt - 1));
            EXPECT_EQ(env.counts.arrivals, half && legacy ? 1 : 0);
            const auto obs = env.step({}, 1).observation;
            ASSERT_EQ(obs.now_us, 6000);
            EXPECT_EQ(env.counts.arrivals, 1);
            EXPECT_TRUE(obs.ball.last_measurement.valid);
            EXPECT_EQ(obs.ball.last_measurement.available_us, 5500);
        }
    }
}

TEST(Experiment, SensorNoiseStreamsAreIndependentOfLoss) {
    auto d = nominal();
    Model m(d, Fixture::Free);
    Environment env(m);
    Scenario s;
    s.seed = 2201;
    s.jitter = 3000;
    auto scanTimes = [&](double loss, bool legacy) {
        s.drop = loss;
        s.legacySensors = legacy;
        env.reset(d.p, s);
        std::vector<Us> result;
        for (int k = 0; k < 100; ++k) {
            env.step({}, 1);
            if (env.last().sampled)
                result.push_back(env.last().generated.time.available_us);
        }
        return result;
    };
    auto clean = scanTimes(0, false);
    ASSERT_EQ(clean.size(), 20);
    EXPECT_EQ(clean, scanTimes(1, false));
    EXPECT_NE(clean, scanTimes(0, true));
    EXPECT_EQ(clean, scanTimes(0, false));
}

TEST(Experiment, LagAndClippingAreDistinct) {
    auto d = nominal();
    Evaluation eval(d.p, {});
    Frame f{};
    f.dt = d.p.rate.dt;
    f.rates[2] = .5 * (d.p.gimbal.knee + d.p.gimbal.noLoad);
    f.request.pitch = f.limited.pitch = 1.;
    f.applied.pitch = -3.;
    eval.write(f);
    EXPECT_FALSE(f.saturated(2));
    EXPECT_DOUBLE_EQ(eval.minReserve[2], 1.);
    EXPECT_DOUBLE_EQ(eval.cost.saturations[2], 0.);
    f.request.pitch = 4.;
    EXPECT_TRUE(f.saturated(2));
    eval.write(f);
    EXPECT_DOUBLE_EQ(eval.cost.saturations[2], seconds(f.dt));
}

TEST(DriveInput, OnlyQueueSamplesDuringSimulation) {
    Session live(nominal().p);
    for (int j = 0; j < 1000; ++j)
        live.send(Action::Input);
    live.send(Action::Quit);
    Command command;
    ASSERT_TRUE(live.commands.pop(command));
    EXPECT_EQ(command.action, Action::Quit);
    live.accepting = true;
    live.send(Action::Input);
    live.accepting = false;
    for (int j = 0; j < 1000; ++j)
        live.send(Action::Input);
    EXPECT_TRUE(live.commands.pop(command));
    EXPECT_FALSE(live.commands.pop(command));
    EXPECT_EQ(live.commandDrops.load(), 0u);
}

TEST(Experiment, SensorOverflowPublishesTerminalFrame) {
    auto d = nominal();
    d.p.latency = 400000; // deliberately exceed the 64-packet queue
    Model model(d, Fixture::Base);
    Scenario s;
    s.stage = Stage::M2;
    Environment env(model);
    Session listener(d.p);
    env.sink = &listener;
    env.reset(d.p, s);
    env.step({}, 400);
    EXPECT_EQ(env.end, End::Numeric);
    EXPECT_EQ(env.last().end, End::Numeric);
    EXPECT_EQ(listener.time.load(), 320000);
    EXPECT_EQ(env.counts.steps, 320);
}

TEST(Mpc, PacedResetWhileComputing) {
    auto d = nominal();
    Model model(d, Fixture::Free);
    Environment env(model);
    Scenario s;
    MpcSettings settings;
    settings.paced = true;
    Predictive controller(d.p, s.stage, settings);
    for (int i = 0; i < 8; ++i) {
        controller.reset(env.reset(d.p, s).metadata);
        while (env.observation().now_us <= 20000)
            env.tick(controller);
    }
}

TEST(DriveInput, PausedSamplesDoNotFillTheCommandQueue) {
    Session s(nominal().p);
    s.accepting = true;
    s.paused = true;
    for (int i = 0; i < 1000; ++i)
        s.send(Action::Input);
    s.send(Action::Pause);
    Command c;
    ASSERT_TRUE(s.commands.pop(c));
    EXPECT_EQ(c.action, Action::Pause);
    EXPECT_EQ(s.commandDrops.load(), 0u);
    EXPECT_FALSE(s.commands.pop(c));
    EXPECT_FALSE(std::signbit(mapDevice({-.01, -.02, true}, s.p).forward_mps));
}
TEST(RoadTiming, HeldCommandComparedToIntervalStart) {
    auto d = nominal();
    RoadScore score{};
    score.road.kind = "flat";
    score.road.configure(d.p.track);
    score.entry = 1;
    Frame f{};
    f.dt = 1000;
    f.truth.forward = 1.;
    f.truth.yaw = .2;
    score.observe(f, d.p);
    f.obs.reference = {1., .2};
    f.t = 1000;
    f.truth.forward = 1.5;
    f.truth.yaw = -.5;
    score.observe(f, d.p);
    EXPECT_DOUBLE_EQ(score.speedError.mean(), 0.);
    EXPECT_DOUBLE_EQ(score.yawError.mean(), 0.);
}

TEST(Keyboard, FreshTwistOnly) {
    twist::Keyboard kb;
    kb.receive(.5, -.2, 1);
    EXPECT_TRUE(kb.last.active(700000, 0));
    EXPECT_FALSE(kb.last.active(700000, 1));
    EXPECT_FALSE(kb.last.active(750001, 0));
    kb.receive(.5, -.2, 600000);
    EXPECT_FALSE(kb.last.active(850000, 0));
    kb.receive(0, 0, 650000);
    EXPECT_EQ(kb.last.forward, 0.);
    kb.receive(NAN, 1, 700000);
    EXPECT_FALSE(kb.last.active(700001, 0));
}

TEST(OuterServo, DeliveredMovesReproduceTeacher) {
    struct Replay final : OuterServo {
        using OuterServo::OuterServo;
        OuterMove next{};
        OuterMove propose(const Observation &, MotionCommand, double) noexcept override {
            return next;
        }
    };
    for (bool half : {false, true}) {
        auto cfg = readJson("traybot.json");
        selectHardware(cfg, readJson("hardware.json"), "d250");
        if (half) {
            cfg["physics_dt"] = .0005;
            cfg["rates_hz"]["physics"] = 2000;
        }
        auto d = assemble(cfg, readJson("boxes_mm.json"));
        auto p = d.controllerParams();
        p.adaptive = p.enhanced = p.recovery = true;
        Scenario sc;
        sc.speed = 1.2;
        sc.yaw = .6;
        sc.drop = .1;
        sc.seed = 96000000;
        Model m(d, Fixture::Free);
        Environment a(m), b(m);
        Predictive teacher(p, sc.stage, {});
        Replay replay(p, sc.stage, {});
        for (int trial = 0; trial < 2; ++trial) {
            teacher.reset(a.reset(p, sc).metadata);
            replay.reset(b.reset(p, sc).metadata);
            ASSERT_FALSE(replay.delivered().valid);
            while (a.end == End::None) {
                a.tick(teacher, true);
                replay.next = teacher.delivered();
                b.tick(replay, true);
                const auto &x = a.last(), &y = b.last();
                ASSERT_TRUE(x.t == y.t && x.end == y.end && x.request == y.request &&
                            x.limited == y.limited && x.applied == y.applied && x.qpos == y.qpos &&
                            x.qvel == y.qvel && x.info.prediction.action == y.info.prediction.action)
                    << x.t;
            }
            ASSERT_EQ(a.end, End::Time);
        }
    }
}
