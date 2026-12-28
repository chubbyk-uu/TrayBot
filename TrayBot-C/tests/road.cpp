#include "tb/eval.hpp"
#include "tb/mpc.hpp"
#include <gtest/gtest.h>
using namespace traybot;

TEST(Road, WheelPowerAndSlipUseActualContactAndAppliedTorque) {
    auto c = readJson("traybot.json");
    selectHardware(c, readJson("hardware.json"), "d250");
    auto d = assemble(c, readJson("boxes_mm.json"));
    Evaluation e(d.p, Scenario{});
    EXPECT_DOUBLE_EQ(e.minReserve[0], d.p.wheel.limit);
    EXPECT_DOUBLE_EQ(e.minReserve[2], 4.);
    Frame f{};
    f.dt = d.p.rate.dt;
    f.rates = {10., 20., 100., 100.};
    f.applied = f.limited = f.request = motorsOf({3., -4., 2., -2.});
    f.truth.normal = {50., 0.};
    f.truth.slip = {.25, 4.};
    e.write(f);
    EXPECT_DOUBLE_EQ(e.drivePeak, 30.);
    EXPECT_DOUBLE_EQ(e.brakePeak, 80.);
    EXPECT_DOUBLE_EQ(e.netBrakePeak, 50.);
    EXPECT_DOUBLE_EQ(e.contactSlip.rms(), .25);
    EXPECT_DOUBLE_EQ(e.minReserve[0], d.p.wheel.limit - 3.);
}

TEST(Road, CompiledSurface) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    for (auto kind : {"flat", "uphill", "downhill", "wave", "step", "groove", "pit", "rough", "route"}) {
        Road r;
        r.kind = kind;
        if (r.kind == "step" || r.kind == "pit")
            r.side = "left";
        if (r.kind == "groove")
            r.side = "right";
        r.configure(d.p.track);
        d.config["road"] = r.config();
        Model m(d, Fixture::Free);
        auto s = m.data();
        m.reset(s.get(), d.p);
        ASSERT_EQ(m.m->nhfield, 1);
        ASSERT_EQ(m.m->geom_type[m.floor], mjGEOM_HFIELD);
        ASSERT_EQ(m.m->nq, 18);
        ASSERT_EQ(m.m->neq, 0);
        double ray[] = {0., 0., -1.};
        for (double x : {0., r.start, r.start + r.length * .5, r.start + r.length * .28, r.end() + .4}) {
            x = std::round(x / r.dx) * r.dx;
            for (double y : {-.2, .2}) {
                double point[] = {x, y, 2.};
                double z = 2. - mj_rayHfield(m.m.get(), s.get(), m.floor, point, ray, nullptr);
                EXPECT_NEAR(z, r.height(x, y), 2e-7) << kind << " x=" << x << " y=" << y;
            }
        }
    }
}
TEST(Road, MixedSequenceAndTriangleOrientation) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    Road r;
    r.kind = "rough";
    r.configure(d.p.track);
    d.config["road"] = r.config();
    Model m(d, Fixture::Free);
    auto s = m.data();
    m.reset(s.get(), d.p);
    auto height = [&](double x, double y) {
        double point[] = {x, y, 2.}, ray[] = {0., 0., -1.};
        return 2. - mj_rayHfield(m.m.get(), s.get(), m.floor, point, ray, nullptr);
    };
    EXPECT_NEAR(height(r.start + .12, 0), .01, 1.e-7);
    EXPECT_NEAR(height(r.start + .2 * r.length + .05, 0), -.01, 1.e-7);
    for (int wheel = 0; wheel < 2; wheel++) {
        double x = r.targetCenter(wheel), y = wheel == 0 ? .2 : -.2;
        EXPECT_LT(height(x, y), -.009);
        EXPECT_NEAR(height(x, -y), 0., 1e-7);
        // A point halfway across the cell diagonal should have the same
        // elevation in MuJoCo as in the GPU vertex buffer.
        x += .04;
        EXPECT_NEAR(height(x + .005, y + .025), .5 * (height(x, y) + height(x + .01, y + .05)), 1e-7);
    }
    EXPECT_GT(height(r.start + .79 * r.length, 0), .009);
    EXPECT_LT(height(r.start + .85 * r.length, 0), -.009);
}
TEST(Road, NoCreditForStoppingOrMissing) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    RoadScore score;
    auto &r = score.road;
    r.kind = "pit";
    r.side = "right";
    r.configure(d.p.track);
    Frame f{};
    f.dt = d.p.rate.dt;
    f.truth.wheelY = {d.p.track * .5, -d.p.track * .5};
    score.observe(f, d.p);
    EXPECT_EQ(score.result().at("covered"), false);
    f.truth.wheelX = {r.end() + .2, r.end() + .2};
    score.observe(f, d.p);
    EXPECT_EQ(score.result().at("covered"), false);
    f.truth.wheelX = {r.start + .12, r.start + .12};
    score.observe(f, d.p);
    EXPECT_EQ(score.result().at("covered"), true);
    f.truth.wheelY[0] = 2.;
    score.observe(f, d.p);
    EXPECT_EQ(score.result().at("covered"), false);
}
TEST(Road, InvalidMeshOrSizeRejected) {
    Road r;
    r.kind = "step";
    r.dx = .1;
    EXPECT_THROW(r.configure(.42), std::exception);
    r.dx = .01;
    r.amplitude = .2;
    EXPECT_THROW(r.configure(.42), std::exception);
}
TEST(Road, VerticalFacesAndContinuousShoulders) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    for (auto kind : {"step", "groove"})
        for (auto side : {"both", "left", "right"}) {
            Road r;
            r.kind = kind;
            r.side = side;
            r.sharp = true;
            r.configure(d.p.track);
            d.config["road"] = r.config();
            Model m(d, Fixture::Free);
            EXPECT_NO_THROW(m.verify(d));
            ASSERT_EQ(m.m->nhfield, 0);
            ASSERT_EQ(m.m->body_geomnum[0], r.surfaces());
            ASSERT_EQ(m.m->npair, 2 * r.surfaces() + 1);
            auto state = m.data();
            m.reset(state.get(), d.p);
            for (double y : {-.21, .21})
                for (double x : {r.start - .0001, r.start + .0001, r.end() - .0001, r.end() + .0001}) {
                    double src[] = {x, y, .4}, ray[] = {0, 0, -1};
                    int id = -1;
                    double hit = mj_ray(m.m.get(), state.get(), src, ray, nullptr, 1, -1, &id, nullptr);
                    ASSERT_GE(id, 0);
                    EXPECT_EQ(m.m->geom_bodyid[id], 0);
                    EXPECT_NEAR(src[2] - hit, r.height(x, y), 1e-9);
                }
        }
}
TEST(Road, SynchronizedSupportDetectsBothLipsOnEitherWheel) {
    for (int wheel : {0, 1}) {
        auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
        auto &p = d.p;
        p.adaptive = p.recovery = p.enhanced = true;
        Road r;
        r.kind = "step";
        r.length = 1.5;
        r.side = wheel ? "right" : "left";
        r.sharp = wheel == 1;
        r.configure(p.track);
        d.config["road"] = r.config();
        Model m(d, Fixture::Free);
        Environment env(m);
        Scenario sc;
        sc.speed = r.speed;
        sc.maneuver = Maneuver::Straight;
        Predictive policy(p, sc.stage, {});
        policy.reset(env.reset(p, sc).metadata);
        WheelSupport held;
        std::array<int, 2> air{}, detected{}, falseLoaded{};
        while (env.end == End::None && env.observation().now_us < 8500000) {
            env.tick(policy, true);
            const auto &f = env.last();
            const auto &s = f.info.support;
            ASSERT_TRUE(s.valid);
            if (!p.rate.at(f.t).imu_encoder) {
                ASSERT_EQ(held.load, s.load);
                ASSERT_EQ(held.roadTorque, s.roadTorque);
                ASSERT_EQ(held.airborne, s.airborne);
                continue;
            }
            held = s;
            if (f.t > 0) {
                ASSERT_TRUE(s.torqueValid);
            }
            const auto &truth = f.truth;
            for (int edge : {0, 1}) {
                if (std::abs(truth.wheelX[wheel] - (edge ? r.end() : r.start)) > .2)
                    continue;
                if (!truth.wheelTouch[wheel]) {
                    air[edge]++;
                    detected[edge] += s.airborne[wheel];
                }
                if (truth.normal[wheel] > 20)
                    falseLoaded[edge] += s.airborne[wheel];
            }
        }
        for (int edge : {0, 1}) {
            SCOPED_TRACE(testing::Message() << r.side << " edge " << edge);
            ASSERT_GT(air[edge], 3);
            EXPECT_GE(detected[edge], air[edge] - 3);
            EXPECT_LE(falseLoaded[edge], 1);
        }
        policy.reset(env.reset(p, sc).metadata);
        EXPECT_FALSE(policy.info.support.valid);
        env.tick(policy);
        EXPECT_FALSE(policy.info.support.torqueValid);
    }
}
TEST(Road, LosingLoadDoesNotPitchTheEstimate) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = true;
    Observation o;
    Attitude observer;
    o.sensors.body.specific_force[2] = p.g;
    for (; o.now_us < 150000; o.now_us += p.rate.imu)
        observer.update(p, o);
    o.sensors.body.specific_force[2] = 0;
    o.sensors.wheels.rate = {30, 30};
    observer.update(p, o);
    EXPECT_NEAR(o.pitch_rad, 0, 1e-10);
    EXPECT_LT(std::abs(o.forward_mps), .05);
    o.now_us += p.rate.imu;
    o.sensors.wheels.rate = {0, 0};
    o.sensors.body.specific_force[2] = 3 * p.g;
    observer.update(p, o);
    EXPECT_NEAR(o.pitch_rad, 0, 1e-10);
    EXPECT_NEAR(o.forward_mps, 0, 1e-10);
}
TEST(Road, NoFalseTurnWhenMpcEntersSafetyBraking) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = true;
    Classical policy(p, Stage::M3, Mode::ClosedLoop);
    Observation o;
    o.reference = {2., 0.};
    o.ball.axis_valid = {true, true};
    o.now_us = 2000000;
    for (int k = 0; k < 10; k++) {
        o.now_us += p.rate.outer;
        policy.info.demandYaw = .08;
        policy.info.demandV = 1.96;
        policy.shape(o);
    }
    o.ball.axis_valid[0] = false;
    o.now_us += p.rate.outer;
    auto limited = policy.shape(o);
    EXPECT_NEAR(limited.yaw_radps, 0, 1e-12);
    EXPECT_LT(limited.forward_mps, 2);
    o.ball.axis_valid[0] = true;
    for (int k = 0; k < 250; k++) {
        o.now_us += p.rate.outer;
        auto recovered = policy.shape(o);
        EXPECT_NEAR(recovered.yaw_radps, 0, 1e-12);
        EXPECT_NEAR(recovered.forward_mps, 2, .01);
    }
    EXPECT_FALSE(policy.slowing);
}
TEST(Road, DriveAngleAlarmDoesNotOverrideOtherStops) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.recovery = p.enhanced = true;
    for (unsigned mask : {0u, unsigned(V22::AngleKeepMpc), unsigned(V22::AngleKeepCommand),
                          V22::AngleKeepCommand | V22::AngleKeepMpc}) {
        p.v22.mask = mask;
        Predictive policy(p, Stage::Drive, {});
        for (int cause = 0; cause < 5; ++cause) {
            policy.reset({});
            Observation o{};
            o.reference = {1., .5};
            o.ball.axis_valid = {true, true};
            o.now_us = 100000;
            o.sensors.gimbal.angle[1] = 21 * deg;
            if (cause == 1)
                o.ball.axis_valid[1] = false;
            if (cause == 2)
                o.ball.xy[0] = .13 * p.trayScale();
            if (cause == 3)
                o.sensors.gimbal.rate[0] = -1.1 * p.jointSpeed;
            if (cause == 4) {
                policy.course.activeUntil = 200000;
                policy.course.error = .6;
            }
            policy.outer(o);
            const bool stop = cause || !p.v22.has(V22::AngleKeepCommand);
            EXPECT_EQ(policy.info.limited, stop);
            EXPECT_EQ(policy.forward.value == 0, stop);
            EXPECT_EQ(policy.turn.value == 0, stop);
            EXPECT_EQ(policy.info.prediction.submitted, !cause && p.v22.has(V22::AngleKeepMpc));
            EXPECT_DOUBLE_EQ(o.reference.forward_mps, 1.);
        }
    }
}

TEST(Road, JointLookaheadDistinguishesOutwardAndReturningMotion) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.v22.mask = V22::AngleAhead;
    Classical policy(p, Stage::Drive, Mode::ClosedLoop);
    for (int k : {0, 1})
        for (int sign : {-1, 1}) {
            Observation o{};
            o.sensors.gimbal.angle[k] = sign * 21 * deg;
            EXPECT_FALSE(policy.angleEdge(o));
            o.sensors.gimbal.rate[k] = sign * 40 * deg;
            EXPECT_TRUE(policy.angleEdge(o));
            o.sensors.gimbal.rate[k] *= -1;
            EXPECT_FALSE(policy.angleEdge(o));
            o.sensors.gimbal.angle[k] = sign * 24 * deg;
            EXPECT_TRUE(policy.angleEdge(o));
        }
    policy.p.v22.mask = V22::AngleTarget;
    Observation o{};
    o.sensors.gimbal.angle[0] = 21 * deg;
    o.sensors.gimbal.rate[0] = 40 * deg;
    EXPECT_FALSE(policy.angleEdge(o));
    policy.p.jointTargetLimit[0] = 20 * deg;
    EXPECT_TRUE(policy.angleEdge(o));
}

TEST(Road, ShortSafetyBrakesReleaseTheAutomaticProfile) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = p.recovery = true;
    Classical policy(p, Stage::M3, Mode::ClosedLoop);
    Observation o;
    o.reference = {p.vStress, 0.};
    // Trigger the same short limits as the measured 3 m/s pit crossing.
    for (int tick = 500; tick <= 800; ++tick) {
        o.now_us = tick * p.rate.outer;
        bool limit = tick == 564 || tick == 594 || (tick >= 596 && tick <= 602);
        o.ball.axis_valid = {!limit, true};
        auto cmd = policy.shape(o);
        EXPECT_EQ(limit, policy.info.limited);
        EXPECT_LE(cmd.forward_mps, p.vStress + 1.e-12);
        if (limit) {
            EXPECT_TRUE(policy.slowing);
        }
    }
    EXPECT_FALSE(policy.slowing);
    EXPECT_NEAR(policy.forward.value, p.vStress, 1.e-12);
    EXPECT_NEAR(policy.forward.rate, 0., 1.e-12);
}
namespace {
Json roadTrial(Road r, double yaw, bool predictive, Maneuver maneuver = Maneuver::Turn,
               bool recovery = false) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    d.p.adaptive = true;
    d.p.recovery = recovery;
    Scenario sc;
    sc.speed = r.speed;
    sc.stress = sc.speed > d.p.vNom;
    sc.yaw = yaw;
    sc.maneuver = yaw != 0 ? maneuver : Maneuver::Straight;
    if (yaw != 0)
        r.halfWidth = std::ceil(r.speed * 7 + 1);
    r.configure(d.p.track);
    d.config["road"] = r.config();
    Model m(d, Fixture::Free);
    Environment env(m);
    Evaluation eval(d.p, sc);
    eval.road.emplace().road = r;
    env.sink = &eval;
    MpcSettings cfg{};
    cfg.stress = sc.stress;
    std::unique_ptr<Classical> policy;
    if (predictive)
        policy = std::make_unique<Predictive>(d.p, sc.stage, cfg);
    else
        policy = std::make_unique<Classical>(d.p, sc.stage, sc.mode);
    policy->reset(env.reset(d.p, sc).metadata);
    while (env.end == End::None)
        env.tick(*policy);
    return eval.metrics(env);
}
} // namespace
TEST(Road, RecoveryKeepsTheOriginalScoreAfterAnImpact) {
    Road r;
    r.kind = "step";
    r.side = "left";
    r.start = 3.80;
    r.speed = 2.2;
    r.length = .24;
    auto before = roadTrial(r, 0, true);
    EXPECT_TRUE(before.at("road").at("off_map"));
    EXPECT_EQ(before.at("end"), "fallen");
    for (bool predictive : {false, true}) {
        auto after = roadTrial(r, 0, predictive, Maneuver::Straight, true);
        EXPECT_EQ(after.at("end"), "time");
        EXPECT_FALSE(after.at("road").at("off_map"));
        EXPECT_LE(after.at("road").at("max_abs_y_m").get<double>(), .90);
        EXPECT_FALSE(after.at("pass"));
        EXPECT_GT(after.at("speed_mae").get<double>(), .1);
    }
}
TEST(Road, RecoveryTracksAnEarlyStepAndAFastGroove) {
    Road step;
    step.kind = "step";
    step.side = "left";
    step.start = 3.89;
    step.speed = 2;
    Road groove;
    groove.kind = "groove";
    groove.side = "left";
    groove.start = 5.2;
    groove.speed = 2.6;
    groove.length = .22;
    for (bool predictive : {false, true}) {
        SCOPED_TRACE(predictive);
        for (auto road : {step, groove}) {
            SCOPED_TRACE(road.kind);
            const auto score = roadTrial(road, 0., predictive, Maneuver::Straight, true);
            ASSERT_TRUE(score.at("pass").get<bool>()) << score.dump();
            EXPECT_LT(score.at("ball_peak_mm").get<double>(), 100.);
            EXPECT_LT(score.at("speed_mae").get<double>(), .1);
            EXPECT_FALSE(score.at("road").at("off_map").get<bool>());
        }
    }
}
TEST(Road, RecoverAfterHittingARightStepAtSpeed) {
    Road step;
    step.kind = "step";
    step.side = "right";
    step.start = 4.4;
    step.speed = 2.2;
    step.length = .24;
    for (bool predictive : {false, true}) {
        SCOPED_TRACE(predictive);
        auto score = roadTrial(step, 0., predictive, Maneuver::Straight, true);
        ASSERT_TRUE(score.at("pass").get<bool>()) << score.dump();
        EXPECT_DOUBLE_EQ(score.at("duration_s").get<double>(), 16.);
        EXPECT_LT(score.at("ball_peak_mm").get<double>(), 100.);
        EXPECT_LT(score.at("speed_mae").get<double>(), .1);
        EXPECT_FALSE(score.at("road").at("off_map").get<bool>());
    }
}
TEST(Road, CorrectHeadingOnlyAfterBankDisturbances) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = p.recovery = true;
    Classical policy(p, Stage::M3, Mode::ClosedLoop);
    Observation o;
    o.sensors.body.gyro[2] = 1.;
    o.ball.axis_valid = {true, true};
    for (; o.now_us < 1000000; o.now_us += p.rate.inner)
        EXPECT_DOUBLE_EQ(policy.recoverHeading(o, .125), .125);
    EXPECT_FALSE(policy.info.steeringRecovery);
    o.reference.yaw_radps = .45;
    o.sensors.body.gyro[2] = .45;
    policy.lateralUntil = 5000000;
    for (; o.now_us < 2000000; o.now_us += p.rate.inner)
        EXPECT_DOUBLE_EQ(policy.recoverHeading(o, .125), .125);
    o.sensors.body.gyro[2] += .7;
    policy.bank = .05;
    for (; o.now_us < 3000000; o.now_us += p.rate.inner)
        EXPECT_DOUBLE_EQ(policy.recoverHeading(o, .125), .125);
    policy.shape(o);
    EXPECT_TRUE(policy.info.brakingRecovery);
    EXPECT_TRUE(policy.info.limited);
    policy.bank = 0;
    o.sensors.body.gyro[2] = o.reference.yaw_radps;
    for (; o.now_us < 3300000; o.now_us += p.rate.inner)
        policy.recoverHeading(o, .125);
    EXPECT_TRUE(policy.info.steeringRecovery);
    EXPECT_LT(policy.recoverHeading(o, .125), 0.);
    policy.reset({});
    EXPECT_FALSE(policy.info.steeringRecovery);
    EXPECT_FALSE(policy.info.brakingRecovery);
    EXPECT_DOUBLE_EQ(policy.course.error, 0.);
    EXPECT_DOUBLE_EQ(policy.recoverHeading(o, .125), .125);
}
TEST(Road, JointTravelPreservesNominalLimitsAndLegacyRecordings) {
    auto config = readJson("traybot.json");
    selectHardware(config, readJson("hardware.json"), "d250");
    const auto boxes = readJson("boxes_mm.json");
    const auto p = assemble(config, boxes).controllerParams();
    EXPECT_DOUBLE_EQ(p.soft, 20 * deg);
    EXPECT_DOUBLE_EQ(p.jointTargetLimit[0], 25 * deg);
    EXPECT_DOUBLE_EQ(p.jointTargetLimit[1], 25 * deg);
    EXPECT_DOUBLE_EQ(p.hard, 30 * deg);
    config["tray"].erase("pitch_target_deg");
    const auto rollOnly = assemble(config, boxes).controllerParams();
    EXPECT_DOUBLE_EQ(rollOnly.jointTargetLimit[0], rollOnly.soft);
    EXPECT_DOUBLE_EQ(rollOnly.jointTargetLimit[1], 25 * deg);
    config["tray"].erase("roll_target_deg");
    const auto legacy = assemble(config, boxes).controllerParams();
    EXPECT_DOUBLE_EQ(legacy.jointTargetLimit[1], legacy.soft);
    for (auto key : {"pitch_target_deg", "roll_target_deg"}) {
        for (double invalid : {-1., 19., 30., 31.}) {
            config["tray"][key] = invalid;
            EXPECT_THROW(assemble(config, boxes), std::runtime_error);
        }
        config["tray"].erase(key);
    }
    for (auto params : {p, rollOnly, legacy}) {
        for (bool world : {false, true}) {
            params.v22.mask = world ? unsigned(V22::WorldRoll) : 0u;
            for (double sign : {-1., 1.}) {
                Classical c(params, Stage::Drive, Mode::ClosedLoop);
                Observation obs;
                c.bank = -sign * 28 * deg;
                c.trayTrim = {sign * 35 * deg, sign * 35 * deg};
                for (; obs.now_us < 1000000; obs.now_us += params.rate.inner) {
                    c.tray(obs);
                    EXPECT_LE(std::abs(c.info.angles[0]), params.jointTargetLimit[0]);
                    EXPECT_LE(std::abs(c.info.angles[1]), params.jointTargetLimit[1]);
                }
                EXPECT_NEAR(c.info.angles[0], sign * params.jointTargetLimit[0], 1e-10);
                EXPECT_NEAR(c.info.angles[1], sign * params.jointTargetLimit[1], 1e-10);
                if (world)
                    EXPECT_NEAR(c.worldRollRef, sign * params.soft, 1e-10);
                c.reset({});
                c.tray({});
                EXPECT_DOUBLE_EQ(c.info.angles[1], 0.);
            }
        }
    }
}
TEST(Road, OnlyOutwardFeedforwardFadesBeyondTheTarget) {
    const auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).controllerParams();
    for (int k : {0, 1}) {
        for (double sign : {-1., 1.}) {
            auto torque = [&](double angle, double feed) {
                Classical c(p, Stage::Drive, Mode::ClosedLoop);
                Observation o;
                o.sensors.gimbal.angle[k] = sign * angle;
                c.jointFeedRate[k] = sign * feed;
                c.tray(o);
                return sign * (k == 0 ? c.held.pitch : c.held.roll);
            };
            const double limit = p.jointTargetLimit[k], mid = .5 * (p.hard + limit);
            const double full = torque(limit, 1) - torque(limit, 0);
            EXPECT_GT(full, 0.);
            EXPECT_NEAR(torque(mid, 1) - torque(mid, 0), .5 * full, 1e-10);
            EXPECT_NEAR(torque(mid, -1) - torque(mid, 0), -full, 1e-10);
            EXPECT_DOUBLE_EQ(torque(p.hard, 1), torque(p.hard, 0));
        }
    }
}
TEST(Road, FastRollCompensationRequiresAnOutwardShockAndExpires) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = p.recovery = true;
    Classical policy(p, Stage::M3, Mode::ClosedLoop);
    Observation o;
    policy.lateralUntil = 3000000;
    o.forward_mps = 2.;
    o.yaw_radps = .9;
    policy.bank = .025;
    o.sensors.body.gyro[0] = -.75;
    policy.tray(o);
    EXPECT_FALSE(policy.info.rollRecovery);
    o.sensors.body.gyro[0] = .75;
    policy.info.demandYaw = .6;
    policy.tray(o);
    EXPECT_FALSE(policy.info.rollRecovery);
    policy.info.demandYaw = 0;
    policy.tray(o);
    EXPECT_TRUE(policy.info.rollRecovery);
    o.sensors.body.gyro[0] = 0;
    o.now_us = 300000 - p.rate.inner;
    policy.tray(o);
    EXPECT_TRUE(policy.info.rollRecovery);
    o.now_us = 300000;
    policy.tray(o);
    EXPECT_FALSE(policy.info.rollRecovery);
    EXPECT_EQ(policy.rollImpact, 0.);
    o.sensors.body.gyro[0] = .75;
    policy.tray(o);
    ASSERT_TRUE(policy.info.rollRecovery);
    policy.reset({});
    EXPECT_FALSE(policy.info.rollRecovery);
    EXPECT_EQ(policy.rollImpact, 0.);
    EXPECT_LT(policy.rollUntil, 0);
}
TEST(Road, PitchRecoilFollowsMeasuredBankAndExpiresAfterTheRollResponse) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = p.recovery = true;
    Classical policy(p, Stage::M3, Mode::ClosedLoop);
    Observation o;
    policy.extraAccel = 2.;
    policy.bank = -.12;
    policy.tray(o);
    EXPECT_FALSE(policy.info.pitchRecovery);
    policy.rollUntil = 300000;
    policy.bank = -.05;
    policy.tray(o);
    EXPECT_DOUBLE_EQ(policy.info.axial, 0.);
    policy.bank = -.075;
    policy.tray(o);
    EXPECT_NEAR(policy.info.axial, .4 * 1.3, 1e-12);
    policy.bank = -.15;
    policy.tray(o);
    EXPECT_NEAR(policy.info.axial, .8 * 1.3, 1e-12);
    policy.extraAccel = -.5;
    policy.bank = 0.;
    o.now_us = 1000000 - p.rate.inner;
    policy.tray(o);
    EXPECT_FALSE(policy.info.rollRecovery);
    EXPECT_TRUE(policy.info.pitchRecovery);
    EXPECT_NEAR(policy.info.axial, -.4, 1e-12);
    o.now_us = 1000000;
    policy.tray(o);
    EXPECT_FALSE(policy.info.pitchRecovery);
    EXPECT_DOUBLE_EQ(policy.info.axial, 0.);
    policy.rollUntil = 1300000;
    policy.bank = .1;
    policy.tray(o);
    ASSERT_TRUE(policy.info.pitchRecovery);
    policy.reset({});
    EXPECT_DOUBLE_EQ(policy.peakBank, 0.);
    EXPECT_FALSE(policy.info.pitchRecovery);
}
TEST(Road, NominalLoadResponseFadesWithSpeedAndRejectsInconsistentLoads) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = p.recovery = true;
    for (double direction : {-1., 1.}) {
        Classical policy(p, Stage::M3, Mode::ClosedLoop);
        Observation o;
        o.now_us = 1000000;
        policy.extraAccel = 1.;
        policy.loadUntil = o.now_us + 450000;
        policy.info.demandV = 1.2 * direction;
        policy.tray(o);
        EXPECT_TRUE(policy.info.loadResponse);
        EXPECT_DOUBLE_EQ(policy.info.axial, .1);
        policy.info.demandV = 1.4 * direction;
        policy.tray(o);
        EXPECT_NEAR(policy.info.axial, .15, 1.e-12);
        policy.info.demandV = 1.6 * direction;
        policy.tray(o);
        EXPECT_FALSE(policy.info.loadResponse);
        EXPECT_DOUBLE_EQ(policy.info.axial, .2);
        policy.info.demandV = direction;
        policy.info.accel[0] = .75 * direction;
        policy.loadTorque = .6 * direction;
        policy.loadCompensation(o);
        EXPECT_FALSE(policy.loadMismatch);
        policy.loadTorque = -.6 * direction;
        policy.loadCompensation(o);
        EXPECT_TRUE(policy.loadMismatch);
        policy.tray(o);
        EXPECT_FALSE(policy.info.loadResponse);
        policy.loadTorque = 0.;
        policy.loadCompensation(o);
        EXPECT_DOUBLE_EQ(policy.nominalBlend(), 0.);
        policy.reset({});
        EXPECT_FALSE(policy.loadMismatch);
        EXPECT_DOUBLE_EQ(policy.nominalBlend(), 1.);
    }
}
TEST(Road, HigherBallFeedbackOnlyDuringObservedTransients) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = p.recovery = true;
    Classical policy(p, Stage::M3, Mode::ClosedLoop);
    Observation o;
    o.ball.axis_valid = {true, true};
    o.ball.xy[0] = .01;
    EXPECT_NEAR(policy.feedback(o)[0], -.056, 1.e-12);
    policy.spinUntil = 600000;
    EXPECT_NEAR(policy.feedback(o)[0], -.0875, 1.e-12);
    o.now_us = policy.spinUntil;
    EXPECT_NEAR(policy.feedback(o)[0], -.056, 1.e-12);
    policy.loadUntil = 900000;
    policy.loadMismatch = true;
    EXPECT_NEAR(policy.feedback(o)[0], -.056, 1.e-12);
    o.ball.axis_valid[0] = false;
    EXPECT_DOUBLE_EQ(policy.feedback(o)[0], 0.);
}
TEST(Road, UphillTurnKeepsBallAtTrayCenter) {
    Road r;
    r.kind = "uphill";
    r.grade = 12;
    r.length = 2.6;
    auto score = roadTrial(r, .6, false);
    EXPECT_EQ(score.at("pass"), true) << score.dump();
    EXPECT_GT(score.at("road").at("max_roll_deg").get<double>(), 1.);
}
TEST(Road, FastSlalomTracksReversal) {
    Road r;
    r.speed = 3;
    for (bool predictive : {false, true}) {
        auto score = roadTrial(r, .6, predictive, Maneuver::Slalom);
        EXPECT_EQ(score.at("pass"), true) << score.dump();
        EXPECT_LE(score.at("road").at("reverse_yaw_mae").get<double>(), .1);
    }
}
TEST(Road, MpcStopsAfterFastRoughCourse) {
    Road r;
    r.kind = "rough";
    r.speed = 1.8;
    auto score = roadTrial(r, 0, true);
    EXPECT_EQ(score.at("pass"), true) << score.dump();
    EXPECT_LE(score.at("stop_mae").get<double>(), .05);
}
TEST(Road, SingleWheelStepRecovers) {
    Road r;
    r.kind = "step";
    r.side = "left";
    for (bool predictive : {false, true}) {
        auto score = roadTrial(r, 0, predictive);
        EXPECT_EQ(score.at("pass"), true) << score.dump();
        EXPECT_GT(score.at("road").at("longest_unload_ms")[0].get<double>(), 0.);
        EXPECT_FALSE(score.at("road").at("recovery_15_s").is_null());
    }
}
TEST(Road, UphillGrooveRecoversUnderLoad) {
    Road r;
    r.kind = "route";
    r.grade = 16;
    r.amplitude = .015;
    for (bool predictive : {false, true}) {
        auto score = roadTrial(r, 0, predictive);
        EXPECT_EQ(score.at("pass"), true) << score.dump();
        for (auto tau : score.at("peak_Nm"))
            EXPECT_LE(tau.get<double>(), 4.);
    }
}
TEST(Road, FastSingleWheelGrooveRecovers) {
    Road r;
    r.kind = "groove";
    r.side = "left";
    r.length = .22;
    r.sharp = true;
    r.speed = 3;
    for (bool predictive : {false, true}) {
        auto score = roadTrial(r, 0, predictive);
        EXPECT_EQ(score.at("pass"), true) << score.dump();
        EXPECT_GT(score.at("road").at("longest_unload_ms")[0].get<double>(), 0.);
        for (auto tau : score.at("peak_Nm"))
            EXPECT_LE(tau.get<double>(), 4.);
    }
}
TEST(Road, FallingWheelDriveIsDirectional) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.adaptive = true;
    for (double direction : {-1., 1.})
        for (int side : {0, 1}) {
            Classical policy(p, Stage::M3, Mode::ClosedLoop);
            Observation o;
            o.now_us = 2000000;
            o.forward_mps = 2. * direction;
            o.sensors.body.gyro[0] = side ? .3 : -.3;
            policy.bank = .03 * o.sensors.body.gyro[0];
            o.sensors.body.specific_force[2] = 8.;
            o.sensors.wheels.rate = {o.forward_mps / p.r, o.forward_mps / p.r};
            policy.wheels(o);
            EXPECT_GT(direction * policy.info.descentDrive[side], 0.);
            EXPECT_LE(direction * policy.info.descentDrive[side], 3.);
            EXPECT_EQ(policy.info.descentDrive[1 - side], 0.);
            o.sensors.wheels.rate[side] += direction * 12.;
            policy.wheels(o);
            EXPECT_EQ(policy.info.descentDrive, Vec2{});
            o.sensors.wheels.rate[side] = o.forward_mps / p.r;
            o.sensors.body.specific_force[2] = p.g;
            policy.wheels(o);
            EXPECT_EQ(policy.info.descentDrive, Vec2{});
        }
}
TEST(Road, ScoringViolationIsRememberedWithoutStopping) {
    auto p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    Scenario sc;
    Evaluation ev(p, sc);
    Frame f{};
    f.dt = p.rate.dt;
    f.truth.ball = {.06, .08};
    ev.write(f);
    EXPECT_EQ(ev.violation, -1);
    f.t += f.dt;
    f.truth.ball = {.08, .08};
    ev.write(f);
    f.t += f.dt;
    f.truth.ball = {.02, .02};
    ev.write(f);
    EXPECT_EQ(ev.violation, 2 * f.dt);
    EXPECT_STREQ(ev.violationMetric, "ball_peak_mm");
    EXPECT_EQ(ev.samples, 3);
}
TEST(Road, UnannouncedPayloadAndFrictionArePlantOnly) {
    auto cfg = readJson("traybot.json");
    auto boxes = readJson("boxes_mm.json");
    auto baseline = assemble(cfg, boxes);
    cfg["challenge"] = {{"payload_kg", .40}, {"wheel_mu", .45}, {"ball_mu", .12}};
    auto heavy = assemble(cfg, boxes);
    Model m(heavy, Fixture::Free);
    EXPECT_NO_THROW(m.verify(heavy));
    EXPECT_NEAR(mj_getTotalmass(m.m.get()), baseline.p.mass + .4, 1e-10);
    EXPECT_GT(heavy.group('T').I[0], baseline.group('T').I[0]);
    EXPECT_DOUBLE_EQ(heavy.muWheel, .45);
    EXPECT_DOUBLE_EQ(heavy.muBall, .12);
    auto params = heavy.controllerParams();
    EXPECT_DOUBLE_EQ(params.mass, baseline.p.mass);
    EXPECT_DOUBLE_EQ(params.offsetMass, baseline.p.offsetMass);
    EXPECT_DOUBLE_EQ(params.turnDrag, baseline.p.turnDrag);
    EXPECT_EQ(params.jointI, baseline.p.jointI);
    EXPECT_EQ(params.lqr.K, baseline.p.lqr.K);
}
TEST(Road, UnannouncedPhysicalPulseIsTimeBounded) {
    for (int dt : {500, 1000}) {
        auto cfg = readJson("traybot.json");
        cfg["physics_dt"] = seconds(dt);
        cfg["rates_hz"]["physics"] = 1000000 / dt;
        cfg["challenge"] = {{"push_x_Ns", -.75}, {"push_y_Ns", .25}};
        auto d = assemble(cfg, readJson("boxes_mm.json"));
        Model m(d, Fixture::Free);
        auto p = d.controllerParams();
        p.adaptive = true;
        Environment env(m);
        Scenario sc;
        sc.duration = 5200000;
        Classical policy(p, sc.stage, sc.mode);
        policy.reset(env.reset(p, sc).metadata);
        Vec2 impulse{};
        double initialPitch{}, delta{};
        while (env.end == End::None) {
            env.tick(policy, true);
            const auto &f = env.last();
            bool active = f.t >= 5000000 && f.t < 5050000;
            if (f.t == 5000000)
                initialPitch = f.prePitch;
            if (f.t == 5050000)
                delta = f.truth.pitch - initialPitch;
            EXPECT_DOUBLE_EQ(f.truth.push[0], active ? -15 : 0);
            EXPECT_DOUBLE_EQ(f.truth.push[1], active ? 5 : 0);
            for (int i = 0; i < 2; ++i)
                impulse[i] += f.truth.push[i] * seconds(dt);
        }
        EXPECT_EQ(env.end, End::Time);
        EXPECT_NEAR(impulse[0], -.75, 1e-10);
        EXPECT_NEAR(impulse[1], .25, 1e-10);
        EXPECT_LT(delta, -1.e-4);
    }
}
TEST(Road, CombinedHillIncludesPitsAndReturnsToFlat) {
    Road route;
    route.kind = "route";
    route.grade = 8;
    route.configure(.42);
    const double center = route.start + .5 * route.length;
    EXPECT_NEAR(route.height(center, 0.), 2.4 * std::tan(8 * deg), 1e-9);
    EXPECT_EQ(route.height(route.end() + .1, 0), 0.);
    for (int i = 0; i < 2; ++i) {
        double x = route.targetCenter(i);
        EXPECT_NEAR(route.height(x, i == 0 ? .21 : -.21) - route.height(x, 0.), -.01, 1e-9);
    }
}
TEST(Road, ArenaCompiledMapAndSpawn) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    Road r;
    r.kind = "arena";
    r.spawn = 1;
    r.seed = 33;
    r.configure(d.p.track);
    for (auto lane : lanes)
        for (double side : {-.5, .5})
            EXPECT_EQ(r.height(lane.x, lane.y + side * d.p.track), 0);
    d.config["road"] = r.config();
    EXPECT_EQ(Road::load(r.config()).config(), r.config());
    Model m(d, Fixture::Free);
    m.verify(d);
    auto s = m.data();
    m.reset(s.get(), d.p);
    EXPECT_EQ(s->qpos[0], -26.);
    EXPECT_EQ(s->qpos[1], 10.);
    EXPECT_EQ(m.m->body_geomnum[0], 4);
    EXPECT_EQ(r.friction(2, d.muWheel), .25);
    double ray[] = {0., 0., -1.};
    for (double x : {-23., -20., -17., -2., 0., 2., 20., 21.25}) {
        for (auto lane : lanes) {
            if (lane.name == "grip")
                continue;
            double point[] = {x, lane.y + .20, 2.};
            double z = 2. - mj_rayHfield(m.m.get(), s.get(), m.floor, point, ray, nullptr);
            EXPECT_NEAR(z, r.height(x, point[1]), 2e-7) << lane.name << " at " << x;
        }
    }
    EXPECT_NEAR(r.height(-22, 10) - r.height(-23, 10), std::tan(4 * deg), 1.e-10);
    EXPECT_NEAR(r.height(22, 10) - r.height(21, 10), -std::tan(20 * deg), 1.e-10);
    EXPECT_GT(r.height(18, -10), 0);
    EXPECT_GT(r.height(20, -9.79), 0);
    EXPECT_EQ(r.height(20, -10.21), 0);
    EXPECT_LT(r.height(18, -14), 0);
    EXPECT_LT(r.height(22, -14.21), 0);
    EXPECT_LT(r.height(20, -18.20), 0);
    double first = r.height(21.25, -26);
    r.seed++;
    EXPECT_NE(r.height(21.25, -26), first);
}

TEST(Road, TiltObservationPreservesStrictGradeAndReset) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    Model model(d, Fixture::Free);
    Scenario sc;
    sc.tilt = 36 * deg;
    sc.duration = 3 * d.p.rate.dt;
    Environment strict(model), extended(model, true);
    Evaluation grade(d.p, sc);
    extended.sink = &grade;
    strict.reset(d.p, sc);
    extended.reset(d.p, sc);
    ASSERT_EQ(strict.step({}, 1).end, End::Angle);
    ASSERT_EQ(extended.step({}, 1).end, End::None);
    EXPECT_EQ(strict.last().qpos, extended.last().qpos);
    EXPECT_EQ(strict.last().qvel, extended.last().qvel);
    EXPECT_EQ(extended.firstTilt, d.p.rate.dt);
    ASSERT_EQ(extended.step({}, 2).end, End::Time);
    auto report = grade.metrics(extended);
    EXPECT_FALSE(report.at("pass").get<bool>());
    EXPECT_EQ(report.at("first_violation"), "tilt");
    EXPECT_EQ(report.at("tilt_study").at("first_35_s"), seconds(d.p.rate.dt));
    extended.sink = nullptr;
    sc.tilt = 0;
    extended.reset(d.p, sc);
    ASSERT_EQ(extended.step({}, 3).end, End::Time);
    EXPECT_EQ(extended.firstTilt, -1);
}
TEST(Road, HardwareTrackDoesNotMoveObstacleForScoring) {
    RoadScore score;
    score.road.kind = "pit";
    score.road.side = "left";
    score.road.configure(.42);
    Params p = assemble(readJson("traybot.json"), readJson("boxes_mm.json")).p;
    p.track = .48;
    Frame f;
    f.dt = p.rate.dt;
    f.truth.wheelX[0] = score.road.targetCenter(0);
    f.truth.wheelY[0] = p.track / 2;
    score.observe(f, p);
    EXPECT_NEAR(score.closest[0], .03, 1e-12);
}

TEST(Road, ConsecutiveLeftAndRightSupport) {
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    for (auto kind : {"repeat_step", "alternate_step", "repeat_pit", "alternate_pit", "bank_flip"}) {
        Road r;
        r.kind = kind;
        r.start = 3.;
        r.length = 1.6;
        r.cycles = 4;
        r.side = "left";
        r.configure(.42);
        auto mirror = Road::load(r.config());
        mirror.side = "right";
        d.config["road"] = r.config();
        Model model(d, Fixture::Free);
        auto data = model.data();
        model.reset(data.get(), d.p);
        double ray[] = {0., 0., -1.};
        for (int i = 0; i < 4; ++i) {
            double x = 3.2 + .4 * i;
            double y = r.kind.starts_with("repeat") || i % 2 == 0 ? .21 : -.21;
            EXPECT_NEAR(r.height(x, y), r.kind.ends_with("pit") ? -.01 : .01, 1e-10);
            EXPECT_NEAR(r.height(x, -y), r.kind == "bank_flip" ? -.01 : 0., 1e-10);
            for (double v : {y, -y}) {
                EXPECT_NEAR(r.height(x, v), mirror.height(x, -v), 1e-10);
                double point[] = {x, v, 2.};
                double z = 2. - mj_rayHfield(model.m.get(), data.get(), model.floor, point, ray, nullptr);
                EXPECT_NEAR(z, r.height(x, v), 2e-7);
            }
        }
    }
}
