#include "tb/core.hpp"
#include <gtest/gtest.h>
using namespace traybot;
TEST(Lqr, Golden) {
    auto k = solveLqr(15, 3.71612, 1.9609257666666666, .11, .006655, .0015, 9.81, .002);
    EXPECT_LT(k.radius, 1);
    EXPECT_NEAR(k.K(1), -67.89580462334334, 1e-7);
}
#include "tb/curtain.hpp"
namespace {
Params optical() {
    Params p;
    p.first = -.19875;
    p.clear = .4;
    p.pitch = .0025;
    p.radius = .025;
    p.beamHeight = .01;
    return p;
}
} // namespace
TEST(IR, FiniteLines) {
    auto p = optical();
    Stamp stamp{0, 5000, true};
    for (int i = -1500; i <= 1500; i++) {
        V3 x(i * .0001, -i * .0001, p.radius);
        auto f = intersect(p, x, stamp);
        auto r = decode(p, f);
        ASSERT_EQ(r.validMask, 3);
        ASSERT_LE((eigen(r.measured) - x.head<2>()).cwiseAbs().maxCoeff(), .00125001);
    }
    auto edge = decode(p, intersect(p, {.19, 0, .025}, stamp));
    EXPECT_TRUE(edge.truncated[0]);
    EXPECT_EQ(edge.validMask, 2);
    auto outside = intersect(p, {.23, 0, .025}, stamp);
    EXPECT_TRUE(outside.along_x.none() && outside.along_y.none());
    EXPECT_EQ(decode(p, intersect(p, {0, 0, .036}, stamp)).validMask, 0);
    auto split = intersect(p, {0, 0, .025}, stamp);
    split.along_x.reset(79);
    EXPECT_EQ(decode(p, split).validMask, 1);
}
TEST(Lqr, InvalidGeneratorRejected) {
    for (double r : {0., -1., 1e-300, std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()})
        EXPECT_THROW(solveLqr(15, 3.7, 1.96, r, .006, .0015, 9.81, .002), std::exception);
    EXPECT_THROW(solveLqr(15, 3.7, 1.96, .11, .006, .0015, 9.81, 1e300), std::exception);
}
TEST(IR, ClockAndValidity) {
    auto p = optical();
    BallFilter k;
    EstimateInfo r{};
    auto b = intersect(p, {.05, 0, .025}, {0, 5000, true});
    EXPECT_EQ(k.ingest(p, {}, 5000, r), Arrival::Invalid);
    EXPECT_EQ(k.ingest(p, b, 4999, r), Arrival::Future);
    EXPECT_FALSE(k.predict(0).last_measurement.valid);
    EXPECT_EQ(k.ingest(p, b, 5000, r), Arrival::Accepted);
    EXPECT_EQ(k.ingest(p, b, 5000, r), Arrival::Duplicate);
    auto f = intersect(p, {0, .19, .025}, {10000, 12000, true});
    EXPECT_EQ(k.ingest(p, f, 12000, r), Arrival::Invalid);
    EXPECT_EQ(k.ingest(p, b, 13000, r), Arrival::Late);
    EXPECT_TRUE(k.predict(50000).axis_valid[1]);
    auto prediction = k.predict(50001);
    EXPECT_FALSE(prediction.axis_valid[1]);
    EXPECT_TRUE(prediction.axis_valid[0]);
    auto repeat = k.predict(50001);
    EXPECT_EQ(prediction.xy, repeat.xy);
}
TEST(IR, AxisCorrectionsKeepTheirOwnClocks) {
    auto p = optical();
    BallFilter filter;
    EstimateInfo info{};
    auto ingest = [&](double x, double y, Us t, Us now) {
        return filter.ingest(p, intersect(p, {x, y, .025}, {t, t + 5000, true}), now, info);
    };
    EXPECT_EQ(ingest(.02, -.04, 0, 4999), Arrival::Future);
    EXPECT_FALSE(filter.predict(4999).axis_measurement[0].valid);
    EXPECT_EQ(ingest(.02, -.04, 0, 5000), Arrival::Accepted);
    auto first = filter.predict(5000);
    EXPECT_EQ(ingest(.03, .19, 5000, 10000), Arrival::Invalid);
    auto split = filter.predict(10000);
    EXPECT_EQ(split.axis_measurement[0].sample_us, 5000);
    EXPECT_EQ(split.axis_measurement[0].available_us, 10000);
    EXPECT_EQ(split.axis_measurement[1].sample_us, 0);
    EXPECT_EQ(split.axis_measurement[1].available_us, 5000);
    EXPECT_NE(split.corrected_xy[0], first.corrected_xy[0]);
    EXPECT_EQ(split.corrected_xy[1], first.corrected_xy[1]);
    EXPECT_EQ(ingest(.04, .04, 5000, 11000), Arrival::Duplicate);
    EXPECT_EQ(ingest(.04, .04, 0, 11000), Arrival::Late);
    auto stale = filter.predict(51000);
    EXPECT_EQ(stale.corrected_xy, split.corrected_xy);
    EXPECT_NE(stale.xy[0], split.xy[0]);
    EXPECT_FALSE(stale.axis_valid[1]);
    EXPECT_TRUE(stale.axis_valid[0]);
    EXPECT_EQ(ingest(.01, .01, 50000, 55000), Arrival::Accepted);
    EXPECT_EQ(filter.predict(55000).axis_measurement[1].sample_us, 50000);
    filter = {};
    EXPECT_FALSE(filter.predict(0).axis_measurement[1].valid);
}
TEST(Motor, SpeedAndBrake) {
    Motor m{4, 270 / rpm, 360 / rpm, .0015};
    EXPECT_DOUBLE_EQ(m.capacity(270 / rpm, 1), 4);
    EXPECT_NEAR(m.capacity(-315 / rpm, -2), 2, 1e-10);
    EXPECT_DOUBLE_EQ(m.capacity(360 / rpm, 1), 0);
    EXPECT_DOUBLE_EQ(m.capacity(450 / rpm, -1), 4);
}
TEST(Motion, ReferenceBoundsAndMirror) {
    Params p;
    p.aNom = .8;
    p.jerk = 2;
    for (double speed : {.3, 1.2}) {
        Scenario s;
        s.speed = speed;
        s.yaw = .6;
        Scenario mirror = s;
        mirror.yaw = -s.yaw;
        MotionCommand last{};
        double a = 0, alpha = 0;
        for (Us t = 0; t < 16000000; t += 10000) {
            auto r = trajectory(p, s, t), other = trajectory(p, mirror, t);
            ASSERT_EQ(r.forward_mps, other.forward_mps);
            ASSERT_EQ(r.yaw_radps, -other.yaw_radps);
            double acc = (r.forward_mps - last.forward_mps) * 100,
                   rot = (r.yaw_radps - last.yaw_radps) * 100;
            ASSERT_LE(std::abs(acc), .800001);
            ASSERT_LE(std::abs(acc - a), .020001);
            ASSERT_LE(std::abs(rot), 1.000001);
            ASSERT_LE(std::abs(rot - alpha), .040001);
            if (t >= 4500000 && t < 5800000) {
                EXPECT_EQ(r.forward_mps, speed);
            }
            if (t >= 7000000 && t < 8500000) {
                EXPECT_EQ(r.yaw_radps, .6);
            }
            if (t >= 15000000) {
                EXPECT_EQ(r.forward_mps, 0);
            }
            a = acc;
            alpha = rot;
            last = r;
        }
    }
}
TEST(Motion, StickSlew) {
    Shaper s;
    for (int i = 0; i < 1200; i++) {
        double old = s.rate;
        auto y = s.advance(i < 300 ? 2 : i < 600 ? -2 : 0, 1.2, .8, 2, .01);
        ASSERT_LE(std::abs(s.rate), .800001);
        ASSERT_LE(std::abs(s.rate - old), .020001);
        ASSERT_LE(std::abs(y), 1.201);
    }
    EXPECT_NEAR(s.value, 0, 1e-6);
}
TEST(Motion, DiscreteStopSettlesAtFractionalTargets) {
    for (double target : {1.e-7, -.00015, .112034, -.58391, 1.19, -2.03594, 3.}) {
        Shaper s;
        for (int i = 0; i < 500; ++i) {
            auto prev = s;
            double value = s.advance(target, 3., .8, 2., .01, true);
            ASSERT_LE(std::abs(s.rate - prev.rate), .0200000001);
            ASSERT_LE(std::abs(s.rate), .8000000001);
            ASSERT_LE(std::abs(target - value), std::abs(target - prev.value) + 1.e-12);
            ASSERT_LE(std::abs(value), std::abs(target) + 1.e-12);
        }
        EXPECT_NEAR(s.value, target, 1.e-12);
        EXPECT_NEAR(s.rate, 0., 1.e-12);
    }
}
TEST(IR, InertialPredictionRespectsOpticalAgeAndArrival) {
    auto p = optical();
    p.enhanced = true;
    p.rate.imu = 2000;
    BallFilter filter;
    Imu imu{};
    imu.time = {0, 0, true};
    filter.observe(p, imu, 0);
    imu.time = {2000, 3000, true};
    imu.specific_force = {1.4, 0, 9.81};
    imu.gyro = {1, 0, 0};
    filter.observe(p, imu, 2999);
    EstimateInfo out{};
    auto b = intersect(p, {0, 0, p.radius}, {0, 1000, true});
    EXPECT_EQ(filter.ingest(p, b, 1000, out), Arrival::Accepted);
    EXPECT_EQ(filter.predict(2000).velocity[0], 0);
    filter.observe(p, imu, 3000);
    filter.observe(p, imu, 4000);
    auto e = filter.predict(4000);
    EXPECT_NEAR(e.velocity[0], -.002, 1e-12);
    EXPECT_NEAR(e.velocity[1], p.radius, 1e-12);
    EXPECT_NEAR(e.xy[0], -.002 * .003, 1e-12);
    EXPECT_NEAR(e.xy[1], p.radius * .003, 1e-12);
    // A delayed optical sample bisects the inertial interval.
    BallFilter delayed;
    imu.time = {0, 0, true};
    imu.gyro = {};
    delayed.observe(p, imu, 0);
    imu.time = {2000, 2000, true};
    delayed.observe(p, imu, 2000);
    b.time = {1000, 3000, true};
    ASSERT_EQ(delayed.ingest(p, b, 3000, out), Arrival::Accepted);
    EXPECT_NEAR(delayed.predict(3000).velocity[0], -.001, 1e-12);
    EXPECT_NEAR(delayed.predict(3000).xy[0], -.001 * .0015, 1e-12);
    for (Us t = 4000; t <= 300000; t += 2000) {
        imu.time = {t, t, true};
        delayed.observe(p, imu, t);
    }
    EXPECT_FALSE(delayed.predict(300000).axis_valid[0]);
    delayed = {};
    EXPECT_FALSE(delayed.predict(0).last_measurement.valid);
    EXPECT_EQ(delayed.ingest(p, b, 3000, out), Arrival::Accepted);
    EXPECT_EQ(delayed.predict(3000).velocity[0], 0);
}

TEST(Trajectory, ReverseAndConfiguredYawLimits) {
    Params p{};
    p.jerk = 4.;
    p.aNom = 1.;
    p.yawAccel = .5;
    p.yawJerk = 2.;
    Scenario s;
    s.speed = -1.2;
    s.yaw = -.6;
    EXPECT_DOUBLE_EQ(trajectory(p, s, 6000000).forward_mps, -1.2);
    EXPECT_DOUBLE_EQ(trajectory(p, s, 6125000).yaw_radps, -.015625);
    EXPECT_NEAR(trajectory(p, s, 14000000).forward_mps, 0., 1e-12);
}
TEST(PhysicalModel, YawAndGradeLimits) {
    Params p{};
    p.mass = 15.8;
    p.g = 9.81;
    p.r = .125;
    p.wheel.limit = 8.;
    EXPECT_DOUBLE_EQ(p.loadLimit(), 6.);
    p.scaledLoad = true;
    EXPECT_GT(p.loadLimit(), p.mass * p.g * p.r * std::sin(20 * deg));
    p.wheel.limit = 4.;
    EXPECT_DOUBLE_EQ(p.loadLimit(), 6.);
    p.rollingYaw = true;
    // A ball initially at rest in the lab has v_y = -w*x on a rotating deck.
    // In the lab its acceleration is zero at that instant for constant w.
    EXPECT_DOUBLE_EQ(p.yawPositionGain() - p.yawVelocityGain(), -1.);
    EXPECT_NEAR(1. - p.yawPositionGain(), 2. / 7, 1e-14);
}

#include "tb/qp.hpp"

TEST(Attitude, HeadingIsDistinctFromWorldSpin) {
    Params p{};
    p.g = 9.81;
    p.configureStudy(ControlStudy::Observer);
    Observation o{};
    Attitude filter{};
    o.sensors.body.gyro[1] = .2;
    for (int i = 0; i <= 1000; ++i) {
        o.now_us = i * 2000;
        o.sensors.body.gyro[2] = .6 * std::cos(.0004 * i);
        filter.update(p, o);
    }
    auto &q = o.world_from_body;
    double heading = std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
    EXPECT_NEAR(heading, 1.2, 1e-12);
    EXPECT_NEAR(o.yaw_radps, .6 * std::pow(std::cos(.4), 2), 1e-12);
}
TEST(Attitude, WheelImpulseUsesBothMotorTicks) {
    Params p{};
    p.adaptive = true;
    p.ml = 4.;
    p.g = 9.81;
    p.r = .125;
    p.rate.imu = 2000;
    p.configureStudy(ControlStudy::Observer);
    Observation o{};
    Attitude filter{};
    for (int i = 0; i <= 30; ++i) {
        o.now_us = i * 2000;
        o.sensors.body.specific_force[2] = p.g;
        filter.update(p, o);
    }
    o.now_us += 2000;
    o.sensors.body.specific_force[2] = 0.;
    filter.accumulate({2., 2., 0., 0.}, 1000);
    filter.accumulate({}, 1000);
    filter.update(p, o);
    EXPECT_NEAR(o.forward_mps, -.001, 1e-14);
    o.now_us += 2000;
    filter.update(p, o);
    EXPECT_NEAR(o.forward_mps, -.001, 1e-14);
}
TEST(PhysicalModel, OneControlStudyAtATime) {
    Params p;
    p.yawEffort = 2. * .0791918166017316;
    p.configureStudy(ControlStudy::Yaw);
    EXPECT_DOUBLE_EQ(p.gains.response, .0085);
    EXPECT_DOUBLE_EQ(p.gains.change, 1.025);
    EXPECT_DOUBLE_EQ(p.gains.yawP, .85);
    p.configureStudy(ControlStudy::Steering);
    EXPECT_DOUBLE_EQ(p.gains.response, .017);
    EXPECT_DOUBLE_EQ(p.gains.yawP, 1.70);
    p.wheel.limit = 8.;
    p.configureStudy(ControlStudy::Impact);
    EXPECT_DOUBLE_EQ(p.impactScale(), 2.);
    EXPECT_DOUBLE_EQ(p.gains.yawP, .85);
}
TEST(Prediction, SaturatedAffineSlope) {
    QP::Row x = QP::Row::Ones();
    QP::clampPrediction(x, 1.3, true);
    EXPECT_EQ(x[0], 1.);
    x[QP::N] = -2.;
    QP::clampPrediction(x, 1.3, true);
    EXPECT_EQ(x[QP::N], -1.3);
    EXPECT_TRUE(x.head<QP::N>().isZero());
}
TEST(Contact, DegenerateGeometryAndDelayedSamplesAreInvalid) {
    SupportObserver observer;
    Params p{};
    p.support.chassisMass = 12.;
    Observation o{};
    o.sensors.body.time = o.sensors.tray.time = o.sensors.wheels.time =
        o.sensors.gimbal.time = {0, 0, true};
    EXPECT_FALSE(observer.update(p, o).valid);
    p.track = .42;
    p.r = .125;
    p.hO = .74;
    p.surface = .09;
    p.jointI[1] = .02;
    o.now_us = 1000;
    EXPECT_FALSE(observer.update(p, o).valid);
}
