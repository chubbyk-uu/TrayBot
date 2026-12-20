#include "tb/core.hpp"
#include <gtest/gtest.h>

namespace traybot {
namespace {
struct SupportTest : testing::Test {
    Params p;
    SupportObserver observer;
    Observation o;

    void stamp(Us t) {
        o.now_us = t;
        auto &s = o.sensors;
        s.body.time = s.tray.time = s.wheels.time = s.gimbal.time = {t, t, true};
    }
    void SetUp() override {
        p.mass = p.support.chassisMass = 10;
        p.g = 10;
        p.track = .4;
        p.support.wheelWidth = .04;
        p.r = p.surface = .1;
        p.hO = .7;
        p.wheelI = .01;
        p.wheel.armature = .002;
        p.support.rollInertia = 1;
        p.jointI = {.02, .02};
        p.rate.imu = 2000;
        p.rate.motor = 1000;
        stamp(0);
        o.sensors.body.specific_force[2] = o.sensors.tray.specific_force[2] = p.g;
    }
};

TEST_F(SupportTest, LoadSplitBothDirectionsAndFreeFall) {
    observer.update(p, o);
    for (int sign : {-1, 1}) {
        o.now_us += 1000;
        observer.update(p, o);
        stamp(o.now_us + 1000);
        // Torque about the axle is +/-20 Nm when just one wheel carries 100 N.
        o.sensors.tray.specific_force[1] = -sign * 20 * (p.hO - p.r);
        auto s = observer.update(p, o);
        EXPECT_NEAR(s.load[0], 50. * (1 + sign), 1e-10);
        EXPECT_NEAR(s.load[1], 50. * (1 - sign), 1e-10);
        EXPECT_EQ(s.airborne[0], sign < 0);
        EXPECT_EQ(s.airborne[1], sign > 0);
    }
    stamp(o.now_us + 2000);
    o.sensors.body.specific_force = o.sensors.tray.specific_force = {};
    auto s = observer.update(p, o);
    EXPECT_TRUE(s.airborne[0] && s.airborne[1]);
}

TEST_F(SupportTest, DoNotConfuseEdgeTractionWithFlight) {
    observer.update(p, o);
    o.previous_applied.left = .2;
    o.now_us = 1000;
    observer.update(p, o);
    stamp(2000);
    o.sensors.tray.specific_force[1] = 20 * (p.hO - p.r);
    auto s = observer.update(p, o);
    EXPECT_TRUE(s.light[0]);
    EXPECT_FALSE(s.airborne[0]);
    EXPECT_NEAR(s.roadTorque[0], .2, 1e-12);
    stamp(4000);
    o.previous_applied.left = 0;
    s = observer.update(p, o);
    EXPECT_FALSE(s.torqueValid); // A missing motor tick invalidates the impulse.
    EXPECT_FALSE(s.airborne[0]);
    o.now_us = 5000;
    observer.update(p, o);
    stamp(6000);
    EXPECT_TRUE(observer.update(p, o).airborne[0]);
    o.now_us = 7000;
    EXPECT_TRUE(observer.update(p, o).valid);
    o.now_us = 8000;
    EXPECT_FALSE(observer.update(p, o).valid);
}

TEST_F(SupportTest, RollServoIsNotBodyRoll) {
    o.previous_applied.roll = .4;
    o.sensors.tray.specific_force[1] = -.1 * .4 / .02;
    auto s = observer.update(p, o);
    EXPECT_NEAR(s.load[0], 51., 1e-10);
    EXPECT_NEAR(s.load[1], 49., 1e-10);
}

TEST_F(SupportTest, AppliedImpulseUsesBothMotorTicksAndRelativeRotorInertia) {
    auto first = observer.update(p, o);
    EXPECT_TRUE(first.valid);
    EXPECT_FALSE(first.torqueValid);
    o.now_us = 1000;
    o.previous_applied.left = 1;
    o.sensors.body.specific_force[2] = 0;
    EXPECT_EQ(observer.update(p, o).load, first.load);
    stamp(2000);
    o.sensors.body.specific_force[2] = p.g;
    o.previous_applied.left = 3;
    o.sensors.body.gyro[1] = .1;
    o.sensors.wheels.rate[0] = (.004 - .1 * p.wheelI) / (p.wheelI + p.wheel.armature);
    auto next = observer.update(p, o);
    EXPECT_TRUE(next.torqueValid);
    EXPECT_NEAR(next.roadTorque[0], 0., 1e-12);
    EXPECT_NEAR(next.roadTorque[1], -.5, 1e-12);
    EXPECT_FALSE(next.airborne[0] || next.airborne[1]);
}

TEST_F(SupportTest, RequiresSimultaneousAvailableSignalsAndClearsHistory) {
    o.sensors.wheels.time.available_us = 2000;
    EXPECT_FALSE(observer.update(p, o).valid);
    stamp(2000);
    o.sensors.tray.time = {0, 0, true};
    EXPECT_FALSE(observer.update(p, o).valid);
    stamp(4000);
    EXPECT_TRUE(observer.update(p, o).valid);
    observer = {};
    stamp(0);
    EXPECT_FALSE(observer.update(p, o).torqueValid);
}
} // namespace
} // namespace traybot
