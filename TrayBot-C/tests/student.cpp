#include "../rl/student.hpp"
#include <gtest/gtest.h>
using namespace traybot;
using namespace traybot::rl::student;
namespace {
Observation observed(Us t) {
    Observation o;
    o.now_us = o.ball.predicted_to_us = t;
    Stamp stamp{t / 2000 * 2000, t / 2000 * 2000, true};
    o.sensors.body.time = o.sensors.tray.time = o.sensors.gimbal.time = o.sensors.wheels.time = stamp;
    return o;
}

TEST(Student, OpticalMemory) {
    Params p;
    History h;
    Input x{};
    for (Us t = 0; t <= 64000; t += 1000) {
        auto o = observed(t);
        auto &b = o.ball;
        b.xy = {.1, -.1}; // moving extrapolation must never enter EMA
        if (t >= 5000) {
            b.axis_valid = {true, t <= 50000};
            b.axis_measurement.fill(Stamp{0, 5000, true});
            b.corrected_xy = {.01, .02};
        }
        if (t >= 14000 && t != 19000) {
            b.axis_measurement[0] = {10000, 14000, true};
            b.corrected_xy[0] = -.01;
        }
        if (t >= 63000) {
            b.axis_measurement[1] = {55000, 63000, true};
            b.corrected_xy[1] = 0;
            b.axis_valid[1] = true;
        }
        h.push(o, true);
        if (t % 4000)
            continue;
        x = h.read(p, false);
        EXPECT_EQ(x[fresh], float(t == 8000 || t == 16000));
        EXPECT_EQ(x[fresh + 1], float(t == 8000 || t == 64000));
        if (t >= 8000) {
            for (int i = 0; i < 2; ++i) {
                double tau = i ? .300 : .050;
                EXPECT_NEAR(x[memory + 7 * i + 5], t < 16000 ? .2 : .4 * std::exp(-.010 / tau) - .2,
                            1e-6);
                EXPECT_NEAR(x[memory + 7 * i + 6], t < 64000 ? .4 : .4 * std::exp(-.055 / tau), 1e-6);
            }
        }
        if (t == 52000) {
            EXPECT_EQ(x[design - channels + 24], 1);
            EXPECT_EQ(x[design - channels + 25], 0);
        }
    }
    h.reset();
    h.push(observed(0), true);
    auto init = h.read(p, false);
    EXPECT_EQ(init[memory + 5], 0);
    EXPECT_EQ(init[fresh + 1], 0);
    EXPECT_THROW(h.push(observed(0), true), std::invalid_argument);
    auto o = observed(1000);
    o.ball.axis_measurement[0] = {0, 1500, true};
    EXPECT_THROW(h.push(o, true), std::invalid_argument);
}

TEST(Student, HeadingHoldAndReset) {
    Params p;
    p.rate.motor = 1000;
    Policy net;
    net.useHeading = true;
    Driver driver(net, p, false, true, 200);
    for (Us t = 0; t <= 5000; t += 1000) {
        auto o = observed(t);
        o.reference.yaw_radps = .4;
        o.yaw_radps = t == 0 ? -.2 : .7;
        driver.update(o);
        if (t < 5000)
            EXPECT_EQ(driver.heading, 0);
    }
    EXPECT_NEAR(driver.heading, 1.2 * std::expm1(-.005 / 2.) / .25, 1e-8);
    driver.reset();
    driver.update(observed(0));
    EXPECT_EQ(driver.heading, 0);
}

TEST(Student, BoundedHeadingReversalAndReset) {
    Params p;
    p.rate.motor = 1000;
    Policy net;
    net.useHeading = true;
    net.headingMode = Heading::Mode::Bounded;
    Driver driver(net, p, false, true, 200);
    // Synthetic error sustained for 5 s each way. The next decision sees the first reversal.
    for (Us t = 0; t <= 20010000; t += 1000) {
        auto o = observed(t);
        const int sign = (t / 5000000) % 2 ? -1 : 1;
        o.yaw_radps = sign * .6;
        driver.update(o);
        const auto elapsed = t % 5000000;
        if (t >= 5000000 && elapsed < 5000)
            EXPECT_FLOAT_EQ(driver.heading, -sign * 4.f);
        if (t >= 5000000 && elapsed == 5000)
            EXPECT_NEAR(driver.heading, -sign * 3.988, 1e-6);
    }
    driver.reset();
    driver.update(observed(0));
    EXPECT_EQ(driver.heading, 0);
}

TEST(Student, PhysicalReflectionAndReset) {
    Params p;
    p.H = .83;
    p.rate.motor = 1000;
    p.wheel.limit = 8;
    p.gimbal.limit = 4;
    Policy net;
    for (size_t i = 0; i < net.weights.size(); ++i)
        net.weights[i] = float(.03 * std::sin(.4 * i));
    Driver a(net, p, true, true, 200), b(net, p, true, true, 200);
    MotorCommand initial{};
    for (Us t = 0; t <= 40000; t += 1000) {
        auto o = observed(t);
        o.pitch_rad = t * 1e-6;
        o.world_from_body = o.world_from_tray = {.99, .03, .07, -.11};
        o.sensors.body.specific_force = o.sensors.tray.specific_force = {1, 2, 3};
        o.sensors.body.gyro = o.sensors.tray.gyro = {.1, .2, .3};
        o.sensors.wheels.rate = {2, -3};
        o.sensors.gimbal.angle = o.sensors.gimbal.rate = {.3, -.2};
        o.previous_applied = {-.4, .2, .1, .3};
        o.reference = {1, .4};
        o.yaw_radps = -.2;
        o.ball.xy = o.ball.corrected_xy = {.01, .03};
        o.ball.velocity = {.1, -.3};
        o.ball.axis_valid = {true, true};
        o.ball.axis_measurement.fill({0, 0, true});
        auto u = a.update(o);
        if (!t)
            initial = u;
        for (auto *q : {&o.world_from_body, &o.world_from_tray}) {
            (*q)[1] *= -1;
            (*q)[3] *= -1;
        }
        for (auto *s : {&o.sensors.body, &o.sensors.tray}) {
            s->specific_force[1] *= -1;
            s->gyro[0] *= -1;
            s->gyro[2] *= -1;
        }
        std::swap(o.sensors.wheels.rate[0], o.sensors.wheels.rate[1]);
        o.sensors.gimbal.angle[1] *= -1;
        o.sensors.gimbal.rate[1] *= -1;
        o.previous_applied = {.2, -.4, .1, -.3};
        o.reference.yaw_radps *= -1;
        o.yaw_radps *= -1;
        o.ball.xy[1] *= -1;
        o.ball.corrected_xy[1] *= -1;
        o.ball.velocity[1] *= -1;
        auto v = b.update(o);
        EXPECT_EQ(a.input, reflect(b.input));
        EXPECT_EQ(u.left, v.right);
        EXPECT_EQ(u.pitch, v.pitch);
        EXPECT_EQ(u.roll, -v.roll);
    }
    EXPECT_FLOAT_EQ(a.input[0], .02f / .3f);
    EXPECT_FLOAT_EQ(a.input[design - channels], .04f / .3f);
    a.reset();
    Driver clean(net, p, true, true, 200);
    EXPECT_EQ(a.update(observed(0)), clean.update(observed(0)));
    EXPECT_EQ(a.input, clean.input);
    EXPECT_NE(initial, MotorCommand{});
}
TEST(Student, RestFeedbackIsCausalAndSymmetric) {
    Params p;
    p.pitch = .0025;
    p.rate.motor = 1000;
    Policy net;
    Driver driver(net, p, false, true, 200), plain(net, p, false, true, 200);
    driver.rest = RestFeedback::quiet();
    auto frame = [](Us t) {
        auto o = observed(t);
        o.ball.axis_valid = {true, true};
        o.ball.axis_measurement.fill(Stamp{t, t, true});
        o.ball.xy = o.ball.corrected_xy = {.001, -.002};
        o.ball.velocity = {-.01, .01};
        return o;
    };
    for (Us t = 0; t <= 1000000; t += 1000) {
        driver.update(frame(t));
        plain.update(frame(t));
        if (t == 495000)
            EXPECT_NEAR(driver.input[19], .625 * plain.input[19], 1e-7);
    }
    EXPECT_FLOAT_EQ(driver.input[19], .25f * plain.input[19]);
    EXPECT_FLOAT_EQ(driver.input[channels + 22], .20f * plain.input[channels + 22]);
    EXPECT_FLOAT_EQ(driver.input[memory + 13], .25f * plain.input[memory + 13]);
    auto x = reflect(plain.input);
    auto o = frame(1000000);
    o.ball.xy[1] *= -1;
    o.ball.velocity[1] *= -1;
    driver.rest.apply(x, o, p.pitch, .005);
    EXPECT_EQ(x, reflect(driver.input));
    // Every release must expose the original history, including both optical EMAs.
    for (Us t = 1001000; t <= 1005000; t += 1000) {
        auto start = frame(t);
        start.reference.yaw_radps = -.3;
        driver.update(start);
        plain.update(start);
        if (t < 1005000)
            EXPECT_NE(driver.input, plain.input);
    }
    EXPECT_EQ(driver.input, plain.input);
    EXPECT_EQ(driver.rest.settled, 0.);
    for (int k = 0; k < 4; k++) {
        driver.rest.settled = 1;
        auto input = plain.input;
        auto alarm = frame(1005000);
        if (k == 0)
            input[design - channels + 25] = 0;
        if (k == 1)
            alarm.ball.xy[1] = .011;
        if (k == 2)
            alarm.ball.velocity[0] = -.12;
        if (k == 3)
            alarm.forward_mps = .06;
        const auto before = input;
        driver.rest.apply(input, alarm, p.pitch, .005);
        EXPECT_EQ(input, before);
        EXPECT_EQ(driver.rest.settled, 0.);
    }
    driver.rest.settled = 1;
    driver.reset();
    EXPECT_EQ(driver.rest.settled, 0.);
    EXPECT_EQ(driver.rest.position, .25f);
}
} // namespace
