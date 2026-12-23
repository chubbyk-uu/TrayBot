#pragma once
#include "high.hpp"
#include <chrono>
namespace traybot::rl::outer {
using high::hidden;
using high::Input;
using high::inputs;
using Action = std::array<float, 4>;
constexpr std::array<double, 4> caps{.35, .08, .16, .16};
struct Policy {
    static constexpr int size = (inputs + 1) * hidden + (hidden + 1) * hidden + (hidden + 1) * 4 + 2;
    std::array<float, size> weights{};
    Action predict(const Input &x) const {
        const float *ptr = weights.data();
        Eigen::Vector<float, inputs> v = Eigen::Map<const Eigen::Vector<float, inputs>>(x.data());
        auto h = Actor::linear<hidden>(ptr, v);
        h = h.array().tanh();
        auto z = Actor::linear<hidden>(ptr, h);
        z = z.array().tanh();
        auto y = Actor::linear<4>(ptr, z);
        return {y[0], y[1], y[2], y[3]};
    }
    Action mean(const Input &x) const {
        auto a = predict(x), b = predict(high::reflectHigh(x));
        for (int j = 0; j < 4; j++)
            a[j] = .5f * (a[j] + (j % 2 ? -b[j] : b[j]));
        // Shared trainable skip, initialized at zero even in the ball channels.
        for (int j = 0; j < 2; j++)
            a[2 + j] += weights[size - 2] * x[19 + j] + weights[size - 1] * x[21 + j];
        return a;
    }
};
struct Driver final : OuterServo {
    const Policy *net;
    const int period;
    const bool density;
    high::Signals signals;
    Input x{};
    Action noise{}, mu{}, raw{};
    OuterMove pending{}, held{}, teacher{};
    double inference{};
    Driver(const Params &p, Stage stage, MpcSettings m, const Policy *model, int hz, bool linear)
        : OuterServo(p, stage, m), net(model), period(1000000 / hz), density(linear) {}
    void reset(const Reset &meta) noexcept override {
        OuterServo::reset(meta);
        signals = {};
        pending = held = teacher = {};
        x = {};
        noise = mu = raw = {};
        inference = 0;
    }
    MotorCommand update(const Observation &o, Due due) noexcept override {
        if (due.imu_encoder)
            signals.sense(o, p.r);
        inference = 0;
        return Classical::update(o, due);
    }
    OuterMove propose(const Observation &o, MotionCommand ref, double baseA) noexcept override {
        const bool valid = o.ball.axis_valid[0] && o.ball.axis_valid[1] && !info.limited;
        // Deliver the previous decision first, including when sampling at 100 Hz.
        if (o.now_us >= 10000 && (o.now_us - 10000) % period == 0)
            held = net ? pending : teacher;
        if (o.now_us % period == 0) {
            x = signals.features(o, p, density, {});
            x[36] = float(baseA / 2);
            x[37] = float(clip((ref.forward_mps - o.forward_mps) / .2, 4.));
            x[38] = float(clip((ref.yaw_radps - o.yaw_radps) / .3, 4.));
            if (net) {
                const auto before = std::chrono::steady_clock::now();
                mu = net->mean(x);
                for (int j = 0; j < 4; j++) {
                    raw[j] = mu[j] + noise[j];
                    pending.delta[j] = caps[j] * std::tanh(raw[j]);
                }
                pending.valid = valid;
                inference =
                    std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - before)
                        .count();
            }
        }
        auto result = held;
        if (net && !valid)
            result.valid = false;
        return result;
    }
};
} // namespace traybot::rl::outer
