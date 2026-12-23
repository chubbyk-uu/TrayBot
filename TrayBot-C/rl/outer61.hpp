#pragma once
#include "outer.hpp"
namespace traybot::rl::v61 {
using outer::Action;
constexpr int inputs = 104, hidden = 128;
using Input = std::array<float, inputs>;
inline Input reflect(Input x) {
    high::Input frame{};
    std::copy_n(x.begin(), 48, frame.begin());
    frame = high::reflectHigh(frame);
    std::copy(frame.begin(), frame.end(), x.begin());
    for (int i : {48, 51, 53, 55, 57, 59, 61, 63, 68, 70})
        x[i] *= -1;
    for (int k = 72; k < inputs; k += 8)
        for (int i : {1, 3, 6, 7})
            x[k + i] *= -1;
    return x;
}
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
        auto a = predict(x), b = predict(reflect(x));
        for (int j = 0; j < 4; j++)
            a[j] = .5f * (a[j] + (j % 2 ? -b[j] : b[j]));
        return a;
    }
    Action apply(const Input &x, Action latent) const {
        for (auto &v : latent)
            v *= x[71];
        for (int j = 0; j < 2; j++)
            latent[j + 2] += weights[size - 2] * x[19 + j] + weights[size - 1] * x[21 + j];
        for (auto &v : latent)
            v = std::tanh(v);
        return latent;
    }
};

struct Driver final : OuterServo {
    const Policy &net;
    const int period;
    const bool density;
    high::Signals signals;
    Input x{};
    Action noise{}, mu{}, raw{}, action{};
    OuterMove pending{}, active{};
    double inference{}, heading{};
    std::array<std::array<float, 8>, 16> history{};
    int cursor{};
    Driver(const Params &p, Stage stage, MpcSettings m, const Policy &policy, int hz, bool linear)
        : OuterServo(p, stage, m), net(policy), period(1000000 / hz), density(linear) {}
    void reset(const Reset &meta) noexcept override {
        OuterServo::reset(meta);
        signals = {};
        pending = active = {};
        x = {};
        noise = mu = raw = action = {};
        inference = heading = 0;
        history = {};
        cursor = 0;
    }
    MotorCommand update(const Observation &o, Due due) noexcept override {
        if (due.imu_encoder)
            signals.sense(o, p.r);
        inference = 0;
        return Classical::update(o, due);
    }
    OuterMove propose(const Observation &o, MotionCommand ref, double baseA) noexcept override {
        const bool valid = o.ball.axis_valid[0] && o.ball.axis_valid[1] && !info.limited;
        const auto prior = active;
        if (o.now_us >= 10000 && (o.now_us - 10000) % period == 0)
            active = pending;
        // All memory advances on the shared 10 ms clock, even between decisions.
        heading = clip(heading + .01 * (o.yaw_radps - ref.yaw_radps), .25);
        auto frame = signals.features(o, p, density, {});
        frame[36] = float(baseA / 2);
        frame[37] = float(clip((ref.forward_mps - o.forward_mps) / .2, 4.));
        frame[38] = float(clip((ref.yaw_radps - o.yaw_radps) / .3, 4.));
        if (o.now_us % period == 0) {
            std::copy(frame.begin(), frame.end(), x.begin());
            const std::array state{
                bank / .15,         loadTorque / (p.loadLimit() + 1.), extraAccel / 1.3,
                heading / .25,      tracking.correction[0] / .16,      tracking.correction[1] / .16,
                tracking.lastA / 2, tracking.lastYawRate / 2};
            for (int j = 0; j < 8; j++)
                x[48 + j] = float(clip(state[j], 4.));
            for (int j = 0; j < 4; j++) {
                x[56 + j] = float(prior.delta[j] / outer::caps[j]);
                x[60 + j] = float(active.delta[j] / outer::caps[j]);
            }
            x[64] = prior.valid;
            x[65] = active.valid;
            x[66] = o.now_us < loadUntil;
            x[67] = float(profile.back() / 3);
            x[68] = float(yawIntegral / .35);
            x[69] = float(clip((info.demandV - tracking.command.forward_mps) / .1, 4.));
            x[70] = float(clip((info.demandYaw - tracking.command.yaw_radps) / .1, 4.));
            // Only the learned increment fades near equilibrium. Keep the frozen
            // ball feedback, shaping, tracking and all actuator limits unchanged.
            auto sq = [](double v) { return v * v; };
            x[71] = float(std::min(1., sq(ref.forward_mps / .25) + sq(ref.yaw_radps / .25) +
                                           sq(o.forward_mps / .25) + sq(o.yaw_radps / .25) +
                                           sq(o.pitch_rate / .5) + sq(o.ball.xy[0] / .05) +
                                           sq(o.ball.xy[1] / .05)));
            int col = 72;
            for (int lag : {2, 5, 10, 16}) {
                const auto &f = history[(cursor + 16 - lag) % 16];
                std::copy(f.begin(), f.end(), x.begin() + col);
                col += 8;
            }
            const auto start = std::chrono::steady_clock::now();
            mu = net.mean(x);
            for (int j = 0; j < 4; j++)
                raw[j] = mu[j] + noise[j];
            action = net.apply(x, raw);
            for (int j = 0; j < 4; j++)
                pending.delta[j] = outer::caps[j] * action[j];
            pending.valid = valid;
            inference =
                std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start)
                    .count();
        }
        history[cursor] = {frame[19], frame[20], frame[21], frame[22],
                           frame[0],  frame[37], frame[38], frame[32]};
        cursor = (cursor + 1) % 16;
        auto result = active;
        if (!valid)
            result.valid = false;
        return result;
    }
};
} // namespace traybot::rl::v61
