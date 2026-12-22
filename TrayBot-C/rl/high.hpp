#pragma once
#include "actor_c.hpp"
#include "tb/mpc.hpp"

namespace traybot::rl::high {
constexpr int inputs = 48, hidden = 64;
using Input = std::array<float, inputs>;
using Vector = std::array<float, 3>;
using Preference = MpcBias::Values;

inline Input reflectHigh(Input x) {
    for (int i : odd)
        x[i] *= -1;
    for (int i : {38, 40, 42, 46})
        x[i] *= -1;
    for (int i : {7, 26})
        std::swap(x[i], x[i + 1]);
    return x;
}
struct Policy {
    static constexpr int size = (inputs + 1) * hidden + (hidden + 1) * hidden + (hidden + 1) * 3;
    std::array<float, size> weights{};
    Vector predict(const Input &x) const {
        const float *ptr = weights.data();
        Eigen::Vector<float, inputs> v = Eigen::Map<const Eigen::Vector<float, inputs>>(x.data());
        auto h = Actor::linear<hidden>(ptr, v);
        h = h.array().tanh();
        auto z = Actor::linear<hidden>(ptr, h);
        z = z.array().tanh();
        auto y = Actor::linear<3>(ptr, z);
        return {y[0], y[1], y[2]};
    }
    Vector mean(const Input &x) const {
        auto a = predict(x), b = predict(reflectHigh(x));
        return {.5f * (a[0] + b[0]), .5f * (a[1] + b[1]), .5f * (a[2] - b[2])};
    }
};

// Read only the 500 Hz causal observation. Remember short transients between decisions.
struct Signals {
    double pitchRate{}, rollRate{}, left{}, right{}, shock{}, common{}, lateral{};
    void sense(const Observation &o, double radius) {
        const auto &w = o.sensors.wheels.rate;
        const auto &g = o.sensors.body.gyro;
        const double l = radius * (w[0] - left), r = radius * (w[1] - right);
        const double dp = g[1] - pitchRate, dr = g[0] - rollRate;
        left = w[0];
        right = w[1];
        pitchRate = g[1];
        rollRate = g[0];
        if (o.now_us == 0)
            return;
        const double level =
            std::max({std::abs(l) / .012, std::abs(r) / .012, std::abs(dp) / .010, std::abs(dr) / .010});
        shock *= std::exp(-.002 / .12);
        if (level > shock) {
            shock = level;
            common = clip((l + r) / .12 + dp / .08, 1.);
            lateral = clip((r - l) / .12 + dr / .08, 1.);
        }
    }
    double gate() const { return std::clamp((shock - 1.) / 3., 0., 1.); }
    Input features(const Observation &o, const Params &p, bool density, Preference last) const {
        Input x{};
        Features tmp{};
        observe(tmp, o);
        std::copy_n(tmp.end() - width, width, x.begin());
        x[32] = float(c::roll(o.world_from_body));
        for (int i = 0; i < 3; i++)
            x[36 + i] = float(last[i] / MpcBias::maximum[i]);
        x[39] = float(common * gate());
        x[40] = float(lateral * gate());
        x[41] = float(gate());
        x[42] = float(clip(o.sensors.body.gyro[2], 4.));
        x[43] = float((p.H - .83) / .2);
        x[44] = float(density);
        x[45] = float(clip(x[5] * 4., 4.));
        x[46] = float(clip(x[6] * 4., 4.));
        x[47] = float(std::min(shock, 4.));
        return x;
    }
    Preference probe(const Observation &o) const {
        // A fixed signal for transport delay measurement only.
        const double m = gate();
        return {m * .25 * clip(-common + o.pitch_rate, 1.),
                m * .015 * clip(common + o.ball.xy[0] / .04, 1.),
                m * .015 * clip(lateral + o.ball.xy[1] / .04, 1.)};
    }
};
} // namespace traybot::rl::high
