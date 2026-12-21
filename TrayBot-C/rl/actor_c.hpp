#pragma once
#include "actor.hpp"
#include "tb/core.hpp"

namespace traybot::rl::c {
constexpr int frames = 6, channels = width + 12, count = frames * channels;
constexpr std::array swaps{7, 26, 36, 40, 44};
constexpr std::array extraOdd{39, 43, 47};
using Window = std::array<float, count>;

inline double roll(const std::array<double, 4> &q) {
    return std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
}

// No plant state or score enters this function. Reuse the legacy feature scales,
// but replace the quaternion component before moving the new frame into history.
inline void append(Window &x, const Params &p, const Observation &o, MotorCommand base,
                   Action previous) {
    Features tmp{};
    observe(tmp, o);
    std::move(x.begin() + channels, x.end(), x.begin());
    auto dst = x.end() - channels;
    std::copy(tmp.end() - width, tmp.end(), dst);
    dst[32] = float(std::clamp(roll(o.world_from_body) / .15, -4., 4.));
    const auto &s = o.sensors;
    auto clipped = values(
        applyLimits(p, base, {s.wheels.rate[0], s.wheels.rate[1], s.gimbal.rate[0], s.gimbal.rate[1]}));
    for (int i = 0; i < 4; ++i) {
        double u = values(base)[i], limit = i < 2 ? p.wheel.limit : p.gimbal.limit;
        dst[36 + i] = float(std::clamp(u / limit, -4., 4.));
        dst[40 + i] = float(std::clamp((u - clipped[i]) / limit, -4., 4.));
        dst[44 + i] = previous[i] / (i < 2 ? 2.f : .5f);
    }
    for (int i = 0; i < channels; ++i)
        if (!std::isfinite(dst[i]))
            throw std::runtime_error("invalid policy input");
}

inline Window reflectC(Window x) {
    for (int i = 0; i < count; i += channels) {
        for (int j : odd)
            x[i + j] *= -1;
        for (int j : extraOdd)
            x[i + j] *= -1;
        for (int j : swaps)
            std::swap(x[i + j], x[i + j + 1]);
    }
    return x;
}

// Continuous, symmetric attenuation near steady motion. Squared normalized
// velocity error, body rotation, vertical acceleration and estimated ball offset.
inline float activity(const Window &x) {
    float e = 0;
    for (int i = 0; i < count; i += channels) {
        auto sq = [](float v) { return v * v; };
        e = std::max(e, sq(3 * x[i + 5]) + sq(6 * x[i + 1]) + sq(6 * x[i + 2]) + sq(2 * x[i + 15]) +
                            sq(x[i + 19]) + sq(x[i + 20]));
    }
    return e / (1 + e);
}
// Predict one 10 ms increment from the preceding four increments. Use only
// the actor's causal, clipped features. Mirrors exchange wheels and flip roll.
inline float innovation(const Window &x, double radius) {
    auto error = [&](int j) {
        const auto *last = x.data() + count - channels;
        return std::abs(last[j] - last[j - channels] - .25f * (last[j - channels] - x[j]));
    };
    double wheel = std::max(error(7), error(8)) * (24 * radius / .015);
    double body = std::max(error(1), error(2)) * (3. / .030);
    double t = std::clamp((std::max(wheel, body) - 1.) / 3., 0., 1.);
    return float(t * t * (3 - 2 * t));
}

struct Policy {
    static constexpr int hidden = 128,
                         size = (count + 1) * hidden + (hidden + 1) * hidden + (hidden + 1) * 4;
    std::array<float, size> weights{};
    Action predict(const Window &x) const {
        const float *ptr = weights.data();
        Eigen::Vector<float, count> v = Eigen::Map<const Eigen::Vector<float, count>>(x.data());
        auto h = Actor::linear<hidden>(ptr, v);
        h = h.array().tanh();
        auto z = Actor::linear<hidden>(ptr, h);
        z = z.array().tanh();
        auto y = Actor::linear<4>(ptr, z);
        return {y[0], y[1], y[2], y[3]};
    }
    Action mean(const Window &x) const {
        auto a = predict(x), b = predict(reflectC(x));
        return {.5f * (a[0] + b[1]), .5f * (a[1] + b[0]), .5f * (a[2] + b[2]), .5f * (a[3] - b[3])};
    }
};
} // namespace traybot::rl::c
