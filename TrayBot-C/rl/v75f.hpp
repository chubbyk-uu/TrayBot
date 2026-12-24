#pragma once
#include "v75e.hpp"

namespace traybot::v75f {
using v7::Four;
constexpr int projectionSize = 256 * 8;
constexpr int settings = 2;
constexpr int flags = v75::fusion;

// One state per vehicle. These inputs are the current arrived IMU readings,
// sampled on the 20 ms decision clock. No road, time-of-impact or contact labels.
struct Fusion {
    int hold{};
    double gain{};
    Eigen::Vector4f drive = Eigen::Vector4f::Zero();
    double advance(const v72::Input &x, const float *config) {
        const bool shock = std::abs(x[23]) > .5 || std::abs(x[24]) > .5;
        if (shock)
            hold = 20;
        if (hold) {
            gain = 1.;
            --hold;
        } else
            gain = std::max(0., gain - .05);
        // The two endpoints allow exact replay of either frozen strategy.
        return std::lerp(double(config[0]), double(config[1]), gain);
    }

    double alpha{};
    Four target(const Eigen::Vector4f &base, const Four &delta, const Vec2 &rate, Four &last) const {
        if (alpha == 0.)
            return v73::target(delta, rate, last);
        if (alpha == 1.)
            return v75e::combine(base, delta, rate, last);
        Four recovery;
        v75e::combine(base, delta, rate, recovery);
        for (int i = 0; i < 4; ++i)
            last[i] = std::lerp(std::tanh(.5 * double(drive[i])), recovery[i], alpha);
        return v73::fromNormalized(rate, last);
    }
};
} // namespace traybot::v75f
