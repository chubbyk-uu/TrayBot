#pragma once
#include "v75e.hpp"

namespace traybot::v75f {
using v7::Four;
constexpr int projectionSize = 256 * 8;
constexpr int settings = 3; // lower endpoint, upper endpoint, F2 correction scale (0 selects F1)

// One state per vehicle. These inputs are the current arrived IMU readings,
// sampled on the 20 ms decision clock. No road, time-of-impact or contact labels.
struct Fusion {
    struct Envelope {
        int hold{};
        double gain{};
        double update(bool trigger, double release) {
            if (trigger)
                hold = 20;
            if (hold) {
                gain = 1.;
                --hold;
            } else
                gain = std::max(0., gain - release);
            return gain;
        }
    } lateral, bounce;
    double turn{};
    Eigen::Vector4f drive = Eigen::Vector4f::Zero();
    double advance(const v72::Input &x, const float *config, bool anticipate) {
        if (config[2] == 0) {
            const bool shock = std::abs(x[23]) > .5 || std::abs(x[24]) > .5;
            return std::lerp(double(config[0]), double(config[1]), lateral.update(shock, .05));
        }
        // x[2] is relative to the shaped command. Use both speed estimates
        // so a slipping wheel cannot instantly turn recovery off.
        const double command = 3. * x[27];
        const double speed = std::max(std::abs(command), std::abs(command + x[2]));
        const double rollRate = std::abs(x[23]), yawError = .4 * std::abs(x[161]);
        const double risk = speed * std::max(rollRate, .5 * yawError);
        const bool symmetric = std::abs(x[22]) < .05 && rollRate < .1 && yawError < .12;
        const double side = lateral.update(risk > 1.5, .05);
        const double heave = bounce.update(symmetric && std::abs(x[24]) > .5, .1);
        // Requested yaw and its derivative come from the shaped reference.
        // Transfer to E for aggressive commanded turns. Only an observed
        // disturbance may increase the correction above E's original action.
        if (anticipate) {
            const bool rapid = std::abs(x[53]) > 1.5 || std::abs(x[28]) > .85;
            turn = rapid ? 1. : std::max(0., turn - .025);
        }
        const double impact = std::max(side, heave) * std::clamp(double(config[2]), 0., 2.);
        return std::lerp(double(config[0]), double(config[1]), std::max(turn, impact));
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
            last[i] = clip(std::lerp(std::tanh(.5 * double(drive[i])), recovery[i], alpha), 1.);
        return v73::fromNormalized(rate, last);
    }
};
} // namespace traybot::v75f
