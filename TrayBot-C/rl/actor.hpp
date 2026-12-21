#pragma once
#include "control.hpp"
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace traybot::rl {
constexpr Us period = 5000;
constexpr int history = 4, width = 36, inputs = history * width;
using Features = std::array<float, inputs>;
using Action = std::array<float, 4>;
constexpr Action limits{.8f, .8f, .24f, .24f};
constexpr float blend = .35f;

// Reflect in the vehicle's longitudinal plane. Accelerations are polar vectors,
// angular rates are axial vectors. Left and right wheel channels exchange places.
constexpr std::array odd{2, 4, 6, 10, 12, 14, 17, 20, 22, 29, 30, 32, 33, 35};
inline Features reflect(Features x) {
    for (int i = 0; i < inputs; i += width) {
        for (int j : odd)
            x[i + j] = -x[i + j];
        std::swap(x[i + 7], x[i + 8]);
        std::swap(x[i + 26], x[i + 27]);
    }
    return x;
}

// No model, scenario, world state or reward is available at this boundary.
inline void observe(Features &x, const Observation &o) {
    const auto &s = o.sensors;
    const auto &b = o.ball;
    const auto &a = o.previous_applied;
    const bool fresh = b.last_measurement.usable(o.now_us);
    const double age = fresh ? (o.now_us - b.last_measurement.sample_us) / 20000. : 4.;
    const std::array frame{o.pitch_rad / .3,
                           o.pitch_rate / 3,
                           s.body.gyro[0] / 3,
                           o.forward_mps / 3,
                           o.yaw_radps / 2,
                           (o.forward_mps - o.reference.forward_mps) / .5,
                           (o.yaw_radps - o.reference.yaw_radps) / .6,
                           s.wheels.rate[0] / 24,
                           s.wheels.rate[1] / 24,
                           s.gimbal.angle[0] / .35,
                           s.gimbal.angle[1] / .35,
                           s.gimbal.rate[0] / 5,
                           s.gimbal.rate[1] / 5,
                           s.body.specific_force[0] / 12,
                           s.body.specific_force[1] / 12,
                           (s.body.specific_force[2] - 9.81) / 12,
                           s.tray.specific_force[0] / 12,
                           s.tray.specific_force[1] / 12,
                           (s.tray.specific_force[2] - 9.81) / 12,
                           b.xy[0] / .05,
                           b.xy[1] / .05,
                           b.velocity[0] / .4,
                           b.velocity[1] / .4,
                           age,
                           double(fresh && b.axis_valid[0]),
                           double(fresh && b.axis_valid[1]),
                           a.left / 8,
                           a.right / 8,
                           a.pitch / 4,
                           a.roll / 4,
                           s.tray.gyro[0] / 3,
                           s.tray.gyro[1] / 3,
                           o.world_from_body[1] / .15,
                           s.tray.gyro[2] / 3,
                           o.reference.forward_mps / 3,
                           o.reference.yaw_radps};
    static_assert(frame.size() == width);
    std::move(x.begin() + width, x.end(), x.begin());
    for (int i = 0; i < width; ++i) {
        if (!std::isfinite(frame[i]))
            throw std::runtime_error("non-finite observation");
        x[inputs - width + i] = float(std::clamp(frame[i], -4., 4.));
    }
}

// torch.nn.Linear stores output rows, then the bias. No heap work during inference.
struct Actor {
    bool mirror{};
    bool rateWeighted{};
    static constexpr int hidden = 64, latent = 32;
    static constexpr int size = (inputs + 1) * hidden + (hidden + 1) * latent + (latent + 1) * 4;
    std::array<float, size> weights{};
    template <int Out, int In>
    static Eigen::Vector<float, Out> linear(const float *&p, const Eigen::Vector<float, In> &x) {
        Eigen::Map<const Eigen::Matrix<float, Out, In, Eigen::RowMajor>> matrix(p);
        p += In * Out;
        Eigen::Map<const Eigen::Vector<float, Out>> bias(p);
        p += Out;
        return matrix * x + bias;
    }
    Action predict(const Features &x) const {
        const auto *p = weights.data();
        Eigen::Vector<float, inputs> features = Eigen::Map<const Eigen::Vector<float, inputs>>(x.data());
        auto h = linear<hidden>(p, features);
        h = h.array().tanh();
        auto z = linear<latent>(p, h);
        z = z.array().tanh();
        auto y = linear<4>(p, z);
        return {y[0], y[1], y[2], y[3]};
    }
    Action mean(const Features &x) const {
        auto a = predict(x);
        if (!mirror)
            return a;
        auto b = predict(reflect(x));
        return {.5f * (a[0] + b[1]), .5f * (a[1] + b[0]), .5f * (a[2] + b[2]), .5f * (a[3] - b[3])};
    }
    // The steady lean for acceleration a is atan(a/g). At a=0 its rate
    // under nominal jerk is jerk/g. Only attenuate the extra wheel torque.
    float wheelGain(const Observation &o, double nominalRate) const {
        if (!rateWeighted)
            return 1.f;
        const auto &w = o.sensors.body.gyro;
        double scale = nominalRate * nominalRate;
        return float(scale / (scale + w[0] * w[0] + w[1] * w[1]));
    }
};

inline MotorCommand add(MotorCommand u, const Action &delta) {
    return {u.left + delta[0], u.right + delta[1], u.pitch + delta[2], u.roll + delta[3]};
}
} // namespace traybot::rl
