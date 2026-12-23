#pragma once
#include "tb/experiment.hpp"
#include "v7.hpp"

namespace traybot::v72 {
using v7::Four;
constexpr int dim = v7::dim + 4;
using Input = std::array<float, dim>;

// Never alter the sample shared with the estimator. Acceleration before
// the first integration and absent lagged frames have no history yet.
inline Input encode(const v7::Memory &mem, const v7::Input &base, const Observation &o) {
    Input x{};
    std::copy(base.begin(), base.end(), x.begin());
    int count = 0;
    for (int lag : {0, 1, 2, 4, 7, 10}) {
        auto f = x.begin() + count++ * v7::width;
        if (mem.n <= lag)
            std::fill_n(f, v7::width, 0.f);
        else if (mem.n == lag + 1)
            f[24] = 0;
    }
    x[153] = o.reference.yaw_radps;
    // Center normal, fresh telemetry at zero. Never simulate a valid scan.
    x[154] = .1f * (1 - x[154]);
    x[155] = .1f * (1 - x[155]);
    x[156] = o.ball.last_measurement.valid ? x[156] - .1f : 0.f;
    x[158] *= .25f;
    x[159] *= .25f;
    x[160] = clip((o.reference.forward_mps - o.forward_mps) / .4, 5.);
    x[161] = clip((o.reference.yaw_radps - o.yaw_radps) / .4, 5.);
    x[162] = (10 - std::min(10, mem.n - 1)) * .01f; // missing history in 20 ms ticks, scaled
    x[163] = o.ball.last_measurement.valid ? 0.f : .1f;
    return x;
}
inline Input mirror(Input x, bool incremental = false) {
    v7::Input head{};
    std::copy_n(x.begin(), v7::dim, head.begin());
    head = v7::mirror(head);
    std::copy(head.begin(), head.end(), x.begin());
    if (incremental) {
        for (int k = 0; k < 150; k += v7::width) {
            std::swap(x[k + 18], x[k + 19]);
            x[k + 19] *= -1;
        }
    }
    x[161] *= -1;
    return x;
}
inline Eigen::Vector4f mean(const v7::Net &net, const Input &x, bool incremental = false) {
    auto a = net.predict<dim>(x), b = net.predict<dim>(mirror(x, incremental));
    b[1] *= -1;
    b[3] *= -1;
    return .5f * (a + b);
}
inline Four target(Four raw, Four &last) {
    auto common = raw[0], diff = raw[1];
    raw[0] = common - diff;
    raw[1] = common + diff;
    for (int j = 0; j < 4; j++) {
        last[j] = std::tanh(.5 * raw[j]);
        raw[j] = last[j] * (j < 2 ? 36. : .48);
    }
    return raw;
}
inline double tiltRate2(const Frame &f) {
    // qvel[3:6] is expressed in the free body's local frame. Project
    // onto world horizontal at the same (post-step) instant.
    auto &q = f.qpos;
    const double wx = f.qvel[3], wy = f.qvel[4], wz = f.qvel[5];
    const double vertical = 2 * (q[4] * q[6] - q[3] * q[5]) * wx + 2 * (q[5] * q[6] + q[3] * q[4]) * wy +
                            (1 - 2 * (q[4] * q[4] + q[5] * q[5])) * wz;
    return std::max(0., wx * wx + wy * wy + wz * wz - vertical * vertical);
}
} // namespace traybot::v72
