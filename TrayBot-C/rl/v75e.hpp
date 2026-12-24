#pragma once
#include "v75.hpp"

namespace traybot::v75e {
constexpr int in = v72::dim + 8;
constexpr int parameters = (in + 1) * 128 + 129 * 64 + 65 * 4;
using v7::Four;
inline Eigen::Vector4f branch(const float *w, const v72::Input &x, const std::array<float, 8> &z,
                              bool mirror) {
    Eigen::Vector<float, in> a;
    a.head<v72::dim>() = Eigen::Map<const Eigen::Vector<float, v72::dim>>(x.data());
    a.tail<8>() = Eigen::Map<const Eigen::Vector<float, 8>>(z.data());
    if (mirror)
        for (int j : {2, 3, 5, 6, 7})
            a[v72::dim + j] *= -1;
    auto h = v7::layer<128>(w, a);
    auto y = v7::layer<64>(w, h);
    return v7::layer<4>(w, y);
}

inline Eigen::Vector4f residual(const v7::Net &net, const v72::Input &x, const std::array<float, 8> &z) {
    auto w = net.weights + net.size() + 256 * (v72::dim - v7::dim);
    auto a = branch(w, x, z, false);
    auto b = branch(w, v72::mirror(x, true), z, true);
    b[1] *= -1;
    b[3] *= -1;
    const float v = x[27] * 15.f, yaw = x[28] * 5.f;
    const float gain = 1.f - std::exp(-v * v - yaw * yaw);
    return (.5f * gain) * (a + b);
}

// PPO samples a Gaussian residual in latent coordinates. Keep its likelihood
// there. Only after sampling do we convert to physical targets and clamp.
inline Four combine(const Eigen::Vector4f &base, const Four &delta, const Vec2 &rate, Four &last) {
    for (int j = 0; j < 4; ++j)
        last[j] = clip(std::tanh(.5 * base[j]) + .5 * delta[j], 1.);
    return v73::fromNormalized(rate, last);
}
} // namespace traybot::v75e
