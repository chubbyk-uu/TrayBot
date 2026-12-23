#pragma once
#include "tb/core.hpp"
#include <Eigen/Core>
#include <algorithm>
namespace traybot::v7 {
using Four = std::array<double, 4>;
struct Servo {
    double kv, wn, zeta;
    Four target(const Params &p, MotionCommand ref, Four delta) const {
        delta[0] += (ref.forward_mps - .5 * p.track * ref.yaw_radps) / p.r;
        delta[1] += (ref.forward_mps + .5 * p.track * ref.yaw_radps) / p.r;
        return delta;
    }
    MotorCommand apply(const Params &p, const Encoders &wheels, const Encoders &gim, Four goal) const {
        Four u{};
        for (int j = 0; j < 2; ++j) {
            u[j] = kv * (goal[j] - wheels.rate[j]);
            double I = p.jointI[j] + p.gimbal.armature;
            u[j + 2] = I * wn * (wn * (goal[j + 2] - gim.angle[j]) - 2 * zeta * gim.rate[j]);
        }
        return motorsOf(u);
    }
};
constexpr int width = 22, dim = width * 6 + 8, priv = 12;
using Input = std::array<float, dim>;
using FrameData = std::array<float, width>;
inline Input mirror(Input x) {
    for (int j = 0; j < width * 6; j += width) {
        std::swap(x[j + 4], x[j + 5]);
        std::swap(x[j + 18], x[j + 19]);
        for (int k : {3, 7, 9, 11, 13, 15, 17, 21})
            x[j + k] = -x[j + k];
    }
    x[dim - 7] *= -1;
    x[dim - 5] *= -1;
    return x;
}
struct Memory {
    Four last{};
    std::array<FrameData, 11> frames{};
    int n{}, quiet{};
    double origin{}, heading{};
    bool parked{};
    Input sense(const Params &p, const Observation &o) {
        const auto &s = o.sensors;
        const auto &b = o.ball;
        const auto &g = s.gimbal;
        const auto &w = s.wheels;
        double dist = (w.angle[0] + w.angle[1]) * .5 * p.r;
        const auto r = o.reference;
        if (!n)
            origin = dist;
        if (r.forward_mps || r.yaw_radps) {
            parked = false;
            quiet = 0;
        } else if (!parked) {
            quiet = std::abs(o.forward_mps) < .02 && std::abs(o.yaw_radps) < .03 &&
                            std::abs(o.pitch_rate) < .04
                        ? quiet + 1
                        : 0;
            if (quiet >= 10) {
                parked = true;
                origin = dist;
            }
        }
        if (n)
            heading = clip(heading + .02 * (o.yaw_radps - r.yaw_radps), .35);
        auto &f = frames[n % 11];
        int i = 0;
        auto put = [&](double v) { f[i++] = float(std::abs(v) < 1.e-30 ? 0 : clip(v, 5.)); };
        put(o.pitch_rad / .08);
        put(o.pitch_rate / .6);
        put(o.forward_mps / .6);
        put(o.yaw_radps / 1.);
        for (auto v : w.rate)
            put(v / 8);
        for (auto v : g.angle)
            put(v / .15);
        for (auto v : g.rate)
            put(v / 3);
        for (auto v : b.xy)
            put(v / .035);
        for (auto v : b.velocity)
            put(v / .35);
        put(s.body.specific_force[0] / 8);
        put(s.body.specific_force[1] / 8);
        put(s.tray.gyro[1]);
        put(s.tray.gyro[0]);
        for (auto v : last)
            put(v);
        Input x{};
        i = 0;
        for (int lag : {0, 1, 2, 4, 7, 10}) {
            const auto &prev = frames[std::max(0, n - lag) % 11];
            std::copy(prev.begin(), prev.end(), x.begin() + i);
            i += width;
        }
        x[i++] = clip((dist - origin) / .15, 4.);
        x[i++] = heading / .35;
        x[i++] = r.forward_mps / 3;
        x[i++] = r.yaw_radps / 2;
        x[i++] = b.axis_valid[0];
        x[i++] = b.axis_valid[1];
        x[i++] = b.last_measurement.valid
                     ? clip(seconds(o.now_us - b.last_measurement.sample_us) / .05, 2.)
                     : 2;
        x[i++] = (p.H - .83) / .2;
        ++n;
        for (auto &v : x)
            if (std::abs(v) < 1e-30f)
                v = 0;
        return x;
    }
};
template <int out, int in>
inline Eigen::Vector<float, out> layer(const float *&ptr, const Eigen::Vector<float, in> &x) {
    Eigen::Map<const Eigen::Matrix<float, out, in, Eigen::RowMajor>> m(ptr);
    ptr += in * out;
    Eigen::Map<const Eigen::Vector<float, out>> b(ptr);
    ptr += out;
    Eigen::Vector<float, out> y = m * x + b;
    if constexpr (out != 4)
        y = (y.array() < 0.f).select(y.array().min(0.f).exp() - 1.f, y.array());
    return y;
}
struct Net {
    const float *weights;
    bool deep;
    int size() const { return (dim + 1) * 256 + (deep ? 257 * 256 : 0) + 257 * 128 + 129 * 4; }
    Eigen::Vector4f run(const Input &x) const {
        auto ptr = weights;
        Eigen::Vector<float, dim> a = Eigen::Map<const Eigen::Vector<float, dim>>(x.data());
        auto h = layer<256>(ptr, a);
        if (deep)
            h = layer<256>(ptr, h);
        return layer<4>(ptr, layer<128>(ptr, h));
    }
    Eigen::Vector4f mean(const Input &x) const {
        auto a = run(x), b = run(mirror(x));
        std::swap(b[0], b[1]);
        b[3] *= -1;
        return (a + b) * .5f;
    }
};
} // namespace traybot::v7
