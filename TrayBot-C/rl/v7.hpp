#pragma once
#include "tb/core.hpp"
#include <Eigen/Core>
#include <algorithm>
namespace traybot::v7 {
using Four = std::array<double, 4>;
struct Servo {
    double kv, wn, zeta;
    static Four target(Four raw, Four &last) {
        Four goal{};
        for (int j = 0; j < 4; ++j) {
            const double cap = j < 2 ? 36. : .48;
            last[j] = std::tanh(raw[j] * ((j < 2 ? 1.76 : .0308) / cap));
            goal[j] = cap * last[j];
        }
        return goal;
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
constexpr int width = 25, dim = width * 6 + 10, priv = 12;
using Input = std::array<float, dim>;
using FrameData = std::array<float, width>;
inline Input mirror(Input x) {
    for (int j = 0; j < width * 6; j += width) {
        std::swap(x[j + 4], x[j + 5]);
        std::swap(x[j + 18], x[j + 19]);
        for (int k : {3, 7, 9, 11, 13, 15, 17, 21, 22, 23})
            x[j + k] = -x[j + k];
    }
    x[dim - 9] *= -1;
    x[dim - 7] *= -1;
    return x;
}
struct Memory {
    Four last{};
    std::array<FrameData, 11> frames{};
    int n{}, quiet{};
    double origin{}, heading{};
    bool parked{};
    Input sense(const Params &p, const Observation &o, bool density = false, bool legacy = false,
                bool incremental = false) {
        const auto &s = o.sensors;
        const auto &b = o.ball;
        const auto &g = s.gimbal;
        const auto &w = s.wheels;
        double dist = (w.angle[0] + w.angle[1]) * .5 * p.r;
        const auto r = o.reference;
        if (!n || (!legacy && (!parked || r.forward_mps || r.yaw_radps)))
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
        put(o.pitch_rad / (incremental ? .15 : .08));
        put(o.pitch_rate / (incremental ? 1. : .6));
        put(legacy ? o.forward_mps / .6 : o.forward_mps);
        put(o.yaw_radps / 1.);
        for (auto v : w.rate)
            put(v / (incremental ? 10. : 8.));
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
        const auto &q = o.world_from_body;
        put(std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) / .15);
        put(s.body.gyro[0]);
        put((s.body.specific_force[2] - p.g) / 10);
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
        x[i++] = density;
        x[i++] = parked;
        ++n;
        for (auto &v : x)
            if (std::abs(v) < 1e-30f)
                v = 0;
        return x;
    }
};
template <int out, int in>
inline Eigen::Vector<float, out> layer(const float *&ptr, const Eigen::Vector<float, in> &x,
                                       const Eigen::Vector<float, out> *extra = nullptr) {
    Eigen::Map<const Eigen::Matrix<float, out, in, Eigen::RowMajor>> m(ptr);
    ptr += in * out;
    Eigen::Map<const Eigen::Vector<float, out>> b(ptr);
    ptr += out;
    Eigen::Vector<float, out> y = m * x + b;
    if (extra)
        y += *extra;
    if constexpr (out != 4)
        y = (y.array() < 0.f).select(y.array().min(0.f).exp() - 1.f, y.array());
    return y;
}
struct Net {
    const float *weights;
    bool deep;
    bool legacy = false;
    bool cruise = false;
    static constexpr int extra = 16;
    const float *latent{};
    bool warm{};
    const float *motion{};
    static constexpr int dynamic = 8;
    static constexpr int skipSize = 16;
    const float *skip{};
    void configure(int n) {
        cruise = n == size() + 1 || n == size() + 1 + extra;
        if (n == size() + 1 + extra + dynamic + skipSize)
            skip = weights + n - skipSize;
        if (skip || n == size() + 1 + extra + dynamic) {
            cruise = true;
            motion = weights + size() + 1 + extra;
        }
        if (motion || n == size() + 1 + extra)
            latent = weights + size() + 1;
    }
    int size() const { return (dim + 1) * 256 + (deep ? 257 * 256 : 0) + 257 * 128 + 129 * 4; }
    template <int d>
    Eigen::Vector4f predict(const std::array<float, d> &x,
                            const Eigen::Vector<float, 256> *extraInput = nullptr) const {
        auto ptr = weights;
        Eigen::Vector<float, d> a = Eigen::Map<const Eigen::Vector<float, d>>(x.data());
        auto h = layer<256>(ptr, a, extraInput);
        if (deep)
            h = layer<256>(ptr, h);
        return layer<4>(ptr, layer<128>(ptr, h));
    }
    Eigen::Vector4f run(const Input &x) const {
        if (!legacy)
            return predict<dim>(x);
        // Read-only replay of the original stationary checkpoint.
        std::array<float, 140> old;
        for (int i = 0; i < 6; i++)
            std::copy_n(x.data() + i * width, 22, old.data() + i * 22);
        std::copy_n(x.data() + 6 * width, 8, old.data() + 132);
        return predict<140>(old);
    }
    Eigen::Vector4f mean(const Input &x) const {
        auto y = x;
        float v = 0;
        float omega = x[153] * 2;
        Eigen::Array2f wheels;
        float speed{}, turn{}, lateral{}, fast{}, rate{};
        if (cruise) {
            for (int i = 0; i < 150; i += 25)
                v += x[i + 2];
            v /= 6.f;
            if (motion) {
                const float e = x[152] * 3.f - v;
                fast = std::tanh(e * e * e * 4.f);
                rate = v * (omega - x[3]);
            }
            speed = std::tanh((x[152] * 3.f - v) / .22f);
            turn = std::tanh((omega - x[3]) / .6f);
            lateral = warm ? std::tanh(v * omega * .6f) : v * omega;
            v = std::clamp(v + (.22f + (latent ? latent[0] : 0.f)) * speed, -3.8f, 3.8f);
            wheels << v - .21f * omega, v + .21f * omega;
            const float arc = (latent ? latent[12] * lateral : 0) + (motion ? motion[3] * rate : 0);
            for (int i = 0; i < 150; i += 25) {
                if (latent) {
                    if (motion) {
                        y[i] += motion[0] * fast;
                        y[i + 6] += motion[1] * fast;
                        y[i + 11] += motion[4] * rate;
                        y[i + 13] += motion[5] * lateral;
                    }
                    y[i] += latent[1] * speed;
                    y[i + 6] += latent[2] * speed;
                    y[i + 10] += latent[3] * speed;
                    y[i + 7] += latent[6] * lateral - arc / .15f;
                    y[i + 21] -= arc / .48f;
                    y[i + 15] += latent[13] * lateral;
                    y[i + 14] += latent[14] * speed;
                    y[i + 12] += latent[15] * speed;
                    y[i + 11] += latent[7] * lateral;
                }
                y[i + 2] -= v;
                y[i + 3] -= omega;
                for (int j = 0; j < 2; j++) {
                    y[i + 4 + j] -= wheels[j];
                    y[i + 18 + j] -= wheels[j] / 4.5f;
                }
            }
            y[152] = (x[152] * 3.f - v) * 2.f;
            y[153] *= 4.f;
        }
        auto a = run(y), b = run(mirror(y));
        std::swap(b[0], b[1]);
        b[3] *= -1;
        Eigen::Vector4f mean = (a + b) * .5f;
        if (latent) {
            float d = latent[8] * omega + latent[9] * turn;
            if (motion) {
                d += motion[6] * x[151];
                mean[2] += motion[2] * fast;
                mean[3] += (motion[3] / .0308f + motion[7]) * rate;
            }
            mean[0] += latent[4] * speed - d;
            mean[1] += latent[4] * speed + d;
            mean[2] += latent[5] * speed;
            mean[3] += latent[10] * lateral + latent[11] * turn + latent[12] * lateral / .0308f;
        }
        if (skip) {
            // Sparse, reflection-equivariant linear projections trained from zero.
            const float common = skip[0] * x[0] + skip[1] * x[1] + skip[2] * x[10] + skip[3] * x[12] +
                                 skip[4] * speed + skip[5] * fast;
            const float diff = skip[6] * turn + skip[7] * x[13];
            mean[0] += common - diff;
            mean[1] += common + diff;
            mean[2] += skip[8] * x[10] + skip[9] * x[12] + skip[10] * x[1];
            mean[3] += skip[11] * x[11] + skip[12] * x[13] + skip[13] * x[7] + skip[14] * x[9] +
                       skip[15] * rate;
        }
        if (cruise)
            for (int i = 0; i < 2; i++) {
                float c = wheels[i] / 4.5f;
                mean[i] = weights[size()] * std::atanh(c) + mean[i] / (1 - c * c);
            }
        return mean;
    }
};
} // namespace traybot::v7
