#pragma once
#include "v75.hpp"

namespace traybot::v76 {
using v7::Four;
constexpr v7::Servo servo{1., 32., .9};
constexpr int period = 20000;
constexpr std::array<int, 6> lags{0, 1, 2, 4, 7, 10};
constexpr int common = 17, context = 14, slow = 6;
template <bool tray> constexpr int width = common + (tray ? 14 : 2);
template <bool tray> constexpr int dim = width<tray> * lags.size() + context + (tray ? 0 : slow);
template <bool tray> using Input = std::array<float, dim<tray>>;
using Pair = std::array<double, 2>;

inline Pair incremental(const Vec2 &rate, const Four &goal) {
    double l = goal[0] - rate[0], r = goal[1] - rate[1];
    return {(l + r) / 24., (r - l) / 24.};
}

template <bool tray> Input<tray> mirror(Input<tray> x) {
    int j = 0;
    for (size_t k = 0; k < lags.size(); ++k, j += width<tray>) {
        std::swap(x[j + 4], x[j + 5]);
        for (int i : {3, 7, 9, 11, 13, 14, 16, 18})
            x[j + i] *= -1;
        if constexpr (tray)
            for (int i : {20, 22, 28, 30})
                x[j + i] *= -1;
    }
    for (int i : {1, 3, 5, 6, 7, 8, 10})
        x[j + i] *= -1;
    if constexpr (!tray)
        for (int i : {2, 3, 4, 5})
            x[j + context + i] *= -1;
    return x;
}

// The two histories have different physical layouts. No optical field is
// stored in the wheel policy's ring, even in the free-ball model.
template <bool tray> struct History {
    std::array<std::array<float, width<tray>>, 11> frames{};
    Pair last{};
    int n{}, quiet{};
    bool parked{};
    double origin{}, heading{}, bias{}, filtered{}, cross{};
    MotionCommand previous{};
    Input<tray> sample(const Params &p, bool density, const Observation &o, MotionCommand ref,
                       Pair feed = {}) {
        const auto &s = o.sensors;
        const auto &g = s.gimbal;
        const auto &w = s.wheels;
        const auto &q = o.world_from_body;
        const double roll =
            std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
        const double v = ref.forward_mps, y = ref.yaw_radps, ev = v - o.forward_mps;
        const double dv = (v - previous.forward_mps) / .02, dy = (y - previous.yaw_radps) / .02;
        previous = ref;
        const auto &cmd = o.reference;
        double dist = .5 * p.r * (w.angle[0] + w.angle[1]);
        if (cmd.forward_mps || cmd.yaw_radps) {
            parked = false;
            quiet = 0;
        }
        if (!parked) {
            origin = dist;
            if (!cmd.forward_mps && !cmd.yaw_radps) {
                quiet = std::abs(o.forward_mps) < .02 && std::abs(o.yaw_radps) < .03 &&
                                std::abs(o.pitch_rate) < .04
                            ? quiet + 1
                            : 0;
                parked = quiet >= 10;
            }
        }
        if (n)
            heading = clip(heading + .02 * (o.yaw_radps - cmd.yaw_radps), .35);
        auto &f = frames[n % 11];
        int i = 0;
        auto put = [&](double a) { f[i++] = float(a); };
        put(o.pitch_rad / .15);
        put(o.pitch_rate);
        put(o.forward_mps);
        put(o.yaw_radps);
        put(w.rate[0]);
        put(w.rate[1]);
        put(g.angle[0] / .15);
        put(g.angle[1] / .15);
        put(g.rate[0] / 3);
        put(g.rate[1] / 3);
        put(s.body.specific_force[0] / 8);
        put(s.body.specific_force[1] / 8);
        put(n ? (s.body.specific_force[2] - p.g) / 10 : 0);
        put(roll / .15);
        put(s.body.gyro[0]);
        put(s.tray.gyro[1]);
        put(s.tray.gyro[0]);
        put(last[0]);
        put(last[1]);
        if constexpr (tray) {
            auto &b = o.ball;
            put(b.xy[0] / .035);
            put(b.xy[1] / .035);
            put(b.velocity[0] / .35);
            put(b.velocity[1] / .35);
            put(b.axis_valid[0]);
            put(b.axis_valid[1]);
            put(b.last_measurement.valid ? seconds(o.now_us - b.last_measurement.sample_us) / .05 : 2.);
            put(b.last_measurement.valid);
            put(feed[0]);
            put(feed[1]);
            put(s.tray.specific_force[0] / 4);
            put(s.tray.specific_force[1] / 4);
        }
        Input<tray> x{};
        int j = 0;
        for (int lag : lags) {
            if (n >= lag) {
                auto h = frames[(n - lag) % 11];
                h[2] -= float(v);
                for (int a : {4, 5})
                    h[a] = (h[a] - float(v / p.r)) / 10;
                std::copy(h.begin(), h.end(), x.begin() + j);
            }
            j += width<tray>;
        }
        auto add = [&](double a) { x[j++] = float(a); };
        add((cmd.forward_mps - v) / 3);
        add(cmd.yaw_radps);
        add(dv);
        add(dy);
        add(ev / .4);
        add((y - o.yaw_radps) / .4);
        add(o.forward_mps * o.yaw_radps);
        add(o.forward_mps * y);
        add(o.forward_mps * dy);
        add((dist - origin) / .15);
        add(y);
        add((p.H - .83) / .2);
        add(density);
        add(parked);
        if constexpr (!tray) {
            bias = clip(.99 * bias + .02 * clip(ev, .4), .20);
            filtered += .2 * (clip(ev, 1.) - filtered);
            const double straight = std::exp(-25 * y * y);
            cross = clip((.90 + .095 * straight) * cross +
                             .02 * straight * o.forward_mps * std::sin(heading),
                         .6);
            const double gain = -std::expm1(-25 * (v * v + y * y));
            for (double a :
                 {bias / .10, filtered / .25, heading / .15, cross / .30, (o.yaw_radps - y) / .6,
                  (o.forward_mps * o.yaw_radps - s.body.specific_force[1]) / 4})
                add(gain * a);
        }
        ++n;
        for (auto &a : x)
            a = std::clamp(a, -5.f, 5.f);
        return x;
    }
};

template <bool tray> struct Actor {
    static constexpr int size = (dim<tray> + 1) * 256 + 257 * 128 + 129 * 2;
    const float *weights;
    bool centerPark{};
    Eigen::Vector2f forward(const Input<tray> &x) const {
        auto w = weights;
        Eigen::Vector<float, dim<tray>> a = Eigen::Map<const Eigen::Vector<float, dim<tray>>>(x.data());
        auto h = v7::layer<256>(w, a);
        auto z = v7::layer<128>(w, h);
        return Eigen::Map<const Eigen::Matrix<float, 2, 128, Eigen::RowMajor>>(w) * z +
               Eigen::Map<const Eigen::Vector2f>(w + 256);
    }
    Pair rawMean(const Input<tray> &x) const {
        auto a = forward(x), b = forward(mirror<tray>(x));
        return {.5 * (a[0] + b[0]), .5 * (a[1] - b[1])};
    }
    Pair mean(const Input<tray> &x) const {
        Pair y = rawMean(x);
        if constexpr (!tray) {
            // Only design constants and the latch survive in the equilibrium input.
            if (centerPark && x[127] == 1.f) {
                Input<false> rest{};
                rest[125] = x[125];
                rest[126] = x[126];
                rest[127] = 1;
                y[0] -= rawMean(rest)[0];
            }
        }
        return y;
    }
};

struct Decision {
    Input<false> chassis{};
    Input<true> tray{};
    Pair wheelMean{}, trayMean{}, feed{};
    Four goal{};
};
struct Policy {
    History<false> chassis{};
    History<true> tray{};
    Decision decide(const Params &p, bool density, const Observation &o, MotionCommand ref,
                    Actor<false> drive, Actor<true> deck, Four noise = {}, Pair external = {}) {
        Decision d;
        d.chassis = chassis.sample(p, density, o, ref);
        d.wheelMean = drive.mean(d.chassis);
        Four last;
        d.goal = v73::target({d.wheelMean[0] + noise[0], d.wheelMean[1] + noise[1], 0, 0},
                             o.sensors.wheels.rate, last);
        chassis.last = d.feed = incremental(o.sensors.wheels.rate, d.goal);
        if (deck.weights) {
            d.tray = tray.sample(p, density, o, ref, d.feed);
            d.trayMean = deck.mean(d.tray);
            for (int i = 0; i < 2; ++i) {
                tray.last[i] = std::tanh(.5 * (d.trayMean[i] + noise[i + 2]));
                d.goal[i + 2] = .48 * tray.last[i];
            }
        } else {
            for (int i = 0; i < 2; ++i)
                d.goal[i + 2] = clip(external[i], .48);
        }
        return d;
    }
};
} // namespace traybot::v76
