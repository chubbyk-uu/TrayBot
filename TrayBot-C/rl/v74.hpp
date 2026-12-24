#pragma once
#include "v75f.hpp"

namespace traybot::v74 {
// Fixed 164-column layout. Reuse redundant history slots for command dynamics.
// The critic retains absolute speeds. A centered actor uses relative speeds only.
constexpr int relative = 1, lateral = 2, integral = 4;
// Keep both masked controls and live observations on the same 166-input kernel.
constexpr int extended = 8, force = 16;
inline int width(int flags) {
    if (v75::adaptive(flags))
        return v72::dim + 8;
    return flags >= 0 && (flags & extended) ? v72::dim + 2 : v72::dim;
}
inline int weightOffset(int flags) {
    if (v75::fused(flags))
        return 256 * (v72::dim - v7::dim) + v75e::parameters + v75f::projectionSize + v75f::settings;
    return v75::parallelHead(flags) ? 256 * (v72::dim - v7::dim) + v75e::parameters
                                    : 256 * (width(flags) - v7::dim);
}
inline bool valid(int flags) {
    return (flags >= -1 && flags <= 7) || flags == 11 || flags == 27 || flags == v75::world ||
           v75::adaptive(flags);
}
struct Reference {
    v75f::Fusion fusion{};
    Vec2 sum{};
    int count{};
    Us lastStamp{};
    std::array<float, 2> tray{};
    // D: last two seconds of reference-relative motion. No road or contact labels.
    double speedBias{}, crossTrack{}, filtered{};
    std::array<float, 8> adaptive{};
    void accumulate(const Observation &o, int flags) {
        if (flags < 0 || (!(flags & force) && !v75::adaptive(flags)))
            return;
        const auto &s = o.sensors.tray;
        if (!s.time.usable(o.now_us) || s.time.sample_us <= lastStamp)
            return;
        lastStamp = s.time.sample_us;
        for (int i = 0; i < 2; ++i)
            sum[i] += s.specific_force[i];
        ++count;
    }
    MotionCommand previous{};
    double error{};
    v72::Input input{};
    void sample(const v7::Memory &mem, const v7::Input &obs, const Observation &o, MotionCommand ref,
                int flags) {
        for (int i = 0; i < 2; ++i)
            tray[i] = count ? float(clip(sum[i] / (count * 4.), 3.)) : 0.f;
        sum = {};
        count = 0;
        input = v72::encode(mem, obs, o);
        const double v = ref.forward_mps, w = ref.yaw_radps;
        const double dv = (v - previous.forward_mps) / .02;
        const double dw = (w - previous.yaw_radps) / .02;
        input[27] = v / 3;
        input[28] = w;
        input[52] = dv;
        input[53] = dw;
        previous = ref;
        input[160] = clip((v - o.forward_mps) / .4, 5.);
        input[161] = clip((w - o.yaw_radps) / .4, 5.);
        if (flags & lateral) {
            input[78] = o.forward_mps * o.yaw_radps;
            input[103] = o.forward_mps * w;
            input[128] = clip(o.forward_mps * dw, 5.);
        }
        if (v75::adaptive(flags)) {
            const double ev = v - o.forward_mps;
            const double gain = 1. - std::exp(-std::pow(v / .2, 2) - std::pow(w / .2, 2));
            // Fade old evidence over ~180 ms in a sustained manoeuvre. Never reset
            // from one command edge, or mistake a measured yaw impulse for a turn.
            const double steady = flags & v75::decaySpeed ? std::exp(-dv * dv) : 1.;
            const double straight = flags & v75::decayCross ? std::exp(-25 * w * w) : 1.;
            speedBias = clip((.99 - .09 * (1 - steady)) * speedBias + .02 * steady * clip(ev, .4), .20);
            filtered += .2 * (clip(ev, 1.) - filtered);
            crossTrack = clip((.995 - .095 * (1 - straight)) * crossTrack +
                                  .02 * straight * o.forward_mps * std::sin(mem.heading),
                              .6);
            adaptive = {
                float(speedBias / .1),
                float(filtered / .25),
                float(mem.heading / .15),
                float(crossTrack / .3),
                tray[0],
                tray[1],
                float(clip((o.yaw_radps - w) / .6, 3.)),
                float(clip((o.forward_mps * o.yaw_radps - o.sensors.body.specific_force[1]) / 4., 3.))};
            // Preserve the frozen policy at zero reference, including cold parking.
            for (auto &a : adaptive)
                a *= float(gain);
        }
        if (flags & integral) {
            error = clip(.99 * error + .02 * (v - o.forward_mps), .20);
            input[77] = error / .10;
        }
        if (flags & relative) {
            // Translate all valid history to the current command's moving frame.
            int k = 0;
            for (int lag : {0, 1, 2, 4, 7, 10}) {
                if (mem.n > lag) {
                    if (k != 25 && k != 50 && !(k == 75 && (flags & integral)))
                        input[k + 2] -= float(v);
                    for (int j : {4, 5})
                        input[k + j] -= float(v * .8); // D250: 1 / (radius * 10)
                }
                k += v7::width;
            }
        }
    }
    Eigen::Vector4f base = Eigen::Vector4f::Zero();
    v7::Four target(int flags, const v7::Four &raw, const Vec2 &rate, v7::Four &last) const {
        if (v75::fused(flags))
            return fusion.target(base, raw, rate, last);
        return v75::parallelHead(flags) ? v75e::combine(base, raw, rate, last)
                                        : v73::target(raw, rate, last);
    }
    Eigen::Vector4f mean(const v7::Net &net, int flags) {
        auto x = input;
        if (flags & relative) {
            x[152] -= x[27];
            x[27] = 0;
        }
        auto projected = [&](const float *tail) -> Eigen::Vector4f {
            Eigen::Map<const Eigen::Matrix<float, 256, 8, Eigen::RowMajor>> projection(tail);
            Eigen::Vector<float, 8> z = Eigen::Map<const Eigen::Vector<float, 8>>(adaptive.data());
            Eigen::Vector<float, 256> h = projection * z;
            auto a = net.predict<v72::dim>(x, &h);
            for (int j : {2, 3, 5, 6, 7})
                z[j] *= -1;
            h.noalias() = projection * z;
            auto b = net.predict<v72::dim>(v72::mirror(x, true), &h);
            b[1] *= -1;
            b[3] *= -1;
            return .5f * (a + b);
        };
        if (v75::fused(flags)) {
            const auto tail = net.weights + net.size() + 256 * (v72::dim - v7::dim) + v75e::parameters;
            fusion.alpha = fusion.advance(input, tail + v75f::projectionSize, flags == v75::turnFusion);
            if (fusion.alpha != 1.)
                fusion.drive = projected(tail);
            if (fusion.alpha == 0.)
                return fusion.drive;
        }
        if (v75::parallelHead(flags)) {
            base = v72::mean(net, x, true);
            return v75e::residual(net, input, adaptive);
        }
        if (v75::adaptive(flags))
            return projected(net.weights + net.size() + 256 * (v72::dim - v7::dim));
        if (!(flags & extended))
            return v72::mean(net, x, true);
        auto predict = [&](const v72::Input &state, float sign) {
            std::array<float, v72::dim + 2> full;
            std::copy(state.begin(), state.end(), full.begin());
            full[v72::dim] = tray[0];
            full[v72::dim + 1] = sign * tray[1];
            return net.predict<v72::dim + 2>(full);
        };
        auto a = predict(x, 1), b = predict(v72::mirror(x, true), -1);
        b[1] *= -1;
        b[3] *= -1;
        return .5f * (a + b);
    }
};
} // namespace traybot::v74
