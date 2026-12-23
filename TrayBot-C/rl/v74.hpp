#pragma once
#include "v73.hpp"

namespace traybot::v74 {
// Fixed 164-column layout. Reuse redundant history slots for command dynamics.
// The critic retains absolute speeds. A centered actor uses relative speeds only.
constexpr int relative = 1, lateral = 2, integral = 4;
struct Reference {
    MotionCommand previous{};
    double error{};
    v72::Input input{};
    void sample(const v7::Memory &mem, const v7::Input &obs, const Observation &o, MotionCommand ref,
                int flags) {
        input = v72::encode(mem, obs, o);
        const double v = ref.forward_mps, w = ref.yaw_radps;
        const double dw = (w - previous.yaw_radps) / .02;
        input[27] = v / 3;
        input[28] = w;
        input[52] = (v - previous.forward_mps) / .02;
        input[53] = dw;
        previous = ref;
        input[160] = clip((v - o.forward_mps) / .4, 5.);
        input[161] = clip((w - o.yaw_radps) / .4, 5.);
        if (flags & lateral) {
            input[78] = o.forward_mps * o.yaw_radps;
            input[103] = o.forward_mps * w;
            input[128] = clip(o.forward_mps * dw, 5.);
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
    Eigen::Vector4f mean(const v7::Net &net, int flags) const {
        auto x = input;
        if (flags & relative) {
            x[152] -= x[27];
            x[27] = 0;
        }
        return v72::mean(net, x, true);
    }
};
} // namespace traybot::v74
