#pragma once
#include "v72.hpp"
namespace traybot::v73 {
using v7::Four;
inline Four fromNormalized(const Vec2 &rate, const Four &last) {
    return {clip(rate[0] + 12 * (last[0] - last[1]), 42.), clip(rate[1] + 12 * (last[0] + last[1]), 42.),
            .48 * last[2], .48 * last[3]};
}
// Sample the two encoders once per decision, then hold the targets for ten servo ticks.
inline Four target(const Four &raw, const Vec2 &rate, Four &last) {
    for (int j = 0; j < 4; ++j)
        last[j] = std::tanh(.5 * raw[j]);
    return fromNormalized(rate, last);
}
inline double risk(double pitch, double rate, double lean) {
    const double excess = std::max({0., lean - .35, std::abs(pitch + .15 * rate) - .32});
    return .7 * std::tanh(16 * excess * excess);
}
} // namespace traybot::v73
