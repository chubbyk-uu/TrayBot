#pragma once
#include "v73.hpp"

namespace traybot::v75 {
// V7.4 observations and actions, except that the last two angles describe
// a desired deck normal in a level frame that follows the vehicle heading.
constexpr int world = 35, memory = world | 64;
constexpr int decaySpeed = 128, decayCross = 256, residual = 512;
constexpr int fusion = memory | decayCross | residual | 1024;
constexpr int turnFusion = fusion | 2048;
constexpr bool fused(int flags) {
    return flags == fusion || flags == turnFusion;
}
constexpr bool parallelHead(int flags) {
    return flags >= 0 && (flags & residual);
}
constexpr bool adaptive(int flags) {
    return (flags & ~(decaySpeed | decayCross | residual)) == memory || fused(flags);
}
struct Tracking {
    v7::Four goal{};
    Vec2 rate{};
};
inline Tracking resolve(const Observation &o, v7::Four target) {
    const auto &q = o.world_from_body;
    const double roll = std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
    const double theta = o.pitch_rad;
    // R_BH = Rx(-roll) Ry(-theta). Do not subtract Euler angles independently.
    const V3 n = rx(-roll) * ry(target[2] - theta) * rx(target[3]) * V3::UnitZ();
    const auto &g = o.sensors.body.gyro;
    const double yawRate =
        (g[1] * std::sin(roll) + g[2] * std::cos(roll)) / std::max(.1, std::cos(theta));
    const V3 spin = V3(g[0], g[1], g[2]) - yawRate * (rx(-roll) * ry(-theta)).col(2);
    // Differentiate the held normal only. No derivative kick when the Actor updates.
    const V3 dn = n.cross(spin);
    const double h = std::max(1.e-8, std::hypot(n.x(), n.z()));
    const Vec2 angle{std::atan2(n.x(), n.z()), std::atan2(-n.y(), h)};
    Tracking result{target, {(n.z() * dn.x() - n.x() * dn.z()) / (h * h), -dn.y() / h}};
    for (int i = 0; i < 2; ++i) {
        result.goal[2 + i] = clip(angle[i], .48);
        if (std::abs(angle[i]) >= .48)
            result.rate[i] = 0.;
    }
    return result;
}
inline MotorCommand apply(const v7::Servo &servo, const Params &p, const Observation &o, v7::Four target,
                          int flags, Tracking *record = nullptr) {
    Tracking t{target, {}};
    auto feedback = o.sensors.gimbal;
    if (flags == world || adaptive(flags)) {
        t = resolve(o, target);
        for (int i = 0; i < 2; ++i)
            feedback.rate[i] -= t.rate[i];
    }
    if (record)
        *record = t;
    return servo.apply(p, o.sensors.wheels, feedback, t.goal);
}
} // namespace traybot::v75
