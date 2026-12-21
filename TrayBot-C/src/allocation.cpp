#include "tb/core.hpp"
#include <limits>

namespace traybot {
namespace {
// Sum of weighted squared linear residuals in two shaft torques.
// Positive tracking weights keep H positive definite even in free flight.
struct WheelCost {
    double l{}, cross{}, r{}, bl{}, br{};
    void add(double x, double y, double target, double weight) noexcept {
        l += weight * x * x;
        cross += weight * x * y;
        r += weight * y * y;
        bl += weight * x * target;
        br += weight * y * target;
    }

    Vec2 solve(Vec2 lo, Vec2 hi) const noexcept {
        const double det = l * r - cross * cross;
        const double x = (r * bl - cross * br) / det;
        const double y = (l * br - cross * bl) / det;
        if (x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1])
            return {x, y};
        // The constrained minimizer lies on one of four edges, including corners.
        double best = std::numeric_limits<double>::infinity();
        Vec2 result{};
        auto consider = [&](double a, double b) {
            const double cost = a * (l * a - 2 * bl) + b * (r * b - 2 * br) + 2 * cross * a * b;
            if (cost < best) {
                best = cost;
                result = {a, b};
            }
        };
        for (auto bound : {lo, hi}) {
            consider(bound[0], std::clamp((br - cross * bound[0]) / r, lo[1], hi[1]));
            consider(std::clamp((bl - cross * bound[1]) / l, lo[0], hi[0]), bound[1]);
        }
        return result;
    }
};
} // namespace

Vec2 allocateWheels(const Params &p, const Observation &o, const WheelSupport &s, Vec2 requested,
                    double bank, double yawTarget, double speedError, double pitchRateError) noexcept {
    if (!s.valid || !s.torqueValid)
        return requested;
    // A disturbance can excite the fast pitch mode without changing
    // the speed of x + L theta. Only damp the part seen with opposite
    // signs by the gyro and the forward-speed observer.
    const auto &D = p.lqr.D;
    const double divisor = D(1, 0) + p.r * D(0, 0);
    const double L = (D(1, 1) + p.r * D(0, 1)) / divisor;
    const double response = (D(1, 1) / p.r + D(0, 1)) / D.determinant();
    const double tau = std::sqrt(p.inertia / (p.ml * p.g));
    // Ignore the first 6 cm/s. With two loaded wheels, remove the
    // remaining velocity error over 0.175 pendulum time constants.
    const double matched = .5 * (clip(L * pitchRateError, std::abs(speedError)) -
                                 clip(speedError, L * std::abs(pitchRateError)));
    const double grip = std::clamp(2. * std::min(s.load[0], s.load[1]) / (p.mass * p.g), 0., 1.);
    const double damping = grip * (matched - clip(matched, .06)) / (.35 * tau * response);
    requested[0] += damping;
    requested[1] += damping;

    const auto &rate = o.sensors.wheels.rate;
    Vec2 lo, hi;
    bool feasible = true;
    for (int i = 0; i < 2; ++i) {
        lo[i] = -p.wheel.capacity(rate[i], -1.);
        hi[i] = p.wheel.capacity(rate[i], 1.);
        feasible &= requested[i] >= lo[i] && requested[i] <= hi[i] && !s.airborne[i];
    }
    if (feasible)
        return requested;
    // Eliminate longitudinal acceleration from the two rows of the pendulum
    // model. An airborne wheel retains the shaft reaction but loses traction.
    const double reaction = p.r * D(0, 0) / (p.r * D(0, 0) + D(1, 0));
    const auto &gyro = o.sensors.body.gyro;
    const double roll = bank + tau * (gyro[0] + std::tan(clip(o.pitch_rad, 85 * deg)) * o.yaw_radps);
    const double lateral = o.forward_mps * (o.yaw_radps - yawTarget);
    const double risk = std::clamp(
        (std::abs(roll) + std::abs(lateral) / p.g) * (p.r + p.ml / p.mass) / (.5 * p.track), 0., 1.);
    WheelCost cost;
    Vec2 pitch, traction;
    for (int i = 0; i < 2; ++i) {
        pitch[i] = s.airborne[i] ? reaction : 1.;
        traction[i] = s.airborne[i] ? 0. : 1.;
        const double x = i == 0, y = i == 1;
        cost.add(x, y, requested[i], 5.);
        if (s.airborne[i]) {
            const double speed = o.forward_mps + (i == 0 ? -.5 : .5) * p.track * o.yaw_radps;
            const double slip = rate[i] + gyro[1] - speed / p.r;
            const double sync = -(p.wheelI + p.wheel.armature) * slip / (.2 * tau);
            cost.add(x, y, clip(sync, p.wheel.limit), .5);
        }
    }
    cost.add(pitch[0], pitch[1], requested[0] + requested[1], 1.);
    cost.add(-traction[0], traction[1], requested[1] - requested[0], .5 + risk);
    return cost.solve(lo, hi);
}
} // namespace traybot
