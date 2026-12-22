#include "tb/curtain.hpp"
namespace traybot {
LightCurtain intersect(const Params &p, const V3 &x, Stamp stamp) noexcept {
    LightCurtain out;
    out.time = stamp;
    double z = x.z() - p.beamHeight, r2 = p.radius * p.radius - z * z;
    if (r2 < 0)
        return out;
    for (int k = 0; k < 2; k++) {
        auto &bits = k == 0 ? out.along_y : out.along_x;
        double end = std::max(0., std::abs(x[1 - k]) - p.clear * .5);
        for (int i = 0; i < 160; i++) {
            double delta = x[k] - (p.first + p.pitch * i);
            bits[i] = (delta * delta + end * end <= r2 + 1e-16);
        }
    }
    return out;
}
EstimateInfo decode(const Params &p, const LightCurtain &b) noexcept {
    EstimateInfo r;
    r.ir = b.time;
    r.delivered = true;
    for (int k = 0; k < 2; k++) {
        auto &bits = k == 0 ? b.along_y : b.along_x;
        int lo = 160, hi = -1;
        for (int i = 0; i < 160; i++)
            if (bits[i]) {
                lo = std::min(lo, i);
                hi = i;
                ++r.width[k];
            }
        if (hi < lo)
            continue;
        r.truncated[k] = lo == 0 || hi == 159;
        r.measured[k] = p.first + .5 * p.pitch * (hi + lo);
        // A clipped or split shadow has an ambiguous midpoint. Predict that axis independently.
        if (b.time.valid && !r.truncated[k] && r.width[k] == hi - lo + 1 && r.width[k] >= 2 &&
            r.width[k] <= 1 + int(2 * p.radius / p.pitch + 1e-9))
            r.validMask |= 1 << k;
    }
    return r;
}
void BallFilter::observe(const Params &p, const Imu &imu, Us now) noexcept {
    const auto stamp = imu.time;
    if (!p.enhanced || !stamp.valid || stamp.sample_us < 0 || stamp.sample_us > stamp.available_us ||
        stamp.available_us > now || (previous.time.valid && stamp.sample_us <= previous.time.sample_us))
        return;
    if (previous.time.valid && stamp.sample_us - previous.time.sample_us == p.rate.imu) {
        const double dt = seconds(p.rate.imu);
        const auto estimate = predict(previous.time.sample_us);
        const auto &g = imu.gyro, &old = previous.gyro;
        const double w = .5 * (g[2] + old[2]), dw = g[2] - old[2];
        // Rolling sphere in deck coordinates. The IMU is at the deck center,
        // so its specific force already includes motion of the raised surface.
        Increment step{previous.time.sample_us, stamp.sample_us};
        for (int i = 0; i < 2; ++i) {
            int j = 1 - i;
            double sign = i == 0 ? 1. : -1.;
            double dv = -(5. / 7) * imu.specific_force[i] * dt - sign * p.radius * (g[j] - old[j]);
            if (estimate.axis_valid[0] && estimate.axis_valid[1])
                dv += p.yawPositionGain() * dt * w * w * estimate.xy[i] +
                      sign * (p.yawPositionGain() * dw * estimate.xy[j] +
                              p.yawVelocityGain() * dt * w * estimate.velocity[j]);
            step.dv[i] = clip(dv, .25);
        }
        history[head++ % history.size()] = step;
    }
    previous = imu;
}
BallFilter::Motion BallFilter::motion(Us from, Us to) const noexcept {
    Motion result;
    // A 5 ms optical sample can bisect a 2 ms inertial interval. Integrate
    // only the overlapping part, with its own time arm about the endpoint.
    for (size_t n = 0; n < std::min(head, history.size()); ++n) {
        const auto &step = history[(head - n - 1) % history.size()];
        if (step.end <= from)
            break;
        Us a = std::max(from, step.start), b = std::min(to, step.end);
        if (a >= b)
            continue;
        for (int i = 0; i < 2; ++i) {
            const double dv = step.dv[i] * double(b - a) / double(step.end - step.start);
            result.dv[i] += dv;
            result.dp[i] += dv * .5 * seconds((to - a) + (to - b));
        }
    }
    return result;
}
void BallFilter::Axis::correct(double z, Stamp t, double pitch, double dp, double dv,
                               double noise) noexcept {
    double variance = pitch * pitch / 12;
    if (!last.valid || t.sample_us - last.sample_us > 250000) {
        state = {z, 0};
        cov.setZero();
        cov(0, 0) = variance;
        cov(1, 1) = .01;
    } else {
        double dt = seconds(t.sample_us - last.sample_us);
        Eigen::Matrix2d F, Q;
        F << 1, dt, 0, 1;
        Q << dt * dt * dt / 3, dt * dt / 2, dt * dt / 2, dt;
        state = F * state;
        state[0] += dp;
        state[1] += dv;
        cov = F * cov * F.transpose() + noise * Q;
        V2 K = cov.col(0) / (cov(0, 0) + variance);
        state += K * (z - state[0]);
        Eigen::Matrix2d J = Eigen::Matrix2d::Identity();
        J.col(0) -= K;
        cov = J * cov * J.transpose() + K * variance * K.transpose();
    }
    last = t;
}
Arrival BallFilter::ingest(const Params &p, const LightCurtain &b, Us now, EstimateInfo &out) noexcept {
    auto s = b.time;
    if (!s.valid)
        return Arrival::Invalid;
    if (s.sample_us < 0 || s.sample_us > s.available_us || s.available_us > now)
        return Arrival::Future;
    if (lastSeen == s.sample_us)
        return Arrival::Duplicate;
    if (lastSeen > s.sample_us)
        return Arrival::Late;
    lastSeen = s.sample_us;
    out = decode(p, b);
    for (int k = 0; k < 2; k++)
        if (out.validMask & (1 << k)) {
            const auto delta = motion(axes[k].last.sample_us, s.sample_us);
            axes[k].correct(out.measured[k], s, p.pitch, delta.dp[k], delta.dv[k],
                            p.enhanced ? .0005 : .002);
        }
    return out.validMask == 3 ? Arrival::Accepted : Arrival::Invalid;
}
BallEstimate BallFilter::predict(Us now) const noexcept {
    BallEstimate b;
    b.predicted_to_us = now;
    for (int k = 0; k < 2; k++) {
        auto &a = axes[k];
        if (!a.last.valid)
            continue;
        Us age = now - a.last.sample_us;
        if (age < 0)
            continue;
        b.axis_measurement[k] = a.last;
        b.corrected_xy[k] = a.state[0];
        const auto delta = motion(a.last.sample_us, now);
        b.xy[k] = a.state[0] + seconds(age) * a.state[1] + delta.dp[k];
        b.velocity[k] = a.state[1] + delta.dv[k];
        b.axis_valid[k] = age >= 0 && age <= 50000;
        if (!b.last_measurement.valid || a.last.sample_us < b.last_measurement.sample_us)
            b.last_measurement = a.last;
    }
    return b;
}
} // namespace traybot
