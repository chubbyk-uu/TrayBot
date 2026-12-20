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
            r.width[k] <= 1 + int(2 * p.radius / p.pitch))
            r.validMask |= 1 << k;
    }
    return r;
}
void BallFilter::Axis::correct(double z, Stamp t, double pitch) noexcept {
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
        cov = F * cov * F.transpose() + .002 * Q;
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
    if (s.sample_us < 0 || s.sample_us > s.available_us || s.available_us > now)
        return Arrival::Future;
    if (lastSeen == s.sample_us)
        return Arrival::Duplicate;
    if (lastSeen > s.sample_us)
        return Arrival::Late;
    lastSeen = s.sample_us;
    out = decode(p, b);
    for (int k = 0; k < 2; k++)
        if (out.validMask & (1 << k))
            axes[k].correct(out.measured[k], s, p.pitch);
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
        b.xy[k] = a.state[0] + seconds(age) * a.state[1];
        b.velocity[k] = a.state[1];
        b.axis_valid[k] = age >= 0 && age <= 50000;
        if (!b.last_measurement.valid || a.last.sample_us < b.last_measurement.sample_us)
            b.last_measurement = a.last;
    }
    return b;
}
} // namespace traybot
