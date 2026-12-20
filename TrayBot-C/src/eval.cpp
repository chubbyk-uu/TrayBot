#include "tb/eval.hpp"
#include "tb/mpc.hpp"
namespace traybot {
void Evaluation::write(const Frame &f) noexcept {
    const auto &t = f.truth;
    Us now = f.t + f.dt;
    double radius = eigen(t.ball).norm();
    ++samples;
    auto &m = f.info.prediction;
    if (p.rate.at(f.t).outer && m.status != SolveStatus::Off) {
        ++solutions[int(m.status)];
        if (m.iterations > 0) {
            steps.add(m.iterations);
            residuals.add(m.residual);
            for (int i = 0; i < 7; i++)
                slack[i] = std::max(slack[i], m.slack[i]);
        }
    }
    cost.add(f, p.rate.at(f.t).actuator, seconds(p.rate.motor));
    tilt.add(t.lean / deg);
    rad.add(radius);
    maxTravel = std::max(maxTravel, std::hypot(t.x, t.y));
    if (p.rate.at(f.t).imu_encoder) {
        angleError.add(f.obs.pitch_rad - f.prePitch);
        maxGyroResidual = std::max(maxGyroResidual, f.gyroResidual);
    }
    // State at t, not the integrated state at t+dt, for half-open scoring windows.
    if (f.t >= sc.duration - 2000000) {
        pitch.add(f.prePitch / deg);
        speed.add(previousForward);
    }
    if (f.t >= sc.duration - 1000000)
        stop.add(std::abs(previousForward));
    // Score against the original task, including any deviation during safety slowdown.
    if (f.t >= 4500000 && f.t < 5800000)
        velocityError.add(std::abs(previousForward - sc.speed));
    if (f.t >= 7000000 && f.t < 8500000)
        yawError.add(std::abs(previousYaw - sc.yaw));
    previousForward = t.forward;
    previousYaw = t.yaw;
    degraded += f.info.degraded;
    limited += f.info.limited;
    if (radius <= .015) {
        if (firstInside < 0)
            firstInside = now;
        if (settled < 0 && now - firstInside >= 2000000)
            settled = firstInside;
    } else
        firstInside = -1;
    auto app = values(f.applied), req = values(f.request);
    bool sat = false;
    for (int i = 0; i < 4; i++) {
        torque[i].add(app[i]);
        request[i].add(req[i]);
        sat |= std::abs(app[i] - req[i]) > 1e-8;
        if (p.rate.at(f.t).actuator)
            minReserve[i] =
                std::min(minReserve[i],
                         (i < 2 ? p.wheel : p.gimbal).capacity(f.rates[i], req[i]) - std::abs(app[i]));
        if (f.t >= sc.duration - 2000000)
            lastPeakTorque = std::max(lastPeakTorque, std::abs(app[i]));
    }
    if (sat) {
        ++saturated;
        if (firstSaturation < 0)
            firstSaturation = f.t;
    }
    for (auto v : t.slip)
        slip.add(v);
    if (t.budget && firstExceed < 0)
        firstExceed = f.t;
    for (int j = 0; j < 10; ++j)
        exceed[j] += (t.budget >> j) & 1;
    double inputs[] = {t.lean,      t.bodyRate,   t.bodyAccel,
                       t.axleAccel, t.ballForce,  eigen(t.angle).cwiseAbs().maxCoeff(),
                       t.jointRate, t.jointAccel, eigen(t.ball).cwiseAbs().maxCoeff(),
                       t.pivotAccel};
    for (int i = 0; i < 10; i++)
        envelope[i].add(inputs[i]);
    for (int k = 0; k < 2; k++) {
        raw[k].squares += f.rawSquares[k];
        raw[k].n += f.rawCount[k];
    }
    if (p.rate.at(f.t).outer && f.obs.ball.last_measurement.valid)
        for (int k = 0; k < 2; k++) {
            if (f.obs.ball.axis_valid[k]) {
                estimate[k].add((f.obs.ball.xy[k] - f.preBall[k]) * 1000);
                estSpeed[k].add(f.obs.ball.velocity[k] - f.preVelocity[k]);
            }
        }
    if (log)
        log->write(f);
    if (display)
        display->write(f);
}
Json Evaluation::metrics(const Environment &env) const {
    auto &c = env.counts;
    bool ok = env.end == End::Time;
    if (sc.stage == Stage::M1)
        ok &= pitch.n > 0 && pitch.maximum < .5 && speed.maximum < .05;
    else if (sc.stage == Stage::M2)
        ok &= settled >= 0 && settled <= 5000000 && raw[0].n && raw[1].n && raw[0].rms() <= 2 &&
              raw[1].rms() <= 2;
    else if (sc.stage != Stage::Drive)
        ok &= velocityError.n && yawError.n && stop.n && rad.rms() <= .03 && rad.maximum <= .1 &&
              velocityError.mean() <= .1 && yawError.mean() <= .1 && stop.mean() <= .05;
    auto maybe = [&](const Moments &m) -> Json { return m.n ? Json(m.mean()) : Json(nullptr); };
    auto rms = [&](const Moments &m) -> Json { return m.n ? Json(m.rms()) : Json(nullptr); };
    auto stamp = [](Us t) -> Json { return t >= 0 ? Json(seconds(t)) : Json(nullptr); };
    Json j = {{"pass", ok},
              {"valid", env.end != End::Numeric},
              {"end", reason(env.end)},
              {"duration_s", seconds(env.last().t + env.last().dt)},
              {"max_tray_gyro_fk_error", maxGyroResidual},
              {"max_travel_m", maxTravel},
              {"max_tilt_deg", tilt.maximum},
              {"last2_max_pitch_deg", pitch.maximum},
              {"last2_max_speed", speed.maximum},
              {"last2_max_Nm", lastPeakTorque},
              {"attitude_error_rms_deg", angleError.rms() / deg},
              {"ball_rms_mm", 1000 * rad.rms()},
              {"ball_peak_mm", 1000 * rad.maximum},
              {"settled_s", stamp(settled)},
              {"speed_mae", maybe(velocityError)},
              {"yaw_mae", maybe(yawError)},
              {"stop_mae", maybe(stop)},
              {"max_slip_mps", slip.maximum},
              {"first_saturation_s", stamp(firstSaturation)},
              {"saturation_fraction", double(saturated) / std::max(1, samples)},
              {"first_budget_exceed_s", stamp(firstExceed)},
              {"counts",
               {{"physics", c.steps},
                {"motor", c.motors},
                {"imu", c.imu},
                {"inner", c.inner},
                {"ir", c.ir},
                {"outer", c.outer},
                {"arrival", c.arrivals},
                {"late", c.late},
                {"duplicate", c.duplicate},
                {"invalid", c.invalid},
                {"drop", c.dropped}}},
              {"cost",
               {{"position2", cost.ball},
                {"relative_speed2", cost.ballSpeed},
                {"tilt2", cost.tilt},
                {"speed_error2", cost.speed},
                {"yaw_error2", cost.yaw},
                {"torque2", cost.torque},
                {"slew2", cost.slew},
                {"positive_J", cost.positive},
                {"negative_J", cost.negative},
                {"saturation_s", cost.saturations},
                {"touches", cost.touches},
                {"falls", cost.falls}}}};
    if (!ok)
        j["failure_s"] = j.at("duration_s");
    for (int i = 0; i < 4; ++i) {
        j["peak_Nm"].push_back(torque[i].maximum);
        j["rms_Nm"].push_back(torque[i].rms());
        j["request_peak_Nm"].push_back(request[i].maximum);
    }
    const char *names[] = {"lean_rad",  "body_rad_s",  "body_rad_s2",  "axle_m_s2",   "ball_force_N",
                           "joint_rad", "joint_rad_s", "joint_rad_s2", "ball_axis_m", "pivot_m_s2"};
    for (int k = 0; k < 10; ++k) {
        j["peak"][names[k]] = envelope[k].maximum;
        j["over_budget_s"][names[k]] = seconds(p.rate.dt * exceed[k]);
    }
    for (int k = 0; k < 2; k++) {
        j["raw_rms_mm"].push_back(rms(raw[k]));
        j["estimate_rms_mm"].push_back(rms(estimate[k]));
        j["estimate_speed_rms"].push_back(rms(estSpeed[k]));
    }
    if (steps.n || solutions[static_cast<int>(SolveStatus::Missing)]) {
        for (int i = 1; i < 8; i++)
            j["mpc"]["status"][solverName(SolveStatus(i))] = solutions[i];
        j["mpc"]["slack_max"] = slack;
        j["mpc"]["max_residual"] = residuals.maximum;
        j["mpc"]["iterations_mean"] = steps.mean();
        j["mpc"]["iterations_max"] = steps.maximum;
        j["mpc"]["fallback"] = solutions[3] + solutions[4] + solutions[5] + solutions[6] + solutions[7];
    }
    j["raw_sample_count"] = {raw[0].n, raw[1].n};
    j["min_reserve_Nm"] = minReserve;
    j["pivot_limit_m_s2"] = pivotLimit(p);
    j["degraded_s"] = seconds(degraded * p.rate.dt);
    j["limited_s"] = seconds(limited * p.rate.dt);
    j["counts"]["pending"] = c.ir - c.arrivals - c.dropped;
    auto resolved = c.arrivals + c.dropped;
    j["loss_fraction"] =
        resolved ? Json(double(c.invalid + c.late + c.duplicate + c.dropped) / resolved) : Json(nullptr);
    return j;
}
Json performance(const std::vector<TimeSample> &times) {
    Json res;
    std::vector<double> v;
    v.reserve(times.size());
    auto add = [&](const char *name, auto member) {
        v.clear();
        for (auto &sample : times)
            if (sample.*member > 0)
                v.push_back(sample.*member);
        if (v.empty())
            return;
        std::sort(v.begin(), v.end());
        auto at = [&](double q) { return v[std::ceil(q * v.size()) - 1]; };
        res[name] = {
            {"calls", v.size()}, {"p50", at(.5)}, {"p95", at(.95)}, {"p99", at(.99)}, {"max", v.back()}};
    };
    add("sense", &TimeSample::sense);
    add("estimate", &TimeSample::estimate);
    add("control", &TimeSample::control);
    add("physics", &TimeSample::physics);
    add("step", &TimeSample::step);
    add("mpc", &TimeSample::solve);
    return res;
}
} // namespace traybot
