#include "tb/eval.hpp"
#include "tb/mpc.hpp"
namespace traybot {
void RoadScore::observe(const Frame &f, const Params &p, Us duration) noexcept {
    const auto &t = f.truth;
    Us now = f.t + f.dt;
    double r = eigen(t.ball).norm();
    // The held reference belongs to the start of the interval.
    double forward = priorSpeed, yaw = priorYaw;
    priorSpeed = t.forward;
    priorYaw = t.yaw;
    elapsed += f.dt;
    if (r <= .015)
        inside15 += f.dt;
    if (r <= .03)
        inside30 += f.dt;
    if (f.t >= duration - 1000000)
        finalSecond.add(1000 * r);
    if (f.t >= 10800000 && f.t < 11200000)
        reversal.add(std::abs(yaw - f.obs.reference.yaw_radps));
    // Measure distance along the horizontal path until the first interval
    // of 0.5 s that stays below 5 cm/s. Never treat a zero crossing as a stop.
    if (f.t >= 11000000 && brakeEnd < 0) {
        if (f.t == 11000000)
            brakeSpeed = t.forward;
        brakeDistance += std::hypot(t.x - previousPosition[0], t.y - previousPosition[1]);
        if (std::abs(t.forward) <= .05) {
            if (brakeBegin < 0) {
                brakeBegin = now;
                firstStopDistance = brakeDistance;
            }
            if (now - brakeBegin >= 500000)
                brakeEnd = brakeBegin;
        } else
            brakeBegin = -1;
    }
    previousPosition = {t.x, t.y};
    if (f.truth.push[0] != 0 || f.truth.push[1] != 0) {
        if (pushingUntil < 0)
            pushPitch = f.prePitch;
        pushingUntil = now;
        for (int k = 0; k < 2; ++k)
            impulse[k] += t.push[k] * seconds(f.dt);
    }
    if (pushingUntil >= 0) {
        if (f.t < Pulse::start + 2000000)
            pushBall.add(r);
        if (now > pushingUntil && pushRecovery < 0) {
            if (r <= .015 && std::abs(t.forward - f.obs.reference.forward_mps) <= .1 &&
                std::abs(t.yaw - f.obs.reference.yaw_radps) <= .1 &&
                std::abs(t.pitch - pushPitch) <= 2 * deg) {
                if (pushStable < 0)
                    pushStable = now;
                if (now - pushStable >= 500000)
                    pushRecovery = pushStable - pushingUntil;
            } else
                pushStable = -1;
        }
    }
    highSpeed = std::max(highSpeed, t.forward);
    lowSpeed = std::min(lowSpeed, t.forward);
    if (r > peak) {
        peak = r;
        peakAt = now;
    }
    if (t.lean > lean) {
        lean = t.lean;
        peakTiltAt = now;
    }
    maxX = std::max(maxX, t.x);
    maxY = std::max(maxY, std::abs(t.y));
    high = std::max(high, t.z - p.r);
    low = std::min(low, t.z - p.r);
    roll = std::max(roll, std::abs(t.roll));
    clearance = std::max(clearance, t.ballHeight - p.radius);
    if (entry < 0 && std::max(t.wheelX[0], t.wheelX[1]) >= road.start - p.r) {
        entry = now;
        entrySpeed = t.forward;
    }
    if (exit < 0 && std::min(t.wheelX[0], t.wheelX[1]) >= road.end() + p.r)
        exit = now;
    if (exit >= 0 && recovery < 0) {
        if (r <= .015) {
            if (backInside < 0)
                backInside = now;
            if (now - backInside >= 500000)
                recovery = backInside - exit;
        } else
            backInside = -1;
    }
    for (int i = 0; i < 2; i++) {
        offMap |= t.wheelX[i] < -2 + p.r || t.wheelX[i] > road.lastX() - p.r ||
                  std::abs(t.wheelY[i]) > road.halfY() - .5 * p.support.wheelWidth - .0025;
        peakNormal[i] = std::max(peakNormal[i], t.normal[i]);
        // A single wheel must actually pass over its assigned feature.
        // The road owns the obstacle coordinates, even for a wider axle.
        double lateral = t.wheelY[i] - (i == 0 ? 1 : -1) * road.track / 2;
        closest[i] = std::min(closest[i], std::hypot(t.wheelX[i] - road.targetCenter(i), lateral));
    }
    if (entry < 0)
        return;
    if (exit < 0 || now - exit <= 500000) {
        speedError.add(std::abs(forward - f.obs.reference.forward_mps));
        yawError.add(std::abs(yaw - f.obs.reference.yaw_radps));
        ball.add(r);
        speedMin = std::min(t.forward, speedMin);
        speedMax = std::max(t.forward, speedMax);
    }
    for (int i = 0; i < 3; i++) {
        bool light = i == 2 ? t.ballHeight > p.radius + .001 : t.normal[i] < 1.;
        current[i] = light ? current[i] + f.dt : 0;
        longest[i] = std::max(longest[i], current[i]);
        unload[i] += light ? f.dt : 0;
    }
}
Json RoadScore::result() const {
    auto at = [](Us t) -> Json { return t < 0 ? Json(nullptr) : Json(seconds(t)); };
    auto measured = [&](double x) -> Json { return entry < 0 ? Json(nullptr) : Json(x); };
    bool aligned = true;
    if (road.kind == "pit" || road.mixed() || road.side != "both") {
        if (road.side != "right")
            aligned &= closest[0] <= .10;
        if (road.side != "left")
            aligned &= closest[1] <= .10;
    }
    Json j = road.config();
    j["brake_distance_m"] = brakeEnd >= 0 ? Json(firstStopDistance) : Json(nullptr);
    j["brake_time_s"] = at(brakeEnd >= 0 ? brakeEnd - 11000000 : -1);
    j["brake_entry_mps"] = elapsed > 11000000 ? Json(brakeSpeed) : Json(nullptr);
    j["reverse_yaw_mae"] = reversal.n ? Json(reversal.mean()) : Json(nullptr);
    j["pulse_Ns"] = impulse;
    j["push_peak_mm"] = pushBall.n ? Json(1000 * pushBall.maximum) : Json(nullptr);
    j["push_recovery_s"] = at(pushRecovery);
    j["inside_15_fraction"] = double(inside15) / std::max<Us>(1, elapsed);
    j["inside_30_fraction"] = double(inside30) / std::max<Us>(1, elapsed);
    j["recovery_15_s"] = at(recovery);
    j["last_second_ball_rms_mm"] = finalSecond.n ? Json(finalSecond.rms()) : Json(nullptr);
    j["min_speed_mps"] = lowSpeed;
    j["max_speed_mps"] = highSpeed;
    j.update({{"covered", entry >= 0 && exit >= 0 && aligned && !offMap},
              {"on_target", aligned},
              {"off_map", offMap},
              {"entry_s", at(entry)},
              {"clear_s", at(exit)},
              {"entry_mps", measured(entrySpeed)},
              {"max_x_m", maxX},
              {"max_abs_y_m", maxY},
              {"axle_min_m", low},
              {"axle_max_m", high},
              {"closest_center_m", closest},
              {"max_roll_deg", roll / deg},
              {"peak_ball_s", at(peakAt)},
              {"peak_tilt_s", at(peakTiltAt)},
              {"max_clearance_mm", clearance * 1000},
              {"peak_normal_N", peakNormal},
              {"local_speed_mae", measured(speedError.mean())},
              {"local_yaw_mae", measured(yawError.mean())},
              {"local_speed_min", measured(speedMin)},
              {"local_speed_max", measured(speedMax)},
              {"local_ball_rms_mm", measured(1000 * ball.rms())},
              {"local_ball_peak_mm", measured(1000 * ball.maximum)}});
    for (int i = 0; i < 3; i++) {
        j["unload_ms"].push_back(unload[i] * .001);
        j["longest_unload_ms"].push_back(longest[i] * .001);
    }
    return j;
}
void Evaluation::write(const Frame &f) noexcept {
    const auto &t = f.truth;
    Us now = f.t + f.dt;
    double radius = eigen(t.ball).norm();
    ++samples;
    ++radialBins[radius <= .005 ? 0 : radius <= .010 ? 1 : radius <= .020 ? 2 : radius <= .050 ? 3 : 4];
    if (road)
        road->observe(f, p, sc.duration);
    auto &m = f.info.prediction;
    if (p.rate.at(f.t).outer && m.status != SolveStatus::Off) {
        ++solutions[int(m.status)];
        if (m.iterations > 0) {
            steps.add(m.iterations);
            residuals.add(m.residual);
            for (size_t i = 0; i < slack.size(); i++)
                slack[i] = std::max(slack[i], m.slack[i]);
        }
    }
    cost.add(f, p.rate.at(f.t).actuator, seconds(p.rate.motor));
    tilt.add(t.lean / deg);
    rad.add(radius);
    const auto &initial = envOrigin;
    maxTravel = std::max(maxTravel, std::hypot(t.x - initial[0], t.y - initial[1]));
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
    // Do not terminate on a scoring threshold. Record the first instant
    // at which even an error-free remainder cannot meet its full window.
    if (violation < 0 && (sc.stage == Stage::M3 || sc.stage == Stage::M4)) {
        if (radius > .100)
            violationMetric = "ball_peak_mm";
        else if (rad.squares * f.dt > .03 * .03 * sc.duration)
            violationMetric = "ball_rms_mm";
        else if (velocityError.sum * f.dt > .1 * 1300000)
            violationMetric = "speed_mae";
        else if (yawError.sum * f.dt > .1 * 1500000)
            violationMetric = "yaw_mae";
        else if (stop.sum * f.dt > .05 * 1000000)
            violationMetric = "stop_mae";
        if (violationMetric)
            violation = now;
    }
    previousForward = t.forward;
    previousYaw = t.yaw;
    degraded += f.info.degraded;
    limited += f.info.limited;
    guarded += f.info.guarded;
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
        sat |= f.saturated(i);
        if (p.rate.at(f.t).actuator)
            minReserve[i] = std::min(
                minReserve[i],
                (i < 2 ? p.wheel : p.gimbal).capacity(f.rates[i], app[i] == 0 ? req[i] : app[i]) -
                    std::abs(app[i]));
        if (f.t >= sc.duration - 2000000)
            lastPeakTorque = std::max(lastPeakTorque, std::abs(app[i]));
    }
    if (sat) {
        ++saturated;
        if (firstSaturation < 0)
            firstSaturation = f.t;
    }
    double power = 0;
    for (int i = 0; i < 2; ++i) {
        slip.add(t.slip[i]);
        if (t.normal[i] > 0)
            contactSlip.add(t.slip[i]);
        const double watts = app[i] * f.rates[i];
        power += watts;
        drivePeak = std::max(drivePeak, watts);
        brakePeak = std::max(brakePeak, -watts);
    }
    netBrakePeak = std::max(netBrakePeak, -power);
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
              {"contact_slip_rms_mps", contactSlip.rms()},
              {"wheel_drive_peak_W", drivePeak},
              {"wheel_brake_peak_W", brakePeak},
              {"net_wheel_brake_peak_W", netBrakePeak},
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
    for (auto count : radialBins)
        j["ball_zone_fraction"].push_back(samples ? double(count) / samples : 0.);
    if (road) {
        j["road"] = road->result();
        if (sc.stage != Stage::Drive) {
            ok &= j.at("road").at("covered").get<bool>();
            j["pass"] = ok;
        }
    }
    if (env.observeTilt) {
        j["tilt_study"] = {{"first_35_s", stamp(env.firstTilt)}, {"other_checks_pass", ok}};
        ok &= env.firstTilt < 0;
        j["pass"] = ok;
    }
    if (!ok) {
        j["failure_s"] = j.at("duration_s");
        j["first_violation_s"] = violation >= 0 ? stamp(violation) : j.at("duration_s");
        if (violationMetric)
            j["first_violation"] = violationMetric;
        else if (env.end != End::Time)
            j["first_violation"] = reason(env.end);
        else if (road && !j["road"].at("covered").get<bool>())
            j["first_violation"] = "missed";
        else
            j["first_violation"] = "window";
    }
    if (env.observeTilt && env.firstTilt >= 0 &&
        (env.firstTilt < env.last().t + env.last().dt || env.end == End::Time)) {
        j["failure_s"] = stamp(env.firstTilt);
        if (violation < 0 || violation > env.firstTilt) {
            j["first_violation_s"] = stamp(env.firstTilt);
            j["first_violation"] = "tilt";
        }
    }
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
    if (std::any_of(solutions.begin(), solutions.end(), [](auto count) { return count != 0; })) {
        for (int i = 1; i < 8; i++)
            j["mpc"]["status"][solverName(SolveStatus(i))] = solutions[i];
        j["mpc"]["slack_max"] = slack;
        j["mpc"]["max_residual"] = residuals.maximum;
        j["mpc"]["iterations_mean"] = steps.mean();
        j["mpc"]["iterations_max"] = steps.maximum;
        j["mpc"]["fallback"] = solutions[3] + solutions[4] + solutions[5] + solutions[6] + solutions[7];
    }
    if (env.warning >= 0)
        j["mujoco_warning"] = env.warning;
    j["raw_sample_count"] = {raw[0].n, raw[1].n};
    j["min_reserve_Nm"] = minReserve;
    j["pivot_limit_m_s2"] = pivotLimit(p);
    j["degraded_s"] = seconds(degraded * p.rate.dt);
    j["limited_s"] = seconds(limited * p.rate.dt);
    j["guarded_s"] = seconds(guarded * p.rate.dt);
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
