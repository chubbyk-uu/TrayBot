#include "tb/core.hpp"
namespace traybot {
namespace {
double pitchTangent(double angle) noexcept {
    // Keep a finite lever arm even in diagnostics continued after a fall.
    return std::tan(clip(angle, 85 * deg));
}
Quat quat(const M3 &R) {
    Eigen::Quaterniond q(R);
    return {q.w(), q.x(), q.y(), q.z()};
}
} // namespace
void Attitude::update(const Params &p, Observation &o) noexcept {
    const auto &s = o.sensors;
    auto &gyro = s.body.gyro;
    double w = gyro[1], v = p.r * ((s.wheels.rate[0] + s.wheels.rate[1]) * .5 + w);
    const double odometry = v;
    double dt = last < 0 ? 0 : seconds(o.now_us - last);
    if (p.adaptive) {
        // ZYX body kinematics, enabled above axle vibration. Use the
        // accelerometer as a slow drift reference only after contact settles.
        double rate =
            gyro[0] + pitchTangent(theta) * (gyro[1] * std::sin(roll) + gyro[2] * std::cos(roll));
        if (roll != 0 || std::abs(rate) > .015) {
            roll += .5 * (rate + rollRate) * dt;
            if (o.now_us > impactUntil + 150000 && std::abs(rate) < .02) {
                const auto &a = s.body.specific_force;
                double angle = std::atan2(a[1] - v * yawRate, a[2]);
                roll += dt * clip(angle - roll, .05);
                if (std::abs(roll) < .0001 && std::abs(rate) < .006)
                    roll = 0;
            }
            w = gyro[1] * std::cos(roll) - gyro[2] * std::sin(roll);
        }
        rollRate = rate;
    }
    theta += .5 * (pitchRate + w) * dt;
    // In the forward/vertical plane: f_x*cos(theta)+f_z*sin(theta) = dv/dt.
    // Integrate innovations to avoid differentiating the encoder signal.
    auto &f = s.body.specific_force;
    // At release the floor may not yet supply a normal force. Ignore that
    // incomplete interval and normalise by the vertical specific force during settling.
    if (aligned >= 0 && dt > 0) {

        double error = (v - wheelPrev) - (f[0] * std::cos(theta) + f[2] * std::sin(theta)) * dt;
        if (p.adaptive && o.now_us - aligned > 50000) {
            double split = p.r * (s.wheels.rate[0] - s.wheels.rate[1]) + p.track * gyro[2];
            if (std::abs(error) > .022 || std::abs(f[2] - p.g) > .72 * p.g || std::abs(split) > .12)
                impactUntil = o.now_us + 80000;
            if (o.now_us < impactUntil) {
                error = 0;
                // Angular momentum of the body about the moving axle. A wheel
                // can briefly spin freely, so the non-slip constraint is unreliable.
                const auto &u = o.previous_applied;
                const double moment = p.study == ControlStudy::Observer
                                          ? p.ml * p.g * std::sin(theta) * dt - impulse
                                          : (p.ml * p.g * std::sin(theta) - u.left - u.right) * dt;
                double change = moment - p.inertia * (w - pitchRate) +
                                2 * p.wheel.armature * ((odometry - wheelPrev) / p.r - (w - pitchRate));
                double predicted = vprev + change / p.ml;
                // Recover the encoder estimate smoothly once the two agree again.
                double delta = odometry - predicted;
                double weight = std::abs(split) < .05 && std::abs(f[2] - p.g) < .55 * p.g ? .14 : 0;
                v = predicted + weight * clip(delta, .12);
            }
        }
        double gain = (o.now_us - aligned == p.rate.imu) ? 1. / dt : .6;
        theta += clip(error * gain / std::max(.7 * p.g, f[2] * std::cos(theta) - f[0] * std::sin(theta)),
                      .15);
    }
    if (aligned < 0 && o.now_us >= 10000 && f[2] > .5 * p.g)
        aligned = o.now_us;
    double wz = gyro[2] * std::cos(theta) - gyro[0] * std::sin(theta);
    if (roll != 0)
        wz = (gyro[2] * std::cos(roll) + gyro[1] * std::sin(roll)) * std::cos(theta) -
             gyro[0] * std::sin(theta);
    // World vertical spin and the time derivative of ZYX heading differ in a bank.
    const double headingRate = p.study == ControlStudy::Observer
                                   ? (gyro[2] * std::cos(roll) + gyro[1] * std::sin(roll)) /
                                         std::max(std::cos(theta), std::cos(85 * deg))
                                   : wz;
    yaw += .5 * (yawDot + headingRate) * dt;
    yawDot = headingRate;
    impulse = 0.;
    distance += .5 * (vprev + v) * dt;
    yawRate = wz;
    pitchRate = w;
    wheelPrev = odometry;
    vprev = v;
    last = o.now_us;
    o.forward_mps = v;
    o.distance_m = distance;
    o.yaw_radps = wz;
    o.pitch_rad = theta;
    o.pitch_rate = w;
    M3 R = rz(yaw) * ry(theta);
    if (roll != 0)
        R = R * rx(roll);
    o.world_from_body = quat(R);
    o.world_from_tray = quat(R * ry(s.gimbal.angle[0]) * rx(s.gimbal.angle[1]));
}
MotorCommand applyLimits(const Params &p, MotorCommand request,
                         const std::array<double, 4> &speed) noexcept {
    auto a = values(request);
    for (int i = 0; i < 4; i++)
        a[i] = clip(a[i], (i < 2 ? p.wheel : p.gimbal).capacity(speed[i], a[i]));
    return motorsOf(a);
}
void Classical::reset(const Reset &) noexcept {
    held = {};
    trayTrim = {};
    info = {};
    supportObserver = {};
    shockLevel = lateralRisk = 0;
    pivotCorrection = 0;
    lateralUntil = -1;
    rollUntil = -1;
    rollImpact = peakBank = 0;
    loadMismatch = false;
    bank = leverRate = leverDerivative = vibration = 0;
    centerSpeed = loadTorque = 0;
    loadUntil = spinUntil = rejectUntil = -1;
    pivotResidual = extraAccel = predictedPivot = 0;
    jointFeedRate = {};
    turnCorrection = {};
    yawIntegral = yawBias = diff = path = tiltRate = wheelFF = axleSpeed = 0;
    steeringUntil = roughUntil = -1;
    course = {};
    profile = {};
    forward = {};
    turn = {};
    slowing = pauseMpc = false;
    target.setZero();
    rate.setZero();
    correction.setZero();
    worldRollRef = worldRollRate = 0;
}
double Classical::nominalBlend() const noexcept {
    if (!p.recovery || loadMismatch)
        return 0.;
    // Fade out the extra low-speed response before the fast roll controller.
    return std::clamp((1.6 - std::abs(info.demandV)) / .4, 0., 1.);
}
V2 Classical::feedback(const Observation &o) noexcept {
    V2 force = eigen(info.accel);
    if (mode == Mode::Level)
        force.setZero();
    else
        force[0] += pivotCorrection;
    bool have = o.ball.axis_valid[0] && o.ball.axis_valid[1];
    info.degraded = mode == Mode::ClosedLoop && !have;
    if (mode == Mode::ClosedLoop && have) {
        double blend = o.now_us < loadUntil || o.now_us < spinUntil ? nominalBlend() : 0.;
        const double wn = (p.sportDrive ? 2.6 : 2.0) + .5 * blend, zeta = .85;
        // The moving contact plane contributes -(5h/7+R) times the
        // angular acceleration to the local rolling equation.
        auto &gyro = o.sensors.tray.gyro;
        V2 compensated =
            eigen(o.ball.velocity) + (p.surface * 5. / 7 + p.radius) * V2(gyro[1], -gyro[0]);
        // Damp inertial motion relative to the center, including rotation of the tray axes.
        if (p.sportDrive)
            compensated += o.yaw_radps * V2(-o.ball.xy[1], o.ball.xy[0]);
        force -= 1.4 * (wn * wn * eigen(o.ball.xy) + 2 * zeta * wn * compensated);
    }
    return force;
}
void Classical::outer(const Observation &o) noexcept {
    if (stage != Stage::M2)
        track(o, shape(o));
    correction = feedback(compensate(o));
}
// Predict the fast component of pivot acceleration from the upcoming change
// of wheel torque. Leave persistent loads to the existing outer loop.
double Classical::pivotFeedforward(const Observation &o) noexcept {
    if (!info.support.valid || !info.support.torqueValid) {
        predictedPivot = 0.;
        return 0.;
    }
    const auto &D = p.lqr.D;
    const double h = p.hO - p.r;
    const double rolling = ((D(1, 1) - h * D(1, 0)) / p.r + D(0, 1) - h * D(0, 0)) / D.determinant();
    const double free = (p.ml - h * p.mass) / (p.mass * p.inertia - p.ml * p.ml);
    const auto &w = o.sensors.wheels.rate;
    auto delta = [&](int k, double request, double previous) {
        const double effort = clip(request, p.wheel.capacity(w[k], request));
        return (info.support.airborne[k] ? free : rolling) * (effort - previous);
    };
    predictedPivot *= std::exp(-p.servoFrequency() * seconds(p.rate.inner));
    predictedPivot +=
        delta(0, held.left, o.previous_applied.left) + delta(1, held.right, o.previous_applied.right);
    return clip(predictedPivot, ControlGains::pivotLimit);
}
void Classical::tray(const Observation &o) noexcept {
    const auto &j = o.sensors.gimbal;
    V2 angles = eigen(j.angle), vel = eigen(j.rate);
    // Transform the desired world normal through the yaw-following body frame.
    double baseRoll = bank, lateral = 0;
    if (mode != Mode::Level && o.now_us < lateralUntil)
        lateral = clip(o.forward_mps * (o.yaw_radps - info.demandYaw), 2.3);
    // A hard impact moves the axle faster than the tilt servo can follow.
    // Prefer measured pitch rate to differentiating a slipping wheel twice.
    double axial = (mode == Mode::Level || o.now_us >= loadUntil)
                       ? 0.
                       : pivotGain * clip(extraAccel, ControlGains::pivotLimit);
    // The axle can recoil in pitch well after roll has subsided. Use the
    // bank measured during the preceding fast roll response to scale the
    // existing, filtered estimate of pivot acceleration.
    constexpr Us recoil = 700000;
    if (o.now_us < rollUntil)
        peakBank = std::max(peakBank, std::abs(bank));
    else if (o.now_us >= rollUntil + recoil)
        peakBank = 0;
    info.pitchRecovery = peakBank > .05;
    if (info.pitchRecovery)
        axial +=
            std::clamp((peakBank - .05) / .05, 0., 1.) * .8 * clip(extraAccel, ControlGains::pivotLimit);
    // The additional pitch reference rate below already follows part of
    // the support motion. Reduce its direct acceleration term accordingly.
    double blend = mode == Mode::ClosedLoop && o.now_us < loadUntil ? nominalBlend() : 0.;
    info.loadResponse = blend > 0;
    axial -= (.1 * blend) * clip(extraAccel, ControlGains::pivotLimit);
    if ((p.study == ControlStudy::Pivot || p.study == ControlStudy::Coupled) && stage != Stage::M2)
        axial += pivotGain * pivotFeedforward(o);
    info.axial = axial;
    info.lateral = lateral;
    info.load = loadTorque;
    info.bank = baseRoll;
    bool impulse = o.now_us < spinUntil && o.now_us < lateralUntil;
    // A fast one-sided impact can lift a wheel long before the light curtain
    // observes a large error. Detect outward roll accompanied by unexpected yaw.
    double gx = o.sensors.body.gyro[0];
    if (p.recovery && mode == Mode::ClosedLoop && o.now_us < lateralUntil &&
        std::abs(o.forward_mps) > 1.6 && std::abs(gx) > .3 &&
        std::abs(o.yaw_radps - info.demandYaw) > .5 && gx * bank >= 0) {
        rollUntil = o.now_us + 300000;
        rollImpact = std::max(rollImpact, std::abs(gx));
    }
    info.rollRecovery = o.now_us < rollUntil;
    if (!info.rollRecovery)
        rollImpact = 0;
    double rollRate = info.rollRecovery ? clip(gx + o.yaw_radps * pitchTangent(o.pitch_rad), 1.) : 0.;
    // Isolate the normal target lead from roll-rate damping and wheel recovery.
    const bool worldRoll = p.v22.has(V22::WorldRoll) && mode != Mode::Level;
    double lead = p.v22.has(V22::NoLead) ? 0. : 1.25 * rollRate * std::min(1., rollImpact / .7);
    if (p.v22.has(V22::FadeLead) && lead != 0. && o.ball.axis_valid[1]) {
        // Positive normal lead accelerates the ball toward +y through gravity.
        // Preserve help toward the centre. Fade only on the endangered side.
        const double ahead = o.ball.xy[1] + .15 * o.ball.velocity[1];
        const double risk = std::copysign(1., lead) * ahead;
        lead *= std::clamp((.100 - risk) / .050, 0., 1.);
    }
    // Fused velocity has already observed the lateral impulse.
    double lateralGain = impulse ? (p.enhanced ? .40 : .85) : .60;
    V3 n = ry(-o.pitch_rad) * V3(correction.x() + axial + turnCorrection[0],
                                 correction.y() + turnCorrection[1] + lead + lateralGain * lateral, p.g);
    if (std::abs(baseRoll) > 1e-7)
        n = rx(-baseRoll) * n;
    target = {std::atan2(n.x(), n.z()), std::atan2(-n.y(), std::hypot(n.x(), n.z()))};
    for (int k = 0; k < 2; ++k)
        if (trayTrim[k] != 0)
            target[k] += trayTrim[k];
    info.trayTarget = pairOf(target); // Before the joint angle, rate and acceleration limits.
    V2 ref = eigen(info.angles);
    double dt = seconds(p.rate.inner), a = p.jointAccel;
    for (int k = 0; k < 2; k++) {
        const double limit = p.jointTargetLimit[k];
        if (k == 1 && worldRoll) {
            // Shape only the world-frame desired roll angle; cancel -baseRoll directly
            // without pushing terrain roll through the 20 rad/s^2 joint shaper.
            double err = clip(target[1] + baseRoll, p.soft) - worldRollRef;
            double braking = std::sqrt(2 * a * std::abs(err) + a * a * dt * dt * .25) - .5 * a * dt;
            double goal = std::copysign(std::min({p.jointSpeed, braking, std::abs(err) / dt}), err);
            worldRollRate += clip(goal - worldRollRate, a * dt);
            worldRollRef = clip(worldRollRef + worldRollRate * dt, p.soft);
            ref[1] = clip(worldRollRef - baseRoll, limit);
            rate[1] = worldRollRate;
            continue;
        }
        double err = clip(target[k], limit) - ref[k];
        double braking = std::sqrt(2 * a * std::abs(err) + a * a * dt * dt * .25) - .5 * a * dt;
        double goal = std::copysign(std::min({p.jointSpeed, braking, std::abs(err) / dt}), err);
        rate[k] += clip(goal - rate[k], a * dt);
        ref[k] = clip(ref[k] + rate[k] * dt, limit);
    }
    info.angles = pairOf(ref);
    V2 result;
    double pitch = o.pitch_rad + angles[0], roll = angles[1];
    if (std::abs(baseRoll) > 1e-7)
        roll += baseRoll;
    V2 grav{std::sin(pitch) * std::cos(roll), std::cos(pitch) * std::sin(roll)};
    for (int k = 0; k < 2; k++) {
        const double wn = (k == 1 && impulse && !p.v22.has(V22::FullRollWn))
                              ? (p.enhanced ? 32. : 28.)
                              : p.servoFrequency();
        constexpr double zeta = .85;
        // Differentiate only planned joint motion, never the quantized curtain feedback.
        double referenceRate = mode == Mode::Level ? 0 : jointFeedRate[k];
        if (k == 1 && worldRoll) {
            if (o.now_us < lateralUntil) {
                double bankRate = o.sensors.body.gyro[0] + o.yaw_radps * pitchTangent(o.pitch_rad);
                referenceRate += .5 * worldRollRate - bankRate;
            }
        } else {
            if (k == 1 && mode != Mode::Level && o.now_us < lateralUntil) {
                // Inertial roll damping. Increase the body-rate cancellation
                // for sustained rough travel, not an isolated wheel strike.
                double rough = std::clamp((vibration - .5) / .15, 0., 1.);
                referenceRate += .30 * rate[1] - (1.5 + .25 * rough) * o.sensors.body.gyro[0];
            }
            if (k == 1 && info.rollRecovery)
                referenceRate += .60 * rate[1] - 1.1 * rollRate;
        }
        if (k == 0 && mode != Mode::Level && o.now_us < loadUntil)
            referenceRate -= pitchRateGain * clip(o.pitch_rate - tiltRate, .45);
        if (k == 0 && info.loadResponse)
            referenceRate += ((p.enhanced ? .9 : .6) * blend) * rate[0];
        // The body-rate feedforward can keep driving outward even after the
        // position target stops. Fade only that component across the reserve.
        const double limit = p.jointTargetLimit[k];
        if (limit > p.soft && std::abs(angles[k]) > limit && angles[k] * referenceRate > 0)
            referenceRate *= std::max(0., (p.hard - std::abs(angles[k])) / (p.hard - limit));
        result[k] =
            p.jointI[k] * (wn * wn * (ref[k] - angles[k]) + 2 * zeta * wn * (referenceRate - vel[k])) -
            p.offsetMass * p.g * grav[k];
    }
    // Moving support creates an offset torque opposite the inertial acceleration.
    result += p.offsetMass * V2((info.accel[0] + axial) * std::cos(pitch) * std::cos(roll),
                                -(info.accel[1] + .5 * lateral) * std::cos(roll));
    held.pitch = result[0];
    held.roll = result[1];
}
double Shaper::advance(double desired, double speed, double accel, double jerk, double dt,
                       bool discreteStop) noexcept {
    double error = clip(desired, speed) - value;
    double stopping =
        std::sqrt(2 * jerk * std::abs(error) + jerk * jerk * dt * dt * .25) - jerk * dt * .5;
    if (discreteStop) {
        // With a held rate u, the last n increments sum to
        // dt * (n*u - jerk*dt*n*(n-1)/2). Invert this discrete sum.
        // A continuous stopping distance can alternate around the target
        // indefinitely and keep the safety shaper engaged during braking.
        const double n = std::max(1., std::ceil(stopping / (jerk * dt)));
        stopping = std::abs(error) / (n * dt) + .5 * jerk * dt * (n - 1.);
    }
    double next = std::copysign(std::min(accel, stopping), error);
    rate += clip(next - rate, jerk * dt);
    value += rate * dt;
    return value;
}
bool Classical::angleEdge(const Observation &o) const noexcept {
    const auto &gimbal = o.sensors.gimbal;
    for (int k = 0; k < 2; ++k) {
        const double q = gimbal.angle[k], dq = gimbal.rate[k];
        const bool ahead = p.v22.has(V22::AngleAhead);
        const double limit = ahead || p.v22.has(V22::AngleTarget) ? p.jointTargetLimit[k] : p.soft;
        const double travel = ahead && q * dq > 0 ? .08 * std::abs(dq) : 0.;
        if (std::abs(q) + travel > .95 * limit)
            return true;
    }
    return false;
}
MotionCommand Classical::shape(const Observation &o) noexcept {
    double dt = seconds(p.rate.outer);
    double v = o.reference.forward_mps, yaw = o.reference.yaw_radps;
    bool blind = !o.ball.axis_valid[0] || !o.ball.axis_valid[1];
    const bool angle = angleEdge(o);
    const bool edge = eigen(o.ball.xy).cwiseAbs().maxCoeff() > .12 * p.trayScale() ||
                      eigen(o.sensors.gimbal.rate).cwiseAbs().maxCoeff() > p.jointSpeed;
    // Do not keep driving into a large uncommanded turn. Use the normal
    // bounded deceleration, leaving the scoring reference untouched.
    if (o.now_us < course.activeUntil && std::abs(course.error) > .5)
        course.brakingUntil = o.now_us + 2000000;
    info.brakingRecovery = o.now_us <= course.brakingUntil && std::abs(course.error) > .075;
    // Only an angle-only warning can be decoupled from braking or QP dispatch.
    const bool stop = (blind && o.now_us > 50000) || edge || info.brakingRecovery;
    info.limited = stop || (angle && !p.v22.has(V22::AngleKeepCommand));
    pauseMpc = stop || (angle && !p.v22.has(V22::AngleKeepMpc));
    if (info.limited)
        slowing = true;
    info.guarded = false;
    if (stage == Stage::Drive || slowing) {
        const double limit =
            stage == Stage::Drive || !p.adaptive ? p.vNom : std::max(p.vNom, std::abs(v));
        if (stage == Stage::Drive && p.enhanced && p.sportDrive && p.impactGuard && !blind) {
            // Leave steering and acceleration headroom when the estimated ball is
            // moving outward. Keep the original driver request in the evaluator.
            double reach = (eigen(o.ball.xy) + .15 * eigen(o.ball.velocity)).norm();
            double joint = eigen(o.sensors.gimbal.angle).cwiseAbs().maxCoeff() / p.soft;
            double risk =
                std::clamp(std::max((reach / p.trayScale() - .055) / .065, (joint - .75) / .20), 0., 1.);
            // The first impact is unannounced. After strong shocks or banking, leave
            // headroom for the next wheel strike. Release gradually after smooth travel.
            double clear = std::clamp(seconds(o.now_us - roughUntil) / 2., 0., 1.);
            double safe = roughUntil < 0 ? p.vNom : p.standardSpeed + (p.vNom - p.standardSpeed) * clear;
            info.guarded = std::abs(v) > safe || risk > 0;
            v = clip(v, safe);
            v *= 1 - .55 * risk;
            yaw *= 1 - .75 * risk;
        }
        v = forward.advance(info.limited ? 0 : v, limit, p.aNom, p.jerk, dt, p.recovery);
        double yawAccel = p.yawAccel;
        if (p.sportDrive) {
            // Allow fast spins at rest. During braking the filtered speed can still be
            // high after the stick returns to center. Reserve bank for that transient.
            const double speed = std::max(std::abs(profile.back()), std::abs(v));
            const double accel = std::max(std::abs(info.accel[0]), std::abs(forward.rate));
            const double bound = p.yawNom / (1. + .25 * speed + .6 * std::min(1., accel / p.aNom));
            yaw = clip(yaw, std::min(bound, p.lateralAccel / std::max(.01, speed)));
            yawAccel /= 1. + (p.v22.has(V22::SportTurn) ? .4 : .6) * speed;
        }
        yaw = turn.advance(info.limited ? 0 : yaw, p.yawNom, yawAccel, p.yawJerk, dt, p.recovery);
        // After recovery, hand a settled command back to the automatic
        // profile. Shaping it twice stretches the subsequent braking ramp.
        if (p.adaptive && stage != Stage::Drive && !info.limited &&
            std::abs(v - o.reference.forward_mps) < 1e-8 &&
            std::abs(yaw - o.reference.yaw_radps) < 1e-8 && std::abs(forward.rate) < 1e-8 &&
            std::abs(turn.rate) < 1e-8)
            slowing = false;
    } else {
        // Differentiate the input profile, not the MPC-adjusted output. Mixing
        // the two can inject a very large derivative on entry to safety braking.
        forward = {v, (v - (p.adaptive ? forward.value : info.demandV)) / dt};
        turn = {yaw, (yaw - (p.adaptive ? turn.value : info.demandYaw)) / dt};
    }
    return {v, yaw};
}
void Classical::track(const Observation &o, MotionCommand reference) noexcept {
    double v = reference.forward_mps, yaw = reference.yaw_radps;
    double dt = seconds(p.rate.outer);
    // From the two rows of D, s=x+L*theta satisfies sdd=ml*g*theta/C.
    // Three causal low-pass stages make the desired pitch acceleration bounded.
    const auto &D = p.lqr.D;
    double C = D(1, 0) + p.r * D(0, 0), L = (D(1, 1) + p.r * D(0, 1)) / C;
    double speed = v, prev = profile.back();
    const double profileTime = p.v22.has(V22::Profile) ? .100 : ControlGains::profileTime;
    for (auto &z : profile) {
        z += (speed - z) * (1 - std::exp(-dt / profileTime));
        speed = z;
    }
    double a = (speed - prev) / dt, lean = C * a / (p.ml * p.g);
    double w = (lean - info.desiredPitch) / dt, alpha = (w - tiltRate) / dt;
    path += dt * .5 * (prev + speed);
    // Limit accumulated displacement after slip so the recovery does not demand a second surge.
    // Scale the recovery allowance with 50 ms of travel, bounded even during yaw loss.
    double allowance = p.enhanced ? std::clamp(.05 * std::abs(v), .09, .125) : .35;
    path = o.distance_m + clip(path - o.distance_m, allowance);
    double bank = -std::atan2(speed * yaw, std::hypot(p.g, a));
    double lastBank = -std::atan2(info.accel[1], std::hypot(p.g, info.accel[0]));
    // x_O = s + (h_O - r - L) * theta to first order.
    pivotCorrection = (p.hO - p.r - L) * alpha;
    double pitchRate = (std::atan2(a, p.g) - std::atan2(info.accel[0], p.g)) / dt - w;
    // Extra lateral lead compensates the measured bank lag at turn entry.
    jointFeedRate = {clip(pitchRate, p.jointSpeed),
                     clip(ControlGains::rollLead * (bank - lastBank) / dt, p.jointSpeed)};
    info.accel = {a, speed * yaw};
    info.desiredPitch = lean;
    tiltRate = w;
    info.distance = path - L * lean;
    axleSpeed = speed - L * w;
    wheelFF = p.r * (D(0, 0) * (a - L * alpha) + D(0, 1) * alpha);
    double err = yaw - o.yaw_radps;
    yawIntegral = clip(yawIntegral + err * dt, .35);
    diff = p.turnDrag * clip(yaw / ControlGains::dragSpeed, 1) + p.gains.yawP * err +
           p.gains.yawI * yawIntegral + p.gains.yawFF * (yaw - info.demandYaw) / dt;
    if ((p.sportDrive || p.enhanced) && mode != Mode::Level) {
        // O is h*lean ahead of the axle, whose speed is speed - L*w.
        // Its turning acceleration includes centripetal, Coriolis and yaw ramp terms.
        const double h = p.hO - p.r;
        turnCorrection = {-h * lean * yaw * yaw,
                          (2 * h - L) * w * yaw + h * lean * (yaw - info.demandYaw) / dt};
    }
    info.demandV = v;
    info.demandYaw = yaw;
}
Observation Classical::compensate(const Observation &o) const noexcept {
    Observation relative = o;
    if (o.now_us < lateralUntil && p.enhanced) {
        // The fused velocity follows the current gyro, without the optical filter lag.
        double rate = o.sensors.body.gyro[0] + o.yaw_radps * pitchTangent(o.pitch_rad);
        relative.ball.velocity[1] -= (5. / 7) * (p.hO - p.r) * rate;
    } else if (o.now_us < lateralUntil) {
        // Always regulate the actual tray center, including a sustained cross slope.
        relative.ball.velocity[1] +=
            (5. / 7 * p.surface + p.radius) * o.sensors.tray.gyro[0] - leverRate;
    }
    return relative;
}
void Classical::observeBank(const Observation &o) noexcept {
    const double lever = 5. / 7 * (p.hO - p.r), trayLever = 5. / 7 * p.surface + p.radius;
    const auto &q = o.world_from_body;
    bank = std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
    double bankRate = o.sensors.body.gyro[0] + o.yaw_radps * pitchTangent(o.pitch_rad);
    if (std::abs(bankRate) > .04)
        lateralUntil = o.now_us + 1400000;
    if (p.enhanced)
        return;
    double dt = seconds(p.rate.inner);
    double rate = lever * bankRate + trayLever * o.sensors.tray.gyro[0];
    // Match the constant-velocity optical filter bandwidth. This avoids
    // subtracting high frequency, instantaneous gyro motion from delayed IR.
    constexpr double wn = 28;
    leverDerivative += dt * (wn * wn * (rate - leverRate) - 1.414 * wn * leverDerivative);
    leverRate += dt * leverDerivative;
}
double Classical::loadCompensation(const Observation &o) noexcept {
    const auto &speeds = o.sensors.wheels.rate;
    // Reject a persistent external load. Eliminating motor torque from
    // the two longitudinal equations gives C*sdd = ml*g*theta - load.
    const auto &D = p.lqr.D;
    const double C = D(1, 0) + p.r * D(0, 0), L = (D(1, 1) + p.r * D(0, 1)) / C;
    double speed = o.forward_mps + L * o.pitch_rate, dt = seconds(p.rate.inner);
    double force = p.ml * p.g * std::sin(o.pitch_rad) - C * (speed - centerSpeed) / dt;
    centerSpeed = speed;
    // A sustained cross slope still needs load compensation. Suspend
    // the update only when left and right odometry disagree with yaw.
    double split = p.r * (speeds[0] - speeds[1]) + p.track * o.yaw_radps;
    if (std::abs(split) > .15) {
        spinUntil = o.now_us + 600000;
        // The load estimate must recover sooner than lateral damping. A
        // second obstacle may arrive while the machine is still climbing.
        rejectUntil = o.now_us + 25000;
    }
    double u =
        std::abs(force) > 2 * p.loadLimit() || o.now_us < rejectUntil || o.now_us < 150000 ? 0 : force;
    loadTorque += (u - loadTorque) * dt / .10;
    double load = loadTorque - clip(loadTorque, ControlGains::loadDeadband);
    double torque = .5 * (1 + p.lqr.K[1] / (p.ml * p.g)) * clip(load, p.loadLimit());
    if (std::abs(loadTorque) > .35) {
        loadUntil = o.now_us + 450000;
        // A negative apparent resistance while building speed can indicate
        // an inertia mismatch. Keep the conservative gain until reset.
        double a = info.accel[0];
        if (p.recovery && std::abs(a) > .35 && loadTorque * a < 0 && a * info.demandV > 0)
            loadMismatch = true;
    }
    // Residual velocity at the gimbal pivot relative to the nominal plan.
    double sine = clip(loadTorque / (p.r * p.mass * p.g), .5);
    double residual = o.forward_mps * std::sqrt(1 - sine * sine) - axleSpeed +
                      (p.hO - p.r) * (o.pitch_rate - tiltRate);
    extraAccel += (residual - pivotResidual - dt * extraAccel) / ControlGains::pivotTime;
    pivotResidual = residual;
    return torque;
}
double Classical::recoverHeading(const Observation &o, double differential) noexcept {
    // Integrate the Euler heading rate across a bank disturbance. Outside
    // this interval a long drive must not accumulate a gyro offset.
    const auto &gyro = o.sensors.body.gyro;
    double dt = seconds(p.rate.inner);
    double yaw =
        (gyro[2] * std::cos(bank) + gyro[1] * std::sin(bank)) / std::max(.75, std::cos(o.pitch_rad));
    double requested = stage == Stage::Drive ? turn.value : o.reference.yaw_radps;
    double rate = yaw - requested;
    const bool sport = stage == Stage::Drive && p.enhanced && p.sportDrive;
    const bool straight = sport && std::abs(requested) < .25 && std::abs(o.reference.yaw_radps) < .25;
    if (o.now_us >= lateralUntil && o.now_us >= course.activeUntil)
        course.error = course.previousRate = course.crossTrack = 0;
    course.error = clip(course.error + .5 * dt * (rate + course.previousRate), 1.57);
    course.previousRate = rate;
    // For a straight stick request integrate lateral drift only over the short
    // impact recovery window. Drop the line reference when the driver turns.
    if (straight)
        course.crossTrack = clip(course.crossTrack + dt * o.forward_mps * std::sin(course.error), .4);
    else
        course.crossTrack = 0;
    if (o.now_us < lateralUntil && std::abs(course.error) > (straight ? .02 : .105))
        course.activeUntil = o.now_us + 6000000;

    // Keep the normal one-wheel torque allocation during the impact.
    // Once roll has settled for 80 ms, restore heading without a torque step.
    double rollRate = gyro[0] + o.yaw_radps * pitchTangent(o.pitch_rad);
    if (std::abs(bank) > .012 || std::abs(rollRate) > .08)
        course.settlingUntil = o.now_us + 80000;
    bool active = o.now_us < course.activeUntil && o.now_us > course.settlingUntil;
    constexpr double blendTime = .080;
    course.blend += dt / blendTime * (double(active) - course.blend);
    if (!active && course.blend < 1.e-8)
        course.blend = 0;
    info.steeringRecovery = course.blend > 0;
    // Start with a heading response four times slower than the handover.
    // Gain 1 rad/(s m), smoothly reverse its sign through zero speed.
    double lateral = course.crossTrack * clip(o.forward_mps / .3, 1.);
    double target = clip(requested - course.error * (.25 / blendTime) - lateral, p.yawNom);
    return differential + course.blend * (10. * (target - yaw) - differential);
}
// Experimental feedback for a transient disturbance. The two leaky peak
// detectors use the natural time scale of the configured pendulum. A yaw
// impulse or a growing bank reserves authority for lateral recovery.
double Classical::impactTorque(const Observation &o, double pitchError, double rateError) noexcept {
    const auto &s = info.support;
    if (!s.valid || o.now_us <= 150000)
        return 0;
    const double tau = std::sqrt(p.inertia / (p.ml * p.g));
    const double dt = seconds(p.rate.inner);
    const double shock = std::abs(o.sensors.body.specific_force[2] / p.g - 1.);
    const double excitation = (s.airborne[0] || s.airborne[1]) ? 1. : shock;
    shockLevel = std::max(std::clamp((excitation - .4) / .55, 0., 1.), shockLevel - dt / (3 * tau));

    const double rollSpeed = o.sensors.body.gyro[0] + o.yaw_radps * pitchTangent(o.pitch_rad);
    const double projected = bank + tau * rollSpeed;
    const double turn = o.forward_mps * (o.yaw_radps - info.demandYaw);
    // Quasi-static tipping acceleration provides a scale, not a stability guarantee.
    const double tip = p.g * .5 * p.track / (p.r + p.ml / p.mass);
    const double risk = (std::abs(turn) + p.g * std::abs(projected)) / tip;
    lateralRisk = std::max(risk, lateralRisk - .5 * (dt / tau));
    double weight = std::min(1., 2. * shockLevel) * std::clamp(1. - lateralRisk / .65, 0., 1.);
    if (p.impactFeedback == ImpactFeedback::Weighted) {
        // A sustained load can require steady lean. Leave the nominal controller
        // in charge there and whenever the ball needs the available authority.
        if (!o.ball.axis_valid[0] || !o.ball.axis_valid[1])
            return 0;
        const double reach = (eigen(o.ball.xy) + tau * eigen(o.ball.velocity)).norm();
        weight *= std::clamp(1. - std::abs(loadTorque) / 1.5, 0., 1.);
        weight *= std::clamp(1. - reach / .05, 0., 1.);
    }
    return -.5 * p.lqr.K[1] * weight * (pitchError + tau * rateError);
}
void Classical::wheels(const Observation &o) noexcept {
    Eigen::Vector4d x{o.distance_m - info.distance, o.pitch_rad - info.desiredPitch,
                      o.forward_mps - axleSpeed, o.pitch_rate - tiltRate};
    double common = (wheelFF - p.lqr.K.dot(x)) / 2;
    auto speeds = o.sensors.wheels.rate;
    if (p.adaptive && stage != Stage::M1)
        common += loadCompensation(o);
    double heading = diff;
    if (p.adaptive) {
        // Tyre scrub depends on the contact patch. When the yaw error persists
        // beyond the nominal response, retain rate feedback through a reversal.
        const double error = info.demandYaw - o.yaw_radps;
        if (o.now_us < lateralUntil) {
            heading += p.gains.steering * ((p.enhanced ? 14. : 11.) * error + 15. * yawIntegral);
            yawBias = 0;
        } else {
            yawBias += (error - yawBias) * seconds(p.rate.inner) / .060;
            if (std::abs(yawBias) > .060)
                steeringUntil = o.now_us + 4000000;
            if (o.now_us < steeringUntil)
                heading += p.gains.steering * 10. * error;
        }
    }
    if (p.recovery && stage != Stage::M1)
        heading = recoverHeading(o, heading);
    const double scale = p.impactScale();
    const double gravity = p.g / 9.81;
    double d;
    // An unloaded motor approaching no-load speed must not consume
    // the yaw authority of its partner. Leave each wheel its own limit.
    info.unloading = 0;
    if (p.adaptive && o.now_us > 150000 && stage != Stage::M1)
        info.unloading = std::clamp((5. - o.sensors.body.specific_force[2] / gravity) / 3., 0., 1.);
    if (o.now_us < lateralUntil) {
        // At speed, an unwanted turn quickly pulls the tray sideways.
        // Give steering more of the differential request on a hard impact.
        // Each wheel still goes through its own continuous torque/speed limit.
        const bool recovering = o.now_us < rollUntil;
        const double extra =
            recovering ? std::clamp(4. * (std::abs(o.forward_mps) - 1.85), 0., 1.6) : 0.;
        d = clip(heading, scale * (5.5 + extra));
        // During a pronounced loss of vertical specific force, yaw
        // authority is very small. Keep wheel momentum available for pitch.
        double flight = info.unloading;
        d *= 1. - flight;
        // Near the bank extremum steering with one loaded wheel can brake
        // the axle sharply. Reserve some longitudinal force until roll reverses.
        if (o.now_us < spinUntil && bank * o.yaw_radps >= 0) {
            double band = recovering ? .75 : .4;
            d *= 1. - (p.enhanced ? .27 : .24) *
                          std::clamp(1. - std::abs(o.sensors.body.gyro[0]) / band, 0., 1.);
        }
        common += flight * (scale * 9.) * clip((o.pitch_rate - tiltRate) / .4, 1.);
    } else {
        double reserve =
            std::min(p.wheel.capacity(speeds[0], common), p.wheel.capacity(speeds[1], common));
        d = clip(heading, std::max(0., reserve - std::abs(common)));
    }
    if (p.impactFeedback != ImpactFeedback::Off)
        common += impactTorque(o, x[1], x[3]);
    if (stage == Stage::Drive && p.enhanced && p.sportDrive && o.now_us < spinUntil &&
        o.now_us < lateralUntil) {
        // When wheel speeds disagree with the gyro, a rising bank makes the
        // fore-aft velocity estimate less reliable. Retain pitch and pitch-rate
        // feedback while reducing the gain on the speed residual. No change
        // to the driver's setpoint or the continuous motor envelope.
        const double predicted = bank + .14 * o.sensors.body.gyro[0];
        const double severity = std::clamp((std::abs(predicted) - .015) / .065, 0., 1.);
        common -= 2. * x[2] * severity;
    }
    const double trimLimit = 2.8 * scale;
    // A loaded axle that drops into a groove can lose its climbing torque
    // as the wheel spins up. Retain drive only against a measured resistance.
    // Leave enough for steering and slip correction, then use the shared
    // continuous torque/speed limiter on each wheel without exception.
    if (info.unloading > 0) {
        const double direction = info.demandV < 0 ? -1. : 1.;
        double resistance = std::max(0., direction * loadTorque - 1.5 * scale);
        double room = std::max(0., p.wheel.limit + std::abs(d) + trimLimit - direction * common);
        common += direction * std::min(8. * (info.unloading * resistance), room);
    }
    held.left = common - d;
    held.right = common + d;
    if (p.adaptive) {
        // A free-spinning wheel has the opposite velocity feedback sign to a
        // grounded inverted pendulum. Reduce torque only outside the slip band.
        auto trim = [&](int k) {
            double slip = p.r * (speeds[k] + o.sensors.body.gyro[1]) - o.forward_mps +
                          (k == 0 ? .5 : -.5) * p.track * o.yaw_radps;
            return clip(2.2 * (slip - clip(slip, .04)), trimLimit);
        };
        info.spinTrim = {trim(0), trim(1)};
        held.left -= info.spinTrim[0];
        held.right -= info.spinTrim[1];
        // On fast, nearly straight travel, a falling wheel can lose
        // angular speed before it meets the far lip of a gap. A small
        // outward roll and reduced specific force identify that interval.
        // Keep the landing wheel turning without accelerating its partner.
        info.descentDrive = {};
        const double wx = o.sensors.body.gyro[0], fz = o.sensors.body.specific_force[2] / gravity;
        if (stage != Stage::M1 &&
            std::abs(o.forward_mps) > (p.study == ControlStudy::Impact ? p.standardSpeed : p.vNom) &&
            std::abs(o.yaw_radps - info.demandYaw) < .15 && fz > 5. && fz < 9. && std::abs(wx) > .1 &&
            std::abs(bank) < .08 && bank * wx >= 0) {
            const double direction = std::copysign(1., o.forward_mps);
            const double split = p.r * (speeds[0] - speeds[1]) + p.track * o.yaw_radps;
            const double slip = direction * (wx < 0 ? split : -split);
            const double lead = 8. * p.track * std::abs(wx);
            info.descentDrive[wx < 0 ? 0 : 1] = direction * std::clamp(3. * (lead - slip), 0., 3.);
            held.left += info.descentDrive[0];
            held.right += info.descentDrive[1];
        }
        if ((p.study == ControlStudy::Allocation || p.study == ControlStudy::Coupled) &&
            stage != Stage::M1) {
            const auto wheel = allocateWheels(p, o, info.support, {held.left, held.right}, bank,
                                              info.demandYaw, x[2], x[3]);
            held.left = wheel[0];
            held.right = wheel[1];
        }
    }
}
MotorCommand Classical::update(const Observation &o, Due due) noexcept {
    if ((p.enhanced || p.impactFeedback != ImpactFeedback::Off) && stage != Stage::M1 &&
        stage != Stage::M2)
        info.support = supportObserver.update(p, o);
    if (!due.inner)
        return held;
    if (p.adaptive)
        observeBank(o);
    if (p.enhanced && p.sportDrive && stage == Stage::Drive) {
        const double z = o.sensors.body.specific_force[2];
        // Bound each sample so that a single high-g outlier cannot switch
        // the tray response. The time constant is independent of physics dt.
        double deviation = std::min(std::abs(z / p.g - 1.), 1.);
        vibration += seconds(p.rate.inner) / .5 * (deviation - vibration);
        if (p.impactGuard && o.now_us > 150000 && (std::abs(z - p.g) > 4 * p.g || std::abs(bank) > .055))
            roughUntil = o.now_us + 7000000;
    }
    if (due.outer && stage != Stage::M1)
        outer(o);
    if (stage != Stage::M2)
        wheels(o);
    if (stage != Stage::M1)
        tray(o);
    return held;
}
} // namespace traybot
namespace traybot {
namespace {
// Symmetric jerk-limited change from zero to v. Short commands use triangular acceleration.
double curve(double t, double v, double a, double jerk) noexcept {
    if (t <= 0 || v == 0)
        return 0;
    if (v < 0)
        return -curve(t, -v, a, jerk);
    double peak = std::min(a, std::sqrt(v * jerk)), ramp = peak / jerk, coast = v / peak;
    if (t < ramp)
        return jerk * t * t * .5;
    if (t < coast)
        return peak * (t - .5 * ramp);
    double remain = std::max(0., coast + ramp - t);
    return v - .5 * jerk * remain * remain;
}
} // namespace
MotionCommand trajectory(const Params &p, const Scenario &s, Us time) noexcept {
    double t = seconds(time), a = s.stress ? p.aStress : p.aNom;
    double v = curve(t - 2, s.speed, a, p.jerk) - curve(t - 11, s.speed,
                                                        s.maneuver == Maneuver::Brake ? p.aStress : a,
                                                        s.maneuver == Maneuver::Brake ? 8. : p.jerk);
    double yaw = curve(t - 6, std::abs(s.yaw), p.yawAccel, p.yawJerk) -
                 curve(t - 9, std::abs(s.yaw), p.yawAccel, p.yawJerk);
    if (s.maneuver == Maneuver::Slalom)
        yaw -= curve(t - 9.9, std::abs(s.yaw), p.yawAccel, p.yawJerk) -
               curve(t - 11.2, std::abs(s.yaw), p.yawAccel, p.yawJerk);
    return {v, s.yaw < 0 ? -yaw : yaw};
}
} // namespace traybot
