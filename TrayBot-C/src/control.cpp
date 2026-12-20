#include "tb/core.hpp"
namespace traybot {
namespace {
Quat quat(const M3 &R) {
    Eigen::Quaterniond q(R);
    return {q.w(), q.x(), q.y(), q.z()};
}
} // namespace
void Attitude::update(const Params &p, Observation &o) noexcept {
    const auto &s = o.sensors;
    auto &gyro = s.body.gyro;
    double w = gyro[1], v = p.r * ((s.wheels.rate[0] + s.wheels.rate[1]) * .5 + w);
    double dt = last < 0 ? 0 : seconds(o.now_us - last);
    theta += .5 * (pitchRate + w) * dt;
    // In the forward/vertical plane: f_x*cos(theta)+f_z*sin(theta) = dv/dt.
    // Integrate innovations to avoid differentiating the encoder signal.
    auto &f = s.body.specific_force;
    // At release the floor may not yet supply a normal force. Ignore that
    // incomplete interval and normalise by the vertical specific force during settling.
    if (aligned >= 0 && dt > 0) {

        double error = (v - vprev) - (f[0] * std::cos(theta) + f[2] * std::sin(theta)) * dt;
        double gain = (o.now_us - aligned == p.rate.imu) ? 1. / dt : .6;
        theta += clip(error * gain / std::max(.7 * p.g, f[2] * std::cos(theta) - f[0] * std::sin(theta)),
                      .15);
    }
    if (aligned < 0 && o.now_us >= 10000 && f[2] > .5 * p.g)
        aligned = o.now_us;
    double wz = gyro[2] * std::cos(theta) - gyro[0] * std::sin(theta);
    yaw += .5 * (yawRate + wz) * dt;
    distance += .5 * (vprev + v) * dt;
    yawRate = wz;
    pitchRate = w;
    vprev = v;
    last = o.now_us;
    o.forward_mps = v;
    o.distance_m = distance;
    o.yaw_radps = wz;
    o.pitch_rad = theta;
    o.pitch_rate = w;
    M3 R = rz(yaw) * ry(theta);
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
    info = {};
    pivotCorrection = 0;
    jointFeedRate = {};
    yawIntegral = diff = path = tiltRate = wheelFF = axleSpeed = 0;
    profile = {};
    forward = {};
    turn = {};
    slowing = false;
    target.setZero();
    rate.setZero();
    correction.setZero();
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
        constexpr double wn = 2.0, zeta = .85;
        // The moving contact plane contributes -(5h/7+R) times the
        // angular acceleration to the local rolling equation.
        auto &gyro = o.sensors.tray.gyro;
        V2 compensated =
            eigen(o.ball.velocity) + (p.surface * 5. / 7 + p.radius) * V2(gyro[1], -gyro[0]);
        force -= 1.4 * (wn * wn * eigen(o.ball.xy) + 2 * zeta * wn * compensated);
    }
    return force;
}
void Classical::outer(const Observation &o) noexcept {
    if (stage != Stage::M2)
        track(o, shape(o));
    correction = feedback(o);
}
void Classical::tray(const Observation &o) noexcept {
    const auto &j = o.sensors.gimbal;
    V2 angles = eigen(j.angle), vel = eigen(j.rate);
    // Transform the desired world normal through the yaw-following body frame.
    V3 n = ry(-o.pitch_rad) * V3(correction.x(), correction.y(), p.g);
    target = {std::atan2(n.x(), n.z()), std::atan2(-n.y(), std::hypot(n.x(), n.z()))};
    V2 ref = eigen(info.angles);
    double dt = seconds(p.rate.inner), a = p.jointAccel;
    for (int k = 0; k < 2; k++) {
        double err = clip(target[k], p.soft) - ref[k];
        double braking = std::sqrt(2 * a * std::abs(err) + a * a * dt * dt * .25) - .5 * a * dt;
        double goal = std::copysign(std::min({p.jointSpeed, braking, std::abs(err) / dt}), err);
        rate[k] += clip(goal - rate[k], a * dt);
        ref[k] = clip(ref[k] + rate[k] * dt, p.soft);
    }
    info.angles = pairOf(ref);
    V2 result;
    double pitch = o.pitch_rad + angles[0], roll = angles[1];
    V2 grav{std::sin(pitch) * std::cos(roll), std::cos(pitch) * std::sin(roll)};
    for (int k = 0; k < 2; k++) {
        constexpr double wn = 20., zeta = .85;
        // Differentiate only planned joint motion, never the quantized curtain feedback.
        double referenceRate = mode == Mode::Level ? 0 : jointFeedRate[k];
        result[k] =
            p.jointI[k] * (wn * wn * (ref[k] - angles[k]) + 2 * zeta * wn * (referenceRate - vel[k])) -
            p.offsetMass * p.g * grav[k];
    }
    // Moving support creates an offset torque opposite the inertial acceleration.
    result += p.offsetMass *
              V2(info.accel[0] * std::cos(pitch) * std::cos(roll), -info.accel[1] * std::cos(roll));
    held.pitch = result[0];
    held.roll = result[1];
}
double Shaper::advance(double desired, double speed, double accel, double jerk, double dt) noexcept {
    double error = clip(desired, speed) - value;
    double stopping =
        std::sqrt(2 * jerk * std::abs(error) + jerk * jerk * dt * dt * .25) - jerk * dt * .5;
    double next = std::copysign(std::min(accel, stopping), error);
    rate += clip(next - rate, jerk * dt);
    value += rate * dt;
    return value;
}
MotionCommand Classical::shape(const Observation &o) noexcept {
    double dt = seconds(p.rate.outer);
    double v = o.reference.forward_mps, yaw = o.reference.yaw_radps;
    bool blind = !o.ball.axis_valid[0] || !o.ball.axis_valid[1];
    bool edge = eigen(o.ball.xy).cwiseAbs().maxCoeff() > .12 ||
                eigen(o.sensors.gimbal.angle).cwiseAbs().maxCoeff() > .95 * p.soft ||
                eigen(o.sensors.gimbal.rate).cwiseAbs().maxCoeff() > p.jointSpeed;
    info.limited = (blind && o.now_us > 50000) || edge;
    if (info.limited)
        slowing = true;
    if (stage == Stage::Drive || slowing) {
        v = forward.advance(info.limited ? 0 : v, p.vNom, p.aNom, p.jerk, dt);
        yaw = turn.advance(info.limited ? 0 : yaw, p.yawNom, 1, 4, dt);
    } else {
        forward = {v, (v - info.demandV) / dt};
        turn = {yaw, (yaw - info.demandYaw) / dt};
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
    for (auto &z : profile) {
        z += (speed - z) * (1 - std::exp(-dt / .120));
        speed = z;
    }
    double a = (speed - prev) / dt, lean = C * a / (p.ml * p.g);
    double w = (lean - info.desiredPitch) / dt, alpha = (w - tiltRate) / dt;
    path += dt * .5 * (prev + speed);
    path = o.distance_m + clip(path - o.distance_m, .35);
    double bank = -std::atan2(speed * yaw, std::hypot(p.g, a));
    double lastBank = -std::atan2(info.accel[1], std::hypot(p.g, info.accel[0]));
    // x_O = s + (h_O - r - L) * theta to first order.
    pivotCorrection = (p.hO - p.r - L) * alpha;
    double pitchRate = (std::atan2(a, p.g) - std::atan2(info.accel[0], p.g)) / dt - w;
    // Extra lateral lead compensates the measured bank lag at turn entry.
    jointFeedRate = {clip(pitchRate, p.jointSpeed), clip(1.75 * (bank - lastBank) / dt, p.jointSpeed)};
    info.accel = {a, speed * yaw};
    info.desiredPitch = lean;
    tiltRate = w;
    info.distance = path - L * lean;
    axleSpeed = speed - L * w;
    wheelFF = p.r * (D(0, 0) * (a - L * alpha) + D(0, 1) * alpha);
    double err = yaw - o.yaw_radps;
    yawIntegral = clip(yawIntegral + err * dt, .35);
    diff = p.turnDrag * clip(yaw / .41, 1) + .85 * err + .75 * yawIntegral +
           .11 * (yaw - info.demandYaw) / dt;
    info.demandV = v;
    info.demandYaw = yaw;
}
MotorCommand Classical::update(const Observation &o, Due due) noexcept {
    if (!due.inner)
        return held;
    if (due.outer && stage != Stage::M1)
        outer(o);
    if (stage != Stage::M2) {
        Eigen::Vector4d x{o.distance_m - info.distance, o.pitch_rad - info.desiredPitch,
                          o.forward_mps - axleSpeed, o.pitch_rate - tiltRate};
        double common = (wheelFF - p.lqr.K.dot(x)) / 2;
        auto speeds = o.sensors.wheels.rate;
        double reserve =
            std::min(p.wheel.capacity(speeds[0], common), p.wheel.capacity(speeds[1], common));
        double d = clip(diff, std::max(0., reserve - std::abs(common)));
        held.left = common - d;
        held.right = common + d;
    }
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
    double yaw = curve(t - 6, std::abs(s.yaw), 1, 4) - curve(t - 9, std::abs(s.yaw), 1, 4);
    if (s.maneuver == Maneuver::Slalom)
        yaw -= curve(t - 9.9, std::abs(s.yaw), 1, 4) - curve(t - 11.2, std::abs(s.yaw), 1, 4);
    return {v, s.yaw < 0 ? -yaw : yaw};
}
} // namespace traybot
