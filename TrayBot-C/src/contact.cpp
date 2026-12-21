#include "tb/core.hpp"

namespace traybot {
const WheelSupport &SupportObserver::update(const Params &p, const Observation &o) noexcept {
    const auto &s = o.sensors;
    const auto &u = o.previous_applied;
    const auto &model = p.support;
    if (motorTime == o.now_us)
        return held;
    if (motorTime >= 0 && o.now_us - motorTime != p.rate.motor)
        complete = false;
    if (motorTime >= 0 && o.now_us > motorTime) {
        double dt = seconds(o.now_us - motorTime);
        impulse[0] += dt * u.left;
        impulse[1] += dt * u.right;
    }
    motorTime = o.now_us;
    const auto t = s.body.time.sample_us;
    auto fresh = [&](const Stamp &stamp) { return stamp.usable(o.now_us) && stamp.sample_us == t; };
    if (sampleTime < 0 || o.now_us - sampleTime >= p.rate.imu)
        held.valid = held.torqueValid = false;
    // Estimate only from simultaneous, zero-delay IMU and encoder data. The
    // torque integral ends at now, not at an earlier delayed sample.
    if (!(p.track > 0 && p.hO > p.r && p.surface > 0 &&
          p.jointI[1] - p.surface * p.offsetMass > 1e-12)) {
        held.valid = held.torqueValid = false;
        return held;
    }
    if (t != o.now_us || t <= sampleTime || !fresh(s.body.time) || !fresh(s.tray.time) ||
        !fresh(s.gimbal.time) || !fresh(s.wheels.time) || model.chassisMass <= 0)
        return held;

    const auto &w = s.body.gyro;
    const auto &v = s.tray.gyro;
    const auto &f = s.body.specific_force;
    const auto &g = s.tray.specific_force;
    const auto &q = s.gimbal.angle;
    const auto &j = s.gimbal.rate;
    const double dt = seconds(t - sampleTime);
    const bool contiguous = sampleTime >= 0 && t - sampleTime == p.rate.imu && t == o.now_us;
    double beta = contiguous ? (j[1] - rollJointRate) / dt : 0.;
    double az = contiguous ? (w[2] - yawRate) / dt : 0.;
    double tz = contiguous ? (v[2] - trayYawRate) / dt : 0.;
    const double h = p.hO - p.r, d = p.surface;
    double cp = std::cos(q[0]), sp = std::sin(q[0]), cr = std::cos(q[1]), sr = std::sin(q[1]);

    // In the tray frame, undo centripetal acceleration of its IMU and solve
    // the roll equation about the pivot. The pitch rotation leaves body Y
    // invariant. That gives instantaneous lateral specific force at the pivot.
    double mx = u.roll - p.gimbal.armature * beta;
    double y0 = g[1] - d * v[1] * v[2];
    double ax = (mx + p.offsetMass * y0 - model.trayYawMinusPitch * v[1] * v[2]) /
                (p.jointI[1] - d * p.offsetMass);
    double pivotY = cr * (y0 + d * ax) - sr * (g[2] + d * (v[0] * v[0] + v[1] * v[1]));
    double pivotZ = f[2] - h * (w[0] * w[0] + w[1] * w[1]);
    double rollAccel = w[1] * w[2] + (f[1] - pivotY) / h;

    // Split the upper assembly's force between the pivot and the tray IMU.
    // The small ball mass is approximated at the surface during rolling.
    double head = p.mass - model.chassisMass;
    double deck = p.offsetMass / d + p.ballMass;
    double headY = (head - deck) * pivotY + deck * (cr * g[1] - sr * g[2]);
    double headZ = (head - deck) * pivotZ + deck * (cp * (sr * g[1] + cr * g[2]) - sp * g[0]);
    double forceY = model.chassisMass * f[1] + model.chassisMoment * (pivotY - f[1]) / h + headY;
    double forceZ = model.chassisMass * f[2] - model.chassisMoment * (w[0] * w[0] + w[1] * w[1]) + headZ;
    double yawMoment = model.trayYawInertia * tz + model.pitchFrameYawInertia * az;
    double upper = cp * (mx + model.pitchFrameRollInertia * rollAccel) +
                   sp * (yawMoment + sr * u.pitch) / std::max(.5, cr);
    double moment = model.rollInertia * rollAccel + model.yawMinusPitch * w[1] * w[2] -
                    model.chassisMoment * f[1] - h * headY + upper -
                    p.wheelI * (s.wheels.rate[0] + s.wheels.rate[1]) * w[2];
    // Moment balance at the axle. Approximate contact at the bottom of
    // each wheel. This measures support along body Z, not the slope normal.
    double split = (moment - p.r * forceY) / p.track;
    held.valid = true;
    held.torqueValid = complete && contiguous;
    for (int i = 0; i < 2; ++i) {
        double load = .5 * forceZ + (i == 0 ? split : -split);
        held.load[i] = std::max(0., load);
        // Absolute wheel spin includes the body's pitch rate. Reflected
        // rotor inertia acts on the relative encoder acceleration only.
        double dw = s.wheels.rate[i] - rate[i];
        double spin = p.wheelI * (dw + w[1] - pitchRate) + p.wheel.armature * dw;
        held.roadTorque[i] = held.torqueValid ? (impulse[i] - spin) / dt : 0.;
        // Contact can move by half a tread width. Near an edge the
        // shaft can still carry road torque even with negligible Z load.
        // The impulse covers the last IMU interval, so it can lag takeoff.
        double band = .5 * model.wheelWidth / p.track * std::max(0., forceZ);
        double floor = .02 * p.mass * p.g;
        bool both = forceZ < floor;
        const double tolerance = p.study == ControlStudy::Impact
                                     ? .01 * (p.wheelI + p.wheel.armature) / (.006655 + .0015)
                                     : .01;
        bool free = held.torqueValid && std::abs(held.roadTorque[i]) < tolerance;
        held.light[i] = both || load < floor + band;
        held.airborne[i] = both || (held.light[i] && free);
    }
    complete = true;
    impulse = {};
    rate = s.wheels.rate;
    pitchRate = w[1];
    rollJointRate = j[1];
    yawRate = w[2];
    trayYawRate = v[2];
    sampleTime = t;
    return held;
}
} // namespace traybot
