#pragma once
#include "columns.hpp"

namespace traybot::rl::student {
// Labels and diagnostics are side channels. Neither enters the student's observation.
struct Shadow {
    Predictive teacher;
    MotorCommand request{};
    Us source{};

    Shadow(const Params &p, const Scenario &sc, const Reset &metadata)
        : teacher(p, sc.stage,
                  MpcSettings{.stress = sc.stress, .brake = sc.maneuver == Maneuver::Brake}) {
        teacher.reset(metadata);
    }

    void update(const Observation &o) {
        auto due = teacher.p.rate.at(o.now_us);
        request = teacher.update(o, due);
        if (due.inner)
            source = o.now_us;
    }

    // Read only the pre-integration motor rates and previous delivered torques from this tick.
    // On odd ms the teacher request is held, but the actuator envelope may have changed.
    static int label(Columns c, const Frame &f, const Shadow *shadow) {
        const ControlInfo empty{};
        const auto &info = shadow ? shadow->teacher.info : empty;
        const auto &mpc = info.prediction;
        c.fields("t", f.t);
        c.fields("source", shadow ? shadow->source : 0);
        c.array("previous", values(f.obs.previous_applied));
        c.array("request", values(shadow ? shadow->request : MotorCommand{}));
        c.array("limited", values(shadow ? applyLimits(shadow->teacher.p, shadow->request, f.rates)
                                         : MotorCommand{}));
        c.array("driver_limited", values(f.limited));
        c.array("applied", values(f.applied));
        c.fields("status", int(mpc.status));
        c.fields("mpc_source", mpc.sample);
        c.fields("submitted", mpc.submitted);
        c.fields("blend", mpc.blend);
        c.fields("degraded", info.degraded);
        c.fields("limited_mode", info.limited);
        c.fields("guarded", info.guarded);
        c.fields("recovery", info.steeringRecovery, info.brakingRecovery, info.rollRecovery,
                 info.pitchRecovery, info.loadResponse);
        c.fields("yaw_integral", shadow ? shadow->teacher.yawIntegral : 0.);
        c.fields("course_error", shadow ? shadow->teacher.course.error : 0.);
        c.fields("course_blend", shadow ? shadow->teacher.course.blend : 0.);
        c.fields("yaw", f.obs.yaw_radps, f.obs.reference.yaw_radps, info.demandYaw);
        return c.size;
    }

    static int physics(Columns c, const Frame &f) {
        c.fields("t", f.t);
        c.array("qpos", f.qpos);
        c.array("qvel", f.qvel);
        c.array("request", values(f.request));
        c.array("limited", values(f.limited));
        c.array("applied", values(f.applied));
        const auto &v = f.truth;
        c.array("ball", v.ball);
        c.fields("attitude", v.pitch, v.roll);
        c.array("touch", v.wheelTouch);
        c.array("normal", v.normal);
        c.array("joint", f.obs.sensors.gimbal.angle);
        c.fields("motion", v.forward, v.yaw, v.lean);
        c.fields("position", v.x, v.y, v.wheelY[0], v.wheelY[1]);
        return c.size;
    }
};

using Tape = py::array_t<double, py::array::c_style>;
// Diagnostics only. All cut times are fixed before the paired run, in motor ticks.
struct Handover {
    int start = 16000;
    int hz{};
    int mask = 15;

    // Diagnostic intervention on requests. The plant still limits all four motors.
    MotorCommand mix(MotorCommand student, MotorCommand teacher) const {
        if (mask == 15)
            return teacher;
        if (mask & 3) {
            auto &a = (mask & 1) ? teacher : student;
            auto &b = (mask & 2) ? teacher : student;
            double common = (a.right + a.left) * .5, diff = (b.right - b.left) * .5;
            student.left = common - diff;
            student.right = common + diff;
        }
        if (mask & 4)
            student.pitch = teacher.pitch;
        if (mask & 8)
            student.roll = teacher.roll;
        return student;
    }
};
struct Audit {
    bool enabled;
    std::vector<Handover> handovers;
    const double *replay;
    int steps;
    Json labels, physics;
    int width = Shadow::label({nullptr, &labels}, {}, nullptr);
    int channels = Shadow::physics({nullptr, &physics}, {});
    Tape decisions, trajectory;
    double *y, *path;

    Audit(int n, bool on, const Tape &tape, int capacity)
        : enabled(on), replay(tape.size() ? tape.data() : nullptr), steps(capacity),
          decisions({on ? n : 0, 3200, width}), trajectory({n, capacity, channels}),
          y(decisions.mutable_data()), path(trajectory.mutable_data()) {
        require(!replay || (on && tape.ndim() == 3 && tape.shape(0) == n && tape.shape(1) == 16000 &&
                            tape.shape(2) == 4),
                "invalid teacher replay");
        std::fill_n(y, decisions.size(), 0.);
        std::fill_n(path, trajectory.size(), 0.);
    }
    void record(int index, const Frame &f) const {
        if (steps) {
            int i = int(f.t / f.dt);
            require(i >= 0 && i < steps, "invalid audit clock");
            Shadow::physics({path + (index * steps + i) * channels}, f);
        }
    }
};
} // namespace traybot::rl::student
