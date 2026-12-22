// V4 E0: change only the rate at which the actuator request is replaced.
// The teacher, estimator and sensors always run on their original clocks.
#include "student.hpp"
#include "trial.hpp"

namespace traybot::rl {
namespace {
struct Trace {
    // The same serializer describes the layout once and writes the data at run time.
    double *dst{};
    Json *layout{};
    int size{};

    template <class... T> void fields(const char *name, T... x) {
        if (layout)
            (*layout)[name] = {size, size + int(sizeof...(T))};
        if (dst)
            ((dst[size++] = double(x)), ...);
        else
            size += int(sizeof...(T));
    }
    template <class T> void array(const char *name, const T &v) {
        if (layout)
            (*layout)[name] = {size, size + int(v.size())};
        if (dst)
            std::copy(v.begin(), v.end(), dst + size);
        size += int(v.size());
    }
    void stamp(const char *name, Stamp s) { fields(name, s.sample_us, s.available_us, s.valid); }
    int label(const Frame &before, const Frame &after, Us source) {
        const auto &o = before.obs;
        const auto &c = before.info;
        const auto &mpc = c.prediction;
        fields("t", o.now_us);
        fields("source", source);
        stamp("body", o.sensors.body.time);
        stamp("tray", o.sensors.tray.time);
        stamp("wheels", o.sensors.wheels.time);
        stamp("gimbal", o.sensors.gimbal.time);
        stamp("x", o.ball.axis_measurement[0]);
        stamp("y", o.ball.axis_measurement[1]);
        array("previous", values(o.previous_applied));
        array("request", values(before.request));
        array("limited", values(before.limited));
        array("applied", values(before.applied));
        fields("status", int(mpc.status));
        fields("mpc_source", mpc.sample);
        fields("submitted", mpc.submitted);
        fields("blend", mpc.blend);
        fields("degraded", c.degraded);
        fields("limited_mode", c.limited);
        fields("guarded", c.guarded);
        fields("recovery", c.steeringRecovery, c.brakingRecovery, c.rollRecovery, c.pitchRecovery,
               c.loadResponse);
        fields("next_t", after.t + after.dt);
        fields("end", int(after.end));
        array("next_qpos", after.qpos);
        array("next_qvel", after.qvel);
        return size;
    }
    int write(const Frame &f, MotorCommand teacher, Us source, bool decision) {
        const auto &o = f.obs;
        const auto &s = o.sensors;
        fields("t", o.now_us);
        fields("decision", decision);
        fields("source", source);
        stamp("body", s.body.time);
        stamp("tray", s.tray.time);
        stamp("wheels", s.wheels.time);
        stamp("gimbal", s.gimbal.time);
        stamp("ball", o.ball.last_measurement);
        stamp("scan", f.scan.time);
        array("body_gyro", s.body.gyro);
        array("body_force", s.body.specific_force);
        array("tray_gyro", s.tray.gyro);
        array("tray_force", s.tray.specific_force);
        array("wheel_angle", s.wheels.angle);
        array("wheel_rate", s.wheels.rate);
        array("joint_angle", s.gimbal.angle);
        array("joint_rate", s.gimbal.rate);
        array("body_q", o.world_from_body);
        array("tray_q", o.world_from_tray);
        fields("motion", o.distance_m, o.forward_mps, o.yaw_radps, o.pitch_rad, o.pitch_rate);
        fields("predicted", o.ball.predicted_to_us);
        array("valid", o.ball.axis_valid);
        array("xy", o.ball.xy);
        array("velocity", o.ball.velocity);
        fields("reference", o.reference.forward_mps, o.reference.yaw_radps);
        array("previous", values(o.previous_applied));
        array("teacher", values(teacher));
        array("request", values(f.request));
        array("limited", values(f.limited));
        array("applied", values(f.applied));
        array("rates", f.rates);
        array("qpos", f.qpos);
        array("qvel", f.qvel);
        array("ball_truth", f.truth.ball);
        fields("end", int(f.end));
        return size;
    }
};

py::tuple hold(const std::string &root, const std::string &cases, int jobs, int hz, bool limited,
               int phase, bool record, bool stand, bool demo) {
    auto specs = Json::parse(cases);
    require(specs.is_array() && !specs.empty() && specs.size() <= 48 && jobs >= 1 && jobs <= 48,
            "invalid E0 batch");
    require(hz == 0 || hz == 500 || hz == 250 || hz == 200 || hz == 100, "invalid E0 frequency");
    const Us period = hz ? 1000000 / hz : 2000;
    require(phase >= 0 && phase < period && phase % 1000 == 0 && (hz || (!phase && !limited)),
            "invalid E0 phase or baseline");
    require(!demo || (!stand && record && phase == 0 && (hz == 0 || limited)), "invalid demonstration");
    Json layout;
    const int width = demo ? Trace{nullptr, &layout}.label({}, {}, 0)
                           : Trace{nullptr, &layout}.write({}, {}, 0, false);
    constexpr int rows = 16000;
    const int capacity = demo ? int(16000000 / period) : rows;
    py::array_t<double> data({record ? int(specs.size()) : 0, capacity, width});
    Array inputs({demo ? int(specs.size()) : 0, capacity, student::count});
    auto *features = inputs.mutable_data();
    auto *output = data.mutable_data();
    auto results = parallelTrials(root, specs, jobs, [&](const Trial &trial, int k) {
        const auto &d = trial.design;
        auto sc = trial.sc;
        auto p = d.controllerParams();
        p.enhanced = p.adaptive = p.recovery = true;
        require(p.rate.motor == 1000 && p.rate.inner == 2000 && p.rate.motor % p.rate.dt == 0 &&
                    sc.duration == rows * p.rate.motor,
                "incompatible E0 clocks");
        if (stand) {
            require(d.config.at("road").at("kind") == "flat" && sc.yaw == 0, "stand needs flat ground");
            sc.speed = 0;
            sc.stress = false;
        }
        Model model(d, Fixture::Free);
        Environment env(model);
        Evaluation score(p, sc);
        if (!stand)
            score.road.emplace().road = Road::load(d.config.at("road"));
        env.sink = &score;
        MpcSettings options;
        options.stress = sc.stress;
        options.brake = sc.maneuver == Maneuver::Brake;
        Predictive teacher(p, sc.stage, options);
        teacher.reset(env.reset(p, sc).metadata);
        student::History history;
        Frame before{};
        Us labelSource = 0;
        MotorCommand held{};
        Us source = 0;
        int ticks = 0, decisions = 0;
        while (env.end == End::None) {
            const auto &o = env.observation();
            const Us t = o.now_us;
            require(t == ticks * p.rate.motor && ticks < rows, "E0 clock mismatch");
            const auto due = p.rate.at(t);
            const auto u = teacher.update(o, due);
            if (due.inner)
                source = t;
            // Seed offset trials at reset. Only the first hold is shortened.
            const bool pick = hz ? t == 0 || t % period == phase : due.inner;
            if (demo) {
                history.push(o, true);
                if (pick) {
                    auto x = history.read(p, d.mode == "linear_density");
                    std::copy(x.begin(), x.end(),
                              features + (k * capacity + decisions) * student::count);
                    labelSource = source;
                }
            }
            decisions += pick;
            if (!hz || pick)
                held = u;
            env.step(held, 1, teacher.info);
            const auto &f = env.last();
            // On the decision tick the common actuator already computed the
            // exact pre-lag clamp. Hold that value on subsequent motor ticks.
            if (pick && limited)
                held = f.limited;
            if (demo && pick)
                before = f;
            if (record && !demo)
                Trace{output + (k * rows + ticks) * width}.write(f, u, source, pick);
            ++ticks;
            if (p.rate.dt < p.rate.motor && env.end == End::None)
                env.step(held, int(p.rate.motor / p.rate.dt) - 1, teacher.info);
            if (demo && (env.end != End::None || (t + p.rate.motor) % period == 0))
                Trace{output + (k * capacity + decisions - 1) * width}.label(before, env.last(),
                                                                             labelSource);
        }
        if (record)
            std::fill(output + (k * capacity + (demo ? decisions : ticks)) * width,
                      output + (k + 1) * capacity * width, 0.);
        if (demo)
            std::fill(features + (k * capacity + decisions) * student::count,
                      features + (k + 1) * capacity * student::count, 0.f);
        auto result = score.metrics(env);
        result["ticks"] = ticks;
        result["decisions"] = decisions;
        return result;
    });
    if (demo)
        return py::make_tuple(Json(results).dump(), inputs, data, layout.dump());
    return py::make_tuple(Json(results).dump(), data, layout.dump());
}
} // namespace

void bindHold(py::module_ &m) {
    m.def("demonstrate", [](const std::string &root, const std::string &cases, int jobs, int hz) {
        return hold(root, cases, jobs, hz, hz != 0, 0, true, false, true);
    });
    m.def(
        "hold",
        [](const std::string &root, const std::string &cases, int jobs, int hz, bool limited, int phase,
           bool record,
           bool stand) { return hold(root, cases, jobs, hz, limited, phase, record, stand, false); },
        py::arg("root"), py::arg("cases"), py::arg("jobs"), py::arg("hz"), py::arg("limited") = false,
        py::arg("phase") = 0, py::arg("record") = true, py::arg("stand") = false);
}
} // namespace traybot::rl
