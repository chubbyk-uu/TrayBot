#pragma once
#include "e6.hpp"
#include "high.hpp"
#include "outer61.hpp"
#include "shadow.hpp"

namespace traybot::rl::drive {
// Offline manual-driving comparison. The host supplies only timestamped stick
// commands resampled at the outer-loop clock, never a reference from a policy.
inline py::tuple replay(const std::string &root, const std::string &arm,
                        const student::Policy *studentNet, const Array &weights,
                        const py::array_t<double, py::array::c_style> &stick, bool arena, bool half,
                        const Json &options = nullptr) {
    const bool study = !options.is_null();
    const Json spec = study ? options : Json::object();
    const bool sport = spec.value("sport", false), raw = spec.value("raw", false);
    const bool collect = spec.value("collect", false);
    const bool matchProfile = spec.value("match_profile", false);
    require(!matchProfile || (collect && sport && !raw), "matching is for sport labels only");
    const int mask = spec.value("mask", 0), start = spec.value("start_ms", 0);
    const bool hold = spec.value("hold", false);
    const bool shadow = studentNet && (collect || mask || spec.value("shadow", false));
    require(mask >= 0 && mask <= 15 && start >= 0 && start % 5 == 0, "invalid intervention");
    require(studentNet || (!raw && !collect && !mask), "student option without student");
    const bool classical = arm == "classical";
    const bool residual = arm == "gate", highLevel = arm == "active" || arm == "gated";
    const bool v61arm = arm == "v61-50" || arm == "v61-100";
    const bool learnedOuter = arm == "outer50" || arm == "outer100";
    require(studentNet || v61arm || learnedOuter || residual || highLevel || arm == "mpc21" ||
                arm == "mpc" || classical,
            "unknown manual policy");
    require(stick.ndim() == 2 && stick.shape(0) > 0 && stick.shape(0) <= 18000 &&
                (study || stick.shape(0) == 6000) && stick.shape(1) == 2,
            "expected up to 180 seconds at 100 Hz");
    auto cfg = readJson(fs::path(root) / "traybot.json");
    selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
    cfg["drive_profile"] = sport ? "sport" : "standard";
    if (arena) {
        Road r;
        r.kind = "arena";
        r.configure(cfg.at("track"));
        cfg["road"] = r.config();
    }
    if (half) {
        cfg["physics_dt"] = .0005;
        cfg["rates_hz"]["physics"] = 2000;
    }
    const auto design = assemble(cfg, readJson(fs::path(root) / "boxes_mm.json"));
    auto p = design.controllerParams();
    p.adaptive = p.recovery = true;
    p.enhanced = !classical && arm != "mpc" && (!studentNet || spec.value("enhanced", false));
    Scenario sc;
    sc.stage = Stage::Drive;
    sc.maneuver = Maneuver::Straight;
    sc.duration = stick.shape(0) * 10000;
    sc.seed = spec.value("seed", 0);
    Model model(design, Fixture::Free);
    Environment env(model, false);
    Evaluation score(p, sc);
    env.sink = &score;
    const bool diagnose = spec.value("diagnose", false);
    if (spec.contains("blank")) {
        const auto fault = spec.at("blank").get<std::vector<int>>();
        require(diagnose && !collect && fault.size() == 3 && fault[0] >= 0 && fault[0] < fault[1] &&
                    Us(fault[1]) * 1000 <= sc.duration && fault[2] >= 1 && fault[2] <= 3,
                "invalid blank interval");
        env.scanFault = {Us(fault[0]) * 1000, Us(fault[1]) * 1000, fault[2]};
    }
    auto reset = env.reset(p, sc).metadata;
    std::unique_ptr<Classical> ctrl;
    std::optional<student::Driver> brain;
    if (studentNet)
        brain.emplace(*studentNet, p, design.mode == "linear_density", true, 200);
    if (arm == "student-quiet") {
        require(studentNet && !collect && !spec.contains("rest"), "invalid quiet evaluation");
        brain->rest = student::RestFeedback::quiet();
    }
    if (spec.contains("rest")) {
        require(studentNet && !collect, "rest feedback requires student evaluation");
        auto gains = spec.at("rest").get<std::vector<float>>();
        require(gains.size() == 2 &&
                    std::all_of(gains.begin(), gains.end(), [](float k) { return k > 0 && k <= 1; }),
                "invalid rest feedback");
        brain->rest = {gains[0], gains[1]};
    }
    std::optional<v61::Policy> policy61;
    outer::Policy outerNet;
    if (!studentNet || shadow) {
        if (v61arm) {
            auto &model61 = policy61.emplace();
            require(weights.ndim() == 1 && weights.size() == model61.size, "incorrect V6.1 policy size");
            std::copy_n(weights.data(), model61.size, model61.weights.begin());
            for (float v : model61.weights)
                require(std::isfinite(v), "invalid weights");
            ctrl = std::make_unique<v61::Driver>(p, sc.stage, MpcSettings{}, model61,
                                                 arm == "v61-50" ? 50 : 100,
                                                 design.mode == "linear_density");
        } else if (learnedOuter) {
            require(weights.ndim() == 1 && weights.size() == outerNet.size,
                    "incorrect outer policy size");
            std::copy_n(weights.data(), outerNet.size, outerNet.weights.begin());
            for (float value : outerNet.weights)
                require(std::isfinite(value), "invalid outer weights");
            ctrl = std::make_unique<outer::Driver>(p, sc.stage, MpcSettings{}, &outerNet,
                                                   arm == "outer50" ? 50 : 100,
                                                   design.mode == "linear_density");
        } else if (classical)
            ctrl = std::make_unique<Classical>(p, sc.stage, sc.mode);
        else {
            auto teacherParams = p;
            if (shadow)
                teacherParams.enhanced = true;
            // Training only. Keep sport speed, accel and jerk from the design, but
            // teach the base shaper used by the student without extra yaw clipping.
            if (matchProfile)
                teacherParams.sportDrive = false;
            ctrl = std::make_unique<Predictive>(teacherParams, sc.stage, MpcSettings{});
        }
        ctrl->reset(reset);
    }
    auto *mpc = dynamic_cast<Predictive *>(ctrl.get());
    require(!highLevel || mpc, "high-level action requires MPC");
    auto copy = [&](auto &net) {
        require(weights.ndim() == 1 && weights.size() == net.size, "incorrect policy size");
        std::copy_n(weights.data(), net.size, net.weights.begin());
    };
    c::Policy low;
    high::Policy high;
    if (residual)
        copy(low);
    if (highLevel)
        copy(high);
    e6::Gate gate;
    high::Signals signals;
    Shaper forward, turn;
    const int ticks = int(sc.duration / 1000);
    py::array_t<double> trace({ticks, diagnose ? 35 : study ? 28 : 6});
    // Student features, heading, four clean teacher labels, reliable label flag.
    Array samples({(collect || (diagnose && studentNet)) ? ticks / 5 : 0, student::count + 6});
    std::fill_n(samples.mutable_data(), samples.size(), 0.f);
    student::Handover change{start, hold ? 200 : 500, mask};
    MotorCommand expert{};
    MotionCommand target{}, shaped{};
    auto *row = trace.mutable_data();
    std::fill_n(row, trace.size(), 0.);
    const auto *command = stick.data();
    {
        py::gil_scoped_release release;
        while (env.end == End::None) {
            const auto &o = env.observation();
            auto due = p.rate.at(o.now_us);
            const int ms = int(o.now_us / 1000);
            if (due.outer) {
                MotionCommand ref{command[0], command[1]};
                command += 2;
                require(std::abs(ref.forward_mps) <= p.vNom && std::abs(ref.yaw_radps) <= p.yawNom,
                        "invalid stick");
                target = ref;
                double dt = seconds(p.rate.outer);
                shaped.forward_mps = forward.advance(ref.forward_mps, p.vNom, p.aNom, p.jerk, dt, true);
                shaped.yaw_radps =
                    turn.advance(ref.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, dt, true);
                env.setReference(brain && !raw ? shaped : target);
            }
            if (shadow) {
                auto teacherObs = o;
                teacherObs.reference = target;
                auto commandNow = ctrl->update(teacherObs, due);
                if (!hold || ms % 5 == 0)
                    expert = commandNow;
            }
            if (highLevel && due.imu_encoder)
                signals.sense(o, p.r);
            if (highLevel && due.outer) {
                auto x = signals.features(o, p, design.mode == "linear_density", mpc->preference());
                auto mu = high.mean(x);
                MpcBias::Values request;
                for (int j = 0; j < 3; j++)
                    request[j] =
                        MpcBias::maximum[j] * (std::tanh(mu[j]) * (arm == "gated" ? x[41] : 1.f));
                mpc->prefer(request);
            }
            auto u = brain ? brain->update(o) : ctrl->update(o, due);
            if (mask && ms >= start)
                u = change.mix(u, expert);
            if (residual && due.outer)
                gate.update(*ctrl, low, p, o, u, nullptr);
            env.step(u, int(p.rate.motor / p.rate.dt), ctrl ? ctrl->info : ControlInfo{},
                     residual ? &gate.wheel : nullptr);
            const auto &f = env.last();
            const auto &v = f.truth;
            if ((collect || (diagnose && brain)) && ms % 5 == 0) {
                auto *a = samples.mutable_data() + ms / 5 * (student::count + 6);
                a = std::copy(brain->input.begin(), brain->input.end(), a);
                *a++ = brain->heading;
                if (collect) {
                    for (double val : values(applyLimits(p, expert, f.rates)))
                        *a++ = float(val);
                    *a = float(ctrl->info.prediction.status == SolveStatus::Solved);
                }
            }
            for (const auto &pair : {v.angle, v.ball, v.absolute})
                row = std::copy(pair.begin(), pair.end(), row);
            if (study) {
                for (double value :
                     {v.forward, v.yaw, shaped.forward_mps, shaped.yaw_radps, v.x, v.y, v.lean, v.pitch})
                    *row++ = value;
                for (const auto &cmd : {f.applied, f.request, expert})
                    for (double value : values(cmd))
                        *row++ = value;
                *row++ = f.obs.ball.xy[0];
                *row++ = f.obs.ball.xy[1];
                if (diagnose) {
                    *row++ = f.obs.ball.axis_valid[0];
                    *row++ = f.obs.ball.axis_valid[1];
                    *row++ = brain ? brain->rest.settled : 0.;
                    for (bool touch : v.wheelTouch)
                        *row++ = touch;
                    for (double force : v.normal)
                        *row++ = force;
                }
            }
        }
    }
    if (study)
        return py::make_tuple(score.metrics(env).dump(), trace, samples);
    return py::make_tuple(score.metrics(env).dump(), trace);
}
} // namespace traybot::rl::drive
