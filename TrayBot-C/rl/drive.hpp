#pragma once
#include "e6.hpp"
#include "high.hpp"

namespace traybot::rl::drive {
// Offline manual-driving comparison. The host supplies only timestamped stick
// commands resampled at the outer-loop clock, never a reference from a policy.
inline py::tuple replay(const std::string &root, const std::string &arm,
                        const student::Policy *studentNet, const Array &weights,
                        const py::array_t<double, py::array::c_style> &stick, bool arena, bool half) {
    const bool residual = arm == "gate", highLevel = arm == "active" || arm == "gated";
    require(studentNet || residual || highLevel || arm == "mpc21", "unknown manual policy");
    require(stick.ndim() == 2 && stick.shape(0) == 6000 && stick.shape(1) == 2,
            "expected 60 seconds at 100 Hz");
    auto cfg = readJson(fs::path(root) / "traybot.json");
    selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
    cfg["drive_profile"] = "standard";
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
    p.enhanced = !studentNet;
    Scenario sc;
    sc.stage = Stage::Drive;
    sc.maneuver = Maneuver::Straight;
    sc.duration = 60000000;
    Model model(design, Fixture::Free);
    Environment env(model, false);
    Evaluation score(p, sc);
    env.sink = &score;
    auto reset = env.reset(p, sc).metadata;
    std::unique_ptr<Predictive> ctrl;
    std::optional<student::Driver> brain;
    if (studentNet)
        brain.emplace(*studentNet, p, design.mode == "linear_density", true, 200);
    else {
        ctrl = std::make_unique<Predictive>(p, sc.stage, MpcSettings{});
        ctrl->reset(reset);
    }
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
    py::array_t<double> trace({60000, 6});
    auto *row = trace.mutable_data();
    std::fill_n(row, trace.size(), 0.);
    const auto *command = stick.data();
    {
        py::gil_scoped_release release;
        while (env.end == End::None) {
            const auto &o = env.observation();
            auto due = p.rate.at(o.now_us);
            if (due.outer) {
                MotionCommand ref{command[0], command[1]};
                command += 2;
                require(std::abs(ref.forward_mps) <= p.vNom && std::abs(ref.yaw_radps) <= p.yawNom,
                        "invalid stick");
                if (brain) {
                    double dt = seconds(p.rate.outer);
                    ref.forward_mps = forward.advance(ref.forward_mps, p.vNom, p.aNom, p.jerk, dt, true);
                    ref.yaw_radps =
                        turn.advance(ref.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, dt, true);
                }
                env.setReference(ref);
            }
            if (highLevel && due.imu_encoder)
                signals.sense(o, p.r);
            if (highLevel && due.outer) {
                auto x = signals.features(o, p, design.mode == "linear_density", ctrl->preference());
                auto mu = high.mean(x);
                MpcBias::Values request;
                for (int j = 0; j < 3; j++)
                    request[j] =
                        MpcBias::maximum[j] * (std::tanh(mu[j]) * (arm == "gated" ? x[41] : 1.f));
                ctrl->prefer(request);
            }
            auto u = brain ? brain->update(o) : ctrl->update(o, due);
            if (residual && due.outer)
                gate.update(*ctrl, low, p, o, u, nullptr);
            env.step(u, int(p.rate.motor / p.rate.dt), ctrl ? ctrl->info : ControlInfo{},
                     residual ? &gate.wheel : nullptr);
            const auto &v = env.last().truth;
            for (const auto &pair : {v.angle, v.ball, v.absolute})
                row = std::copy(pair.begin(), pair.end(), row);
        }
    }
    return py::make_tuple(score.metrics(env).dump(), trace);
}
} // namespace traybot::rl::drive
