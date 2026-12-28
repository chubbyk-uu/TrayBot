#pragma once
#include "tb/eval.hpp"
#include "tb/mpc.hpp"
#include "tb/run.hpp"
#include <exception>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
namespace traybot::rl {
namespace py = pybind11;
using Array = py::array_t<float, py::array::c_style>;
// The paired V2.2 experiments use the original 20-degree reference for
// historical masks. Select the vehicle's pitch and roll travel independently.
inline void setMpcTrial(Params &p, unsigned mask) {
    constexpr unsigned roll = 512, pitch = 1024;
    require(mask < 2 * V22::AngleTarget &&
                !((mask & V22::AngleAhead) && (mask & V22::AngleTarget)),
            "unknown or conflicting V2.2 trial");
    p.v22.mask = mask & ~(roll | pitch);
    if (!(mask & pitch))
        p.jointTargetLimit[0] = p.soft;
    if (!(mask & roll))
        p.jointTargetLimit[1] = p.soft;
}
struct Trial {
    Scenario sc;
    Design design;
    explicit Trial(Json cfg, const Json &boxes, const Json &s, double track, bool computeLqr = true) {
        Road r;
        r.kind = s.at("kind");
        r.speed = s.at("speed");
        r.side = s.value("side", r.side);
        r.grade = s.value("grade", r.grade);
        r.amplitude = s.value("mm", 10.) * .001;
        r.length = s.value("length", 0.);
        r.start = s.value("start", 0.);
        r.sharp = s.value("sharp", false);
        sc.seed = s.at("seed");
        sc.speed = r.speed;
        sc.yaw = s.value("yaw", 0.);
        sc.maneuver = maneuverOf(s.value("maneuver", sc.yaw == 0 ? "straight" : "turn"));
        require(sc.maneuver != Maneuver::Straight || sc.yaw == 0, "straight requires zero yaw");
        if (sc.yaw != 0)
            r.halfWidth = std::ceil(r.speed * 7 + 1);
        require(!r.arena(), "arena is not a scripted road");
        r.configure(track);
        cfg["road"] = r.config();
        if (s.contains("mode"))
            cfg["mast_mass_mode"] = s.at("mode");
        if (s.value("half", false)) {
            cfg["physics_dt"] = .0005;
            cfg["rates_hz"]["physics"] = 2000;
        }
        if (s.contains("height"))
            cfg["tray_height_mm"] = s.at("height");
        if (s.contains("latency_ms"))
            cfg["ir"]["latency"] = .001 * s.at("latency_ms").get<double>();
        if (s.contains("lag_ms"))
            cfg["gimbal_tau_s"] = .001 * s.at("lag_ms").get<double>();
        if (s.contains("challenge"))
            cfg["challenge"] = s.at("challenge");
        sc.drop = s.value("drop", 0.);
        sc.jitter = s.value("jitter_us", Us{0});
        require(sc.drop >= 0 && sc.drop <= 1 && sc.jitter >= 0 && sc.jitter <= 100000,
                "invalid sensor settings");
        design = assemble(std::move(cfg), boxes, computeLqr);
        sc.stress = sc.speed > design.p.vNom;
        require(std::abs(sc.yaw) <= design.p.yawNom, "turn exceeds nominal limit");
    }
};

template <class F>
std::vector<Json> parallelTrials(const std::string &root, const Json &specs, int jobs, F run,
                                 bool computeLqr = true) {
    const int n = int(specs.size());
    std::vector<Json> reports(n);
    std::vector<std::exception_ptr> errors(n);
    {
        py::gil_scoped_release release;
        auto config = readJson(fs::path(root) / "traybot.json");
        const double track = config.at("track");
        selectHardware(config, readJson(fs::path(root) / "hardware.json"), "d250");
        const auto boxes = readJson(fs::path(root) / "boxes_mm.json");
        std::atomic<int> next{};
        std::vector<std::jthread> workers;
        for (int i = 0; i < std::min(n, jobs); ++i)
            workers.emplace_back([&] {
                for (int k; (k = next++) < n;) {
                    try {
                        Trial trial(config, boxes, specs.at(k), track, computeLqr);
                        reports[k] = run(trial, k);
                    } catch (...) {
                        errors[k] = std::current_exception();
                    }
                }
            });
    }
    for (int k = 0; k < n; ++k)
        if (errors[k])
            try {
                std::rethrow_exception(errors[k]);
            } catch (const std::exception &e) {
                throw std::runtime_error("case " + std::to_string(k) + ": " + e.what());
            }
    return reports;
}
void bindC(py::module_ &);
void bindHold(py::module_ &);
void bindStudent(py::module_ &);
} // namespace traybot::rl
