#include "tb/experiment.hpp"
#include "tb/mpc.hpp"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

namespace py = pybind11;
using namespace traybot;

// Test only. Keep the reference on the native tick path. The second instance
// takes a batch of four-channel residuals from Python, held for 5 ms each.
static py::tuple compare(const std::string &root, bool half,
                         py::array_t<double, py::array::c_style> batch) {
    auto cfg = readJson(fs::path(root) / "traybot.json");
    selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
    if (half) {
        cfg["physics_dt"] = .0005;
        cfg["rates_hz"]["physics"] = 2000;
    }
    auto d = assemble(cfg, readJson(fs::path(root) / "boxes_mm.json"));
    Model model(d, Fixture::Free);
    auto p = d.controllerParams();
    p.enhanced = p.adaptive = p.recovery = true;
    Scenario sc;
    sc.speed = p.vNom;
    sc.yaw = p.yawNom;
    constexpr Us period = 5000;
    auto delta = batch.unchecked<2>();
    require(delta.shape(0) * period == sc.duration && delta.shape(1) == 4, "expected 200 Hz x 4");

    Environment reference(model), probe(model);
    Predictive native(p, sc.stage, {}), policy(p, sc.stage, {});
    native.reset(reference.reset(p, sc).metadata);
    policy.reset(probe.reset(p, sc).metadata);
    MotorCommand request{};
    while (reference.end == End::None) {
        reference.tick(native, true);
        const auto &obs = probe.observation();
        const auto t = obs.now_us;
        const auto due = p.rate.at(t);
        if (due.actuator) {
            auto base = values(policy.update(obs, due));
            for (int i = 0; i < 4; ++i)
                base[i] += delta(t / period, i);
            request = motorsOf(base);
        }
        probe.step(request, 1, policy.info);
        const auto &a = reference.last();
        const auto &b = probe.last();
        if (a.t != b.t || a.end != b.end || a.request != b.request || a.limited != b.limited ||
            a.applied != b.applied || a.qpos != b.qpos || a.qvel != b.qvel) {
            auto change =
                py::make_tuple(b.request.left - a.request.left, b.request.right - a.request.right,
                               b.request.pitch - a.request.pitch, b.request.roll - a.request.roll);
            return py::make_tuple(reference.counts.steps, a.t, change);
        }
    }
    require(reference.end == End::Time && reference.observation().now_us == sc.duration,
            "reference ended early");
    return py::make_tuple(reference.counts.steps, py::none(), py::none());
}

PYBIND11_MODULE(TORCH_EXTENSION_NAME, module) {
    module.def("compare", &compare, py::arg("root"), py::arg("half"), py::arg("batch").noconvert());
}
