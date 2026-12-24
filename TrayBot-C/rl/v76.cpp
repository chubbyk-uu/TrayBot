#include "v76.hpp"
#include "trial.hpp"
namespace traybot::v76 {
using namespace rl;

template <bool tray> Actor<tray> load(const Array &a) {
    require(a.ndim() == 1, "V7.6 weight rank");
    return Actor<tray>::parse(a.data(), int(a.size()));
}

template <bool tray> auto reflection() {
    Input<tray> indices{};
    for (int i = 0; i < dim<tray>; ++i)
        indices[i] = i + 1;
    return mirror<tray>(indices);
}

// Synthetic, already delivered observations for stateful interface probes.
// The policy never receives the physics state, experiment metadata or reward.
py::list replay(const Array &c, const Array &t, const Array &samples) {
    auto drive = load<false>(c);
    auto deck = load<true>(t);
    auto x = samples.unchecked<2>();
    require(x.shape(1) == 24 || x.shape(1) == 26, "replay columns");
    Params p{};
    p.r = .125;
    p.g = 9.81;
    p.H = .83;
    // Nominal D250 for the synthetic fixture. Preserve legacy probe inputs.
    if (drive.options.flags & DriveOptions::turnSlip) {
        p.mass = 15.8;
        p.ml = 3.72637;
        p.track = .42;
    }
    Policy policy{};
    py::list rows;
    for (int k = 0; k < x.shape(0); ++k) {
        if (x(k, 23))
            policy = {};
        Observation o{};
        o.now_us = policy.chassis.n * Us(period);
        o.forward_mps = x(k, 0);
        o.yaw_radps = x(k, 1);
        o.reference = {x(k, 2), x(k, 3)};
        o.sensors.wheels.rate = {x(k, 4), x(k, 5)};
        o.sensors.wheels.angle = {x(k, 6), x(k, 6)};
        o.pitch_rad = x(k, 7);
        o.sensors.gimbal.angle = {x(k, 8), x(k, 9)};
        o.sensors.gimbal.rate = {x(k, 10), x(k, 11)};
        o.sensors.body.specific_force = {0, x(k, 12), 9.81};
        o.ball.xy = {x(k, 13), x(k, 14)};
        o.ball.velocity = {x(k, 15), x(k, 16)};
        o.ball.axis_valid = {bool(x(k, 17)), bool(x(k, 18))};
        o.ball.last_measurement = {o.now_us - Us(x(k, 19)), o.now_us, bool(x(k, 17) || x(k, 18))};
        o.sensors.body.gyro[0] = x(k, 20);
        const auto ref = x.shape(1) == 26 ? MotionCommand{x(k, 24), x(k, 25)} : o.reference;
        auto d = policy.decide(p, false, o, ref, drive, deck, {x(k, 21), x(k, 22), 0, 0});
        rows.append(py::make_tuple(d.chassis, d.tray, d.wheelMean, d.trayMean, d.feed, d.goal));
    }
    return rows;
}

// Interface/plant study only. Identical target sequences can be applied to
// either fixture. A nonempty tray network replaces the external deck angles.
py::tuple probe(const std::string &root, const std::string &spec, const Array &c, const Array &t,
                const Array &schedule, bool fixed, bool reuse) {
    auto drive = load<false>(c);
    auto deck = t.size() ? load<true>(t) : Actor<true>{nullptr};
    require(!(fixed && deck.weights), "fixed-ball rollouts use external tray targets");
    auto x = schedule.unchecked<2>();
    require(x.shape(0) > 0 && x.shape(0) <= 6400 && x.shape(1) == 6, "schedule dimensions");
    auto cfg = readJson(fs::path(root) / "traybot.json");
    selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
    auto s = Json::parse(spec);
    Trial trial(cfg, readJson(fs::path(root) / "boxes_mm.json"), s, cfg.at("track"), false);
    auto &design = trial.design;
    if (s.value("plane", false)) {
        require(s.at("kind") == "flat", "expected flat floor");
        design.config.erase("road");
    }
    auto nominal = design.config;
    nominal.erase("challenge");
    auto p = assemble(nominal, design.envelopes, false).p;
    p.enhanced = p.adaptive = true;
    auto sc = trial.sc;
    if (s.value("stand", false)) {
        sc.speed = sc.yaw = 0;
        sc.stress = false;
    }
    sc.duration = x.shape(0) * period;
    if (fixed)
        sc.stage = Stage::ChassisTraining;
    Model model(design, fixed ? Fixture::FixedBall : Fixture::Free);
    Environment e(model, false, reuse ? PhysicsStep::ReuseForward : PhysicsStep::Full);
    e.reset(p, sc);
    Policy policy{};
    Decision d{};
    Four request{};
    constexpr int cols = 33;
    py::array_t<double> data({int(sc.duration / p.rate.dt), cols});
    auto z = data.mutable_unchecked<2>();
    while (e.end == End::None) {
        const auto &o = e.observation();
        int i = o.now_us / period;
        if (o.now_us % period == 0) {
            d = policy.decide(p, design.mode == "linear_density", o, o.reference, drive, deck,
                              {x(i, 0), x(i, 1), x(i, 2), x(i, 3)}, {x(i, 4), x(i, 5)});
        }
        if (p.rate.at(o.now_us).inner)
            request = values(v75::apply(servo, p, o, d.goal, v75::world));
        e.step(motorsOf(request), 1);
        const auto &f = e.last();
        const auto &v = f.truth;
        int j = 0;
        auto put = [&](double a) { z(e.counts.steps - 1, j++) = a; };
        put(seconds(f.t));
        for (double a : d.goal)
            put(a);
        for (double a : values(f.request))
            put(a);
        for (double a : values(f.applied))
            put(a);
        for (double a : f.rates)
            put(a);
        for (double a : v.absolute)
            put(a);
        put(v.pitch);
        put(v.roll);
        put(v.forward);
        put(v.yaw);
        put(eigen(v.ball).norm());
        put(v.ballForce);
        for (double a : d.feed)
            put(a);
        put(f.obs.ball.last_measurement.valid);
        put(v.lean);
        put(v.wheelTouch[0]);
        put(v.wheelTouch[1]);
        put(v.normal[0]);
        put(v.normal[1]);
    }
    require(e.end != End::Numeric, "invalid V7.6 simulation");
    return py::make_tuple(data[py::slice(0, e.counts.steps, 1)], reason(e.end));
}
} // namespace traybot::v76
void bindChassis(pybind11::module_ &);
PYBIND11_MODULE(v76_native, m) {
    bindChassis(m);
    using namespace traybot::v76;
    m.def("probe", probe);
    m.def("replay", replay);
    m.attr("chassis_mirror") = reflection<false>();
    m.attr("tray_mirror") = reflection<true>();
}
