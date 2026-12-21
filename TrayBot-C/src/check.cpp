#include "tb/model.hpp"
#include <sstream>
namespace traybot {
Json checkPhysics(const Design &design, const Model &sim) {
    auto &m = sim.m;
    auto &p = design.p;
    auto d = sim.data();
    auto advance = [&](int ms) {
        for (int t = 0; t < 1000 * ms; t += p.rate.dt)
            mj_step(m.get(), d.get());
        mj_forward(m.get(), d.get());
    };
    Json result = sim.verify(design);
    auto sweep = design.sweep();
    bool ok = sweep.at("pass");
    result["clearance"] = std::move(sweep);
    int checks = 0;
    double error = 0;
    for (double a : {-p.hard, -p.soft, 0., p.soft, p.hard})
        for (double b : {-p.hard, -p.soft, 0., p.soft, p.hard}) {
            sim.reset(d.get(), p);
            d->qpos[sim.axes[2].q] = a;
            d->qpos[sim.axes[3].q] = b;
            M3 R = ry(a) * rx(b);
            V3 center = p.hO * V3::UnitZ() + R.col(2) * p.surface;
            int s = m->jnt_qposadr[index(m.get(), mjOBJ_JOINT, "sphere")];
            Eigen::Map<V3>(d->qpos + s) = center + R.col(2) * p.radius;
            mj_forward(m.get(), d.get());
            error = std::max({error, (rotation(d->xmat, sim.tray) - R).norm(),
                              (xyz(d->site_xpos, sim.center) - center).norm()});
            for (int i = 0; i < d->ncon; ++i)
                ok &= d->contact[i].dist >= -1e-8;
            ++checks;
        }
    result["combinations"] = checks;
    result["pose_error"] = error;
    ok &= error < 1e-9;
    sim.reset(d.get(), p);
    advance(120);
    double load[2]{}, mu = 0, ballMu = 0;
    int dim = 0;
    int sphere = index(m.get(), mjOBJ_GEOM, "ball");
    for (int i = 0; i < d->ncon; i++) {
        auto &c = d->contact[i];
        auto hits = [&](int a, int b) {
            return (c.geom[0] == a && c.geom[1] == b) || (c.geom[0] == b && c.geom[1] == a);
        };
        for (int k = 0; k < 2; k++)
            if (hits(sim.floor, sim.wheels[k])) {
                double f[6];
                mj_contactForce(m.get(), d.get(), i, f);
                load[k] += f[0];
                mu = c.friction[0];
                dim = c.dim;
            }
        if (hits(sphere, sim.deck)) {
            ballMu = c.friction[0];
            ok &= c.dim == 3;
        }
    }
    ok &= dim == 3 && std::abs(mu - design.muWheel) < 1e-8 && std::abs(ballMu - design.muBall) < 1e-8;
    for (auto l : load)
        ok &= std::abs(l - p.mass * p.g / 2) < .01 * p.mass * p.g;
    result["support_N"] = {load[0], load[1]};
    result["friction"] = {mu, ballMu};
    // Motion tests use signed displacement, not just the sign of the joint coordinate.
    for (int k = 0; k < 4; k++) {
        sim.reset(d.get(), p);
        advance(80);
        const auto &a = sim.axes[k];
        d->ctrl[a.motor] = k < 2 ? .25 : .05;
        advance(20);
        double rate = d->qvel[a.v], action = d->qfrc_actuator[a.v];
        M3 R = rotation(d->xmat, sim.base).transpose() * rotation(d->xmat, sim.tray);
        double delta = k == 2 ? -R(2, 0) : k == 3 ? R(2, 1) : d->qvel[0];
        bool valid = delta > 0 && rate > 0 && std::abs(action - d->ctrl[a.motor]) < 1e-10;
        if (k < 2)
            valid &= d->qvel[4] < 0 && d->qvel[5] * (k ? 1 : -1) > 0;
        ok &= valid;
        result["pulses"].push_back({{"axis", k},
                                    {"rate", rate},
                                    {"signed_response", delta},
                                    {"reaction", d->qvel[4]},
                                    {"yaw", d->qvel[5]},
                                    {"torque", action},
                                    {"pass", valid}});
    }
    Model slope(design, Fixture::Slope);
    auto sd = slope.data();
    slope.reset(sd.get(), p);
    int v = slope.m->jnt_dofadr[index(slope.m.get(), mjOBJ_JOINT, "sphere")];
    V3 downhill = ry(5 * deg).col(0);
    double first = 0, last = 0;
    Us firstTime = 0, lastTime = 0;
    for (Us t = 0; t < 250000; t += p.rate.dt) {
        mj_step(slope.m.get(), sd.get());
        last = downhill.dot(xyz(sd->qvel + v));
        lastTime = t + p.rate.dt;
        if (!firstTime && lastTime >= 50000) {
            first = last;
            firstTime = lastTime;
        }
    }
    require(firstTime > 0 && lastTime > firstTime, "insufficient samples for slope check");
    double acc = (last - first) / seconds(lastTime - firstTime),
           target = 5. / 7 * p.g * std::sin(5 * deg);
    double slip = std::abs(last - p.radius * sd->qvel[v + 4]);
    ok &= std::abs(acc - target) <= .1 * target && slip < .005;
    result["slope"] = {{"m_s2", acc}, {"theory", target}, {"slip_m_s", slip}};
    result["pass"] = ok;
    return result;
}
} // namespace traybot
