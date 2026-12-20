#include "tb/ui.hpp"
namespace traybot {
void VisualState::resetCamera(int n) {
    camera = n;
    zoom = 1;
    azimuth = elevation = 0;
    hidden = n == 5;
}
void VisualState::append(const Snapshot &s) {
    if (s.t < frame.t) {
        history.clear();
        trail.clear();
    }
    frame = s;
    if (history.empty() || s.t > history.back().t + .00999)
        history.push_back(s);
    while (!history.empty() && s.t - history.front().t > 6)
        history.pop_front();
}
namespace {
void line(mjvScene &scene, V3 a, V3 b, float width, const std::array<float, 4> &color,
          int shape = mjGEOM_LINE) {
    if (scene.ngeom >= scene.maxgeom)
        return;
    auto &g = scene.geoms[scene.ngeom++];
    mjv_initGeom(&g, shape, nullptr, nullptr, nullptr, color.data());
    mjv_connector(&g, shape, width, a.data(), b.data());
    g.category = mjCAT_DECOR;
    g.objtype = mjOBJ_UNKNOWN;
    g.objid = -1;
    g.segid = -1;
    g.emission = .35;
}
} // namespace
void renderScene(VisualState &v, const mjModel *m, mjData *d, mjvScene &scene, mjrContext &ctx, Gpu *gpu,
                 Layout l) {
    const auto &s = v.frame;
    std::copy_n(s.qpos.begin(), m->nq, d->qpos);
    std::copy_n(s.qvel.begin(), m->nv, d->qvel);
    d->time = s.t;
    mj_forward(m, d); // private visualization data, no callbacks
    auto id = [&](mjtObj kind, const char *n) { return index(m, kind, n); };
    int base = id(mjOBJ_BODY, "F"), P = id(mjOBJ_BODY, "P"), T = id(mjOBJ_BODY, "T");
    V3 origin = xyz(d->xpos, P), axle = xyz(d->xpos, base);
    M3 R = rotation(d->xmat, T);
    V3 center = origin + v.p.surface * R.col(2);
    double yaw = std::atan2(rotation(d->xmat, base)(1, 0), rotation(d->xmat, base)(0, 0)) / deg;
    mjvCamera camera;
    mjv_defaultFreeCamera(m, &camera);
    camera.type = mjCAMERA_FREE;
    // Follow heading with a constant oblique view. Camera 5 looks toward the aft drive.
    const bool left = v.road && v.road->side == "left";
    // Top view uses the dashboard convention: forward (+X) up, +Y left.
    double az[] = {145, 145, 90, 180, 0, 32, left ? -115. : 115.};
    double el[] = {-27, -27, -10, -10, -89.9, -12, -12};
    V3 gaze = axle;
    gaze.z() = v.p.H * .515 + (v.road ? axle.z() - v.p.r : 0.);
    double range = (v.p.H + .18) * 1.59;
    if (v.camera == 4) {
        gaze = center;
        range = .68;
    }
    if (v.camera == 5) {
        gaze = origin;
        range = .36;
    }
    if (v.camera == 6) {
        gaze = axle + rotation(d->xmat, base).col(1) * ((left ? .5 : -.5) * v.p.track);
        gaze.z() -= .35 * v.p.r;
        range = 4.6 * v.p.r;
    }
    std::copy_n(gaze.data(), 3, camera.lookat);
    camera.azimuth = az[v.camera] + yaw + v.azimuth;
    camera.elevation = std::clamp(el[v.camera] + v.elevation, -89.9, 20.);
    camera.distance = range * v.zoom;
    mjvOption opt;
    mjv_defaultOption(&opt);
    opt.geomgroup[2] = !v.hidden;
    mjv_updateScene(m, d, &opt, nullptr, &camera, mjCAT_ALL, &scene);
    scene.flags[mjRND_SHADOW] = 0;
    scene.flags[mjRND_REFLECTION] = 0;
    if (v.axes) {
        line(scene, origin, origin + .135 * rotation(d->xmat, P).col(0), .003, {1, .35, .1, 1},
             mjGEOM_ARROW);
        line(scene, origin, origin + .142 * rotation(d->xmat, base).col(1), .003, {.1, .65, 1, 1},
             mjGEOM_ARROW);
        line(scene, center, center + .09 * R.col(2), .002, {.05, .95, .7, 1}, mjGEOM_ARROW);
    }
    if (v.beams) {
        for (int k = 0; k < 2; k++)
            for (int i = 0; i < 160; i++) {
                bool blocked = unsigned(s.mask[5 * k + i / 32]) & (1u << (i % 32));
                V3 a = V3::Zero();
                a[k] = v.p.first + v.p.pitch * i;
                a[1 - k] = v.p.clear * .5;
                a.z() = v.p.beamHeight;
                V3 b = a;
                b[1 - k] *= -1;
                line(scene, center + R * a, center + R * b, 1,
                     blocked ? std::array<float, 4>{1, .23, .15, .75}
                             : std::array<float, 4>{0, .75, .63, .18});
            }
    }
    if (!v.hidden && !v.illustration && v.camera != 5) {
        for (size_t i = 1; i < v.history.size(); i += 3) {
            V3 a{v.history[i - 1].ball[0], v.history[i - 1].ball[1], .0008};
            auto &last = v.history[std::min(i + 2, v.history.size() - 1)];
            V3 b{last.ball[0], last.ball[1], .0008};
            if ((a - b).norm() > .0001)
                line(scene, center + R * a, center + R * b, 2, {1, .46, .08, .95});
        }
        for (int j = 0; j < 48; j++) {
            V3 a = rz(j * 2 * std::numbers::pi / 48.) * V3(.03, 0, .0005);
            V3 b = rz(2 * std::numbers::pi / 48.) * a;
            line(scene, center + R * a, center + R * b, 1, {.03, .46, .44, .9});
        }
    }
    V3 ground{axle.x(), axle.y(), .001};
    if (v.road && v.road->sharp) {
        ground.z() = v.road->height(axle.x(), axle.y()) + .002;
    } else if (m->nhfield) {
        double start[] = {axle.x(), axle.y(), axle.z() + .5}, ray[] = {0., 0., -1.};
        double hit = mj_rayHfield(m, d, id(mjOBJ_GEOM, "floor"), start, ray, nullptr);
        ground.z() = hit >= 0 ? start[2] - hit + .002 : axle.z() - v.p.r;
    }
    if (v.trail.empty() || (v.trail.back() - ground).norm() > .025)
        v.trail.push_back(ground);
    while (v.trail.size() > 200)
        v.trail.pop_front();
    for (size_t i = 1; i < v.trail.size(); i++)
        line(scene, v.trail[i - 1], v.trail[i], 3, {.08, .88, .76, .85});
    mjrRect rect{0, l.bottom, l.viewWidth, l.height - l.top - l.bottom};
    if (gpu)
        gpu->draw(scene, rect, axle.data(), v.p.r);
    else
        mjr_render(rect, &scene, &ctx);
}
} // namespace traybot
