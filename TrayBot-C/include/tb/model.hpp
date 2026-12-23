#pragma once
#include "tb/design.hpp"
#include <memory>
#include <mujoco/mujoco.h>
namespace traybot {
using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using DataPtr = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
void checkVersion();
ModelPtr loadModel(const std::string &xml);
std::string makeModel(const Design &, Fixture);
int index(const mjModel *, mjtObj, const char *);
struct Axis {
    int joint = -1, q = -1, v = -1, motor = -1;
};
struct Pulse {
    static constexpr Us start = 5000000, duration = 50000;
    Us onset = start; // Only the development phase sweep overrides this.
    Vec2 force{};
    bool enabled() const { return force[0] != 0 || force[1] != 0; }
};
struct Model {
    std::string xml;
    ModelPtr m;
    Fixture fixture;
    bool arena{};
    Pulse pulse;
    double gimbalRetention{};
    int base, pitch, tray, center, ball, deck, floor;
    std::array<int, 4> rim, sensors;
    std::array<int, 2> wheels;
    std::array<Axis, 4> axes;
    // All world-attached geoms in this model are road surfaces.
    int touchingGround(const mjContact &c) const noexcept {
        for (int i = 0; i < 2; ++i)
            if (c.geom[i] >= 0 && m->geom_bodyid[c.geom[i]] == 0)
                return c.geom[1 - i];
        return -1;
    }
    bool finiteRoad() const noexcept { return m->nhfield || m->body_geomnum[0] > 1; }
    Model(const Design &, Fixture);
    DataPtr data() const;
    void reset(mjData *, const Params &, double tilt = 0, V2 offset = V2::Zero(), double trayRoll = 0) const;
    Json verify(const Design &) const;
};
inline Eigen::Map<const V3> xyz(const mjtNum *x, int i = 0) {
    return Eigen::Map<const V3>(x + 3 * i);
}
inline Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> rotation(const mjtNum *x,
                                                                               int i = 0) {
    return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(x + 9 * i);
}
Json checkPhysics(const Design &, const Model &);
} // namespace traybot
