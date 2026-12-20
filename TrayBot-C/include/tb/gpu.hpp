#pragma once
#include <memory>
#include <mujoco/mujoco.h>
namespace traybot {
// Submit MuJoCo's resolved mjvGeom instances in batches. No physics or scene ownership.
class Gpu {
    struct Impl;
    std::unique_ptr<Impl> data;

  public:
    explicit Gpu(const mjModel *);
    ~Gpu();
    void draw(const mjvScene &, mjrRect, const double *axle, double wheelRadius);
};
} // namespace traybot
