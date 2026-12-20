#pragma once
#include "tb/gpu.hpp"
#include "tb/run.hpp"
#include <deque>
struct GLFWwindow;
namespace traybot {
struct VisualState {
    Snapshot frame{};
    double duration{}, fps{}, factor = 1, rtf{};
    int changeMm{};
    bool playback{}, illustration{}, driving{}, gamepad{}, paused{}, beams{}, hidden{}, axes{},
        snapshot{}, connected{}, guide = false;
    bool magnify = true;
    int exportFps{};
    std::string outcome, algorithm;
    int camera = 1;
    float azimuth = 0, elevation = 0, zoom = 1;
    double seek = -1;
    std::string badge;
    std::optional<Road> road;
    std::deque<Snapshot> history;
    std::deque<V3> trail;
    const Params &p;
    explicit VisualState(const Params &params) : p(params) {}
    void append(const Snapshot &);
    void resetCamera(int number);
};
struct Layout {
    int width, height, viewWidth, top, bottom;
    float scale;
};
struct Dashboard {
    void init(GLFWwindow *);
    void shutdown();
    void draw(VisualState &, Layout, Session *);
};
void renderScene(VisualState &, const mjModel *, mjData *, mjvScene &, mjrContext &, Gpu *, Layout);
} // namespace traybot
