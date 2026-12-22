#pragma once
#include "tb/gpu.hpp"
#include "tb/run.hpp"
#include <deque>
struct GLFWwindow;
namespace traybot {
struct PadSample;
enum class Screenshot { None, Manual, Required };
struct VisualState {
    Snapshot frame{};
    double duration{}, fps{}, factor = 1, rtf{};
    int changeMm{};
    bool playback{}, illustration{}, driving{}, gamepad{}, ros2{}, paused{}, beams{}, hidden{}, axes{},
        connected{}, guide = false;
    Screenshot snapshot{};
    bool magnify = true, bench = false;
    int exportFps{};
    std::string outcome, algorithm;
    int camera = 1;
    float azimuth = 0, elevation = 0, zoom = 1;
    std::array<double, 3> cameraRates{};
    bool homeHeld{}, cycleHeld{};
    struct {
        int orbitFrames{}, tiltFrames{}, ltFrames{}, rtFrames{}, homes{}, cycles{};
    } cameraUsage;
    double seek = -1;
    std::string badge;
    std::optional<Road> road;
    std::deque<Snapshot> history;
    std::deque<V3> trail;
    const Params &p;
    explicit VisualState(const Params &params) : p(params) {}
    void append(const Snapshot &);
    void resetCamera(int number);
    void adjustCamera(double horizontal, double vertical, double logZoom);
    void updateCamera(const PadSample &, double dt);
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
