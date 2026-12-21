#define SDL_MAIN_HANDLED
#include "tb/pad.hpp"
#include "tb/ui.hpp"
#include <SDL2/SDL.h>
#include <gtest/gtest.h>
using namespace traybot;

TEST(Gamepad, CameraIsIndependentOfDriving) {
    ASSERT_EQ(SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER), 0) << SDL_GetError();
    int id = SDL_JoystickAttachVirtual(SDL_JOYSTICK_TYPE_GAMECONTROLLER, SDL_CONTROLLER_AXIS_MAX,
                                       SDL_CONTROLLER_BUTTON_MAX, 0);
    ASSERT_GE(id, 0) << SDL_GetError();
    auto *stick = SDL_JoystickOpen(id);
    ASSERT_NE(stick, nullptr);
    Pad pad(true, id);
    Params p;
    p.vNom = 1.9;
    p.yawNom = 2.;
    VisualState v(p);
    auto axis = [&](int i, Sint16 x) { EXPECT_EQ(SDL_JoystickSetVirtualAxis(stick, i, x), 0); };
    auto button = [&](int i, bool down) { EXPECT_EQ(SDL_JoystickSetVirtualButton(stick, i, down), 0); };
    axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT, -32768);
    axis(SDL_CONTROLLER_AXIS_TRIGGERRIGHT, -32768);
    axis(SDL_CONTROLLER_AXIS_RIGHTX, 2000);
    axis(SDL_CONTROLLER_AXIS_RIGHTY, -2000);
    axis(SDL_CONTROLLER_AXIS_LEFTY, -32768);
    axis(SDL_CONTROLLER_AXIS_LEFTX, 16384);
    const auto reference = mapDevice({1., -.5, true}, p);
    auto frames = [&](int n) {
        while (n--) {
            auto s = pad.sample();
            const auto motion = mapDevice(s.drive, p);
            EXPECT_EQ(motion.forward_mps, reference.forward_mps);
            EXPECT_EQ(motion.yaw_radps, reference.yaw_radps);
            v.updateCamera(s, 1. / 60);
        }
    };
    button(SDL_CONTROLLER_BUTTON_A, true);
    button(SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, true);
    EXPECT_TRUE(pad.sample().reset);
    EXPECT_TRUE(pad.sample().next);
    EXPECT_FALSE(pad.sample().previous);
    button(SDL_CONTROLLER_BUTTON_A, false);
    button(SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, false);
    button(SDL_CONTROLLER_BUTTON_LEFTSHOULDER, true);
    EXPECT_TRUE(pad.sample().previous);
    button(SDL_CONTROLLER_BUTTON_LEFTSHOULDER, false);
    frames(10);
    EXPECT_EQ(v.azimuth, 0);
    EXPECT_EQ(v.elevation, 0);
    EXPECT_EQ(v.zoom, 1);
    axis(SDL_CONTROLLER_AXIS_RIGHTX, 22000);
    axis(SDL_CONTROLLER_AXIS_RIGHTY, -22000);
    axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT, 32767);
    frames(30);
    EXPECT_LT(v.azimuth, -20);
    EXPECT_GT(v.elevation, 10);
    EXPECT_GT(v.zoom, 1.5);
    axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT, -32768);
    axis(SDL_CONTROLLER_AXIS_TRIGGERRIGHT, 32767);
    frames(60);
    EXPECT_LT(v.zoom, .8);
    for (int i = 1; i <= 6; ++i) {
        button(SDL_CONTROLLER_BUTTON_Y, true);
        frames(10);
        EXPECT_EQ(v.camera, i % 6 + 1);
        button(SDL_CONTROLLER_BUTTON_Y, false);
        frames(1);
    }
    EXPECT_EQ(v.cameraUsage.cycles, 6);
    v.resetCamera(5);
    button(SDL_CONTROLLER_BUTTON_RIGHTSTICK, true);
    frames(10);
    EXPECT_EQ(v.cameraUsage.homes, 1);
    EXPECT_EQ(v.camera, 1);
    EXPECT_FALSE(v.hidden);
    EXPECT_EQ(v.azimuth, 0);
    EXPECT_EQ(v.elevation, 0);
    EXPECT_EQ(v.zoom, 1);
    button(SDL_CONTROLLER_BUTTON_RIGHTSTICK, false);
    frames(5);
    auto angle = v.azimuth;
    SDL_JoystickClose(stick);
    ASSERT_EQ(SDL_JoystickDetachVirtual(id), 0);
    auto disconnected = pad.sample();
    EXPECT_FALSE(disconnected.drive.connected);
    v.updateCamera(disconnected, .02);
    EXPECT_EQ(v.azimuth, angle);
    EXPECT_EQ(v.cameraRates, (std::array<double, 3>{}));
    SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
}

TEST(Gamepad, CameraTimingAndLimits) {
    Params p;
    for (int fps : {30, 60, 120}) {
        VisualState v(p);
        PadSample s;
        s.drive.connected = true;
        s.rightX = 1;
        for (int i = 0; i < fps; ++i)
            v.updateCamera(s, 1. / fps);
        s.rightX = 0;
        for (int i = 0; i < fps; ++i)
            v.updateCamera(s, 1. / fps);
        EXPECT_NEAR(v.azimuth, -135, .001);
        auto angle = v.azimuth;
        v.updateCamera(s, 1.);
        EXPECT_EQ(v.azimuth, angle);
        v.resetCamera(4);
        s.rightY = 1;
        s.rt = 1;
        for (int i = 0; i < 2 * fps; ++i)
            v.updateCamera(s, 1. / fps);
        EXPECT_NEAR(v.elevation, 0, .001);
        EXPECT_FLOAT_EQ(v.zoom, .28f);
        v.resetCamera(1);
        s.rightY = -1;
        s.lt = 1;
        s.rt = 0;
        v.updateCamera(s, 10.);
        EXPECT_LT(v.elevation, 5);
        for (int i = 0; i < 2 * fps; ++i)
            v.updateCamera(s, 1. / fps);
        EXPECT_NEAR(v.elevation, 47, .001);
        EXPECT_FLOAT_EQ(v.zoom, 4);
    }
}

TEST(Gamepad, VirtualControllerAndDisconnect) {
    ASSERT_EQ(SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER), 0) << SDL_GetError();
    int id = SDL_JoystickAttachVirtual(SDL_JOYSTICK_TYPE_GAMECONTROLLER, SDL_CONTROLLER_AXIS_MAX,
                                       SDL_CONTROLLER_BUTTON_MAX, 0);
    ASSERT_GE(id, 0) << SDL_GetError();
    auto *stick = SDL_JoystickOpen(id);
    ASSERT_NE(stick, nullptr);
    Pad pad(true, id);
    auto d = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    Model model(d, Fixture::Free);
    Environment sim(model);
    Scenario s;
    s.stage = Stage::Drive;
    s.duration = 9000000;
    Evaluation score(d.p, s);
    sim.sink = &score;
    Classical controller(d.p, s.stage, s.mode);
    controller.reset({0, d.p.H});
    sim.reset(d.p, s);
    ASSERT_EQ(SDL_JoystickSetVirtualAxis(stick, SDL_CONTROLLER_AXIS_LEFTX, 2000), 0);
    EXPECT_DOUBLE_EQ(mapDevice(pad.sample().drive, d.p).yaw_radps, 0);
    double peakV = 0, peakYaw = 0;
    while (sim.end == End::None) {
        auto t = sim.observation().now_us;
        if (t == 500000) {
            ASSERT_EQ(SDL_JoystickSetVirtualAxis(stick, SDL_CONTROLLER_AXIS_LEFTY, -32768), 0);
        }
        if (t == 3000000) {
            ASSERT_EQ(SDL_JoystickSetVirtualAxis(stick, SDL_CONTROLLER_AXIS_LEFTX, -32768), 0);
        }
        if (t == 5000000) {
            SDL_JoystickClose(stick);
            ASSERT_EQ(SDL_JoystickDetachVirtual(id), 0);
        }
        if (d.p.rate.at(t).outer) {
            Device device = pad.sample().drive;
            ASSERT_EQ(device.connected, t < 5000000);
            auto ref = mapDevice(device, d.p);
            EXPECT_NEAR(ref.forward_mps, t >= 500000 && t < 5000000 ? d.p.vNom : 0., 1e-6);
            EXPECT_NEAR(ref.yaw_radps, t >= 3000000 && t < 5000000 ? d.p.yawNom : 0., 1e-6);
            sim.setReference(ref);
        }
        sim.tick(controller);
        peakV = std::max(peakV, sim.last().truth.forward);
        peakYaw = std::max(peakYaw, sim.last().truth.yaw);
        if (t == 5010000) {
            EXPECT_GT(sim.last().truth.forward, 1.);
        }
    }
    EXPECT_EQ(sim.end, End::Time);
    EXPECT_GT(peakV, 1.1);
    EXPECT_GT(peakYaw, .55);
    EXPECT_LT(score.stop.mean(), .05);
    EXPECT_LT(score.rad.maximum, .1);
    std::cout << "virtual SDL input, peak speed " << peakV << ", peak yaw " << peakYaw
              << ", final speed MAE " << score.stop.mean() << ", max radius mm "
              << 1000 * score.rad.maximum << '\n';
    SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
}

TEST(Gamepad, ReconnectAfterDetach) {
    ASSERT_EQ(SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER), 0);
    auto attach = [] {
        return SDL_JoystickAttachVirtual(SDL_JOYSTICK_TYPE_GAMECONTROLLER, SDL_CONTROLLER_AXIS_MAX,
                                         SDL_CONTROLLER_BUTTON_MAX, 0);
    };
    int index = attach();
    ASSERT_GE(index, 0);
    Pad pad(true, index);
    EXPECT_TRUE(pad.sample().drive.connected);
    ASSERT_EQ(SDL_JoystickDetachVirtual(index), 0);
    EXPECT_FALSE(pad.sample().drive.connected);
    int replacement = attach();
    ASSERT_EQ(replacement, index);
    EXPECT_TRUE(pad.sample().drive.connected);
    ASSERT_EQ(SDL_JoystickDetachVirtual(replacement), 0);
    SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
}
