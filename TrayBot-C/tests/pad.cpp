#define SDL_MAIN_HANDLED
#include "tb/pad.hpp"
#include <SDL2/SDL.h>
#include <gtest/gtest.h>
using namespace traybot;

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
    EXPECT_DOUBLE_EQ(mapDevice(pad.sample(), d.p).yaw_radps, 0);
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
            Device device = pad.sample();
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
