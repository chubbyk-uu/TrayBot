#include "tb/pad.hpp"
#ifdef TB_SDL
#define SDL_MAIN_HANDLED
#include <SDL2/SDL.h>
#endif
namespace traybot {
#ifdef TB_SDL

Pad::Pad(bool open, int index) : preferred(index) {
    if (!open)
        return;
    require(!SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER), SDL_GetError());
    enabled = true;
    connect();
    if (!device) {
        SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
        throw std::runtime_error("no SDL gamepad, use drive --input keyboard");
    }
}
void Pad::connect() {
    for (int i = 0; i < SDL_NumJoysticks(); ++i)
        if ((preferred == -1 || preferred == i) && SDL_IsGameController(i)) {
            device = SDL_GameControllerOpen(i);
            if (device)
                return;
        }
}
Pad::~Pad() {
    if (device)
        SDL_GameControllerClose(device);
    if (enabled)
        SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
}
PadSample Pad::sample() {
    if (!enabled)
        return {};
    SDL_PumpEvents();
    // This module owns SDL input. GLFW handles window events separately.
    SDL_FlushEvents(SDL_JOYAXISMOTION, SDL_CONTROLLERDEVICEREMAPPED);
    SDL_GameControllerUpdate();
    if (device && !SDL_GameControllerGetAttached(device)) {
        SDL_GameControllerClose(device);
        device = nullptr;
        return {};
    }
    if (!device)
        connect();
    if (!device)
        return {};
    auto axis = [&](SDL_GameControllerAxis a) { return SDL_GameControllerGetAxis(device, a); };
    PadSample s;
    s.drive = {-axis(SDL_CONTROLLER_AXIS_LEFTY) / 32768., -axis(SDL_CONTROLLER_AXIS_LEFTX) / 32768.,
               true};
    s.rightX = axis(SDL_CONTROLLER_AXIS_RIGHTX) / 32768.;
    s.rightY = axis(SDL_CONTROLLER_AXIS_RIGHTY) / 32768.;
    s.lt = axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT) / 32767.;
    s.rt = axis(SDL_CONTROLLER_AXIS_TRIGGERRIGHT) / 32767.;
    s.home = SDL_GameControllerGetButton(device, SDL_CONTROLLER_BUTTON_RIGHTSTICK);
    s.cycle = SDL_GameControllerGetButton(device, SDL_CONTROLLER_BUTTON_Y);
    s.reset = SDL_GameControllerGetButton(device, SDL_CONTROLLER_BUTTON_A);
    s.previous = SDL_GameControllerGetButton(device, SDL_CONTROLLER_BUTTON_LEFTSHOULDER);
    s.next = SDL_GameControllerGetButton(device, SDL_CONTROLLER_BUTTON_RIGHTSHOULDER);
    return s;
}
#else
Pad::~Pad() = default;
Pad::Pad(bool open, int) {
    require(!open, "SDL2 unavailable, use --input keyboard");
}
PadSample Pad::sample() {
    return {};
}
#endif
} // namespace traybot
