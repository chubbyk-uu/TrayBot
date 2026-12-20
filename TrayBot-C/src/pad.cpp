#include "tb/pad.hpp"
#ifdef TB_SDL
#define SDL_MAIN_HANDLED
#include <SDL2/SDL.h>
#endif
namespace traybot {
#ifdef TB_SDL

Pad::Pad(bool open, int preferred) {
    if (!open)
        return;
    require(!SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER), SDL_GetError());
    for (int i = 0; i < SDL_NumJoysticks(); ++i)
        if ((preferred == -1 || preferred == i) && SDL_IsGameController(i)) {
            device = SDL_GameControllerOpen(i);
            if (device)
                return;
        }
    SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
    throw std::runtime_error("no SDL gamepad, use drive --input keyboard");
}
Pad::~Pad() {
    if (device) {
        SDL_GameControllerClose(device);
        SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
    }
}
Device Pad::sample() {
    SDL_PumpEvents();
    SDL_GameControllerUpdate();
    if (!device || !SDL_GameControllerGetAttached(device))
        return {};
    return {-SDL_GameControllerGetAxis(device, SDL_CONTROLLER_AXIS_LEFTY) / 32768.,
            -SDL_GameControllerGetAxis(device, SDL_CONTROLLER_AXIS_LEFTX) / 32768., true};
}
#else
Pad::~Pad() = default;
Pad::Pad(bool open, int) {
    require(!open, "SDL2 unavailable, use --input keyboard");
}
Device Pad::sample() {
    return {};
}
#endif
} // namespace traybot
