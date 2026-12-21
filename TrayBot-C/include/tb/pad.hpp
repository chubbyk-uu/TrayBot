#pragma once
#include "tb/session.hpp"
struct _SDL_GameController;
namespace traybot {
struct PadSample {
    Device drive{};
    double rightX{}, rightY{}, lt{}, rt{};
    bool home{}, cycle{}, reset{}, previous{}, next{};
};
// SDL stays inside tb_ui. The virtual pad test uses the same polling path.
class Pad {
    _SDL_GameController *device{};
    int preferred = -1;
    bool enabled{};
    void connect();

  public:
    explicit Pad(bool open, int index = -1);
    Pad(const Pad &) = delete;
    Pad &operator=(const Pad &) = delete;
    ~Pad();
    PadSample sample();
};
} // namespace traybot
