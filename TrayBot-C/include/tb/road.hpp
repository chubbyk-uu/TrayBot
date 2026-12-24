#pragma once
#include "tb/arena.hpp"
#include "tb/design.hpp"
namespace traybot {
// Road geometry stays in the simulation library. No road data is exposed
// through the estimator or policy interfaces.
struct Road {
    std::string kind = "flat", side = "both";
    double speed = 1.2, grade = 4, amplitude = .01, length = 0, start = 0, dx = 0;
    int cycles = 2;
    bool sharp = false;
    int spawn{}, seed{};
    // Optional training layout. The driving arena keeps its original order.
    std::array<int, 5> stations{1, 2, 3, 4, 5};
    bool arena() const { return kind == "arena"; }
    double friction(int surface, double normal) const {
        return arena() && surface ? grip.at(surface - 1) : normal;
    }
    int surfaces() const { return arena() ? 4 : sharp ? (side == "both" ? 3 : 5) : 1; }
    static std::string surfaceName(int i) { return i == 0 ? "floor" : "floor_" + std::to_string(i); }
    double track = .42;
    double halfWidth{}, dy{};
    void configure(double wheelTrack);
    Json config() const;
    double height(double x, double y) const;
    int rows() const { return arena() ? 1081 : 1 + 2 * int(std::round(halfWidth / dy)); }
    double halfY() const { return arena() ? 27 : halfWidth; }
    int cols() const {
        if (arena())
            return 1201;
        return 1 + int(std::ceil((std::max({14., speed * 10 + 3., end() + .5}) + 2.) / dx));
    }
    double lastX() const { return arena() ? 30. : (cols() - 1) * dx - 2.; }
    bool mixed() const { return kind == "rough" || kind == "route"; }
    double targetCenter(int sideIndex) const {
        return mixed() ? start + (sideIndex == 0 ? .38 : .58) * length + .14 : .5 * (start + end());
    }
    double end() const;
    static Road load(const Json &);
    std::string generate(std::string xml) const;
};
} // namespace traybot
