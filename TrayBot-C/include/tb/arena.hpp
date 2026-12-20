#pragma once
#include <array>
#include <cmath>
#include <string_view>

namespace traybot {
// Coordinates are shared only by the map generator and the dashboard.
struct Lane {
    std::string_view name;
    double x, y;
};
inline constexpr std::array<Lane, 11> lanes{{
    {"center", 0, 0},
    {"slope", -26, 10},
    {"cross", -26, 14},
    {"wave", -26, 18},
    {"mixed", -26, 22},
    {"grip", -26, 27},
    {"step", -26, -10},
    {"groove", -26, -14},
    {"pit", -26, -18},
    {"ripple", -26, -22},
    {"gravel", -26, -26},
}};
inline constexpr std::array<double, 3> grip{.8, .25, 1.1};
inline int laneAt(double y) {
    if (y >= 24)
        return 5;
    for (int i = 1; i < int(lanes.size()); ++i)
        if (std::abs(y - lanes[i].y) < 2)
            return i;
    return 0;
}
} // namespace traybot
