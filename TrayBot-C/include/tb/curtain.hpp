#pragma once
#include "tb/core.hpp"

namespace traybot {
// Only the optical sensor sees scene geometry. Both axes are finite 400 mm segments.
LightCurtain intersect(const Params &, const V3 &local, Stamp) noexcept;
EstimateInfo decode(const Params &, const LightCurtain &) noexcept;
enum class Arrival { Accepted, Invalid, Late, Duplicate, Future };
class BallFilter {
    struct Motion {
        Vec2 dp{}, dv{};
    };
    struct Increment {
        Us start{}, end{};
        Vec2 dv{};
    };
    std::array<Increment, 128> history{};
    size_t head{};
    Imu previous{};
    Motion motion(Us from, Us to) const noexcept;
    struct Axis {
        V2 state = V2::Zero();
        Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
        Stamp last{};
        void correct(double z, Stamp t, double pitch, double dp, double dv, double noise) noexcept;
    };
    std::array<Axis, 2> axes;
    Us lastSeen = -1;

  public:
    void observe(const Params &, const Imu &, Us now) noexcept;
    Arrival ingest(const Params &, const LightCurtain &, Us now, EstimateInfo &) noexcept;
    BallEstimate predict(Us now) const noexcept;
};
} // namespace traybot
