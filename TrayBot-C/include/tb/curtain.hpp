#pragma once
#include "tb/core.hpp"

namespace traybot {
// Only the optical sensor sees scene geometry. Both axes are finite 400 mm segments.
LightCurtain intersect(const Params &, const V3 &local, Stamp) noexcept;
EstimateInfo decode(const Params &, const LightCurtain &) noexcept;
enum class Arrival { Accepted, Invalid, Late, Duplicate, Future };
class BallFilter {
    struct Axis {
        V2 state = V2::Zero();
        Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
        Stamp last{};
        void correct(double z, Stamp t, double pitch) noexcept;
    };
    std::array<Axis, 2> axes;
    Us lastSeen = -1;

  public:
    Arrival ingest(const Params &, const LightCurtain &, Us now, EstimateInfo &) noexcept;
    BallEstimate predict(Us now) const noexcept;
};
} // namespace traybot
