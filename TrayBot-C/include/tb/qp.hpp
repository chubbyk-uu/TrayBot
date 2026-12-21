#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>
#include <cstdint>
namespace traybot {
// Four linearly interpolated knots of [longitudinal acceleration, yaw rate,
// forward normal tilt, left normal tilt]. Affine rows end in the constant.
struct QP {
    static constexpr int N = 16, horizon = 40, maxRows = 32 * horizon;
    using Vector = Eigen::Matrix<double, N, 1>;
    using Row = Eigen::Matrix<double, 1, N + 1>;
    using Matrix = Eigen::Matrix<double, N, N>;
    enum Limit { Ball, Speed, Angle, Rate, Accel, Torque, Jerk, AngularAccel, Count };
    struct Constraint {
        Row signal;
        double cap, penalty;
        Limit kind;
    };
    static void clampPrediction(Row &row, double limit, bool zeroSlope) noexcept {
        if (std::abs(row[N]) >= limit) {
            row[N] = std::copysign(limit, row[N]);
            if (zeroSlope)
                row.head<N>().setZero();
        }
    }
    struct Result {
        Vector u = Vector::Zero();
        std::array<double, Count> slack{};
        double residual = 0, objective = 0;
        int iterations = 0;
        bool converged = false;
    };
    Matrix h;
    Vector g;
    int count = 0;
    std::array<Constraint, maxRows> constraints;
    static Row constant(double v) noexcept {
        Row r = Row::Zero();
        r[N] = v;
        return r;
    }
    static double value(const Row &row, const Vector &u) noexcept {
        return row[N] + row.head<N>().dot(u);
    }
    void clear() noexcept;
    void penalize(const Row &, double weight) noexcept;
    void limit(const Row &, double cap, double weight, Limit) noexcept;
    Result solve(const Vector &warm) const noexcept;
};
} // namespace traybot
