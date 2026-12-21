#include "tb/core.hpp"
#include <Eigen/Eigenvalues>
#include <stdexcept>
namespace traybot {
Lqr solveLqr(double mass, double ml, double inertia, double r, double wheelI, double jr, double g,
             double dt) {
    for (double x : {mass, ml, inertia, r, g, dt})
        if (!std::isfinite(x) || x <= 0)
            throw std::invalid_argument("invalid LQR parameter");
    if (!std::isfinite(wheelI) || !std::isfinite(jr) || wheelI < 0 || jr < 0)
        throw std::invalid_argument("invalid wheel inertia");
    Lqr out;
    out.D << mass + 2 * (wheelI + jr) / (r * r), ml - 2 * jr / r, ml - 2 * jr / r, inertia + 2 * jr;
    if (!out.D.allFinite() || !std::isfinite(out.D.determinant()) || out.D.determinant() <= 0 ||
        out.D(0, 0) <= 0)
        throw std::runtime_error("invalid inertia");
    using Mat = Eigen::Matrix<double, 5, 5>;
    Mat gen = Mat::Zero();
    gen(0, 2) = gen(1, 3) = 1;
    gen.block<2, 1>(2, 1) = out.D.inverse() * V2(0, ml * g);
    gen.block<2, 1>(2, 4) = out.D.inverse() * V2(1 / r, -1);
    // ZOH: exponential of the augmented generator. Scale before the Taylor sum.
    gen *= dt;
    if (!gen.allFinite())
        throw std::runtime_error("nonfinite LQR generator");
    int squares = 0;
    while (gen.cwiseAbs().maxCoeff() > .125) {
        if (squares == 64)
            throw std::runtime_error("LQR generator out of range");
        gen *= .5;
        ++squares;
    }
    Mat exp = Mat::Identity(), term = exp;
    for (int i = 1; i <= 24; i++) {
        term = term * gen / i;
        exp += term;
    }
    for (int i = 0; i < squares; i++)
        exp = exp * exp;
    auto &A = out.Ad;
    auto &B = out.Bd;
    A = exp.topLeftCorner<4, 4>();
    B = exp.block<4, 1>(0, 4);
    Eigen::Matrix4d Q = Eigen::Vector4d(10, 300, 8, 8).asDiagonal(), P = Q;
    for (int i = 0; i < 50000; i++) {
        out.K = (B.transpose() * P * A) / (.25 + B.dot(P * B));
        Eigen::Matrix4d next = Q + A.transpose() * P * (A - B * out.K);
        out.residual = (next - P).norm() / P.norm();
        if (out.residual < 1e-14)
            break;
        P = (next + next.transpose()) * .5;
    }
    Eigen::EigenSolver<Eigen::Matrix4d> ev(A - B * out.K, false);
    out.radius = ev.eigenvalues().cwiseAbs().maxCoeff();
    if (!(out.residual < 1e-14 && out.radius < 1 && ev.info() == Eigen::Success))
        throw std::runtime_error("DARE failed");
    return out;
}
} // namespace traybot
