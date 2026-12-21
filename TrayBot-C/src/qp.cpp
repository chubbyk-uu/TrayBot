#include "tb/qp.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>

namespace traybot {
namespace {
void addSquare(QP::Matrix &h, QP::Vector &g, const QP::Row &row, double weight) {
    auto a = row.head<QP::N>();
    // A quadratic residual (a*x + b)^2 contributes a rank-one update.
    h.selfadjointView<Eigen::Lower>().rankUpdate(a.transpose(), weight);
    g.noalias() += a.transpose() * (weight * row[QP::N]);
}
} // namespace
void QP::clear() noexcept {
    count = 0;
    h.setIdentity();
    h *= 1e-6;
    g.setZero();
}
void QP::penalize(const Row &r, double weight) noexcept {
    addSquare(h, g, r, weight);
}
void QP::limit(const Row &r, double cap, double weight, Limit kind) noexcept {
    if (count < maxRows)
        constraints[count++] = {r, cap, weight, kind};
    else
        count = maxRows + 1;
}
QP::Result QP::solve(const Vector &warm) const noexcept {
    Result out;
    if (count > maxRows || !g.allFinite() || !h.allFinite() || !warm.allFinite())
        return out;
    // Each softened constraint has independent nonnegative slacks. At the
    // optimum s=max(0,|row*u+b|-cap). Eliminating s gives a convex piecewise
    // quadratic. Recompute its active set, take a Newton step and backtrack
    // across changes of active set. No allocation or unbounded iteration.
    Vector x = warm;
    auto objective = [&](const Vector &u) {
        double y = u.dot(h.selfadjointView<Eigen::Lower>() * u) * .5 + g.dot(u);
        for (int i = 0; i < count; i++) {
            const auto &c = constraints[i];
            double r = std::max(0., std::abs(value(c.signal, u)) - c.cap);
            y += .5 * c.penalty * r * r;
        }
        return y;
    };
    constexpr int maxIterations = 14;
    for (int iteration = 0; iteration < maxIterations; iteration++) {
        Matrix a = h;
        Vector b = g;
        out.slack.fill(0);
        for (int i = 0; i < count; i++) {
            const auto &c = constraints[i];
            double v = value(c.signal, x);
            if (!std::isfinite(v))
                return out;
            double residual = std::abs(v) - c.cap;
            if (residual <= 0)
                continue;
            out.slack[c.kind] = std::max(out.slack[c.kind], residual);
            Row row = c.signal;
            row[N] -= std::copysign(c.cap, v);
            addSquare(a, b, row, c.penalty);
        }
        Vector grad = a.selfadjointView<Eigen::Lower>() * x + b;
        out.residual = grad.lpNorm<Eigen::Infinity>() / (1 + g.lpNorm<Eigen::Infinity>());
        out.iterations = iteration + 1;
        out.objective = objective(x);
        if (!std::isfinite(out.objective) || !std::isfinite(out.residual))
            return out;
        if (out.residual < 1e-6) {
            out.converged = true;
            out.u = x;
            return out;
        }
        if (iteration + 1 == maxIterations)
            return out; // No further residual evaluation in this budget.
        Eigen::LDLT<Matrix> ld(a);
        if (ld.info() != Eigen::Success || !ld.isPositive())
            return out;
        Vector delta = ld.solve(-grad);
        double alpha = 1, slope = grad.dot(delta);
        if (!(slope < 0) || !std::isfinite(slope))
            return out;
        const double roundoff =
            std::max(1e-13, 8 * std::numeric_limits<double>::epsilon() * std::abs(out.objective));
        bool accepted = false;
        for (int j = 0; j < 12; j++) {
            Vector trial = x + alpha * delta;
            if (objective(trial) <= out.objective + 1e-4 * alpha * slope + roundoff) {
                accepted = true;
                x = trial;
                break;
            }
            alpha *= .5;
        }
        if (!accepted)
            return out;
    }
    return out;
}
} // namespace traybot
