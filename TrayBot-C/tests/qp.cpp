#include "tb/qp.hpp"
#include <gtest/gtest.h>
using namespace traybot;
TEST(Quadratic, SlackAndWarmStart) {
    auto q = std::make_unique<QP>();
    q->clear();
    auto x = QP::constant(0.);
    x[0] = 1;
    auto y = QP::constant(0.);
    y[1] = 1;
    q->penalize(x - QP::constant(3.), 1);
    q->penalize(y - x, 4.);
    q->limit(y, 1, 4., QP::Ball);
    auto result = q->solve(QP::Vector::Zero());
    ASSERT_TRUE(result.converged);
    EXPECT_NEAR(result.u[0], 5. / 3., 3e-6);
    EXPECT_NEAR(result.u[1], 4. / 3., 3e-6);
    EXPECT_NEAR(result.slack[QP::Ball], 1. / 3., 3e-6);
    EXPECT_LT(result.residual, 1e-6);
    EXPECT_EQ(q->solve(result.u).iterations, 1);
    q->g[1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(q->solve(result.u).converged);
}
