#include "tb/experiment.hpp"
#include "tb/road.hpp"
#include <gtest/gtest.h>
using namespace traybot;

namespace {
Design chassis(int mm, const char *mode, bool half = false) {
    auto c = readJson("traybot.json");
    selectHardware(c, readJson("hardware.json"), "d250");
    c["tray_height_mm"] = mm;
    c["mast_mass_mode"] = mode;
    if (half) {
        c["physics_dt"] = .0005;
        c["rates_hz"]["physics"] = 2000;
    }
    return assemble(c, readJson("boxes_mm.json"), false);
}
Eigen::MatrixXd inertia(const Model &m, const Params &p) {
    auto d = m.data();
    m.reset(d.get(), p);
    Eigen::MatrixXd a(m.m->nv, m.m->nv);
    mj_fullM(m.m.get(), d.get(), a.data());
    return a;
}
} // namespace
TEST(FixedBall, TenDesigns) {
    for (int h : {630, 730, 830, 930, 1030})
        for (auto mode : {"fixed_mass", "linear_density"}) {
            auto d = chassis(h, mode);
            Model fixed(d, Fixture::FixedBall), free(d, Fixture::Free);
            auto a = fixed.verify(d), b = free.verify(d);
            for (auto key : {"mass", "cg_m", "O_m"})
                EXPECT_NEAR(double(a.at(key)), double(b.at(key)), 1e-10);
            auto f = inertia(fixed, d.p), g = inertia(free, d.p);
            // For an identical rigid-body motion the full kinetic energy must match.
            auto data = free.data();
            free.reset(data.get(), d.p);
            Eigen::Matrix<double, 3, 16, Eigen::RowMajor> pos, rot;
            mj_jac(free.m.get(), data.get(), pos.data(), rot.data(), data->xpos + free.ball * 3,
                   free.tray);
            Eigen::Matrix<double, 16, 10> rigid = Eigen::Matrix<double, 16, 10>::Identity();
            rigid.middleRows<3>(10) = pos.leftCols<10>();
            rigid.bottomRows<3>() = rot.leftCols<10>();
            EXPECT_LT((rigid.transpose() * g * rigid - f).norm(), 1e-10);
            for (int i : {8, 9})
                EXPECT_NEAR(f(i, i) - g(i, i), .0013475, 1e-12);

            // At nonzero angles and zero velocity qfrc_bias is the gravity term.
            auto rigidData = fixed.data();
            fixed.reset(rigidData.get(), d.p, .13, V2::Zero(), -.08);
            free.reset(data.get(), d.p, .13, V2::Zero(), -.08);
            mj_jac(free.m.get(), data.get(), pos.data(), rot.data(), data->xpos + free.ball * 3,
                   free.tray);
            rigid.middleRows<3>(10) = pos.leftCols<10>();
            rigid.bottomRows<3>() = rot.leftCols<10>();
            Eigen::Map<const Eigen::VectorXd> aBias(rigidData->qfrc_bias, 10),
                bBias(data->qfrc_bias, 16);
            EXPECT_LT((rigid.transpose() * bBias - aBias).norm(), 1e-10);
        }
}
TEST(FixedBall, RoadAndPulse) {
    auto d = chassis(830, "fixed_mass");
    d.config["challenge"] = {{"push_x_Ns", 1.}};
    for (auto kind : {"step", "groove", "pit", "wave", "route", "uphill", "downhill", "rough"}) {
        Road r;
        r.kind = kind;
        r.configure(d.p.track);
        d.config["road"] = r.config();
        Model fixed(d, Fixture::FixedBall), free(d, Fixture::Free);
        fixed.verify(d);
        ASSERT_GT(fixed.m->nhfield, 0);
        ASSERT_EQ(fixed.m->nhfielddata, free.m->nhfielddata);
        EXPECT_TRUE(std::equal(fixed.m->hfield_data, fixed.m->hfield_data + fixed.m->nhfielddata,
                               free.m->hfield_data));
        fixed.pulse.onset = 0;
        Environment env(fixed);
        Scenario sc;
        sc.stage = Stage::ChassisTraining;
        env.reset(d.p, sc);
        env.step({}, 1);
        EXPECT_DOUBLE_EQ(env.last().truth.push[0], 20.);
    }
}
TEST(FixedBall, ResetScanTermination) {
    for (bool half : {false, true}) {
        auto d = chassis(830, "fixed_mass", half);
        Model fixed(d, Fixture::FixedBall), free(d, Fixture::Free);
        Environment env(fixed), real(free);
        Scenario sc;
        for (auto stage : {Stage::M1, Stage::M2, Stage::M3, Stage::M4, Stage::Drive}) {
            sc.stage = stage;
            EXPECT_THROW(env.reset(d.p, sc), std::runtime_error);
        }
        sc.stage = Stage::ChassisTraining;
        EXPECT_THROW(real.reset(d.p, sc), std::runtime_error);
        sc.offset = {.01, 0};
        EXPECT_THROW(env.reset(d.p, sc), std::runtime_error);
        sc.offset = {};
        sc.tilt = .015;
        for (double drop : {0., 1.}) {
            sc.drop = drop;
            auto first = env.reset(d.p, sc, .02);
            EXPECT_FALSE(first.observation.ball.last_measurement.valid);
            EXPECT_DOUBLE_EQ(first.observation.sensors.gimbal.angle[1], .02);
            auto r = env.step({}, 5000 / d.p.rate.dt);
            EXPECT_EQ(r.observation.ball.last_measurement.valid, !drop);
            EXPECT_EQ(r.end, End::None);
            EXPECT_NEAR(env.last().truth.ballHeight, d.p.radius, 1e-10);
            EXPECT_DOUBLE_EQ(env.last().truth.ballForce, 0);
            EXPECT_LT(eigen(env.last().truth.ball).norm(), 1e-12);
            EXPECT_EQ(env.step({}, 3000000 / d.p.rate.dt).end, End::Angle);
        }
        sc.stage = Stage::M3;
        for (auto [x, why] : {std::pair{.18, End::Rim}, std::pair{.24, End::Lost}}) {
            sc.offset = {x, 0};
            real.reset(d.p, sc);
            EXPECT_EQ(real.step({}, 1).end, why);
        }
    }
}

TEST(FixedBall, UnassistedContact) {
    for (bool half : {false, true}) {
        auto d = chassis(830, "fixed_mass", half);
        Model fixed(d, Fixture::FixedBall);
        Environment env(fixed, true);
        Scenario sc;
        sc.stage = Stage::ChassisTraining;
        sc.duration = 2000000;
        env.reset(d.p, sc);
        bool slipped = false, unloaded = false;
        while (env.end == End::None) {
            env.step({8., 8., 0., env.observation().now_us < 40000 ? 4. : 0.}, 1);
            auto &t = env.last().truth;
            for (int i = 0; i < 2; ++i) {
                slipped |= t.wheelTouch[i] && t.slip[i] > .05;
                unloaded |= env.last().t > 10000 && !t.wheelTouch[i] && t.wheelTouch[1 - i];
            }
        }
        EXPECT_TRUE(slipped);
        EXPECT_TRUE(unloaded);
        EXPECT_GT(env.firstTilt, 0);
        EXPECT_EQ(env.end, End::Ground);
    }
}
