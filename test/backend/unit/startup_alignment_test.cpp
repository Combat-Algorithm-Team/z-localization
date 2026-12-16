#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "backend/math.hpp"
#include "backend/startup_alignment.hpp"

namespace backend {
namespace {
// 前 40 点完整一周，尾部 5 点不参与拟合。故意采用非零质心和变化的高度。
std::vector<StartupPair> circle(double radius = 10.) {
    std::vector<StartupPair> pairs;
    const auto pose = yawGuess(degreesToRadians(30.), {2., -1., 0.});
    for (int i = 0; i < 45; ++i) {
        const double a = 2. * kPi * i / 40.;
        const Eigen::Vector3d local(1. + radius * std::cos(a), 3. + radius * std::sin(a), a);
        pairs.push_back({i * .5, local, pose.topLeftCorner<2, 2>() * local.head<2>() +
                                            pose.block<2, 1>(0, 3)});
    }
    return pairs;
}

TEST(StartupAlignment, RecoversSE2AndComputesWorstPointUncertainty) {
    StartupAlignmentConfig c;
    c.height = -.42;
    const auto r = solveStartupAlignment(circle(), c);
    ASSERT_TRUE(r.accepted);
    EXPECT_FALSE(r.control_verified);
    EXPECT_FALSE(r.cad_used);
    EXPECT_EQ(r.inliers, 40);
    EXPECT_EQ(r.inlier_stamps.back(), 19.5);
    EXPECT_NEAR(r.fit_rmse, 0., 1.e-10);
    EXPECT_NEAR(r.holdout_rmse, 0., 1.e-10);
    EXPECT_NEAR(r.center_variance, .16 * .16 / 40., 1.e-12);
    EXPECT_NEAR(r.yaw_variance, .16 * .16 / 4000., 1.e-12);
    EXPECT_NEAR(r.e95, .16 * std::sqrt(5.991 / 40. * (1. + 2.25)), 1.e-10);
    EXPECT_TRUE(r.field_from_local.isApprox(yawGuess(degreesToRadians(30.), {2., -1., -.42})));
}

TEST(StartupAlignment, RejectsInvalidConfigurationAndSampleIdentity) {
    StartupAlignmentConfig c;
    c.holdout = c.min_pairs;
    EXPECT_FALSE(c.valid());
    c = {};
    c.control_point = {1., 2.};
    EXPECT_FALSE(c.valid());
    c = {};
    auto p = circle();
    p.back().stamp = p[p.size() - 2].stamp;
    EXPECT_EQ(solveStartupAlignment(p, c).reason, "invalid_pairs");
    p = circle();
    p.front().local.z() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(solveStartupAlignment(p, c).accepted);
    p.resize(3);
    EXPECT_EQ(solveStartupAlignment(p, c).reason, "collecting");
}

TEST(StartupAlignment, RejectsInsufficientMotionAndLargeFarFieldError) {
    EXPECT_FALSE(solveStartupAlignment(circle(0.), {}).accepted);
    EXPECT_FALSE(solveStartupAlignment(circle(.5), {}).accepted);
    const auto r = solveStartupAlignment(circle(2.), {});
    EXPECT_EQ(r.reason, "uncertainty");
    EXPECT_GT(r.e95, .20);
}

TEST(StartupAlignment, RobustInTrainingButNeverFitsOrDiscardsTheTail) {
    auto p = circle();
    p[3].field.x() += 4.;
    const auto clean = solveStartupAlignment(p, {});
    ASSERT_TRUE(clean.accepted);
    EXPECT_EQ(clean.inliers, 39);
    p.back().field.y() -= 2.;
    const auto r = solveStartupAlignment(p, {});
    EXPECT_EQ(r.reason, "holdout");
    EXPECT_NEAR(r.holdout_rmse, 2. / std::sqrt(5.), 1.e-10);
    EXPECT_TRUE(r.field_from_local.isApprox(clean.field_from_local));
}

TEST(StartupAlignment, IndependentPointDetectsOtherwiseUnobservableCommonOffset) {
    auto p = circle();
    StartupAlignmentConfig c;
    c.control_point = {0., 0., 2., -1.};
    EXPECT_TRUE(solveStartupAlignment(p, c).control_verified);
    for (auto& pair : p)
        pair.field.x() += .3;
    EXPECT_TRUE(solveStartupAlignment(p, {}).accepted);
    EXPECT_EQ(solveStartupAlignment(p, c).reason, "control_point");
}

TEST(StartupAlignment, LineHalfTurnIsResolvedOnlyByMotionAndDiverseAgreement) {
    StartupAlignmentConfig c;
    c.cad_sigma_deg = .2;
    c.cad_lines_deg = {0., -150., 90., 120.};
    const auto r = solveStartupAlignment(circle(2.), c);
    ASSERT_TRUE(r.accepted);
    EXPECT_TRUE(r.cad_used);
    EXPECT_NEAR(yawFromMatrix(r.field_from_local), degreesToRadians(30.), 1.e-10);
    c.cad_lines_deg = {0., -150., 180., 30.};
    EXPECT_FALSE(solveStartupAlignment(circle(), c).cad_used);
    c.cad_lines_deg = {0., -150., 90., 150.};
    const auto fallback = solveStartupAlignment(circle(), c);
    EXPECT_TRUE(fallback.accepted);
    EXPECT_FALSE(fallback.cad_used);
}

TEST(StartupAlignment, CalibratedHeadingMustAgreeAndPreserveCentroid) {
    StartupAlignmentConfig c;
    c.yaw_sigma_deg = .2;
    c.yaw_deg = 30.2;
    const auto r = solveStartupAlignment(circle(2.), c);
    ASSERT_TRUE(r.accepted);
    EXPECT_GT(yawFromMatrix(r.field_from_local), degreesToRadians(30.));
    EXPECT_LT(yawFromMatrix(r.field_from_local), degreesToRadians(c.yaw_deg));
    const Eigen::Vector4d center(1., 3., 0., 1.);
    const auto pose = yawGuess(degreesToRadians(30.), {2., -1., 0.});
    EXPECT_TRUE((r.field_from_local * center).isApprox(pose * center));
    c.yaw_deg = -150.;
    EXPECT_EQ(solveStartupAlignment(circle(), c).reason, "yaw_conflict");
}
}  // namespace
}  // namespace backend
