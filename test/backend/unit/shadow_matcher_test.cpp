#include <gtest/gtest.h>

#include <algorithm>
#include <limits>

#include "backend/geometry.hpp"
#include "backend/shadow_matcher.hpp"

namespace backend {
namespace {
using Pose = Eigen::Matrix4d;

// 三块正交平面，法向可观。仅保留第一块时水平平移和航向均退化。
Cloud::Ptr room(bool floor_only = false) {
    Cloud::Ptr cloud(new Cloud);
    for (int i = -14; i <= 14; ++i)
        for (int j = -13; j <= 13; ++j) {
            const float a = .16f * i, b = .16f * j;
            cloud->push_back(PointType(a, b, -1.6f, 1.f));
            if (!floor_only) {
                cloud->push_back(PointType(2.5f, a, b, 1.f));
                cloud->push_back(PointType(a, -2.5f, b, 1.f));
            }
        }
    return cloud;
}

Keyframe reference(int id = 42, double stamp = 1., double x = .6, bool floor_only = false) {
    Keyframe frame;
    frame.timestamp = stamp;
    frame.index = id;
    frame.optimized_pose = yawGuess(.05, {x, 0., 0.});
    frame.cloud = CloudBlock(transformCloud(*room(floor_only), frame.optimized_pose.inverse()));
    return frame;
}

FrontendFrame query(double stamp, double x = 0.) {
    FrontendFrame frame;
    frame.timestamp = stamp;
    frame.odom_pose(0, 3) = x;
    frame.cloud_local = transformCloud(*room(), frame.odom_pose.inverse());
    return frame;
}

Config settings() {
    Config config;
    config.adaptive.shadow_frames = 1;
    config.adaptive.shadow_confirmations = 3;
    config.adaptive.isolation_seconds = 5.;
    config.tracking.nearest_reference_radius = 7.;
    config.tracking.target_radius = 8.;
    return config;
}

TEST(ShadowMatcher, SelectsCoverageWhenNearestLacksSupportAndDoesNotWriteInput) {
    ShadowMatcher matcher(settings());
    auto poor = reference(51, 1., 0., true);
    auto good = reference();
    const Pose prediction = yawGuess(.01, {.055, .007, .002});
    const auto frame = query(10.);
    const auto before = good.optimized_pose;
    const auto result = matcher.score({frame}, {poor, good}, prediction);
    ASSERT_TRUE(result.valid);
    EXPECT_FALSE(result.accepted);
    EXPECT_TRUE(result.coverage_fallback);
    EXPECT_EQ(result.candidates, 2);
    EXPECT_EQ(result.references, std::vector<int>{42});
    EXPECT_LT(result.nearest_ratio, .5);
    EXPECT_GT(result.ratio, .95);
    EXPECT_EQ(result.rank, 6);
    EXPECT_GE(result.sectors, 6);
    EXPECT_GT(result.gamma, .01);
    EXPECT_NEAR(result.weak_direction.norm(), 1., 1.e-6);
    EXPECT_LT(result.rmse, .001);
    EXPECT_TRUE(result.measured.isApprox(Pose::Identity(), .001));
    EXPECT_TRUE(good.optimized_pose.isApprox(before));
    EXPECT_TRUE(frame.odom_pose.isIdentity());
    EXPECT_NEAR(prediction(0, 3), .055, 1.e-12);

    const auto direct = matcher.score({query(10.5)}, {good, reference(53, 1., 1.2)}, prediction);
    EXPECT_TRUE(direct.valid);
    EXPECT_FALSE(direct.coverage_fallback);
    EXPECT_EQ(direct.references, std::vector<int>{42});
}

TEST(ShadowMatcher, FiltersEpochTimeAndRadiusBeforeMatching) {
    ShadowMatcher matcher(settings());
    auto wrong = reference();
    wrong.epoch = 1;
    EXPECT_EQ(matcher.score({query(6.)}, {wrong, reference(9, 1.001), reference(7, 1., 7.1)},
                            Pose::Identity()).reason, "no_reference");
    auto on_boundary = matcher.score({query(6.5)}, {reference(7, 1.5)}, Pose::Identity());
    ASSERT_TRUE(on_boundary.valid);
    EXPECT_EQ(on_boundary.references, std::vector<int>{7});
    EXPECT_EQ(matcher.score({query(6.5)}, {reference()}, Pose::Identity()).reason, "out_of_order");
    auto q = query(7.);
    q.epoch = 1;
    EXPECT_EQ(matcher.score({q}, {wrong}, Pose::Identity()).confirmations, 1);
    matcher.reset();
    EXPECT_EQ(matcher.score({query(6.)}, {reference()}, Pose::Identity()).confirmations, 1);
}

TEST(ShadowMatcher, DisallowsSelfMatchAtExactWindowBoundary) {
    auto config = settings();
    config.adaptive.isolation_seconds = .1;
    // 同一浮点减法构造时间戳，使边界不受十进制转化的舍入影响。
    const double stamp = .125;
    auto score = ShadowMatcher(config).score({query(stamp - .1), query(stamp)},
                                              {reference(2, stamp - .1)}, Pose::Identity());
    EXPECT_EQ(score.source_frames, 2);
    EXPECT_EQ(score.reason, "no_reference");
}

TEST(ShadowMatcher, ConcatenatesOnlyCausalQueriesAndRejectsBadInput) {
    ShadowMatcher matcher(settings());
    const std::vector<Keyframe> frames{reference()};
    auto earlier = query(10., -.3);
    auto now = query(10.06);
    // 两个时刻各保留一半观测，必须用各自后验归一。
    earlier.cloud_local->erase(earlier.cloud_local->begin() + 1170, earlier.cloud_local->end());
    now.cloud_local->erase(now.cloud_local->begin(), now.cloud_local->begin() + 1170);
    auto result = matcher.score({query(9.95, .8), earlier, now}, frames, Pose::Identity());
    ASSERT_TRUE(result.valid);
    EXPECT_EQ(result.source_frames, 2);
    EXPECT_EQ(result.source_points, 1800);
    EXPECT_GT(result.ratio, .95);
    EXPECT_LT(result.rmse, .001);
    EXPECT_EQ(matcher.score({query(11.), query(11.)}, frames, Pose::Identity()).reason,
              "invalid_window");
    auto bad = query(12.);
    bad.odom_pose(1, 2) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(matcher.score({bad}, frames, Pose::Identity()).reason, "invalid_window");
    bad = query(13.);
    bad.cloud_local->clear();
    EXPECT_EQ(matcher.score({bad}, frames, Pose::Identity()).reason, "invalid_window");
    EXPECT_EQ(matcher.score({}, frames, Pose::Identity()).reason, "no_query");
}

TEST(ShadowMatcher, RejectsPlanarAndWeakGeometryWithManyMatches) {
    auto q = query(10.);
    q.cloud_local = room(true);
    auto deficient = ShadowMatcher(settings()).score({q}, {reference(21, 1., 0., true)},
                                                      Pose::Identity());
    EXPECT_GT(deficient.ratio, .90);
    EXPECT_FALSE(deficient.valid);
    EXPECT_EQ(deficient.reason, "rank_deficient");
    EXPECT_LT(deficient.rank, 6);
    auto config = settings();
    config.adaptive.shadow_min_gamma = .10;
    const auto weak = ShadowMatcher(config).score({query(10.)}, {reference()}, Pose::Identity());
    EXPECT_EQ(weak.reason, "weak_horizontal");
    EXPECT_FALSE(weak.accepted);
    EXPECT_EQ(weak.rank, 6);
    EXPECT_GT(weak.gamma, .0);
    EXPECT_LT(weak.gamma, config.adaptive.shadow_min_gamma);
}

TEST(ShadowMatcher, RequiresDisjointConsistentEvidenceAndExpiresOldConfirmations) {
    ShadowMatcher matcher(settings());
    const std::vector<Keyframe> history{reference()};
    const Pose prediction = yawGuess(0., {.065, 0., 0.});
    EXPECT_EQ(matcher.score({query(10.)}, history, prediction).confirmations, 1);
    EXPECT_EQ(matcher.score({query(10.), query(10.05)}, history, prediction).confirmations, 1);
    EXPECT_EQ(matcher.score({query(10.5)}, history, prediction).confirmations, 2);
    EXPECT_TRUE(matcher.score({query(11.)}, history, prediction).accepted);
    auto repeated = matcher.score({query(11.), query(11.05)}, history, prediction);
    EXPECT_EQ(repeated.reason, "overlapping_window");
    EXPECT_FALSE(repeated.accepted);
    const auto conflict = matcher.score({query(11.5)}, history, yawGuess(0., {-.065, 0., 0.}));
    EXPECT_TRUE(conflict.valid);
    EXPECT_FALSE(conflict.accepted);
    EXPECT_EQ(conflict.reason, "inconsistent");
    EXPECT_EQ(matcher.score({query(12.)}, history, prediction).confirmations, 1);
    EXPECT_EQ(matcher.score({query(20.)}, history, prediction).confirmations, 1);
    EXPECT_FALSE(matcher.score({query(20.5)}, {}, prediction).valid);
    EXPECT_EQ(matcher.score({query(21.)}, history, prediction).confirmations, 1);
}

TEST(ShadowMatcher, RejectsOversizeAndUnconvergedSolutions) {
    auto config = settings();
    config.adaptive.translation_p95 = .03;
    const Pose initial = yawGuess(.01, {.055, .007, .002});
    const auto large = ShadowMatcher(config).score({query(10.)}, {reference()}, initial);
    EXPECT_EQ(large.reason, "large_correction");
    EXPECT_GT(large.translation, config.adaptive.translation_p95);
    EXPECT_FALSE(large.valid);
    config.adaptive.shadow_iterations = 1;
    auto limited = ShadowMatcher(config).score({query(10.)}, {reference()}, initial);
    EXPECT_EQ(limited.iterations, 1);
    EXPECT_EQ(limited.reason, "not_converged");
    EXPECT_FALSE(limited.valid);
}
}  // namespace
}  // namespace backend
