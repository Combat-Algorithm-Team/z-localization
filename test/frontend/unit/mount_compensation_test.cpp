#include "zlio/mount_compensation.hpp"

#include <gtest/gtest.h>
#include <limits>

namespace zlio::mount {
namespace {
constexpr double pi = 3.14159265358979323846;
Motion atRest() {
    return {Eigen::Quaterniond::Identity(), Vector::Zero(), Vector::Zero(),
            Matrix::Zero(), Matrix::Zero()};
}

TEST(MountCompensation, ExactOrBracketedOnly) {
    JointHistory data(30000000);
    EXPECT_FALSE(data.at(100000000));
    ASSERT_TRUE(data.append({100000000, pi - .02, 1.}));
    EXPECT_FALSE(data.append({100000000, 0., 0.}));
    EXPECT_FALSE(data.append({90000000, 0., 0.}));
    EXPECT_FALSE(data.append({101000000, std::numeric_limits<double>::infinity(), 0.}));
    EXPECT_FALSE(data.at(99000000));
    EXPECT_FALSE(data.at(101000000));
    ASSERT_TRUE(data.append({140000000, -pi + .02, 3.}));
    ASSERT_TRUE(data.at(120000000));
    EXPECT_NEAR(data.at(120000000)->yaw, pi, 1.e-12);
    EXPECT_NEAR(data.at(120000000)->rate, 2., 1.e-12);
    EXPECT_FALSE(data.at(109999999));
    EXPECT_FALSE(data.at(130000001));
    EXPECT_TRUE(data.at(110000000));
    EXPECT_TRUE(data.at(140000000));
    data.clear();
    EXPECT_FALSE(data.at(140000000));
    ASSERT_TRUE(data.append({20000000, 0., 200.}));
    ASSERT_TRUE(data.append({40000000, 4., 200.}));
    EXPECT_FALSE(data.at(30000000));
}

TEST(MountCompensation, TiltedCarrierSpinCancelsAtSharedPivot) {
    auto s = atRest();
    const Eigen::Quaterniond chassis(Eigen::AngleAxisd(.6, Vector::UnitX()));
    s.orientation = chassis * Eigen::AngleAxisd(.5 * pi, Vector::UnitZ());
    s.velocity = Vector(0., -2., 0.);
    s.omega = Vector(0., 0., 3.);
    ASSERT_TRUE(s.compensate({1, .5 * pi, 3.}, 0., 0.));
    EXPECT_TRUE(s.orientation.isApprox(chassis, 1.e-12));
    EXPECT_TRUE(s.velocity.isApprox(Vector(2., 0., 0.), 1.e-12));
    EXPECT_NEAR(s.omega.norm(), 0., 1.e-12);
}

TEST(MountCompensation, ParentAndChildCovarianceIncludingCrossTerms) {
    auto s = atRest();
    s.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(.5 * pi, Vector::UnitX()));
    s.velocity = Vector(2., 0., 0.);
    s.omega = Vector(3., 0., 2.);
    s.twist_cov(0, 0) = 4.;
    s.twist_cov(3, 3) = 9.;
    s.twist_cov(0, 3) = s.twist_cov(3, 0) = 1.;
    ASSERT_TRUE(s.compensate({1, .5 * pi, 1.}, .01, .04));
    EXPECT_NEAR(s.pose_cov(4, 4), .01, 1.e-12);
    EXPECT_NEAR(s.pose_cov(5, 5), 0., 1.e-12);
    EXPECT_NEAR(s.twist_cov(1, 1), 4., 1.e-12);
    EXPECT_NEAR(s.twist_cov(4, 4), 9., 1.e-12);
    EXPECT_NEAR(s.twist_cov(1, 4), 1., 1.e-12);
    EXPECT_NEAR(s.twist_cov(0, 3), .06, 1.e-12);
    EXPECT_NEAR(s.twist_cov(5, 5), .04, 1.e-12);
    EXPECT_NEAR(s.omega.z(), 1., 1.e-12);
}

TEST(MountCompensation, RejectInvalidInputs) {
    auto s = atRest();
    EXPECT_FALSE(s.compensate({1, 0., 1.}, -1., 0.));
    EXPECT_FALSE(s.compensate({1, std::numeric_limits<double>::quiet_NaN(), 1.}, 0., 0.));
    s.orientation.coeffs().setZero();
    EXPECT_FALSE(s.compensate({1, 0., 1.}, 0., 0.));
}
}  // namespace
}  // namespace zlio::mount
