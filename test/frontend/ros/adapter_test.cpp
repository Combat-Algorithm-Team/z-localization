// ROS 边界验证显式字段、物理单位及输入队列的关闭语义。
#include <gtest/gtest.h>

#include <array>
#include <cstring>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stdexcept>

#include "apps/input.hpp"
#include "apps/ros.hpp"
#include "execution.hpp"

namespace zlio::ros {
namespace {
TEST(RayCloud, ExactTimesAcrossSecondBoundaryAndCommonTransform) {
    std_msgs::msg::Header header;
    header.stamp = makeTimeMessage(1797405989000000234LL);
    header.frame_id = "base_link";
    const Time t = messageTime(header.stamp);
    const Pose oi{Eigen::Quaterniond(Eigen::AngleAxisd(1.57, Vec3::UnitZ())), {3., -1., .5}};
    const std::vector<Vec3> points{{3., 2., 1.}, {-1., .7, 2.}};
    std::vector<RayOrigin> rays{{{.1, .2, .3}, t - 6245001, 7},
                                {{.4, .5, .6}, t, 0x80000007u}};
    const auto result = makeRayCloudMessage(points, rays, header, "odom", oi);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->header.frame_id, "odom");
    EXPECT_EQ(messageTime(result->header.stamp), t);
    ASSERT_EQ(result->point_step, 28u);
    ASSERT_EQ(result->row_step, 56u);
    ASSERT_EQ(result->fields.size(), 7u);
    EXPECT_EQ(result->fields.back().offset, 24u);
    ASSERT_EQ(result->width, 2u);
    ASSERT_EQ(result->height, 1u);
    sensor_msgs::PointCloud2ConstIterator<float> end(*result, "x"), origin(*result, "origin_x");
    sensor_msgs::PointCloud2ConstIterator<std::int32_t> dt(*result, "time_offset_ns");
    for (std::size_t i=0; i<2; ++i, ++end, ++origin, ++dt) {
        EXPECT_LT((Vec3(end[0], end[1], end[2]) - oi.apply(points[i])).norm(), 1.e-6);
        EXPECT_LT((Vec3(origin[0], origin[1], origin[2]) - oi.apply(rays[i].origin)).norm(), 1.e-6);
        EXPECT_EQ(t + *dt, rays[i].time);
    }
    for (Time invalid : {t + 1, t + std::numeric_limits<std::int32_t>::min() - 1}) {
        rays[0].time = invalid;
        EXPECT_FALSE(makeRayCloudMessage(points, rays, header, "odom", oi));
    }
    rays[0].time = t;
    rays[0].origin.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(makeRayCloudMessage(points, rays, header, "odom", oi));
    EXPECT_FALSE(makeRayCloudMessage(points, {}, header, "odom", oi));
}

TEST(SelfMask, IncludesFloatBoundaryAtAnyHeightAndPreservesWatermarks) {
    LidarSource source;
    source.configure({}, .30);
    Scan scan{{{.30f, 0., 20.}, 11}, {{.22, .22, 0.}, 12}, {{.301, 0., -10.}, 13},
              {{0., -.3, -5.}, 14}, {{.18, .24, 0.}, 15}, {{0., 0., 100.}, 16}};
    for (auto& p : scan) p = source.decode(p.position, p.time);
    ASSERT_EQ(scan.size(), 6U);
    for (auto index : {0, 3, 4, 5}) EXPECT_FALSE(scan[index].position.allFinite());
    EXPECT_EQ(scan[1].position, Vec3(.22, .22, 0.));
    EXPECT_EQ(scan[2].position, Vec3(.301, 0., -10.));
    EXPECT_EQ(scan.front().time, 11);
    EXPECT_EQ(scan.back().time, 16);
}

TEST(SelfMask, LocalBoxDoesNotEnlargeTheWholeChassisDisk) {
    LidarSource source;
    const std::array<double, 6> box{.26, -.15, .30, .36, .02, .41};
    for (const double sign : {-1., 1.}) {
        const Pose mount{Eigen::Quaterniond(Eigen::AngleAxisd(sign*.54, Vec3::UnitX())),
                         {.02, sign*.17, .22}};
        source.configure(mount, .30);
        EXPECT_FALSE(source.contains(mount.inverseApply({.32, -.08, .34})));
        source.configure(mount, .30, box);
        EXPECT_TRUE(source.contains(mount.inverseApply({.32, -.08, .34})));
        EXPECT_FALSE(source.contains(mount.inverseApply({.32, -.08, .15})));
        EXPECT_FALSE(source.contains(mount.inverseApply({.32, .08, .34})));
        EXPECT_FALSE(source.contains(mount.inverseApply({.37, -.08, .34})));
        EXPECT_FALSE(source.contains(mount.inverseApply({.32, -.08, .42})));
    }
}

TEST(SelfMask, UsesEachLidarMountBeforeRangeFiltering) {
    const Pose bp{Eigen::Quaterniond(Eigen::AngleAxisd(-.52, Vec3::UnitX())), {.025, .154, .2187}};
    const Pose ps{Eigen::Quaterniond(Eigen::AngleAxisd(1.04, Vec3::UnitX())), {0., -.267, -.154}};
    LidarSource primary, secondary;
    primary.configure(bp, .30);
    secondary.sensor = 1;
    secondary.configure({bp.rotation * ps.rotation, bp.apply(ps.position)}, .30);
    const Vec3 inside = bp.inverseApply({.1, .2, 7.});
    const Vec3 outside = bp.inverseApply({.1, -.3, -4.});
    Scan scan{{inside, 1}, {ps.inverseApply(inside), 2, 0, 1}, {outside, 3},
              {ps.inverseApply(outside), 4, 0, 1}};
    for (auto& p : scan) p = (p.sensor ? secondary : primary).decode(p.position, p.time);
    EXPECT_FALSE(scan[0].position.allFinite());
    EXPECT_FALSE(scan[1].position.allFinite());
    EXPECT_EQ(scan[2].position, outside);
    EXPECT_EQ(scan[3].position, ps.inverseApply(outside));
    EXPECT_EQ(scan[1].sensor, 1);
}

TEST(SelfMask, CommonCylinderAtAllHeightsForTiltedAndOffsetLidars) {
    LidarSource source;
    for (const double sign : {-1., 1.}) {
        const Pose mount{Eigen::Quaterniond(Eigen::AngleAxisd(sign*.54, Vec3::UnitX())),
                         {.02, sign*.17, .22}};
        for (const double radius : {.30, .35, .36, .375, .38}) {
            source.configure(mount, radius);
            for (const double z : {-2., 0., .34, 1., 20.}) {
                for (int i = 0; i < 72; ++i) {
                    const double a = i * .08726646259971647;
                    for (const double dr : {-.0001, .0001}) {
                        const double r = radius + dr;
                        const Vec3 p = mount.inverseApply({r*std::cos(a), r*std::sin(a), z});
                        EXPECT_EQ(source.contains(p), dr < 0);
                    }
                }
            }
        }
    }
}

TEST(BaseOutput, GravityAlignedOriginAndRigidCloudAreConsistent) {
    BaseOutput output;
    const Pose ip{Eigen::Quaterniond(Eigen::AngleAxisd(.2, Vec3::UnitX())), {.02, .03, .04}};
    const Pose bp{Eigen::Quaterniond(Eigen::AngleAxisd(-.4, Vec3::UnitY())), {.4, .1, .2}};
    output.configure(ip, bp);
    const auto tilt = Eigen::AngleAxisd(.17, Vec3::UnitY()) * Eigen::AngleAxisd(-.13, Vec3::UnitX());
    Pose imu{Eigen::AngleAxisd(.7, Vec3::UnitZ()) * tilt *
                 output.imu_from_base.rotation.conjugate(), {3., -4., 1.}};
    output.initialize(imu);
    auto base = output.pose(imu);
    EXPECT_LT(base.position.norm(), 1.e-12);
    EXPECT_LT(base.rotation.angularDistance(tilt), 1.e-12);
    const Vec3 p(1., 2., 3.);
    const auto msg = makePointCloudMessage({ip.apply(p)}, std_msgs::msg::Header{}, "base_link", &output.imu_from_base);
    sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
    const Vec3 body_point(*x, *y, *z);
    EXPECT_LT((body_point - bp.apply(p)).norm(), 1.e-6);
    EXPECT_LT((base.apply(body_point) -
               output.odom_from_world.apply(imu.apply(ip.apply(p)))).norm(), 1.e-6);
    imu.position.x() += 2.;
    EXPECT_NEAR(output.pose(imu).position.norm(), 2., 1.e-12);
    output.initialize(imu);
    EXPECT_LT(output.pose(imu).position.norm(), 1.e-12);
}

TEST(BaseOutput, SpinningOffsetSensorLeavesCenterStationaryAndTransportsCovariances) {
    BaseOutput output;
    output.configure({}, {Eigen::Quaterniond::Identity(), {.2, 0., 0.}});
    Pose imu{Eigen::Quaterniond::Identity(), {.2, 0., 0.}};
    output.initialize(imu);
    imu.rotation = Eigen::AngleAxisd(1.2, Vec3::UnitZ());
    imu.position = imu.rotation * Vec3(.2, 0., 0.);
    nav_msgs::msg::Odometry msg;
    msg.twist.twist.linear.y = .4;
    msg.twist.twist.angular.z = 2.;
    msg.twist.covariance[35] = 1.;
    msg.pose.covariance[35] = 1.;
    output.convert(msg, imu);
    EXPECT_NEAR(msg.pose.pose.position.x, 0., 1.e-12);
    EXPECT_NEAR(msg.pose.pose.position.y, 0., 1.e-12);
    EXPECT_NEAR(msg.twist.twist.linear.y, 0., 1.e-12);
    EXPECT_NEAR(msg.twist.twist.angular.z, 2., 1.e-12);
    EXPECT_NEAR(msg.twist.covariance[7], .04, 1.e-12);
    EXPECT_NEAR(msg.twist.covariance[11], -.2, 1.e-12);
    EXPECT_NEAR(msg.pose.covariance[0] + msg.pose.covariance[7], .04, 1.e-12);
}

TEST(BaseAcceleration, ConstantAndChangingYawRateCancelAtThePivot) {
    BaseOutput output;
    output.configure({}, {Eigen::Quaterniond::Identity(), {.2, 0., .1}});
    for (double alpha : {0., 3., -4.}) {
        BaseAcceleration accel;
        State state;
        state.gyro_bias.z() = .012;
        for (int i = -2; i <= 2; ++i) {
            const double dt = i * .005;
            const double omega = 2. + alpha * dt;
            state.time = nanoseconds(10. + dt);
            const Imu sample{state.time, {0., 0., omega + .012},
                             {-.2 * omega * omega, .2 * alpha, 9.81}};
            const auto m = accel.push(state, sample, {0., 0., -9.81}, output.imu_from_base);
            ASSERT_EQ(m.has_value(), i == 2);
            if (!m) continue;
            EXPECT_EQ(m->header.frame_id, "base_link");
            EXPECT_EQ(messageTime(m->header.stamp), nanoseconds(10.));
            EXPECT_NEAR(m->accel.linear.x, 0., 1.e-12);
            EXPECT_NEAR(m->accel.linear.y, 0., 1.e-12);
            EXPECT_NEAR(m->accel.linear.z, 0., 1.e-12);
            EXPECT_NEAR(m->accel.angular.z, alpha, 1.e-12);
        }
    }
}

TEST(BaseAcceleration, TiltedMountUsesSameStampGravityBiasAndFullLeverArm) {
    const Pose bi{Eigen::Quaterniond(Eigen::AngleAxisd(.54, Vec3::UnitX())), {-.01, .12, .2}};
    const Pose ip{Eigen::Quaterniond(Eigen::AngleAxisd(.1, Vec3::UnitY())), {-.011, -.023, .044}};
    BaseOutput output;
    output.configure(ip, {bi.rotation * ip.rotation, bi.apply(ip.position)});
    const Vec3 gravity(.04, -.02, -9.79), alpha(.7, -.3, 1.2);
    BaseAcceleration accel;
    for (int ms : {-11, -6, 0, 5, 9, 15}) {
        const double t = ms * .001;
        const auto wb = Eigen::AngleAxisd(.4 + t, Vec3::UnitZ()) * Eigen::AngleAxisd(.3, Vec3::UnitY());
        State state;
        state.time = nanoseconds(1. + t);
        state.pose.rotation = wb * bi.rotation;
        state.accel_bias = {.05, .01, -.02};
        state.gyro_bias = {.01, -.02, .015};
        const Vec3 omega = Vec3(-.4, .2, 2.) + t * alpha;
        const Vec3 translation(1. + t, -.5, .2);
        const Vec3 specific = translation + alpha.cross(bi.position) +
            omega.cross(omega.cross(bi.position)) - wb.conjugate() * gravity;
        const Imu sample{state.time, bi.rotation.conjugate() * omega + state.gyro_bias,
                         bi.rotation.conjugate() * specific + state.accel_bias};
        const auto m = accel.push(state, sample, gravity, output.imu_from_base);
        ASSERT_EQ(m.has_value(), ms >= 9);
        if (!m) continue;
        const double center = ms == 9 ? 0. : .005;
        EXPECT_EQ(messageTime(m->header.stamp), nanoseconds(1. + center));
        const auto& a = m->accel.linear;
        const auto& w = m->accel.angular;
        EXPECT_LT((Vec3(a.x, a.y, a.z) - Vec3(1. + center, -.5, .2)).norm(), 1.e-12);
        EXPECT_LT((Vec3(w.x, w.y, w.z) - alpha).norm(), 1.e-12);
    }
    EXPECT_FALSE(accel.push(State{}, Imu{}, gravity, output.imu_from_base));
    EXPECT_THROW(accel.push(State{}, Imu{1}, gravity, output.imu_from_base), std::logic_error);
}

TEST(PointCloudDecoder, DecodesPointTimesAndRejectsTruncatedPayload) {
    sensor_msgs::msg::PointCloud2 message;
    message.header.stamp.sec = 2;
    sensor_msgs::PointCloud2Modifier modifier(message);
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                  sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                  sensor_msgs::msg::PointField::FLOAT32, "offset_time", 1,
                                  sensor_msgs::msg::PointField::UINT32);
    modifier.resize(2);
    for (std::size_t index = 0; index < 2; ++index) {
        const float xyz[] = {1.F + static_cast<float>(index), 2.F, 3.F};
        const std::uint32_t offset = static_cast<std::uint32_t>(index) * 1000U;
        std::memcpy(message.data.data() + index * message.point_step, xyz, sizeof(xyz));
        std::memcpy(message.data.data() + index * message.point_step + 12, &offset, sizeof(offset));
    }
    PointCloudDecoder decoder({});
    const auto points = decoder.decode(message);
    ASSERT_EQ(points.size(), 2U);
    EXPECT_EQ(points[0].source_index, 0u);
    EXPECT_EQ(points[1].source_index, 1u);
    EXPECT_EQ(points[0].time, nanoseconds(2));
    EXPECT_EQ(points[1].time, nanoseconds(2) + 1000);
    EXPECT_DOUBLE_EQ(points[1].position.x(), 2);
    message.data.pop_back();
    EXPECT_THROW(decoder.decode(message), std::exception);
}

TEST(InputQueue, DrainAcceptsAdmittedWorkAndRejectsNewCallbacks) {
    InputQueue queue(4, 10);
    {
        InputQueue::Admission admitted(queue);
        ASSERT_TRUE(admitted);
        queue.close();
        InputQueue::Admission denied(queue);
        EXPECT_FALSE(denied);
        Imu imu;
        imu.time = 123;
        queue.push(imu);
    }
    const auto event = queue.take();
    ASSERT_TRUE(event);
    EXPECT_EQ(std::get<Imu>(*event).time, 123);
    EXPECT_FALSE(queue.take());
    queue.finish();
}

TEST(InputQueue, CancelDiscardsQueuedAndInFlightResults) {
    InputQueue queue(4, 10);
    {
        InputQueue::Admission admission(queue);
        queue.push(Imu{});
        queue.close(InputQueue::CloseMode::Cancel);
        queue.push(Imu{});
    }
    EXPECT_TRUE(queue.failed());
    EXPECT_FALSE(queue.take());
    queue.finish();
}

TEST(InputQueue, CapacityFailureDoesNotSilentlyDropAcceptedEvent) {
    InputQueue queue(1, 2);
    {
        InputQueue::Admission admission(queue);
        queue.push(Imu{});
        EXPECT_THROW(queue.push(Imu{}), std::exception);
    }
    queue.close();
    EXPECT_TRUE(queue.take());
    EXPECT_FALSE(queue.take());
    queue.finish();
}

TEST(BatchExecutor, JoinsAllPartitionsAndCanBeReusedAfterException) {
    BatchExecutor executor(4);
    std::array<int, 4> visits{};
    EXPECT_THROW(executor.run(4,
                              [&](std::size_t index) {
                                  ++visits[index];
                                  if (index == 1)
                                      throw std::runtime_error("partition failed");
                              }),
                 std::runtime_error);
    EXPECT_EQ(visits, (std::array<int, 4>{1, 1, 1, 1}));
    executor.run(4, [&](std::size_t index) { ++visits[index]; });
    EXPECT_EQ(visits, (std::array<int, 4>{2, 2, 2, 2}));
}
}  // namespace
}  // namespace zlio::ros
