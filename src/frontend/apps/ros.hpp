/**
 * @file ros.hpp
 * @brief 声明 ROS 点云解码和里程计消息构造接口。
 */
#pragma once

#include <builtin_interfaces/msg/time.hpp>
#include <algorithm>
#include <array>
#include <cstddef>
#include <deque>
#include <geometry_msgs/msg/accel_stamped.hpp>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>
#include <vector>

#include "zlio/types.hpp"

namespace zlio::ros {

/// 保存点云逐点时间格式与输入容量。
struct PointCloudFormat {
    std::string time_field = "offset_time";
    double time_scale = 1e-9;
    bool absolute_time = false;
    std::size_t maximum_points = 1000000;
};

/// 保存里程计输出的父坐标系和机体坐标系名称。
struct OutputFrames {
    std::string world = "odom", body = "imu";
};

/// 只在输出边界使用。初始化后保持不变，原始 Estimate、滑窗和去畸变仍在 IMU 系。
struct BaseOutput {
    Pose imu_from_base;
    Pose odom_from_world;
    void configure(const Pose& imu_from_primary, const Pose& base_from_primary);
    void initialize(const Pose& first_world_from_imu);
    Pose pose(const Pose& world_from_imu) const;
    void convert(nav_msgs::msg::Odometry& output, const Pose& world_from_imu) const;
};

/// 仅高频预测回调使用。保留中心样本的姿态补偿结果，等两帧陀螺后计算切向项。
class BaseAcceleration {
public:
    std::optional<geometry_msgs::msg::AccelStamped> push(
        const State& state, const Imu& imu, const Vec3& gravity, const Pose& imu_from_base);

private:
    struct Sample {
        Time time;
        Vec3 gyro, omega, linear;
    };
    std::deque<Sample> samples_;
};

/// 每路雷达初始化一次。先判断车心圆域，仅对局部遮罩候选点计算车体系高度。
struct LidarSource {
    double radius_squared = 0.;
    std::uint8_t sensor = 0;
    bool masked = false;
    Mat3 rotation = Mat3::Identity();
    Vec3 offset = Vec3::Zero();
    std::optional<std::array<double, 6>> self_box;

    void configure(const Pose& base_from_sensor, double radius,
                   std::optional<std::array<double, 6>> box = std::nullopt) {
        // 包含输入点 FLOAT32 对半径边界的舍入。精确判断只需两行投影。
        const double limit = std::max(radius, static_cast<double>(static_cast<float>(radius)));
        radius_squared = limit * limit;
        rotation = base_from_sensor.rotation.toRotationMatrix();
        offset = base_from_sensor.position;
        self_box = box;
        masked = true;
    }

    bool contains(const Vec3& p) const {
        const double x = rotation.row(0).dot(p) + offset.x();
        // 圆柱在车体 X 轴上的投影为 [-r, r]。超出时无需计算 Y。
        const double xx = x * x;
        if (xx > radius_squared && !self_box) return false;
        const double y = rotation.row(1).dot(p) + offset.y();
        if (xx + y * y <= radius_squared) return true;
        if (!self_box) return false;
        const auto& b = *self_box;
        if (x < b[0] || x > b[3] || y < b[1] || y > b[4]) return false;
        const double z = rotation.row(2).dot(p) + offset.z();
        return b[2] <= z && z <= b[5];
    }

    Point decode(Vec3 p, Time time) const {
        // 保留包首尾时间，Input::addScan 在估计前丢弃无效回波。
        if (masked && contains(p))
            p.setConstant(std::numeric_limits<double>::quiet_NaN());
        return {p, time, 0, sensor};
    }
};

/// 按明确字段格式解码 PointCloud2 回波。
class PointCloudDecoder {
public:
    /// 设置时间字段、单位和容量。
    explicit PointCloudDecoder(PointCloudFormat format);
    /// 将点云消息转换为具有获取时间的原始回波。
    Scan decode(const sensor_msgs::msg::PointCloud2& cloud, const LidarSource& source = {}) const;

private:
    PointCloudFormat format_;
};

/// 将 ROS 时间转换为整数纳秒。
Time messageTime(const builtin_interfaces::msg::Time& time);

/// 将整数纳秒规范为 ROS 时间，秒字段越界时拒绝。
builtin_interfaces::msg::Time makeTimeMessage(Time time);

/// 根据完整状态和物理协方差接口构造里程计消息。
nav_msgs::msg::Odometry makeOdometryMessage(const Estimate& estimate, const Vec3& angular_velocity,
                                            const OutputFrames& frames, double gyro_variance);

/// 根据已去畸变的机体系点构造 XYZ 点云，沿用后验的时间戳。
sensor_msgs::msg::PointCloud2 makePointCloudMessage(const std::vector<Vec3>& points,
                                                    const std_msgs::msg::Header& header,
                                                    const std::string& body_frame,
                                                    const Pose* imu_from_base = nullptr);

/// 同步变换每条射线的端点和分组光心。时间相对后验戳，保持整数纳秒。
std::optional<sensor_msgs::msg::PointCloud2> makeRayCloudMessage(
    const std::vector<Vec3>& points, const std::vector<RayOrigin>& rays,
    const std_msgs::msg::Header& header, const std::string& frame, const Pose& odom_from_imu);

}  // namespace zlio::ros
