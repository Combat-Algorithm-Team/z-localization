/**
 * @file odometry.hpp
 * @brief 协调激光惯性估计的启动、观测处理与后验交接。
 */
#pragma once
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "zlio/config.hpp"
#include "zlio/fixed_lag.hpp"
#include "zlio/duet_filter.hpp"
#include "zlio/duet_runtime.hpp"
#include "zlio/initialization.hpp"
#include "zlio/input.hpp"
#include "zlio/map.hpp"
#include "zlio/observation.hpp"
#include "zlio/sampling.hpp"
#include "zlio/trajectory.hpp"
namespace zlio {
class Preparation;
/// 保存观测端点的后验及角速度测量。
struct FrameResult {
    Estimate estimate;
    std::optional<LagPacket> lag_packet;
    double processing_ms = 0;
    Pose secondary_extrinsic;
    Mat6 extrinsic_covariance = Mat6::Zero();
    std::array<std::size_t,2> duet_points{},duet_matches{},duet_history{};
    Vec3 angular_velocity = Vec3::Zero();
    Time begin = 0;
    std::vector<Vec3> cloud;  // 本次新增回波，已去畸变至 estimate 的 IMU 坐标系。
    std::size_t matches = 0;
    bool lidar_updated = false;
    std::vector<RayOrigin> rays;  // 按需构建，空或与 cloud 同序一一对应。
};
/// 管理激光惯性估计的完整处理流程。
class Odometry {
public:
    /// 设置算法参数和输入容量。
    explicit Odometry(Config config, InputBufferLimits limits = {});
    /// 释放估计会话与工作区。
    ~Odometry();
    /// 设置独立后端点云分辨率；零表示关闭额外导出。
    // Called by the estimator worker only, at a window boundary. No filter reset.
    void freezeMapping() {
        if (config_.duet.adaptive()) config_.duet.profile = DualProfile::Race;
    }
    void setOutputResolution(double resolution);
    /// 在前端工作线程按订阅情况开关当前云的分组光心，保留原始点云及滑窗路径。
    void setOutputRays(bool enabled) {
        output_rays_ = enabled && (config_.duet.adaptive() || config_.duet.race());
    }
    /// 在停止准入并汇合工作线程后重设位置与航向，保留物理速度、重力对齐及 IMU 偏置。
    /// 同步变换协方差并清空地图与观测历史；未初始化或缺少惯性历史时返回 false。
    bool resetWarm();
    /// 接收有序惯性测量并推进初始化。
    void addImu(const Imu& sample);
    /// 接收逐点带时间的雷达回波。
    void addScan(Scan scan);
    /// 仅用主雷达已提交的轨迹和地图检查恢复候选，不改变滤波器或入图。
    bool secondaryConsistent(const Scan& probe) const;
    /// 处理已具备时间覆盖的观测并按需排空尾段。
    std::vector<FrameResult> processAvailable(bool flush = false);
    /// 返回是否已完成初始化。
    bool initialized() const { return initialized_; }
    /// 返回已提交的导航估计。
    const Estimate& estimate() const { return filter_.estimate(); }
    /// 返回世界系重力向量。
    const Vec3& gravity() const { return gravity_; }
    /// 返回初始化会话的当前状态。
    const InitializationStatus& initializationStatus() const { return initializer_.status(); }
    /// 返回后续后验允许使用的最早时间。
    std::optional<Time> posteriorWatermark() const;

private:
    /// 消费完整启动扫描并尝试生成初始估计。
    void tryInitialize();
    /// 安装初始化后验、地图及处理水位。
    void acceptInitialization(const InitializationResult& result, Time end);
    /// 将导航状态和名义轨迹推进到目标时刻。
    void predictTo(Time time);
    /// 处理单个观测端点并提交估计结果。
    FrameResult process(Time end);
    Config config_;
    Input input_;
    Initializer initializer_;
    JointFilter filter_;
    std::unique_ptr<DuetRuntime> duet_;
    Trajectory trajectory_;
    // Keep independent of the active profile after freezeMapping().
    const Time trajectory_history_;
    AdaptiveSampler sampler_;
    std::unique_ptr<Preparation> observations_;
    VoxelMap map_;
    std::vector<MapPoint> lag_seed_;
    PlaneLinearizer linearizer_;
    bool initialized_ = false;
    bool output_rays_ = false;
    double output_resolution_ = 0;
    Time initialization_time_ = 0;
    Vec3 gravity_;
};
}  // namespace zlio
