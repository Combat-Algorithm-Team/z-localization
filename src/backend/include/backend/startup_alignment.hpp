#pragma once

#include <Eigen/Core>
#include <limits>
#include <string>
#include <vector>

namespace backend {

// 同一前端代次、同一优化快照中测量参考点在两个坐标系的位置。
struct StartupPair {
    double stamp;
    Eigen::Vector3d local;
    Eigen::Vector2d field;
};

struct StartupAlignmentConfig {
    int min_pairs = 24;  // 包括尾段留出样本
    int holdout = 5;
    double min_span = 3.;
    double sigma_xy = .16;  // 单轴等效标准差，包含时间、杆臂和里程计误差
    double max_rmse = .35;
    double max_e95 = .20;
    double radius = 15.;  // 活动区域到训练内点质心的最大距离
    double height = 0.;   // 外部提供的场地高度基准
    double yaw_deg = 0.;  // 已标定的场地系相对局部图的偏航变换
    double yaw_sigma_deg = 0.;  // 0 关闭
    double cad_sigma_deg = 0.;  // 0 关闭，所有直线作为一次方向辅助
    std::vector<double> cad_lines_deg;  // 人工确认关联的 [local, field, ...]
    std::vector<double> control_point;  // 独立复核点 [local_x, local_y, field_x, field_y]
    double control_tolerance = .20;

    bool valid() const;
};

struct StartupAlignmentResult {
    bool accepted = false;
    std::string reason;
    Eigen::Matrix4d field_from_local = Eigen::Matrix4d::Identity();
    Eigen::Vector2d field_center = Eigen::Vector2d::Zero();
    double center_variance = 0., yaw_variance = 0.;
    double e95 = std::numeric_limits<double>::infinity();
    double fit_rmse = std::numeric_limits<double>::infinity();
    double holdout_rmse = std::numeric_limits<double>::infinity();
    int inliers = 0;
    std::vector<double> inlier_stamps;
    bool control_verified = false;
    bool cad_used = false;
};

// 每次以同一版图的有序样本重建共识。尾段仅评分，绝不参与估计。
StartupAlignmentResult solveStartupAlignment(const std::vector<StartupPair>& pairs,
                                             const StartupAlignmentConfig& config);
}  // namespace backend
