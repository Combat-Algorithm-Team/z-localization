/**
 * @file shadow_matcher.hpp
 * @brief 独立历史参考评分。只读取同代次的查询与快照，不持有图、状态机或 TF 写端。
 */
#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "backend/config.hpp"
#include "backend/types.hpp"

namespace backend {

struct ShadowScore {
    bool valid = false;     ///< 当帧通过精配准与单次质量门。
    bool accepted = false;  ///< 不重叠的连续查询同时通过一致性检查。
    bool coverage_fallback = false;
    std::string reason = "no_query";
    std::vector<int> references;
    int candidates = 0, source_frames = 0, source_points = 0;
    int correspondences = 0, sectors = 0, confirmations = 0, rank = 0, iterations = 0;
    double ratio = 0., rmse = 0., weak_yaw_rad = 0., weak_ratio = 0., gamma = 0.;
    // G 系 x/y 和按 5 m 归一的 yaw。纯转动弱方向不能仅用平面角表示。
    Eigen::Vector3d weak_direction = Eigen::Vector3d::Zero();
    double translation = 0., rotation_deg = 0., nearest_ratio = 0.;
    Eigen::Matrix4d measured = Eigen::Matrix4d::Identity();  ///< G <- B，仅诊断。
};

/// 单线程消费。每轮提供已按源戳配对的最近 100 ms（升序，末帧为查询），
/// 同一只读版本的已隔离参考，以及查询时刻的 G <- B 图预测。
class ShadowMatcher {
public:
    explicit ShadowMatcher(const Config& config);
    ShadowScore score(const std::vector<FrontendFrame>& recent, const std::vector<Keyframe>& history,
                      const Eigen::Matrix4d& predicted);
    /// 主动回退参考版本或更换运行会话时清除所有一致性证据。
    void reset();

private:
    struct Evidence {
        double stamp;
        Eigen::Matrix4d correction;
    };
    AdaptiveConfig adaptive_;
    TrackingConfig tracking_;
    RegistrationConfig registration_;
    std::deque<Evidence> evidence_;
    std::uint64_t epoch_ = 0;
    double last_query_ = -1.;
};

}  // namespace backend
