/**
 * @file reference_index.hpp
 * @brief 单写者维护的在线参考索引。保留轨迹的原始图编号，不改变位姿图。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "backend/types.hpp"

namespace backend {
struct AdaptiveConfig;

struct ReferenceSnapshot {
    // 仅用于局部连续性。禁止送入以当前云做留出检查的配准器。
    std::vector<Keyframe> recent;
    // 同一版图、同代、经过时间隔离和多视角复见的只读局部几何。
    std::vector<Keyframe> history;
    std::uint64_t epoch = 0, graph_revision = 0, version = 0;
    double cutoff = 0.;
    std::size_t confirmed_cells = 0, candidate_cells = 0;
    bool protected_previous = false;
};

class ReferenceIndex {
public:
    using Snapshot = std::shared_ptr<const ReferenceSnapshot>;

    ReferenceIndex();
    ~ReferenceIndex();

    // 调用者传入接收截止时刻持锁捕获的同版轨迹及 revision。几何工作在锁外完成。
    // 空输入、乱序请求或无效元数据返回空指针，不暴露错误版本。
    Snapshot update(const std::vector<Keyframe>& frames, std::uint64_t graph_revision,
                    double query_stamp, const AdaptiveConfig& config);
    // 退回上一个有效参考版本，不能跨前端代次。无可用版本时返回空指针。
    Snapshot rollback();
    void clear();

private:
    struct Impl;
    std::unique_ptr<Impl> data_;
    Snapshot current_, previous_;
    std::uint64_t next_version_ = 1;
};

}  // namespace backend
