#pragma once
#include "zlio/odometry.hpp"

namespace zlio {
// Accumulate only new, individually deskewed returns. No history is recycled
// into the EKF. Each backend packet is expressed at its own last IMU pose.
class RecentFrame {
public:
    void push(const FrameResult& step) {
        if (pending_ && pending_->estimate.state.time != step.begin)
            throw InputDiscontinuity("non-consecutive race frames");
        // Never label a prediction-only endpoint as a matched backend frame.
        if (!step.lidar_updated) {
            pending_.reset();
            return;
        }
        if (!pending_) pending_.emplace().begin = step.begin;
        auto& f = *pending_;
        f.estimate = step.estimate;
        f.angular_velocity = step.angular_velocity;
        f.lidar_updated = true;
        f.matches += step.matches;
        for (const auto& point : step.cloud)
            f.cloud.push_back(step.estimate.state.pose.apply(point));
    }
    std::optional<FrameResult> take(bool flush) {
        if (!pending_ || (!flush && pending_->estimate.state.time - pending_->begin < nanoseconds(.10)))
            return std::nullopt;
        auto frame = std::move(*pending_);
        pending_.reset();
        if (frame.cloud.empty()) return std::nullopt;
        for (auto& point : frame.cloud) point = frame.estimate.state.pose.inverseApply(point);
        return frame;
    }
private:
    std::optional<FrameResult> pending_;
};
}  // namespace zlio
