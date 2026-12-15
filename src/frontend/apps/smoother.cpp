#include "node.hpp"

#include <sstream>

namespace zlio::ros {
void OdometryNode::startSmoother() {
    if (!config_.duet.smooth()) return;
    smoother_queue_.clear();
    smooth_from_raw_ = Pose{};
    smoother_stopping_ = false;
    smoother_worker_ = std::thread([this] { runSmoother(); });
}
void OdometryNode::stopSmoother() {
    if (!smoother_worker_.joinable()) return;
    {
        std::lock_guard<std::mutex> lock(smoother_mutex_);
        smoother_stopping_ = true;
    }
    smoother_ready_.notify_one();
    smoother_worker_.join();
}
Pose OdometryNode::currentCorrection() {
    std::lock_guard<std::mutex> lock(smoother_mutex_);
    return smooth_from_raw_;
}
void OdometryNode::runSmoother() {
    try {
        FixedLag smoother(config_);
        for (;;) {
            LagPacket packet;
            std::size_t backlog;
            {
                std::unique_lock<std::mutex> lock(smoother_mutex_);
                smoother_ready_.wait(lock,[this] {return smoother_stopping_ || !smoother_queue_.empty();});
                if (smoother_queue_.empty()) break;
                packet = std::move(smoother_queue_.front());
                smoother_queue_.pop_front();
                backlog = smoother_queue_.size();
            }
            auto output = smoother.push(std::move(packet));
            if (output) publishSmoothed(*output,backlog);
        }
        if (!queue_->failed() && !freeze_requested_ && rclcpp::ok())
            for (const auto& output:smoother.finish()) publishSmoothed(output,0);
    } catch (const std::exception& e) {
        fail(std::string("fixed-lag backend failed: ")+e.what());
    }
}
void OdometryNode::publishSmoothed(const LagOutput& output, std::size_t backlog) {
    {
        std::lock_guard<std::mutex> lock(smoother_mutex_);
        smooth_from_raw_ = output.smooth_from_raw;
    }
    std_msgs::msg::String status;
    std::ostringstream text;
    text << "{\"time_ns\":" << output.time << ",\"knots\":" << output.knots
         << ",\"cross_frame_planes\":" << output.planes << ",\"points\":[" << output.counts[0]
         << "," << output.counts[1] << "],\"solve_ms\":" << output.solve_ms
         << ",\"backlog\":" << backlog << ",\"submap_points\":" << output.cloud.size() << "}";
    status.data=text.str();
    smoother_status_->publish(status);
    std::unique_lock<std::mutex> boundary(smoother_mutex_,std::defer_lock);
    if (config_.duet.adaptive()) {
        boundary.lock();
        if (frozen_) return;
    }
    if (output.cloud.empty()) return;
    localization_interfaces::msg::FrontendFrame message;
    message.instance_id = reset_cache_.frontendInstanceId();
    message.epoch = epoch_;
    message.sequence = ++sequence_;
    message.begin = makeTimeMessage(output.frozen_begin);
    message.odometry = outputOdometry(output.frozen, output.angular_velocity);
    message.matches = output.planes;
    message.lidar_updated = output.planes>0;
    message.cloud = outputCloud(output.cloud, message.odometry.header);
    frame_pub_->publish(message);
}
}  // namespace zlio::ros
