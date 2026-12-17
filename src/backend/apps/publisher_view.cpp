/**
 * @file publisher_view.cpp
 * @brief 发布可选轨迹、回环、地图及配准诊断几何。
 */

#include <std_msgs/msg/color_rgba.hpp>

#include "apps/publisher.hpp"
#include "apps/ros.hpp"
#include "backend/geometry.hpp"
#include "backend/localization.hpp"
#include "backend/sampling.hpp"

namespace backend::ros {
namespace {

/// 将有效回环边的关键帧端点构造为线段标记。
visualization_msgs::msg::Marker loopMarker(const std::vector<Keyframe>& keyframes,
                                           const std::vector<std::pair<int, int>>& edges,
                                           const std::string& frame,
                                           const builtin_interfaces::msg::Time& stamp) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame;
    marker.header.stamp = stamp;
    marker.ns = "loop_edges";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.08;
    marker.color.r = 1.0F;
    marker.color.g = 0.8F;
    marker.color.b = 0.1F;
    marker.color.a = 1.0F;
    for (const auto& edge : edges) {
        if (edge.first < 0 || edge.second < 0 || edge.first >= static_cast<int>(keyframes.size()) ||
            edge.second >= static_cast<int>(keyframes.size())) {
            continue;
        }
        geometry_msgs::msg::Point from;
        geometry_msgs::msg::Point to;
        from.x = keyframes[static_cast<std::size_t>(edge.first)].optimized_pose(0, 3);
        from.y = keyframes[static_cast<std::size_t>(edge.first)].optimized_pose(1, 3);
        from.z = keyframes[static_cast<std::size_t>(edge.first)].optimized_pose(2, 3);
        to.x = keyframes[static_cast<std::size_t>(edge.second)].optimized_pose(0, 3);
        to.y = keyframes[static_cast<std::size_t>(edge.second)].optimized_pose(1, 3);
        to.z = keyframes[static_cast<std::size_t>(edge.second)].optimized_pose(2, 3);
        marker.points.push_back(from);
        marker.points.push_back(to);
    }
    return marker;
}

}  // namespace

/// 将当前轨迹及已提交回环边转换为按需启用的可视化消息。
void Publisher::publishVisualizationImpl(const VisualizationSnapshot* update) {
    std::lock_guard<std::mutex> lock(view_mutex_);
    if (update) {
        odom_pending_ = static_cast<bool>(odom_path_pub_);
        optimized_pending_ = static_cast<bool>(optimized_path_pub_);
        loops_pending_ = static_cast<bool>(loop_marker_pub_);
    }
    const bool odom = odom_pending_ && odom_path_pub_->get_subscription_count();
    const bool optimized = optimized_pending_ && optimized_path_pub_->get_subscription_count();
    const bool loops = loops_pending_ && loop_marker_pub_->get_subscription_count();
    const bool debug = update && update->include_debug_clouds;
    const bool source = debug && update->debug_aligned_source && aligned_source_pub_ &&
                        aligned_source_pub_->get_subscription_count();
    const bool target = debug && update->debug_target && target_pub_ &&
                        target_pub_->get_subscription_count();
    if (!odom && !optimized && !loops && !source && !target) return;
    // 首位订阅者可能在停车后到达。只在确实需要发送时才捕获整条轨迹。
    const auto snapshot = controller_->mapSnapshot(/*trajectory_only=*/true);
    if (!snapshot || snapshot->epoch != controller_->activeEpoch()) return;
    const auto& keyframes = snapshot->frames;
    // 轨迹和 TF 必须使用同一观测时间轴；回放时节点时钟可能仍是系统时间。
    // 空轨迹以零时刻清空显示，不引入与观测无关的时间戳。
    const builtin_interfaces::msg::Time stamp = keyframes.empty()
                                                    ? builtin_interfaces::msg::Time{}
                                                    : stampFromSec(keyframes.back().timestamp);
    if (odom || optimized) {
        nav_msgs::msg::Path odom_path;
        nav_msgs::msg::Path optimized_path;
        // 将原始 odom 轨迹整体对齐到同一快照的 map 系，保留其相对几何形状。
        Eigen::Matrix4d map_from_odom = Eigen::Matrix4d::Identity();
        if (odom && !keyframes.empty() && (!parameters_.runtime.adaptive.enabled ||
                                           parameters_.runtime.adaptive.startup_uwb)) {
            const Keyframe& latest = keyframes.back();
            map_from_odom = latest.optimized_pose * latest.odom_pose.inverse();
        }
        odom_path.header.frame_id = parameters_.input.map_frame;
        optimized_path.header.frame_id = parameters_.input.map_frame;
        odom_path.header.stamp = stamp;
        optimized_path.header.stamp = stamp;
        if (odom) odom_path.poses.reserve(keyframes.size());
        if (optimized) optimized_path.poses.reserve(keyframes.size());
        for (const Keyframe& keyframe : keyframes) {
            const auto keyframe_stamp = stampFromSec(keyframe.timestamp);
            // 原始 odom 轨迹只连接当前代次，避免将重置前后的不同原点混在一起。
            if (odom && keyframe.epoch == keyframes.back().epoch) {
                odom_path.poses.push_back(matrixToPoseStamped(map_from_odom * keyframe.odom_pose,
                                                              parameters_.input.map_frame,
                                                              keyframe_stamp));
            }
            if (optimized)
                optimized_path.poses.push_back(matrixToPoseStamped(
                    keyframe.optimized_pose, parameters_.input.map_frame, keyframe_stamp));
        }
        if (odom) {
            odom_path_pub_->publish(odom_path);
            odom_pending_ = false;
        }
        if (optimized) {
            optimized_path_pub_->publish(optimized_path);
            optimized_pending_ = false;
        }
    }
    if (loops) {
        const auto deferred = update ? VisualizationSnapshot{} : controller_->visualization();
        const auto& edges = update ? update->loop_edges : deferred.loop_edges;
        loop_marker_pub_->publish(loopMarker(keyframes, edges, parameters_.input.map_frame, stamp));
        loops_pending_ = false;
    }
    if (source) {
        aligned_source_pub_->publish(
            toRosCloud(*transformCloud(*update->debug_aligned_source, snapshot->field_from_graph),
                       parameters_.input.map_frame, stamp));
    }
    if (target) {
        target_pub_->publish(
            toRosCloud(*transformCloud(*update->debug_target, snapshot->field_from_graph),
                       parameters_.input.map_frame, stamp));
    }
}

/// 未订阅时跳过地图合成。先验只需生成一次，后续读者通过 transient_local 取回。
void Publisher::publishMapViews() {
    if (trajectoryViewsEnabled())
        publishVisualizationImpl(nullptr);
    if (!prior_published_ && prior_map_pub_ && prior_map_pub_->get_subscription_count() &&
        !prior_map_.empty()) {
        const auto map = prior_map_.buildOptimizedMap(parameters_.maps.prior_voxel);
        prior_map_pub_->publish(toRosCloud(*map, parameters_.input.map_frame, timeToMsg(node_.now())));
        prior_published_ = true;
    }
    if (!runtime_map_pub_ || !runtime_map_pub_->get_subscription_count() || trajectory_.empty())
        return;
    const auto snapshot = controller_->mapSnapshot(/*trajectory_only=*/false);
    if (!snapshot || snapshot->frames.empty()) return;
    const Cloud::Ptr map = KeyframeMap::buildOptimizedMapFromSnapshot(
        snapshot->frames, parameters_.maps.runtime_voxel);
    if (snapshot->epoch != controller_->activeEpoch() || !controller_->fieldFromGraph()) return;
    runtime_map_pub_->publish(
        toRosCloud(*map, parameters_.input.map_frame, timeToMsg(node_.now())));
}

/// 发布地图坐标系的三条彩色坐标轴。
void Publisher::publishMapAxes() {
    if (!map_axes_pub_) {
        return;
    }
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = parameters_.input.map_frame;
    marker.header.stamp = timeToMsg(node_.now());
    marker.ns = "map_axes";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.08;
    marker.color.a = 1.0F;
    geometry_msgs::msg::Point origin;
    /// 为指定轴端点追加从原点出发的线段及对应颜色。
    const auto add_axis = [&](const double x, const double y, const double z, const float r,
                              const float g, const float b) {
        geometry_msgs::msg::Point end;
        end.x = x;
        end.y = y;
        end.z = z;
        marker.points.push_back(origin);
        marker.points.push_back(end);
        std_msgs::msg::ColorRGBA color;
        color.r = r;
        color.g = g;
        color.b = b;
        color.a = 1.0F;
        marker.colors.push_back(color);
        marker.colors.push_back(color);
    };
    add_axis(2.0, 0.0, 0.0, 1.0F, 0.0F, 0.0F);
    add_axis(0.0, 2.0, 0.0, 0.0F, 1.0F, 0.0F);
    add_axis(0.0, 0.0, 2.0, 0.0F, 0.0F, 1.0F);
    map_axes_pub_->publish(marker);
}

/// 在锁外变换点云，并在复核输出身份及发布周期后发送世界点云。
void Publisher::publishWorldCloud(const FrontendFrame& frame,
                                  const LocalizationProjection& projection,
                                  const builtin_interfaces::msg::Time& stamp) {
    if (!world_cloud_pub_ || !frame.cloud_local || !world_cloud_pub_->get_subscription_count()) {
        return;
    }
    if ((projection.status == LocalizationStatus::Initializing &&
         !parameters_.world_cloud.publish_initializing) ||
        (projection.status != LocalizationStatus::Initializing && !projection.pose_trusted &&
         !parameters_.world_cloud.publish_untrusted)) {
        return;
    }
    const rclcpp::Time cloud_stamp(stamp);
    {
        std::lock_guard<std::mutex> lock(output_mutex_);
        const double elapsed = (cloud_stamp - last_world_cloud_stamp_).seconds();
        if (last_world_cloud_stamp_.nanoseconds() != 0 && elapsed >= 0.0 &&
            elapsed < parameters_.world_cloud.publish_period)
            return;
    }
    // 在发布屏障外变换点云；随后复核身份，避免 NORMAL 中捕获的昂贵转换结果在
    // 并发状态转移或 reset 后泄漏出去。
    const Cloud::Ptr map_cloud = transformCloud(*frame.cloud_local, projection.T_map_sensor);
    const auto message = toRosCloud(*map_cloud, parameters_.input.map_frame, stamp);
    std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    if (!controller_ || !controller_->projectionIsCurrent(projection)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(output_mutex_);
        if (last_world_cloud_stamp_.nanoseconds() != 0 &&
            parameters_.world_cloud.publish_period > 0.0) {
            const double elapsed = (cloud_stamp - last_world_cloud_stamp_).seconds();
            if (elapsed >= 0.0 && elapsed < parameters_.world_cloud.publish_period) {
                return;
            }
        }
        last_world_cloud_stamp_ = cloud_stamp;
    }
    world_cloud_pub_->publish(message);
}

}  // namespace backend::ros
