// Optional standalone output adapter. No TF, graph or estimator feedback.
#include "zlio/mount_compensation.hpp"

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <memory>
#include <stdexcept>

namespace zlio::mount {
namespace {
using Odom = nav_msgs::msg::Odometry;
using Joints = sensor_msgs::msg::JointState;
std::int64_t nanos(const builtin_interfaces::msg::Time& t) {
    if (t.sec < 0 || t.nanosec >= 1000000000u) return 0;
    return std::int64_t(t.sec) * 1000000000 + t.nanosec;
}
std::int64_t tolerance(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0. || seconds > 1.)
        throw std::invalid_argument("sync_tolerance must be within [0, 1] seconds");
    return std::llround(seconds * 1.e9);
}
}  // namespace

class MountCompensation final : public rclcpp::Node {
public:
    MountCompensation()
        : Node("mount_compensation"),
          joints_(tolerance(declare_parameter("sync_tolerance", .03))),
          angle_variance_(declare_parameter("angle_variance", 0.)),
          rate_variance_(declare_parameter("rate_variance", 0.)) {
        if (!std::isfinite(angle_variance_) || !std::isfinite(rate_variance_) ||
            angle_variance_ < 0. || rate_variance_ < 0.)
            throw std::invalid_argument("encoder variances must be nonnegative and finite");
        output_ = create_publisher<Odom>("zlio/chassis_odometry", 64);
        auto qos = rclcpp::SensorDataQoS();
        qos.keep_last(64);
        joint_sub_ = create_subscription<Joints>("zlio/mount_joint", qos,
            [this](Joints::ConstSharedPtr msg) {
                const auto it = std::find(msg->name.begin(), msg->name.end(), "mount_yaw");
                if (it == msg->name.end() || std::find(it + 1, msg->name.end(), "mount_yaw") != msg->name.end() ||
                    msg->position.size() != msg->name.size() || msg->velocity.size() != msg->name.size())
                    return;
                const auto i = std::size_t(it - msg->name.begin());
                const Joint sample{nanos(msg->header.stamp), msg->position[i], msg->velocity[i]};
                if (!std::isfinite(sample.yaw) || !std::isfinite(sample.rate) ||
                    !admit(sample.stamp_ns, last_joint_)) return;
                if (joints_.append(sample)) drain();
            });
        odom_sub_ = create_subscription<Odom>("odometry", qos,
            [this](Odom::ConstSharedPtr msg) {
                if (msg->child_frame_id != "base_link" || msg->header.frame_id.empty() ||
                    msg->header.frame_id == "chassis_link" || !admit(nanos(msg->header.stamp), last_odom_))
                    return;
                pending_.push_back(std::move(msg));
                if (pending_.size() > 128) pending_.pop_front();
                drain();
            });
    }

private:
    bool admit(std::int64_t stamp, std::int64_t& last) {
        if (!stamp || stamp == last) return false;
        if (stamp < last) {
            joints_.clear();
            pending_.clear();
            last_odom_ = last_joint_ = 0;
        }
        last = stamp;
        return true;
    }

    void drain() {
        while (!pending_.empty()) {
            const auto& input = *pending_.front();
            const auto t = nanos(input.header.stamp);
            if (!joints_.ready(t)) break;
            if (const auto joint = joints_.at(t)) publish(input, *joint);
            pending_.pop_front();
        }
    }

    void publish(Odom out, const Joint& joint) {
        auto& p = out.pose.pose.position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
        auto& q = out.pose.pose.orientation;
        auto& v = out.twist.twist.linear;
        auto& w = out.twist.twist.angular;
        Eigen::Map<Matrix> pose(out.pose.covariance.data()), twist(out.twist.covariance.data());
        Motion state{{q.w, q.x, q.y, q.z}, {v.x, v.y, v.z}, {w.x, w.y, w.z}, pose, twist};
        if (!state.compensate(joint, angle_variance_, rate_variance_)) return;
        q.x = state.orientation.x();
        q.y = state.orientation.y();
        q.z = state.orientation.z();
        q.w = state.orientation.w();
        const auto set = [](auto& target, const Vector& a) {
            target.x = a.x(); target.y = a.y(); target.z = a.z();
        };
        set(v, state.velocity);
        set(w, state.omega);
        pose = state.pose_cov;
        twist = state.twist_cov;
        out.child_frame_id = "chassis_link";
        output_->publish(out);
    }

    JointHistory joints_;
    double angle_variance_, rate_variance_;
    std::int64_t last_odom_ = 0, last_joint_ = 0;
    std::deque<Odom::ConstSharedPtr> pending_;
    rclcpp::Subscription<Joints>::SharedPtr joint_sub_;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
    rclcpp::Publisher<Odom>::SharedPtr output_;
};
}  // namespace zlio::mount

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<zlio::mount::MountCompensation>());
    rclcpp::shutdown();
    return 0;
}
