#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>

namespace zlio::mount {
struct Joint {
    std::int64_t stamp_ns;
    double yaw, rate;
};

/// Only exact samples or two close observations are admissible. A discontinuity
/// invalidates pending odometry as well as the joint buffer (caller clears both).
class JointHistory {
public:
    explicit JointHistory(std::int64_t tolerance_ns) : tolerance_(tolerance_ns) {}

    void clear() { data_.clear(); }
    bool ready(std::int64_t t) const { return !data_.empty() && t <= data_.back().stamp_ns; }
    bool append(const Joint& joint) {
        if (joint.stamp_ns <= 0 || ready(joint.stamp_ns) ||
            !std::isfinite(joint.yaw) || !std::isfinite(joint.rate)) return false;
        data_.push_back(joint);
        if (data_.size() > 256) data_.pop_front();
        return true;
    }

    std::optional<Joint> at(std::int64_t t) const {
        const auto b = std::lower_bound(data_.begin(), data_.end(), t,
            [](const Joint& j, std::int64_t stamp) { return j.stamp_ns < stamp; });
        if (b == data_.end()) return {};
        if (b->stamp_ns == t) return *b;
        if (b == data_.begin()) return {};
        const auto& a = *std::prev(b);
        if (t - a.stamp_ns > tolerance_ || b->stamp_ns - t > tolerance_) return {};
        const double u = double(t - a.stamp_ns) / double(b->stamp_ns - a.stamp_ns);
        const double delta = std::remainder(b->yaw - a.yaw, 2. * std::acos(-1.));
        // A half turn or more between consecutive samples is ambiguous.
        if (std::max(std::abs(a.rate), std::abs(b->rate)) *
                (b->stamp_ns - a.stamp_ns) * 1.e-9 >= std::acos(-1.) ||
            std::abs(delta) >= std::acos(-1.) || !std::isfinite(delta)) return {};
        return Joint{t, a.yaw + u * delta, (1. - u) * a.rate + u * b->rate};
    }

private:
    std::int64_t tolerance_;
    std::deque<Joint> data_;
};

using Vector = Eigen::Vector3d;
using Matrix = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;

/// The fixed calibration already transported velocity to the shared pivot.
/// B is the rotating carrier at that pivot, C the chassis. Positive joint yaw
/// rotates B relative to C around +Z from the four-translation calibration zero.
/// ROS pose errors are in the parent, twist errors in the child. Encoder error
/// terms assume mutually independent angle, rate and odometry errors.
struct Motion {
    Eigen::Quaterniond orientation;
    Vector velocity, omega;
    Matrix pose_cov, twist_cov;

    bool compensate(const Joint& joint, double angle_variance, double rate_variance) {
        if (!std::isfinite(joint.yaw) || !std::isfinite(joint.rate) ||
            !orientation.coeffs().allFinite() || std::abs(orientation.norm() - 1.) > .001 ||
            !velocity.allFinite() || !omega.allFinite() ||
            !pose_cov.allFinite() || !twist_cov.allFinite() ||
            !std::isfinite(angle_variance) || !std::isfinite(rate_variance) ||
            angle_variance < 0. || rate_variance < 0.) return false;
        const Eigen::Quaterniond cb(Eigen::AngleAxisd(joint.yaw, Vector::UnitZ()));
        orientation = (orientation * cb.conjugate()).normalized();
        velocity = cb * velocity;
        omega = cb * omega - joint.rate * Vector::UnitZ();

        Matrix rotate = Matrix::Zero();
        rotate.topLeftCorner<3, 3>() = rotate.bottomRightCorner<3, 3>() = cb.toRotationMatrix();
        const Vector axis = orientation * Vector::UnitZ();
        pose_cov.bottomRightCorner<3, 3>() += angle_variance * axis * axis.transpose();
        Eigen::Matrix<double, 6, 1> d;
        d.head<3>() = Vector::UnitZ().cross(velocity);
        d.tail<3>() = Vector::UnitZ().cross(omega);
        twist_cov = (rotate * twist_cov * rotate.transpose() + angle_variance * d * d.transpose()).eval();
        twist_cov(5, 5) += rate_variance;
        return velocity.allFinite() && omega.allFinite() && pose_cov.allFinite() && twist_cov.allFinite();
    }
};
}  // namespace zlio::mount
