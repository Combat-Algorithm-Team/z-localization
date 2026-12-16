#pragma once
#include "zlio/filter.hpp"
#include "zlio/state.hpp"
namespace zlio {
using Mat21 = Eigen::Matrix<double,21,21>;
using Vec21 = Eigen::Matrix<double,21,1>;
struct JointState { State navigation; Pose primary_from_secondary; };
struct JointObservation {
    Mat21 information = Mat21::Zero();
    Vec21 gradient = Vec21::Zero();
    std::array<std::size_t,2> count{};
};
JointState jointRetract(const JointState&, const Vec21&);
Vec21 jointDifference(const JointState&, const JointState&);
Mat21 jointReset(const Vec21&);
// Navigation storage is the marginal of ONE joint posterior, never a second update.
class JointFilter {
public:
    explicit JointFilter(DuetConfig config = {}): config_(config), extrinsic_(config.primary_from_secondary) {}
    void reset(const State&, const Mat15&);
    const State& state() const { return navigation_.state(); }
    const Mat15& covariance() const { return navigation_.covariance(); }
    const Estimate& estimate() const { return navigation_.estimate(); }
    const Pose& extrinsic() const { return extrinsic_; }
    const Mat21& jointCovariance() const { return covariance_; }
    ImuSegment predict(const Imu&, const Imu&, const Vec3&, const ImuNoise&);
    UpdateResult update(const std::function<Linearization(const State&,const Mat15&)>& fn,
                        int iterations, double tolerance) { return navigation_.update(fn,iterations,tolerance); }
    UpdateResult updateJoint(const std::function<JointObservation(const JointState&,const Mat21&)>&,
                             int iterations, double tolerance);
private:
    DuetConfig config_;
    ErrorStateFilter navigation_;
    Pose extrinsic_;
    Mat21 covariance_ = Mat21::Identity();
};
}
