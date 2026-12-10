#pragma once
#include <deque>
#include "zlio/duet_filter.hpp"
#include "zlio/input.hpp"
#include "zlio/map.hpp"
#include "zlio/sampling.hpp"
namespace zlio {
struct DuetPoint {
    Point raw;
    Pose reference_from_acquisition;
};
Vec3 duetBodyPoint(const DuetPoint&,const Pose& body_from_primary,const Pose& primary_from_secondary);
Eigen::Matrix<double,3,21> duetPointJacobian(const DuetPoint&,const JointState&,const Pose& body_from_primary);
struct DuetResult {
    std::vector<Vec3> cloud;
    std::array<std::size_t,2> points{},matches{},history{};
    bool accepted=false;
    double next_interval=.12;
};
class DuetRuntime {
public:
    explicit DuetRuntime(Config config):config_(config),map_(config.map),sampler_(config.sampling) {}
    void seed(const std::vector<MapPoint>& points,Time time) { seed_=points;seed_time_=time; }
    DuetResult process(WindowPointRange,JointFilter&,Trajectory&,Time consumed,double output_resolution,const Vec6& curvature=Vec6::Zero());
private:
    struct HistoricalPoint { Point raw; Pose world_from_acquisition; Mat3 covariance; MapPoseCovariance pose_covariance; };
    Config config_;
    VoxelMap map_;
    AdaptiveSampler sampler_;
    std::array<std::deque<HistoricalPoint>,2> history_;
    std::vector<MapPoint> seed_;
    Time seed_time_=0;
    void rebuild(const Pose&,Time);
    JointObservation linearize(const std::vector<DuetPoint>&,const JointState&,const Mat21&);
};
}
