#include "zlio/duet_runtime.hpp"
#include "covariance.hpp"
#include "likelihood.hpp"
#include "zlio/window.hpp"
#include <Eigen/Eigenvalues>
#include <unordered_map>
#include <unordered_set>
namespace zlio {
namespace {
Pose compose(const Pose& a,const Pose& b) { return {(a.rotation*b.rotation).normalized(),a.apply(b.position)}; }
Pose inverse(const Pose& a) { return {a.rotation.conjugate(),a.rotation.conjugate()*-a.position}; }
Pose at(const Trajectory& trajectory,Time t,const State& reference) {
    if(t==reference.time) return reference.pose;
    for(auto it=trajectory.begin();it!=trajectory.end();++it)
        if(it->start().time<=t && it->end().time>=t) return it->at(t);
    throw InputDiscontinuity("duet point has no IMU trajectory coverage");
}
}
Vec3 duetBodyPoint(const DuetPoint& p,const Pose& main,const Pose& ext) {
    return p.reference_from_acquisition.apply(main.apply(p.raw.sensor ? ext.apply(p.raw.position):p.raw.position));
}
Eigen::Matrix<double,3,21> duetPointJacobian(const DuetPoint& p,const JointState& x,const Pose& main) {
    Eigen::Matrix<double,3,21> H=Eigen::Matrix<double,3,21>::Zero();
    const Vec3 world=x.navigation.pose.apply(duetBodyPoint(p,main,x.primary_from_secondary));
    H.leftCols<15>()=pointJacobian(world);
    if(p.raw.sensor) {
        const Mat3 A=(x.navigation.pose.rotation*p.reference_from_acquisition.rotation*main.rotation).toRotationMatrix();
        H.block<3,3>(0,15)=-A*x.primary_from_secondary.rotation.toRotationMatrix()*skew(p.raw.position);
        H.rightCols<3>()=A;
    }
    return H;
}
void DuetRuntime::rebuild(const Pose& ext,Time now) {
    map_.clear();
    if(now-seed_time_<=nanoseconds(config_.duet.history_seconds)) map_.insert(seed_);
    else seed_.clear();
    std::vector<MapPoint> points;
    for(auto& source:history_) {
        while(!source.empty() && (source.size()>config_.duet.maximum_history_points_per_sensor ||
              now-source.front().raw.time>nanoseconds(config_.duet.history_seconds))) source.pop_front();
        for(const auto& h:source) {
            const Pose transform=compose(h.world_from_acquisition,
                h.raw.sensor ? compose(config_.body_from_lidar,ext):config_.body_from_lidar);
            const Mat3 R=transform.rotation.toRotationMatrix();
            points.push_back({transform.apply(h.raw.position),R*h.covariance*R.transpose(),h.pose_covariance});
        }
    }
    map_.insert(points);
}
JointObservation DuetRuntime::linearize(const std::vector<DuetPoint>& points,const JointState& x,const Mat21& P) {
    struct Group {
        Mat21 A=Mat21::Zero(); Vec21 b=Vec21::Zero();
        Eigen::Matrix<double,21,3> B=Eigen::Matrix<double,21,3>::Zero();
        Mat3 C=Mat3::Zero(); Vec3 d=Vec3::Zero(); const std::array<double,6>* covariance=nullptr;
    };
    std::vector<Group> groups;
    std::unordered_map<const void*,std::size_t> index;
    JointObservation out;
    const RayMeasurementCovariance noise(config_.map.range_sigma,config_.map.angle_sigma_degrees);
    for(const auto& p:points) {
        const Vec3 world=x.navigation.pose.apply(duetBodyPoint(p,config_.body_from_lidar,x.primary_from_secondary));
        const auto H=duetPointJacobian(p,x,config_.body_from_lidar);
        const Mat3 R=(x.navigation.pose.rotation*p.reference_from_acquisition.rotation*config_.body_from_lidar.rotation*
                      (p.raw.sensor ? x.primary_from_secondary.rotation:Eigen::Quaterniond::Identity())).toRotationMatrix();
        const Mat3 measured=R*noise(p.raw.position)*R.transpose();
        const Mat3 predicted=H*P*H.transpose()+measured;
        const auto match=map_.match(world,predicted);
        if(!match || !match->parameter_covariance) continue;
        const double v=match->surface_variance+match->normal.dot(measured*match->normal);
        if(!std::isfinite(v) || v<=0) continue;
        const double innovation=match->plane_variance+match->surface_variance+match->normal.dot(predicted*match->normal);
        if(match->residual*match->residual>9*innovation) continue;
        const Vec21 h=H.transpose()*match->normal; const Vec3 u=match->parameter_jacobian;
        auto [it,inserted]=index.emplace(match->parameter_covariance,groups.size());
        if(inserted) { groups.emplace_back();groups.back().covariance=match->parameter_covariance; }
        auto& g=groups[it->second];
        g.A.noalias()+=h*h.transpose()/v; g.b.noalias()+=h*(match->residual/v);
        g.B.noalias()+=h*u.transpose()/v; g.C.noalias()+=u*u.transpose()/v;
        g.d.noalias()+=u*(match->residual/v); ++out.count[p.raw.sensor];
    }
    // General 21-column Woodbury elimination: same-plane noise is shared across BOTH sensors.
    for(const auto& g:groups) {
        Eigen::SelfAdjointEigenSolver<Mat3> eig(expandPlaneNoise(*g.covariance));
        if(eig.info()!=Eigen::Success || eig.eigenvalues().minCoeff() < -1e-10)
            throw NumericalError("invalid map plane covariance");
        const Mat3 L=eig.eigenvectors()*eig.eigenvalues().cwiseMax(0).cwiseSqrt().asDiagonal();
        Eigen::LDLT<Mat3> solve(Mat3::Identity()+L.transpose()*g.C*L);
        const Eigen::Matrix<double,21,3> B=g.B*L;
        out.information+=g.A-B*solve.solve(B.transpose());
        out.gradient+=g.b-B*solve.solve(L.transpose()*g.d);
    }
    out.information=.5*(out.information+out.information.transpose()).eval(); return out;
}
DuetResult DuetRuntime::process(WindowPointRange input,JointFilter& filter,Trajectory& trajectory,Time consumed,double resolution,const Vec6& curvature) {
    const State reference=filter.state(); const Pose inv=inverse(reference.pose);
    std::vector<DuetPoint> raw; std::vector<SamplingPoint> geometry;
    for(const auto& p:input) if(p.point.time>consumed) {
        DuetPoint q{p.point,compose(inv,at(trajectory,p.point.time,reference))};
        geometry.push_back({duetBodyPoint(q,config_.body_from_lidar,filter.extrinsic()),p.point.time}); raw.push_back(q);
    }
    const auto selected=sampler_.sampleIndices(geometry,seconds(reference.time-consumed),consumed);
    std::vector<DuetPoint> points; points.reserve(selected.update.size());
    DuetResult result;
    for(auto i:selected.update) { points.push_back(raw[i]);++result.points[raw[i].raw.sensor]; }
    rebuild(filter.extrinsic(),reference.time);
    JointObservation last;State last_linearization;
    result.accepted=filter.updateJoint([&](const JointState& x,const Mat21& P) {
        last_linearization=x.navigation;last=linearize(points,x,P); return last;
    },config_.maximum_iterations,config_.convergence_tolerance).accepted;
    result.matches=last.count;
    result.next_interval=config_.window.maximum_interval;
    if(result.accepted && last.count[0]+last.count[1]>0) {
        const Mat15 chart=priorErrorJacobian(filter.state(),last_linearization);
        const Mat6 information=(chart.transpose()*last.information.topLeftCorner<15,15>()*chart).topLeftCorner<6,6>();
        result.next_interval=observationInterval(filter.state(),information,last.count[0]+last.count[1],curvature,config_.window);
    }
    const Pose correction=compose(filter.state().pose,inv);
    if(result.accepted) trajectory.correct(consumed,correction);
    const RayMeasurementCovariance noise(config_.map.range_sigma,config_.map.angle_sigma_degrees);
    const MapPoseCovariance covariance(filter.covariance().topLeftCorner<6,6>());
    // Commit only AFTER matching. Raw source identity and acquisition pose remain reprojectable.
    for(auto i:selected.merge) {
        const auto& p=raw[i];
        history_[p.raw.sensor].push_back({p.raw,compose(filter.state().pose,p.reference_from_acquisition),
                                         noise(p.raw.position),covariance});
    }
    for(std::size_t s=0;s<2;++s) {
        while(history_[s].size()>config_.duet.maximum_history_points_per_sensor) history_[s].pop_front();
        result.history[s]=history_[s].size();
    }
    std::unordered_set<VoxelKey,VoxelHash> cells;
    if(resolution>0) for(const auto& p:raw) {
        const Vec3 q=duetBodyPoint(p,config_.body_from_lidar,filter.extrinsic());
        if(cells.insert(voxelKey(q,resolution)).second) result.cloud.push_back(q);
    }
    return result;
}
}
