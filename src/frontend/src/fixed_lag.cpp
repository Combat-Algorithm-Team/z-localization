#include "zlio/fixed_lag.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <chrono>
#include <unordered_map>
#include <unordered_set>
#include "zlio/state.hpp"
#include "zlio/input.hpp"
#include "zlio/voxel.hpp"
#include "likelihood.hpp"

namespace zlio {
double linearizeImuPair(const WindowState&, const WindowState&, const std::vector<Imu>&,
                        const ImuNoise&, Eigen::MatrixXd&, Eigen::VectorXd&);
std::vector<Vec3> projectRawRays(const WindowFrame&, const WindowState&);

namespace {
constexpr int kLag = 9;
constexpr int kFramesPerSubmap = 6;
constexpr double kInterval = .12;
using Row = Eigen::Matrix<double, 1, 15>;
using Jac = Eigen::Matrix<double, 3, 15>;
using Matrix30 = Eigen::Matrix<double, 30, 30>;
using Vector30 = Eigen::Matrix<double, 30, 1>;
using Clock = std::chrono::steady_clock;
Pose pose(const WindowState& x) {
    return {Eigen::Quaterniond(x.rotation).normalized(), x.position};
}
Pose betweenCharts(const Pose& target, const Pose& source) {
    const Eigen::Quaterniond rotation = target.rotation * source.rotation.conjugate();
    return {rotation, target.position - rotation * source.position};
}
struct Ray {
    Vec3 world;
    unsigned bucket;
    Jac jacobian;
};
// Back-integrate specific force with zero end velocity and gravity in end IMU
// axes. World velocity and gravity are then added analytically at the ray time.
std::vector<Ray> rays(const WindowFrame& frame, const WindowState& x, bool derivatives) {
    const auto local = projectRawRays(frame, x);
    std::vector<Ray> result(local.size());
    std::array<unsigned,2> ordinals{};
    for (std::size_t i = 0; i < local.size(); ++i) {
        const double dt = seconds(frame.raw[i].time - frame.end);
        Ray& r = result[i];
        r.bucket = ordinals[frame.raw[i].sensor]++ % 5;
        r.world = x.position + dt*x.velocity + .5*dt*dt*x.gravity + x.rotation*local[i];
        if (!derivatives) continue;
        r.jacobian.leftCols<3>() = -x.rotation*skew(local[i]);
        r.jacobian.middleCols<3>(3).setIdentity();
        r.jacobian.middleCols<3>(6) = dt*Mat3::Identity();
    }
    if (derivatives) {
        constexpr double step = 1e-5;
        for (int axis=0; axis<6; ++axis) {
            WindowState perturbed = x;
            if (axis<3) perturbed.gyro_bias[axis] += step;
            else perturbed.accel_bias[axis-3] += step;
            const auto moved = projectRawRays(frame, perturbed);
            for (std::size_t i=0; i<result.size(); ++i)
                result[i].jacobian.col(9+axis) = x.rotation*((moved[i]-local[i])/step);
        }
    }
    return result;
}
struct Cell {
    std::vector<std::pair<int,const Ray*>> points;
    int counts[2]{};
};
struct Pair {
    Matrix30 H = Matrix30::Zero();
    Vector30 g = Vector30::Zero();
    int planes = 0;
};
// The two disjoint halves of each interior scan constrain its previous and
// next edge. A common plane's tangent normal and offset are eliminated jointly.
void addPlanes(Pair& pair, const std::vector<Ray>& a, const std::vector<Ray>& b, double sigma) {
    std::unordered_map<VoxelKey,Cell,VoxelHash> cells;
    for (int side=0; side<2; ++side) {
        const auto& cloud = side ? b : a;
        for (std::size_t i=0; i<cloud.size(); ++i) {
            if (cloud[i].bucket!=static_cast<unsigned>(side)) continue;
            auto& c = cells[voxelKey(cloud[i].world,.8)];
            c.points.emplace_back(side,&cloud[i]);
            ++c.counts[side];
        }
    }
    for (const auto& entry: cells) {
        const auto& c = entry.second;
        if (c.counts[0]<3 || c.counts[1]<3) continue;
        Vec3 center = Vec3::Zero();
        for (const auto& p:c.points) center += p.second->world;
        center /= c.points.size();
        Mat3 scatter = Mat3::Zero();
        for (const auto& p:c.points) {
            const Vec3 d = p.second->world-center;
            scatter.noalias() += d*d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Mat3> eig(scatter/c.points.size());
        const auto& l = eig.eigenvalues();
        if (l[1]<.0004 || l[0]>.0025 || l[0]>.10*l[1]) continue;
        const Vec3 normal = eig.eigenvectors().col(0);
        const Mat3 basis = eig.eigenvectors();
        Eigen::Matrix<double,30,3> cross = Eigen::Matrix<double,30,3>::Zero();
        Mat3 C = Mat3::Zero();
        Vec3 u = Vec3::Zero();
        for (const auto& p:c.points) {
            const int at = 15*p.first;
            const Vec3 d = p.second->world-center;
            const double error = normal.dot(d);
            const double weight = 1./(sigma*sigma*std::max(1.,std::abs(error)/(2.5*sigma)));
            const Row J = normal.transpose()*p.second->jacobian;
            const Vec3 U(basis.col(1).dot(d),basis.col(2).dot(d),1.);
            pair.H.block<15,15>(at,at).noalias() += weight*J.transpose()*J;
            pair.g.segment<15>(at).noalias() += (weight*error)*J.transpose();
            cross.middleRows<15>(at).noalias() += weight*J.transpose()*U.transpose();
            C.noalias() += weight*U*U.transpose();
            u += weight*error*U;
        }
        Eigen::LDLT<Mat3> ldlt(C);
        pair.H.noalias() -= cross*ldlt.solve(cross.transpose());
        pair.g.noalias() -= cross*ldlt.solve(u);
        ++pair.planes;
    }
}
// Two further ray partitions observe the frozen map, while the fifth only
// supplies new map supports after marginalization. Active rays never match themselves.
void addHistory(const std::vector<Ray>& cloud, const VoxelMap& map, double sigma,
                Mat15& H, Vec15& g) {
    struct Group {
        Eigen::Matrix<double,15,3> cross = Eigen::Matrix<double,15,3>::Zero();
        Mat3 S = Mat3::Zero();
        Vec3 u = Vec3::Zero();
    };
    std::unordered_map<const std::array<double,6>*,Group> groups;
    const Mat3 query = Mat3::Identity()*(sigma*sigma+.0004);
    for (const auto& r:cloud) {
        if (r.bucket!=2 && r.bucket!=3) continue;
        const auto m = map.match(r.world,query);
        if (!m || !m->parameter_covariance) continue;
        const double var = sigma*sigma + m->surface_variance;
        const double limit = 3.*std::sqrt(var+m->plane_variance+.0004);
        if (std::abs(m->residual)>limit) continue;
        const double w = 1./(var*std::max(1.,std::abs(m->residual)/(2.5*std::sqrt(var))));
        const Row J = m->normal.transpose()*r.jacobian;
        H.noalias() += w*J.transpose()*J;
        g.noalias() += w*m->residual*J.transpose();
        auto& group = groups[m->parameter_covariance];
        const Vec3& U = m->parameter_jacobian;
        group.cross.noalias() += w*J.transpose()*U.transpose();
        group.S.noalias() += w*U*U.transpose();
        group.u += w*m->residual*U;
    }
    for (const auto& entry:groups) {
        const auto& v = entry.second;
        Eigen::SelfAdjointEigenSolver<Mat3> eig(expandPlaneNoise(*entry.first));
        const Mat3 L = eig.eigenvectors()*eig.eigenvalues().cwiseMax(0.).cwiseSqrt().asDiagonal();
        const Eigen::Matrix<double,15,3> B = v.cross*L;
        const Eigen::LDLT<Mat3> ldlt(Mat3::Identity()+L.transpose()*v.S*L);
        H.noalias() -= B*ldlt.solve(B.transpose());
        g.noalias() -= B*ldlt.solve(L.transpose()*v.u);
    }
}
Mat15 priorJacobian(const WindowState& x, const WindowState& prior) {
    Mat15 J = Mat15::Identity();
    const Vec3 phi = (x-prior).head<3>();
    const double theta = phi.norm();
    const Mat3 W = skew(phi);
    const double k = theta<1e-4 ? 1./12. : (1.-.5*theta/std::tan(.5*theta))/(theta*theta);
    J.topLeftCorner<3,3>() += .5*W + k*W*W;
    return J;
}
}  // namespace

FixedLag::FixedLag(Config config):config_(std::move(config)),history_(config_.map) {}

std::optional<LagOutput> FixedLag::push(LagPacket packet) {
    if (!packet.seed.empty()) history_.insert(packet.seed);
    if (!collecting_active_) {
        if (!knots_.empty() && knots_.back().frame.end!=packet.begin)
            throw InputDiscontinuity("fixed-lag input gap at knot boundary");
        collecting_begin_ = packet.begin;
        collecting_active_ = true;
    } else if (collecting_.end != packet.begin) {
        throw InputDiscontinuity("fixed-lag input intervals are not consecutive");
    }
    auto& m = packet.measurements;
    collecting_.raw.insert(collecting_.raw.end(),m.raw.begin(),m.raw.end());
    collecting_.imus.insert(collecting_.imus.end(),m.imus.begin()+(collecting_.imus.empty()?0:1),m.imus.end());
    collecting_.end = m.end;
    collecting_endpoint_ = packet.endpoint;
    if (seconds(m.end-collecting_begin_) + 1e-9 < kInterval) return {};
    appendKnot();
    if (knots_.size()==1) return {};
    return solve();
}

void FixedLag::appendKnot() {
    const auto& x = collecting_endpoint_.state;
    WindowState initial;
    const Pose aligned{correction_.rotation*x.pose.rotation,correction_.apply(x.pose.position)};
    initial.rotation = aligned.rotation.toRotationMatrix();
    initial.position = aligned.position;
    initial.velocity = correction_.rotation*x.velocity;
    initial.gyro_bias = x.gyro_bias;
    initial.accel_bias = x.accel_bias;
    initial.gravity = Vec3(0,0,-config_.gravity);
    initial.covariance = collecting_endpoint_.covariance;
    knots_.push_back({std::move(collecting_),initial,collecting_endpoint_,collecting_begin_});
    collecting_ = {};
    collecting_active_ = false;
    if (knots_.size()==1) {
        prior_state_ = initial;
        // One start prior in right-rotation, world position/velocity and body biases.
        Vec15 sd;
        sd << .02,.02,.02, .02,.02,.02, .15,.15,.15, .015,.015,.015, .20,.20,.20;
        prior_info_.diagonal() = sd.array().square().inverse();
    }
}

std::vector<LagOutput> FixedLag::finish() {
    std::vector<LagOutput> outputs;
    if (collecting_active_) {
        // An arbitrarily short final packet need not have a full-rank preintegration.
        // Use its aligned front-end prediction for the final fractional knot.
        const bool enough_imu = collecting_.imus.size()>=4;
        appendKnot();
        if (knots_.size()>1 && enough_imu) outputs.push_back(solve());
    }
    while (!knots_.empty()) {
        LagOutput tail;
        tail.time = knots_.back().frame.end;
        tail.smooth_from_raw = correction_;
        tail.knots = knots_.size();
        tail.planes = last_planes_;
        retire(tail,knots_.size()==1);
        if (!tail.cloud.empty()) outputs.push_back(std::move(tail));
    }
    return outputs;
}

LagOutput FixedLag::solve() {
    const auto start = Clock::now();
    const int count = static_cast<int>(knots_.size());
    LagOutput out;
    out.knots = count;
    out.time = knots_.back().frame.end;
    // Two Gauss-Newton corrections. A third linearization at the accepted
    // states supplies the retiring factor and first-estimate marginal prior.
    for (int iteration=0; iteration<3; ++iteration) {
        if (iteration==2 && count<kLag) break;
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(15*count,15*count);
        Eigen::VectorXd g = Eigen::VectorXd::Zero(15*count);
        const Mat15 J = priorJacobian(knots_.front().state,prior_state_);
        const Vec15 dx = knots_.front().state-prior_state_;
        H.topLeftCorner<15,15>() = J.transpose()*prior_info_*J;
        g.head<15>() = J.transpose()*(prior_gradient_+prior_info_*dx);
        auto previous = rays(knots_[0].frame,knots_[0].state,true);
        auto addHistoryAt = [&](int index, const std::vector<Ray>& cloud) {
            Mat15 info = Mat15::Zero();
            Vec15 grad = Vec15::Zero();
            addHistory(cloud,history_,config_.map.range_sigma,info,grad);
            H.block<15,15>(15*index,15*index) += info;
            g.segment<15>(15*index) += grad;
        };
        addHistoryAt(0,previous);
        if (iteration<2) out.planes = 0;
        for (int i=1; i<count; ++i) {
            auto next = rays(knots_[i].frame,knots_[i].state,true);
            Pair pair;
            Eigen::MatrixXd imuH;
            Eigen::VectorXd imug;
            linearizeImuPair(knots_[i-1].state,knots_[i].state,knots_[i].frame.imus,
                             config_.noise,imuH,imug);
            pair.H = imuH.topLeftCorner<30,30>();
            pair.g = imug.head<30>();
            addPlanes(pair,previous,next,config_.map.range_sigma);
            H.block<30,30>(15*(i-1),15*(i-1)) += pair.H;
            g.segment<30>(15*(i-1)) += pair.g;
            if (iteration<2) out.planes += pair.planes;
            if (iteration==2) {
                const Mat15 cross = H.block<15,15>(0,15);
                Eigen::LDLT<Mat15> old(H.topLeftCorner<15,15>());
                prior_info_ = H.block<15,15>(15,15) - cross.transpose()*old.solve(cross);
                prior_info_ = (.5*(prior_info_+prior_info_.transpose())).eval();
                prior_gradient_ = g.segment<15>(15)-cross.transpose()*old.solve(g.head<15>());
                prior_state_ = knots_[1].state;
                break;
            }
            addHistoryAt(i,next);
            previous = std::move(next);
        }
        if (iteration==2) break;
        H.diagonal().array() += 1e-7;
        const auto solver = H.ldlt();
        const Eigen::VectorXd step = -solver.solve(g);
        if (iteration==1) {
            const Eigen::MatrixXd marginal = solver.solve(Eigen::MatrixXd::Identity(15*count,15*count));
            // Change additive window/right rotation errors to TDT's SD chart.
            const auto asState = [](const WindowState& k) -> State {
                return {0,pose(k),k.velocity,k.gyro_bias,k.accel_bias};
            };
            for (int index=0; index<count; ++index) {
                const auto& k = knots_[index].state;
                Mat15 transform;
                for (int j=0; j<15; ++j) {
                    WindowState trial = k;
                    trial += 1e-6*Vec15::Unit(j);
                    transform.col(j) = difference(asState(trial),asState(k))/1e-6;
                }
                knots_[index].state.covariance = transform*marginal.block<15,15>(15*index,15*index)*transform.transpose();
            }
        }
        if (!step.allFinite()) throw std::runtime_error("nonfinite fixed-lag increment");
        for (int i=0; i<count; ++i) knots_[i].state += step.segment<15>(15*i);
    }
    correction_ = betweenCharts(pose(knots_.back().state),knots_.back().initial.state.pose);
    out.smooth_from_raw = correction_;
    last_planes_ = out.planes;
    if (count==kLag) retire(out,false);
    for (const auto& p:knots_.back().frame.raw) ++out.counts[p.sensor];
    out.solve_ms = std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    return out;
}

void FixedLag::retire(LagOutput& out, bool force) {
    const auto& oldest = knots_.front();
    if (frozen_count_==0) frozen_begin_ = oldest.begin;
    std::vector<MapPoint> support;
    const MapPoseCovariance pose_cov(oldest.state.covariance.topLeftCorner<6,6>());
    const Mat3 independent = Mat3::Identity()*std::pow(config_.map.range_sigma,2);
    for (const auto& ray:rays(oldest.frame,oldest.state,false)) {
        frozen_points_.push_back(ray.world);
        if (ray.bucket==4) support.push_back({ray.world,independent,pose_cov});
    }
    history_.insert(support);
    if (++frozen_count_==kFramesPerSubmap || force) {
        out.frozen.covariance = oldest.state.covariance;
        out.frozen.state = oldest.initial.state;
        out.frozen.state.pose = pose(oldest.state);
        out.frozen.state.velocity = oldest.state.velocity;
        out.frozen.state.gyro_bias = oldest.state.gyro_bias;
        out.frozen.state.accel_bias = oldest.state.accel_bias;
        out.angular_velocity = oldest.frame.imus.back().angular_velocity;
        out.frozen_begin = frozen_begin_;
        std::unordered_set<VoxelKey,VoxelHash> occupied;
        for (const auto& world:frozen_points_) {
            const Vec3 body = out.frozen.state.pose.inverseApply(world);
            if (occupied.insert(voxelKey(body,.10)).second) out.cloud.push_back(body);
        }
        // Adaptive keeps the global odometry gauge raw throughout. Geometry above
        // is still expressed at the smoothed physical sensor, not a world cloud.
        if (config_.duet.adaptive()) out.frozen = oldest.initial;
        frozen_points_.clear();
        frozen_count_ = 0;
    }
    knots_.pop_front();
}
}  // namespace zlio
