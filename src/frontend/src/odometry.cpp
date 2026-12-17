/**
 * @file odometry.cpp
 * @brief 编排启动、惯性传播、激光校正和地图提交。
 */
#include "zlio/odometry.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <stdexcept>

#include "preparation.hpp"
#include "zlio/state.hpp"
namespace zlio {
namespace {
/// 将倾角、速度与零偏不确定度搬到新误差图表，为位置和航向建立新规范先验。
Mat15 warmCovariance(const Estimate& previous, const Mat3& rotation, const Vec3& yaw_gradient,
                     const Config& config) {
    Mat15 retained = Mat15::Zero();
    retained.block<3, 3>(3, 3) = rotation - Vec3::UnitZ() * yaw_gradient.transpose();
    retained.block<3, 3>(6, 6) = rotation;
    retained.block<3, 3>(9, 9) = rotation;
    retained.block<3, 3>(12, 12) = rotation;
    Mat15 covariance = retained * previous.covariance * retained.transpose();
    const double gauge_variance = config.initialization.registration.initial_state_variance;
    covariance.topLeftCorner<3, 3>().diagonal().setConstant(gauge_variance);
    covariance(5, 5) += gauge_variance;
    return .5 * (covariance + covariance.transpose()).eval();
}
}  // namespace

/// 构造拥有独立职责的估计组件。
Odometry::Odometry(Config config, InputBufferLimits limits)
    : config_(normalizeConfig(std::move(config))),
      input_(config_, limits),
      initializer_(config_),
      filter_(config_.duet),
      duet_(config_.duet.joint() ? std::make_unique<DuetRuntime>(config_):nullptr),
      // Recovery accepts up to 0.5 s of acquisition and 0.5 s of delivery
      // lag. This retention does not lengthen the observation or IMU window.
      trajectory_history_(nanoseconds(std::max(config_.window.maximum_interval,
                                               config_.duet.adaptive() ? 1. : 0.))),
      sampler_(config_.sampling),
      observations_(std::make_unique<Preparation>(config_)),
      map_(config_.map),
      linearizer_(config_.association_threads),
      gravity_(0, 0, -config_.gravity) {
}
/// 释放估计会话及其工作区。
Odometry::~Odometry() = default;
/// 校验独立输出采样分辨率。
void Odometry::setOutputResolution(double resolution) {
    if (!std::isfinite(resolution) || resolution < 0 || (resolution > 0 && resolution < 1e-4))
        throw std::invalid_argument("output cloud resolution must be zero or at least 0.1 mm");
    observations_->setOutputResolution(resolution);
    output_resolution_ = resolution;
}
/// 建立新的 odom 规范，保留运动状态并从连续惯性历史恢复处理。
bool Odometry::resetWarm() {
    if (config_.duet.enabled) return false; // duet requires a cold reset, preserving no stale map.
    if (!initialized_ || !input_.imus().covers(filter_.state().time))
        return false;
    const Estimate previous = filter_.estimate();
    State state = previous.state;
    const Mat3 rotation = state.pose.rotation.toRotationMatrix();
    // 绕世界重力轴去掉航向，不改变 IMU 系中的重力方向；X 轴近竖直时使用 Y 轴。
    const bool use_x = rotation.col(0).head<2>().squaredNorm() > 1e-12;
    const Vec3 heading = rotation.col(use_x ? 0 : 1);
    const double yaw =
        use_x ? std::atan2(heading.y(), heading.x()) : std::atan2(-heading.x(), heading.y());
    const Vec3 yaw_gradient(-heading.z() * heading.x() / heading.head<2>().squaredNorm(),
                            -heading.z() * heading.y() / heading.head<2>().squaredNorm(), 1.);
    const Mat3 world_rotation = Eigen::AngleAxisd(-yaw, Vec3::UnitZ()).toRotationMatrix();
    state.pose.rotation =
        (Eigen::Quaterniond(Eigen::AngleAxisd(-yaw, Vec3::UnitZ())) * state.pose.rotation)
            .normalized();
    state.pose.position.setZero();
    state.velocity = world_rotation * state.velocity;
    JointFilter next_filter(config_.duet);
    next_filter.reset(state, warmCovariance(previous, world_rotation, yaw_gradient, config_));
    auto next = std::make_unique<Preparation>(config_);
    next->setOutputResolution(output_resolution_);
    // 先准备和校验替代状态，再清理旧地图；重置时刻仍保留真实 IMU 插值支撑。
    input_.restartTracking(state.time);
    linearizer_.beginUpdate(0);
    map_.clear();
    observations_ = std::move(next);
    trajectory_ = Trajectory();
    sampler_ = AdaptiveSampler(config_.sampling);
    filter_ = std::move(next_filter);
    initialization_time_ = state.time;
    return true;
}
/// 接收惯性测量并尝试推进启动会话。
void Odometry::addImu(const Imu& sample) {
    if (!input_.addImu(sample))
        return;
    if (!initialized_)
        tryInitialize();
}
/// 接收雷达回波并尝试推进启动会话。
void Odometry::addScan(Scan scan) {
    if(config_.duet.enabled && std::any_of(scan.begin(),scan.end(),[](const Point& p){return p.sensor>1;}))
        throw std::invalid_argument("duet sensor ID must be 0 or 1");
    if(!initialized_ && config_.duet.enabled)
        scan.erase(std::remove_if(scan.begin(),scan.end(),[](const Point& p){return p.sensor!=0;}),scan.end());
    input_.addScan(std::move(scan));
    if (!initialized_)
        tryInitialize();
}
// Probe only. Insufficient overlap or expired trajectory support keeps us on the
// primary. The fixed transforms here match Preparation::project exactly.
bool Odometry::secondaryConsistent(const Scan& probe) const {
    if (!initialized_ || probe.empty() || probe.back().time > filter_.state().time)
        return false;
    auto segment = trajectory_.begin();
    std::size_t inliers = 0;
    const Mat3 covariance = Mat3::Identity() * std::pow(config_.map.range_sigma, 2);
    for (const auto& p : probe) {
        const double range = p.position.norm();
        if (p.sensor != 1 || !std::isfinite(range) || range < config_.minimum_range ||
            range > config_.maximum_range)
            continue;
        while (segment != trajectory_.end() && segment->end().time < p.time) ++segment;
        if (segment == trajectory_.end() || segment->start().time > p.time) continue;
        const Vec3 body = config_.body_from_lidar.apply(
            config_.duet.primary_from_secondary.apply(p.position));
        const auto match = map_.match(segment->at(p.time).apply(body), covariance);
        if (match && std::abs(match->residual) <= .08) ++inliers;
    }
    return inliers >= 16 && 5 * inliers >= probe.size();
}

/// 返回已提交后验或启动边界的时间。
std::optional<Time> Odometry::posteriorWatermark() const {
    return initialized_ ? std::optional<Time>(filter_.state().time) : input_.startupBoundary();
}
/// 安装启动会话生成的导航估计与种子地图。
void Odometry::acceptInitialization(const InitializationResult& result, Time end) {
    if (result.map.empty())
        throw std::logic_error("initialization handover requires an accepted seed map");
    filter_.reset(result.estimate.state, result.estimate.covariance);
    gravity_ = result.gravity;
    map_.insert(result.map);
    if (config_.duet.smooth()) lag_seed_ = result.map;
    if(duet_) duet_->seed(result.map,end);
    initialized_ = true;
    initialization_time_ = end;
    input_.start(end);
}
/// 依次处理具有完整惯性覆盖的启动扫描。
void Odometry::tryInitialize() {
    while (auto packet = input_.takeStartup()) {
        const auto boundary = input_.startupBoundary();
        if (!boundary) {
            if (packet->end < input_.imus().samples().front().time)
                continue;
            input_.advanceStartup(packet->end);
            continue;
        }
        if (packet->end > *boundary) {
            const auto bundle = input_.startupImus(packet->end);
            auto& points = packet->points;
            points.erase(
                std::remove_if(points.begin(), points.end(),
                               [&](const Point& point) { return point.time <= *boundary; }),
                points.end());
            if (points.empty())
                continue;
            if (auto result = initializer_.add(points, packet->end, bundle)) {
                acceptInitialization(*result, packet->end);
                return;
            }
            input_.advanceStartup(packet->end);
        } else {
            input_.advanceStartup(*boundary);
        }
    }
}
/// 顺序积分惯性区间并保存对应的名义轨迹。
void Odometry::predictTo(Time time) {
    const auto& history = input_.imus();
    const auto& samples = history.samples();
    Imu left = history.at(filter_.state().time);
    auto next = std::upper_bound(samples.begin(), samples.end(), left.time,
                                 [](Time stamp, const Imu& sample) { return stamp < sample.time; });
    while (left.time < time) {
        const Imu right = next != samples.end() && next->time <= time ? *next++ : history.at(time);
        trajectory_.append(filter_.predict(left, right, gravity_, config_.noise));
        left = right;
    }
}
/// 处理一个观测端点并按融合状态提交后验。
FrameResult Odometry::process(Time end) {
    const auto started = std::chrono::steady_clock::now();
    const Time observation_begin = input_.consumed();
    predictTo(end);
    const Time begin =
        std::max({end - nanoseconds(config_.window.maximum_interval), initialization_time_,
                  input_.imus().minimumTime().value_or(initialization_time_)});
    const Vec6 curvature = trajectory_.curvature(input_.imus(), filter_.state(), begin);

    if(duet_) {
        auto output=duet_->process(input_.points(end),filter_,trajectory_,observation_begin,output_resolution_,curvature);
        input_.advance(end,output.next_interval);
        trajectory_.discardBefore(end-nanoseconds(config_.window.maximum_interval));
        FrameResult result;
        result.estimate=filter_.estimate(); result.angular_velocity=input_.imus().at(end).angular_velocity;
        result.begin=observation_begin;result.cloud=std::move(output.cloud);result.lidar_updated=output.accepted;
        result.matches=output.matches[0]+output.matches[1];result.duet_points=output.points;
        result.duet_matches=output.matches;result.duet_history=output.history;
        result.secondary_extrinsic=filter_.extrinsic();
        result.extrinsic_covariance=filter_.jointCovariance().bottomRightCorner<6,6>();
        result.processing_ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
        return result;
    }
    auto sampled = observations_->build(input_.points(end), filter_.state(), trajectory_,
                                        {initialization_time_, input_.consumed()}, sampler_, output_rays_);
    UpdateResult update;
    Linearization last_observation;
    State last_linearization;
    const Pose predicted_pose = filter_.state().pose;
    // 每个有界观测区间只融合一次，不用点数替代几何信息判断。
    {
        linearizer_.beginUpdate(sampled.update.size());
        update = filter_.update(
            [&](const State& state, const Mat15& covariance) {
                last_linearization = state;
                last_observation = linearizer_.linearize(sampled.update, map_, state, covariance);
                // 观测校正与时间采样使用同一份信息。
                return last_observation;
            },
            config_.maximum_iterations, config_.convergence_tolerance);
    }
    if (update.accepted) {
        Pose correction;
        correction.rotation = filter_.state().pose.rotation * predicted_pose.rotation.conjugate();
        correction.position =
            filter_.state().pose.position - correction.rotation * predicted_pose.position;

        trajectory_.correct(input_.consumed(), correction);
        observations_->commit(&correction);
    } else {
        observations_->commit(nullptr);
    }
    map_.insert(sampled.merge, filter_.estimate());
    double next_interval = config_.window.maximum_interval;
    if (last_observation.count > 0 && update.accepted) {
        const Mat15 chart = priorErrorJacobian(filter_.state(), last_linearization);
        const Mat6 info =
            (chart.transpose() * last_observation.information * chart).topLeftCorner<6, 6>();
        next_interval = observationInterval(filter_.state(), info, last_observation.count,
                                            curvature, config_.window);
    }
    FrameResult result;
    if (config_.duet.smooth()) {
        auto& packet = result.lag_packet.emplace();
        packet.begin = observation_begin;
        packet.endpoint = filter_.estimate();
        packet.seed = std::move(lag_seed_);
        auto& m = packet.measurements;
        m.end = end;
        const auto& history = input_.imus();
        m.imus.push_back(history.at(observation_begin));
        for (const auto& imu:history.samples())
            if (imu.time>observation_begin && imu.time<end) m.imus.push_back(imu);
        m.imus.push_back(history.at(end));
        const auto points = input_.points(end);
        for (const auto& w:points)
            if (w.point.time>observation_begin) ++result.duet_points[w.point.sensor];
        std::array<std::size_t,2> seen{};
        for (const auto& w:points) {
            auto p = w.point;
            if (p.time<=observation_begin) continue;
            const auto sensor = p.sensor;
            const auto n = result.duet_points[sensor];
            const auto budget = std::min<std::size_t>(config_.duet.profile != DualProfile::Legacy ? 256 : 128,n);
            const auto i = seen[sensor]++;
            if ((i+1)*budget/n == i*budget/n) continue;
            if (sensor) p.position = config_.duet.primary_from_secondary.apply(p.position);
            p.position = config_.body_from_lidar.apply(p.position);
            m.raw.push_back(p);
            ++packet.counts[sensor];
        }
        // The input scheduler retains a longer history for the shared sampler.
        next_interval = config_.window.minimum_interval;
        result.secondary_extrinsic = config_.duet.primary_from_secondary;
    }
    if (config_.duet.race()) {
        // Same 15D update and schedule as mapping, without a lag packet or a 21D solve.
        next_interval = config_.window.minimum_interval;
        for (const auto& w : input_.points(end))
            if (w.point.time > observation_begin) ++result.duet_points[w.point.sensor];
    }
    input_.advance(end, next_interval);
    trajectory_.discardBefore(end - trajectory_history_);
    result.estimate = filter_.estimate();
    result.angular_velocity = input_.imus().at(end).angular_velocity;
    result.begin = observation_begin;
    result.cloud = std::move(sampled.output);
    result.rays = std::move(sampled.rays);
    result.matches = last_observation.count;
    result.lidar_updated = update.accepted;
    result.processing_ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    return result;
}

/// 依次处理已到齐的观测时间片。
std::vector<FrameResult> Odometry::processAvailable(bool flush) {
    std::vector<FrameResult> results;
    if (initialized_)
        while (auto end = input_.nextEnd(flush))
            results.push_back(process(*end));
    return results;
}
}  // namespace zlio
