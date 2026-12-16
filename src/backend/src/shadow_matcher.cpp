/**
 * @file shadow_matcher.cpp
 * @brief 近期云与历史子图的只读对照。数值口径取自 2026-12-16 两包对照。
 */
#include "backend/shadow_matcher.hpp"

#include <algorithm>
#include <bitset>
#include <cmath>
#include <limits>

#include "backend/frame_history.hpp"
#include "backend/geometry.hpp"
#include "backend/knn.hpp"
#include "backend/quality.hpp"
#include "backend/sampling.hpp"

namespace backend {
namespace {
using Pose = Eigen::Matrix4d;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Selection = std::vector<const Keyframe*>;
constexpr double kWindow = .10;
constexpr std::size_t kSamples = 1800;

Vec xyz(const PointType& p) { return {p.x, p.y, p.z}; }

bool rigid(const Pose& pose) {
    const Mat r = pose.topLeftCorner<3, 3>();
    return pose.allFinite() && pose.row(3).isApprox(Pose::Identity().row(3), 1e-6) &&
           std::abs(r.determinant() - 1.) < 1e-5 &&
           (r.transpose() * r).isApprox(Mat::Identity(), 1e-5);
}

// 取等距样本，保证同一输入的重复运行与检索尝试使用完全相同的查询点。
Cloud::Ptr sample(const Cloud& cloud) {
    auto coarse = voxelize(cloud, .15);
    if (coarse->size() <= kSamples)
        return coarse;
    Cloud::Ptr out(new Cloud);
    out->reserve(kSamples);
    for (std::size_t i = 0; i < kSamples; ++i)
        out->push_back((*coarse)[i * coarse->size() / kSamples]);
    return out;
}

Selection neighbors(const std::vector<Keyframe>& frames, std::uint64_t epoch, double cutoff,
                    const Pose& predicted, const TrackingConfig& tracking) {
    Selection candidates;
    const Vec origin = predicted.topRightCorner<3, 1>();
    const auto distance = [&](const Keyframe* k) {
        return (k->optimized_pose.topRightCorner<3, 1>() - origin).squaredNorm();
    };
    for (const auto& k : frames)
        if (k.epoch == epoch && std::isfinite(k.timestamp) && k.timestamp <= cutoff &&
            k.index >= 0 && k.cloud.pointCount() && rigid(k.optimized_pose))
            candidates.push_back(&k);
    std::sort(candidates.begin(), candidates.end(), [&](const Keyframe* a, const Keyframe* b) {
        const double da = distance(a), db = distance(b);
        return da == db ? a->index < b->index : da < db;
    });
    const double radius = tracking.nearest_reference_radius;
    if (candidates.empty() || (radius > 0. && distance(candidates.front()) > radius * radius))
        return {};
    const Vec anchor = candidates.front()->optimized_pose.topRightCorner<3, 1>();
    if (tracking.target_radius > 0.)
        candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [&](const Keyframe* k) {
            return (k->optimized_pose.topRightCorner<3, 1>() - anchor).norm() > tracking.target_radius;
        }), candidates.end());
    return candidates;
}

// 每九个源点取一个。对已被 n 帧支撑的点，新增一票的收益为 1/(1+n)。
Selection byCoverage(const Selection& candidates, const Cloud& source, const Pose& predicted,
                     std::size_t count) {
    const auto probes = (source.size() + 8) / 9;
    std::vector<std::vector<std::size_t>> hits(candidates.size());
    for (std::size_t j = 0; j < candidates.size(); ++j) {
        auto points = candidates[j]->cloud.load();
        if (!points || points->empty())
            continue;
        PointKnnIndex tree;
        tree.setInputCloud(voxelize(*points, .25));
        const Pose pose = candidates[j]->optimized_pose.inverse() * predicted;
        tree.query(probes, 1, [&](std::size_t i) -> Vec {
            return pose.topLeftCorner<3, 3>() * xyz(source[i * 9]) + pose.topRightCorner<3, 1>();
        }, [&](std::size_t i, const Vec&, const std::size_t*, const float* d2, std::size_t) {
            if (d2[0] < .45 * .45)
                hits[j].push_back(i);
        });
    }
    Selection selected;
    std::vector<int> votes(probes);
    std::vector<bool> used(candidates.size());
    while (selected.size() < count) {
        double best = -1.;
        std::size_t index = 0;
        for (std::size_t j = 0; j < candidates.size(); ++j) {
            if (used[j])
                continue;
            double gain = 0.;
            for (auto i : hits[j])
                gain += 1. / (1 + votes[i]);
            if (gain > best) {
                best = gain;
                index = j;
            }
        }
        used[index] = true;
        selected.push_back(candidates[index]);
        for (auto i : hits[index])
            ++votes[i];
    }
    return selected;
}

struct Plane {
    Vec center, normal;
};

// 与普通回环的目标平面门限不同。近邻索引仅含合格面，避免被更近的离群点挡住。
struct Planes {
    std::vector<Plane> data;
    PointKnnIndex tree;

    void build(const Selection& selected, const Vec& origin) {
        Cloud target;
        for (const auto* k : selected) {
            auto cloud = k->cloud.load();
            if (!cloud)
                continue;
            Pose centered = k->optimized_pose;
            centered.topRightCorner<3, 1>() -= origin;
            target += *transformCloud(*cloud, centered);
        }
        target.is_dense = false;
        const auto points = voxelize(target, .12);
        if (points->size() < 8)
            return;
        Cloud::Ptr anchors(new Cloud);
        PointKnnIndex neighbors;
        neighbors.setInputCloud(points);
        neighbors.query(points->size(), 8, [&](std::size_t i) { return xyz((*points)[i]); },
            [&](std::size_t i, const Vec&, const std::size_t* ids, const float* d2, std::size_t n) {
                if (n != 8 || d2[7] >= .55 * .55)
                    return;
                Vec center = Vec::Zero();
                for (std::size_t j = 0; j < n; ++j)
                    center += xyz((*points)[ids[j]]);
                center /= n;
                Mat covariance = Mat::Zero();
                for (std::size_t j = 0; j < n; ++j) {
                    const Vec offset = xyz((*points)[ids[j]]) - center;
                    covariance.noalias() += offset * offset.transpose();
                }
                const Eigen::SelfAdjointEigenSolver<Mat> spectrum(covariance / n);
                const auto& e = spectrum.eigenvalues();
                if (spectrum.info() != Eigen::Success || e[0] >= .02 * .02 || e[1] <= .002 ||
                    e[1] <= .08 * e[2])
                    return;
                data.push_back({center, spectrum.eigenvectors().col(0)});
                anchors->push_back((*points)[i]);
            });
        tree.setInputCloud(anchors);
    }
};

// 以预测车体原点为线性化中心，在 G 系消去 z/roll/pitch，再以 5 m 缩放 yaw。
// gamma 的分母是全部查询点，遮挡和失配点不会从分母中剔除。
bool weakAxis(const Matrix6& h, ShadowScore& out) {
    constexpr int u[] = {0, 1, 5}, w[] = {2, 3, 4};
    Mat a, b, c;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            a(i, j) = h(u[i], u[j]);
            b(i, j) = h(u[i], w[j]);
            c(i, j) = h(w[i], w[j]);
        }
    }
    Eigen::SelfAdjointEigenSolver<Mat> eig(c);
    if (eig.info() != Eigen::Success)
        return false;
    Vec inv = Vec::Zero();
    for (int j = 0; j < 3; ++j)
        if (eig.eigenvalues()[j] > 1e-12 * eig.eigenvalues()[2])
            inv[j] = 1. / eig.eigenvalues()[j];
    const Mat basis = b * eig.eigenvectors();
    Mat schur = a - basis * inv.asDiagonal() * basis.transpose();
    schur.row(2) /= 5.;
    schur.col(2) /= 5.;
    eig.compute(schur);
    if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite())
        return false;
    out.gamma = std::max(0., eig.eigenvalues()[0]) / out.source_points;
    out.weak_ratio = out.gamma * out.source_points / std::max(1e-12, eig.eigenvalues()[2]);
    out.weak_direction = eig.eigenvectors().col(0);
    out.weak_yaw_rad = std::atan2(out.weak_direction.y(), out.weak_direction.x());
    return true;
}

struct NormalEquation {
    Matrix6 h = Matrix6::Zero();
    Vector6 rhs = Vector6::Zero();
    std::bitset<12> sectors;
    int count = 0;
    double squared = 0.;

    NormalEquation(const Planes& planes, const Cloud& source, const Pose& pose) {
        planes.tree.query(source.size(), 1, [&](std::size_t i) -> Vec {
            return pose.topLeftCorner<3, 3>() * xyz(source[i]) + pose.topRightCorner<3, 1>();
        }, [&](std::size_t i, const Vec& p, const std::size_t* ids, const float* d2, std::size_t) {
            if (d2[0] >= .25 * .25)
                return;
            const auto& plane = planes.data[ids[0]];
            const double residual = (p - plane.center).dot(plane.normal);
            if (!std::isfinite(residual) || std::abs(residual) >= .10)
                return;
            const double weight = std::min(1., .03 / std::max(1e-8, std::abs(residual)));
            Vector6 j;
            j << plane.normal, p.cross(plane.normal);
            h.noalias() += weight * j * j.transpose();
            rhs.noalias() -= weight * residual * j;
            ++count;
            squared += residual * residual;
            const double angle = std::atan2(source[i].y, source[i].x);
            sectors.set(std::clamp(int((angle + kPi) * 6. / kPi), 0, 11));
        });
    }
};

ShadowScore fit(const Selection& selected, const Cloud& source, const Pose& predicted,
                const AdaptiveConfig& cfg, const RegistrationConfig& reg) {
    ShadowScore out;
    out.source_points = int(source.size());
    for (const auto* k : selected)
        out.references.push_back(k->index);
    const Vec origin = predicted.topRightCorner<3, 1>();
    Planes planes;
    planes.build(selected, origin);
    Pose pose = predicted;
    pose.topRightCorner<3, 1>().setZero();
    bool converged = false;
    // 第 N 次更新后的对应、残差和谱重新计算，不能用第 N 次更新前的支撑验收。
    for (;;) {
        NormalEquation eq(planes, source, pose);
        out.measured = pose;
        out.measured.topRightCorner<3, 1>() += origin;
        out.translation = pose.topRightCorner<3, 1>().norm();
        out.rotation_deg = radiansToDegrees(rotationAngleFromMatrix(predicted.inverse() * out.measured));
        out.correspondences = eq.count;
        out.ratio = double(eq.count) / out.source_points;
        out.sectors = int(eq.sectors.count());
        out.rmse = eq.count ? std::sqrt(eq.squared / eq.count) : 0.;
        if (eq.count < std::max(80, reg.min_correspondences)) {
            out.reason = "few_correspondences";
            return out;
        }
        const auto analysis = analyzePoseHessian(eq.h, reg.degeneracy_condition_threshold);
        out.rank = analysis.rank;
        if (!analysis.valid || analysis.rank < 6 || converged || out.iterations >= cfg.shadow_iterations) {
            const bool spectrum_ok = weakAxis(eq.h, out);
            if (!analysis.valid || !spectrum_ok || analysis.rank < 6)
                out.reason = "rank_deficient";
            else if (out.gamma < cfg.shadow_min_gamma)
                out.reason = "weak_horizontal";
            else if (out.ratio < cfg.shadow_support)
                out.reason = "low_support";
            else if (out.sectors < std::max(6, reg.min_coverage_sectors))
                out.reason = "poor_coverage";
            else if (out.rmse > std::min(.05, reg.max_rmse > 0. ? reg.max_rmse : .05))
                out.reason = "residual";
            else if (!converged)
                out.reason = "not_converged";
            else if (out.translation > cfg.translation_p95 || out.rotation_deg > cfg.rotation_p95_deg)
                out.reason = "large_correction";
            else
                out.valid = true;
            return out;
        }
        Vector6 delta;
        if (!solveObservablePoseSystem(analysis, eq.rhs, &delta) || !delta.allFinite()) {
            out.reason = "solve_failed";
            return out;
        }
        Pose step = Pose::Identity();
        const auto axis = delta.tail<3>();
        if (axis.norm() > 1e-12)
            step.topLeftCorner<3, 3>() = Eigen::AngleAxisd(axis.norm(), axis.normalized()).toRotationMatrix();
        step.topRightCorner<3, 1>() = delta.head<3>();
        pose = step * pose;
        ++out.iterations;
        converged = delta.norm() < 1e-4;
    }
}
}  // namespace

ShadowMatcher::ShadowMatcher(const Config& config)
    : adaptive_(config.adaptive), tracking_(config.tracking),
      registration_(config.relocalization.point_to_plane_config) {}

void ShadowMatcher::reset() {
    evidence_.clear();
    last_query_ = -1.;
}

ShadowScore ShadowMatcher::score(const std::vector<FrontendFrame>& recent,
                                const std::vector<Keyframe>& history, const Pose& predicted) {
    ShadowScore out;
    const auto reject = [&](const char* reason) {
        evidence_.clear();
        out.reason = reason;
        return out;
    };
    if (recent.empty())
        return reject("no_query");
    const auto& query = recent.back();
    if (query.epoch != epoch_) {
        reset();
        epoch_ = query.epoch;
    }
    if (!rigid(predicted) || !std::isfinite(query.timestamp) || query.timestamp < 0.)
        return reject("invalid_query");
    if (query.timestamp <= last_query_)
        return reject("out_of_order");
    last_query_ = query.timestamp;
    double previous = -1.;
    for (const auto& f : recent) {
        if (f.epoch != epoch_ || !std::isfinite(f.timestamp) || f.timestamp <= previous ||
            !rigid(f.odom_pose) || !f.cloud_local || f.cloud_local->empty())
            return reject("invalid_window");
        previous = f.timestamp;
    }
    SourceAccumulationConfig window;
    window.max_time = kWindow;
    window.max_frames = int(recent.size());
    const auto assembled = accumulateSource(query, recent, window);
    assembled.cloud->is_dense = false;
    auto source = sample(*assembled.cloud);
    out.source_frames = assembled.frame_count;
    out.source_points = int(source->size());
    if (out.source_points < std::max(80, registration_.min_correspondences))
        return reject("few_source_points");
    // 隔离从末帧源戳计，另排除紧贴 100 ms 窗口边界、与最早源帧同戳的子图。
    const double start = query.timestamp - assembled.span_seconds;
    const double cutoff = std::min(query.timestamp - adaptive_.isolation_seconds,
                                   std::nextafter(start, -std::numeric_limits<double>::infinity()));
    const auto candidates = neighbors(history, epoch_, cutoff, predicted, tracking_);
    if (candidates.empty())
        return reject("no_reference");
    const auto count = std::min(candidates.size(), std::size_t(std::max(1, adaptive_.shadow_frames)));
    const Selection nearest(candidates.begin(), candidates.begin() + count);
    out = fit(nearest, *source, predicted, adaptive_, registration_);
    const double nearest_ratio = out.ratio;
    if (candidates.size() > count &&
        (out.ratio < adaptive_.shadow_support || out.reason == "few_correspondences" ||
         out.reason == "poor_coverage" || out.reason == "weak_horizontal" ||
         out.reason == "rank_deficient")) {
        const auto selected = byCoverage(candidates, *source, predicted, count);
        if (!std::is_permutation(selected.begin(), selected.end(), nearest.begin()))
            out = fit(selected, *source, predicted, adaptive_, registration_);
        out.coverage_fallback = true;
    }
    out.nearest_ratio = nearest_ratio;
    out.candidates = int(candidates.size());
    out.source_frames = assembled.frame_count;
    if (!out.valid) {
        evidence_.clear();
        return out;
    }

    // 每个证据窗口不共享查询帧。比较同一车体位置上的残差，避免在离原点较远时
    // 把很小的航向改变误读成很大的平移差。必须与窗口内所有支持解保持一致。
    if (!evidence_.empty() && query.timestamp - evidence_.back().stamp > adaptive_.query_timeout)
        evidence_.clear();
    const Pose correction = out.measured * predicted.inverse();
    for (const auto& prior : evidence_) {
        const Pose difference = (prior.correction * predicted).inverse() * out.measured;
        if (difference.topRightCorner<3, 1>().norm() > adaptive_.translation_p95 ||
            radiansToDegrees(rotationAngleFromMatrix(difference)) > adaptive_.rotation_p95_deg)
            return reject("inconsistent");
    }
    if (!evidence_.empty() && start <= evidence_.back().stamp) {
        out.confirmations = int(evidence_.size());
        out.reason = "overlapping_window";
        return out;
    }
    evidence_.push_back({query.timestamp, correction});
    const auto required = std::size_t(std::max(2, adaptive_.shadow_confirmations));
    while (evidence_.size() > required)
        evidence_.pop_front();
    out.confirmations = int(evidence_.size());
    out.accepted = evidence_.size() == required;
    out.reason = out.accepted ? "accepted" : "confirming";
    return out;
}
}  // namespace backend
