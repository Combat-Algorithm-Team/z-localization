#include "backend/startup_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "backend/math.hpp"
#include "backend/uwb_alignment.hpp"

namespace backend {
namespace {
double square(double x) { return x * x; }

// 已由 UWB 运动消除 π 歧义。所有人工关联须通过方向检查，且至少两个
// 结构相差 15° 以上。重复观测同一结构不能成倍增加先验信息。
std::optional<double> cadCorrection(const StartupAlignmentConfig& c, double yaw,
                                    double yaw_std) {
    if (c.cad_sigma_deg == 0. || c.cad_lines_deg.size() < 4)
        return std::nullopt;
    const double sigma = degreesToRadians(c.cad_sigma_deg);
    const double limit = std::min(degreesToRadians(15.), 3. * std::hypot(sigma, yaw_std));
    double sum = 0., low = limit, high = -limit;
    bool diverse = false;
    for (std::size_t i = 0; i < c.cad_lines_deg.size(); i += 2) {
        const double local = c.cad_lines_deg[i];
        const double delta = degreesToRadians(c.cad_lines_deg[i + 1] - local) - yaw;
        const double residual = .5 * std::atan2(std::sin(2. * delta), std::cos(2. * delta));
        if (!std::isfinite(residual) || std::abs(residual) > limit)
            return std::nullopt;
        low = std::min(low, residual);
        high = std::max(high, residual);
        sum += residual;
        if (std::abs(std::remainder(local - c.cad_lines_deg.front(), 180.)) >= 15.)
            diverse = true;
    }
    if (!diverse || high - low > 3. * std::sqrt(2.) * sigma)
        return std::nullopt;
    return sum / (c.cad_lines_deg.size() / 2);
}
}  // namespace

bool StartupAlignmentConfig::valid() const {
    const auto finite = [](double x) { return std::isfinite(x); };
    for (double x : {min_span, sigma_xy, max_rmse, max_e95, radius, control_tolerance})
        if (!finite(x) || x <= 0.)
            return false;
    return holdout >= 2 && min_pairs >= 5 && holdout <= min_pairs - 3 && finite(height) &&
           finite(yaw_deg) && finite(yaw_sigma_deg) && yaw_sigma_deg >= 0. &&
           finite(cad_sigma_deg) && cad_sigma_deg >= 0. && cad_lines_deg.size() % 2 == 0 &&
           std::all_of(cad_lines_deg.begin(), cad_lines_deg.end(), finite) &&
           (control_point.empty() || control_point.size() == 4) &&
           std::all_of(control_point.begin(), control_point.end(), finite);
}

StartupAlignmentResult solveStartupAlignment(const std::vector<StartupPair>& pairs,
                                             const StartupAlignmentConfig& c) {
    StartupAlignmentResult out;
    auto reject = [&](const char* reason) {
        out.reason = reason;
        return out;
    };
    if (!c.valid())
        return reject("invalid_config");
    if (pairs.size() < static_cast<std::size_t>(c.min_pairs))
        return reject("collecting");
    double last = -std::numeric_limits<double>::infinity();
    for (const auto& p : pairs) {
        if (!std::isfinite(p.stamp) || p.stamp <= last + 1.e-9 || !p.local.allFinite() ||
            !p.field.allFinite())
            return reject("invalid_pairs");
        last = p.stamp;
    }

    // 只复用平面鲁棒拟合算法，不建立持续 UWB 因子。保留至少 80% 训练样本。
    const auto train = pairs.size() - c.holdout;
    UwbAlignmentConfig cfg;
    cfg.use_z = false;
    cfg.max_pairs = static_cast<int>(train);
    cfg.min_pairs = static_cast<int>(train - train / 5);
    cfg.min_baseline = c.min_span;
    cfg.position_std_xy = c.sigma_xy;
    cfg.inlier_threshold = 3. * c.sigma_xy;
    cfg.max_rmse = c.max_rmse;
    UwbAlignmentBootstrapper fit(cfg);
    std::optional<UwbAlignmentEstimate> estimate;
    for (std::size_t i = 0; i < train; ++i) {
        const auto& p = pairs[i];
        estimate = fit.addPair(p.stamp, p.local, {p.field.x(), p.field.y(), 0.});
    }
    if (!estimate)
        return reject("no_consensus");
    const auto& e = *estimate;
    out.inliers = e.inliers;
    out.inlier_stamps = e.inlier_timestamps;
    out.fit_rmse = e.rmse;
    if (!e.observable)
        return reject("unobservable");

    // 将坐标原点移到内点质心，等方差条件下平移和偏航信息解耦。
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    Eigen::Vector2d field_center = Eigen::Vector2d::Zero();
    for (std::size_t i = 0; i < train; ++i) {
        const auto& p = pairs[i];
        if (std::binary_search(out.inlier_stamps.begin(), out.inlier_stamps.end(), p.stamp)) {
            center += p.local.head<2>();
            field_center += p.field;
        }
    }
    center /= e.inliers;
    field_center /= e.inliers;
    const double yaw = yawFromMatrix(e.T_map_odom);
    double yaw_info = 1. / square(e.yaw_std_rad);
    double correction = 0.;
    if (c.yaw_sigma_deg > 0.) {
        const double sigma = degreesToRadians(c.yaw_sigma_deg);
        const double delta = normalizeAngle(degreesToRadians(c.yaw_deg) - yaw);
        if (std::abs(delta) > 3. * std::hypot(sigma, e.yaw_std_rad))
            return reject("yaw_conflict");
        yaw_info += 1. / square(sigma);
        correction = delta / square(sigma) / yaw_info;
    } else if (auto delta = cadCorrection(c, yaw, e.yaw_std_rad)) {
        const double sigma = degreesToRadians(c.cad_sigma_deg);
        yaw_info += 1. / square(sigma);
        correction = *delta / square(sigma) / yaw_info;
        out.cad_used = true;
    }
    out.field_from_local = yawGuess(yaw + correction, {0., 0., c.height});
    const auto rotation = out.field_from_local.topLeftCorner<2, 2>();
    const Eigen::Vector2d translation = field_center - rotation * center;
    out.field_from_local.block<2, 1>(0, 3) = translation;
    double train_sse = 0., holdout_sse = 0.;
    for (std::size_t i = 0; i < pairs.size(); ++i) {
        const auto& p = pairs[i];
        const double r2 = (rotation * p.local.head<2>() + translation - p.field).squaredNorm();
        if (i >= train)
            holdout_sse += r2;
        else if (std::binary_search(out.inlier_stamps.begin(), out.inlier_stamps.end(), p.stamp))
            train_sse += r2;
    }
    out.fit_rmse = std::sqrt(train_sse / e.inliers);
    out.holdout_rmse = std::sqrt(holdout_sse / c.holdout);
    // 半径 D 处，二维位置协方差最大特征值为 σ²/n + D²σψ²。
    const double variance = std::max(square(c.sigma_xy), train_sse / (2. * e.inliers - 3.));
    out.field_center = field_center;
    out.center_variance = variance / e.inliers;
    out.yaw_variance = 1. / yaw_info;
    out.e95 = std::sqrt(5.991 * (out.center_variance + square(c.radius) * out.yaw_variance));
    if (!out.field_from_local.allFinite() || !std::isfinite(yaw_info) ||
        !(out.fit_rmse <= c.max_rmse))
        return reject("fit");
    if (!(out.holdout_rmse <= c.max_rmse))
        return reject("holdout");
    if (!(out.e95 <= c.max_e95))
        return reject("uncertainty");
    if (!c.control_point.empty()) {
        const auto& v = c.control_point;
        const Eigen::Vector2d error =
            rotation * Eigen::Vector2d(v[0], v[1]) + translation - Eigen::Vector2d(v[2], v[3]);
        if (!(error.norm() <= c.control_tolerance))
            return reject("control_point");
        out.control_verified = true;
    }
    out.accepted = true;
    out.reason = "accepted";
    return out;
}
}  // namespace backend
