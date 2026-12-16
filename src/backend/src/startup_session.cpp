// Only raw frontend predictions enter the time buffer. Keep the graph in its own
// gauge and commit one immutable left transform for all public map coordinates.
#include "backend/localization.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <sstream>

namespace backend {
namespace {
constexpr std::size_t kMaxPairs = 120;

Eigen::Vector3d transformPoint(const Eigen::Matrix4d& t, const Eigen::Vector3d& p) {
    return t.topLeftCorner<3, 3>() * p + t.topRightCorner<3, 1>();
}

StartupPair corrected(StartupPair sample, const std::vector<Keyframe>& frames) {
    auto next = std::upper_bound(frames.begin(), frames.end(), sample.stamp,
                                 [](double t, const Keyframe& k) { return t < k.timestamp; });
    const auto& ref = next == frames.begin() ? frames.front() : *std::prev(next);
    sample.local = transformPoint(ref.optimized_pose * ref.odom_pose.inverse(), sample.local);
    return sample;
}

double discrepancy(const Eigen::Matrix4d& transform, const StartupPair& sample) {
    return (transformPoint(transform, sample.local).head<2>() - sample.field).norm();
}
}  // namespace

struct Localization::StartupSession {
    StartupSession(std::uint64_t id, double rate) : epoch(id), fixes({true, false, rate}) {}
    const std::uint64_t epoch;
    std::mutex input;
    TimedPoseBuffer predictions;
    UwbObservationStream fixes;
    std::deque<UwbObservation> pending;
    double last_fix_stamp = 0.;
    // Only the single maintenance worker accesses the following fields.
    std::vector<StartupPair> raw;
    std::vector<StartupPair> anchors;
    StartupAlignmentResult result;
    int conflicts = 0;
    std::size_t rejected = 0, monitored = 0;
    double last_error = 0.;
    int last_loop = -1;
    bool suspect = false, retry = false;
};

void Localization::resetStartupLocked() {
    field_ = {};
    startup_report_.clear();
    adaptive_report_ = adaptiveRace() ? "mode=RACE" : "";
    resetContinuousLocked();
    std::shared_ptr<StartupSession> next;
    if (config_.adaptive.startup_uwb) {
        next = std::make_shared<StartupSession>(active_epoch_, config_.uwb.effective_rate_hz);
        startup_report_ = ";alignment=WAITING";
    } else {
        field_.transform = Eigen::Matrix4d::Identity();
    }
    std::atomic_store(&startup_, std::move(next));
}

// Discard every old pair and rebuild only by explicit request after a conflict.
bool Localization::requestRealignment() {
    const bool accepted = withOutputCommit([&] {
        if (!config_.adaptive.startup_uwb || !field_.suspect || reset_coordinator_.pending() ||
            frontend_status_ != FrontendStatus::Active || state_.status() != LocalizationStatus::Normal)
            return false;
        // This is a new field fit in the same odometry generation. Keep the
        // local reference leases and rollback history intact.
        field_ = {};
        startup_report_ = ";alignment=WAITING";
        std::atomic_store(&startup_, std::make_shared<StartupSession>(
            active_epoch_, config_.uwb.effective_rate_hz));
        invalidateFieldCoverageLocked();
        poses_.advanceRevision();
        return true;
    });
    if (accepted) publishState();
    return accepted;
}

void Localization::ingestStartupPrediction(double stamp, const Eigen::Matrix4d& pose,
                                             std::uint64_t epoch) {
    const auto s = std::atomic_load(&startup_);
    if (!s || s->epoch != epoch || !std::isfinite(stamp) || !pose.allFinite()) return;
    std::lock_guard<std::mutex> lock(s->input);
    auto& buffer = s->predictions;
    if (!buffer.empty() && stamp <= buffer.samples().back().first) return;
    buffer.append(stamp, pose, 10. + std::abs(config_.uwb.time_offset_seconds));
}

bool Localization::ingestStartupFix(double stamp, const Eigen::Vector3d& fix, std::uint64_t epoch) {
    const auto s = std::atomic_load(&startup_);
    if (!s || s->epoch != epoch || !(stamp > 0.)) return false;
    std::lock_guard<std::mutex> lock(s->input);
    if (!std::isfinite(stamp) || !fix.head<2>().allFinite() || stamp <= s->last_fix_stamp)
        return false;
    s->last_fix_stamp = stamp;
    // A transport may keep publishing one stale solution with fresh timestamps.
    if (s->fixes.latest() &&
        (s->fixes.latest()->position_uwb - fix).head<2>().norm() <= 1.e-6) return false;
    if (!s->fixes.ingest(stamp, fix)) return false;
    s->pending.push_back(*s->fixes.latest());
    if (s->pending.size() > kMaxPairs) s->pending.pop_front();
    return true;
}

void Localization::advanceStartup() {
    const auto s = std::atomic_load(&startup_);
    if (!s || s->suspect) return;
    std::vector<Keyframe> frames;
    std::uint64_t revision;
    int last_loop;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_epoch_ != s->epoch || trajectory_.empty() || reset_coordinator_.pending() ||
            state_.status() != LocalizationStatus::Normal) return;
        last_loop = last_accepted_loop_index_;
        if (last_loop == s->last_loop) {
            std::lock_guard<std::mutex> input(s->input);
            if (s->pending.empty() && !s->retry) return;
        }
        revision = trajectory_.revision();
        frames = trajectory_.snapshot();
    }
    frames.erase(std::remove_if(frames.begin(), frames.end(),
                                [&](const auto& k) { return k.epoch != s->epoch; }), frames.end());
    if (frames.empty()) return;

    const auto& cfg = config_.adaptive.alignment;
    const auto& u = config_.uwb;
    std::vector<StartupPair> fresh;
    {
        std::lock_guard<std::mutex> lock(s->input);
        const auto& history = s->predictions.samples();
        while (!s->pending.empty() && !history.empty()) {
            const auto fix = s->pending.front();
            const double stamp = fix.timestamp + u.time_offset_seconds;
            if (stamp > history.back().first) break;  // Wait for a right endpoint.
            s->pending.pop_front();
            const auto right = std::lower_bound(history.begin(), history.end(), stamp,
                [](const auto& sample, double t) { return sample.first < t; });
            // Never extrapolate across missing IMU predictions, even if a single
            // endpoint is close enough for the legacy nearest-neighbour fallback.
            if (right == history.end() ||
                (right->first != stamp &&
                 (right == history.begin() || right->first - stamp > u.odom_sync_tolerance ||
                  stamp - std::prev(right)->first > u.odom_sync_tolerance))) {
                ++s->rejected;
                continue;
            }
            const auto pose = s->predictions.poseAt(stamp, u.odom_sync_tolerance);
            if (!pose) { ++s->rejected; continue; }
            fresh.push_back({stamp, transformPoint(*pose, u.antenna_position_sensor),
                             transformPoint(u.T_map_uwb_fixed, fix.position_uwb).head<2>()});
        }
    }
    // Freeze all accepted samples in raw odom. A changed loop solution requires
    // reconstructing their graph coordinates from the same trajectory revision.
    if (!s->result.accepted) {
        s->raw.insert(s->raw.end(), fresh.begin(), fresh.end());
        if (s->raw.size() > kMaxPairs)
            s->raw.erase(s->raw.begin(), s->raw.end() - kMaxPairs);
        std::vector<StartupPair> pairs;
        for (auto p : s->raw) pairs.push_back(corrected(p, frames));
        auto result = solveStartupAlignment(pairs, cfg);
        if (result.accepted) {
            // Stage only. Recheck revision below before exposing the gauge.
            s->anchors.clear();
            for (const auto& p : s->raw)
                if (std::binary_search(result.inlier_stamps.begin(), result.inlier_stamps.end(),
                                       p.stamp))
                    s->anchors.push_back(p);
        }
        s->result = std::move(result);
    } else {
        const auto& transform = s->result.field_from_local;
        if (last_loop != s->last_loop && !s->anchors.empty()) {
            double sum = 0.;
            for (const auto& p : s->anchors) {
                const double e = discrepancy(transform, corrected(p, frames));
                sum += e * e;
            }
            if (std::sqrt(sum / s->anchors.size()) > cfg.max_rmse) s->suspect = true;
        }
        for (const auto& p : fresh) {
            ++s->monitored;
            s->last_error = discrepancy(transform, corrected(p, frames));
            s->conflicts = s->last_error > std::max(3. * cfg.sigma_xy, cfg.max_rmse)
                               ? s->conflicts + 1 : 0;
            if (s->conflicts >= config_.innovation.conflicts_before_suspect)
                s->suspect = true;
        }
    }
    const auto& r = s->result;
    std::ostringstream report;
    report << ";alignment=" << (s->suspect ? "SUSPECT" : r.accepted ? "ALIGNED" : "WAITING")
           << ";gate=" << r.reason << ";pairs=" << s->raw.size() << ";inliers=" << r.inliers
           << ";fit_m=" << r.fit_rmse << ";holdout_m=" << r.holdout_rmse << ";e95_m=" << r.e95
           << ";control_verified=" << r.control_verified << ";cad_used=" << r.cad_used
           << ";unpaired=" << s->rejected << ";monitor_count=" << s->monitored
           << ";monitor_m=" << s->last_error << ";conflicts=" << s->conflicts;
    bool changed = false;
    withOutputCommit([&] {
        if (s != std::atomic_load(&startup_) || s->epoch != active_epoch_) return;
        if (!field_.transform && (revision != trajectory_.revision() ||
            state_.status() != LocalizationStatus::Normal || reset_coordinator_.pending() ||
            frontend_status_ != FrontendStatus::Active)) {
            s->result.accepted = false;
            s->retry = true;
            return;
        }
        s->retry = false;
        s->last_loop = last_loop;
        startup_report_ = report.str();
        if (r.accepted && !field_.transform) {
            field_.transform = r.field_from_local;
            field_.center = r.field_center;
            field_.center_variance = r.center_variance;
            field_.yaw_variance = r.yaw_variance;
            changed = true;
        }
        if (s->suspect && !field_.suspect) {
            field_.suspect = true;
            changed = true;
        }
        if (changed) poses_.advanceRevision();
    });
    if (changed) publishState();
}
}  // namespace backend
