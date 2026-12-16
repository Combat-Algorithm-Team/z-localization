// Adaptive handover. The maintenance thread owns candidate maps. Never reuse a
// source in the candidate it validates or feed shadow measurements to mapping.
#include <algorithm>
#include <cmath>
#include <chrono>
#include <deque>
#include <iomanip>
#include <limits>
#include <optional>
#include "backend/reference_index.hpp"
#include "backend/shadow_matcher.hpp"
#include <sstream>
#include <unordered_map>

#include "backend/localization.hpp"
#include "backend/logger.hpp"
#include "backend/math.hpp"

namespace backend {
namespace {
using V = Eigen::Vector3d;
struct Cell {
    int x, y, z;
    bool operator==(const Cell& b) const { return x == b.x && y == b.y && z == b.z; }
};
struct Hash {
    std::size_t operator()(Cell p) const {
        return p.x * 73856093u ^ p.y * 19349663u ^ p.z * 83492791u;
    }
};
struct Evidence {
    int first = -1, confirmed = -1;
};
struct Coverage {
    double distance = 0., novelty = 1., repeat = 0.;
    int regions = 0;
    std::vector<bool> visited;
    std::unordered_map<Cell, Evidence, Hash> cells;
};
std::optional<Cell> cell(const PointType& p, const Keyframe& k, double resolution) {
    const V v = (k.optimized_pose.block<3, 3>(0, 0) * p.getVector3fMap().cast<double>() +
                 k.optimized_pose.block<3, 1>(0, 3)) /
                resolution;
    if (!v.allFinite() || v.cwiseAbs().maxCoeff() >= std::numeric_limits<int>::max())
        return std::nullopt;
    return Cell{int(std::floor(v.x())), int(std::floor(v.y())), int(std::floor(v.z()))};
}
// Recompute only viewpoint positions after a loop, without loading any point cloud.
std::vector<bool> visitedRegions(const std::vector<Keyframe>& frames, const AdaptiveConfig& c,
                                 const Eigen::Matrix4d& field_from_graph) {
    if (c.regions.empty()) return {};
    std::vector<Eigen::Vector2d> xy;
    xy.reserve(frames.size());
    for (const auto& k : frames)
        xy.push_back((field_from_graph * k.optimized_pose).block<2, 1>(0, 3));
    std::vector<bool> passed(c.regions.size() / 3, false);
    for (std::size_t j = 0; j < passed.size(); ++j) {
        Eigen::Vector2d center(c.regions[3 * j], c.regions[3 * j + 1]);
        std::optional<std::size_t> first;
        for (std::size_t i = 0; i < xy.size(); ++i) {
            if ((center - xy[i]).norm() > c.regions[3 * j + 2])
                continue;
            if (!first)
                first = i;
            if (frames[i].timestamp - frames[*first].timestamp >= 5. &&
                (xy[i] - xy[*first]).norm() >= 1.) {
                passed[j] = true;
                break;
            }
        }
    }
    return passed;
}
// Re-evaluate from the same optimized snapshot after loop closures. Each voxel
// receives at most one vote per view, regardless of beam count or LiDAR id.
Coverage coverage(const std::vector<Keyframe>& frames, const AdaptiveConfig& c,
                  const Eigen::Matrix4d& field_from_graph) {
    Coverage out;
    std::vector<double> path;
    std::vector<Eigen::Vector2d> xy;
    for (const auto& k : frames) {
        const Eigen::Vector2d p = (field_from_graph * k.optimized_pose).block<2, 1>(0, 3);
        if (!xy.empty())
            out.distance += (p - xy.back()).norm();
        xy.push_back(p);
        path.push_back(out.distance);
        auto cloud = k.cloud.load();
        if (!cloud)
            continue;
        const int index = static_cast<int>(xy.size()) - 1;
        for (const auto& point : *cloud) {
            const auto key = cell(point, k, c.voxel);
            if (!key) continue;
            auto& e = out.cells[*key];
            if (e.first < 0)
                e.first = index;
            if (e.confirmed < 0 && k.timestamp - frames[e.first].timestamp >= 5. &&
                (p - xy[e.first]).norm() >= 1.)
                e.confirmed = index;
        }
    }
    out.visited = visitedRegions(frames, c, field_from_graph);
    out.regions = static_cast<int>(std::count(out.visited.begin(), out.visited.end(), true));
    int changed = 0, stable = 0;
    for (const auto& item : out.cells)
        if (item.second.confirmed >= 0) {
            ++stable;
            if (out.distance - path[item.second.confirmed] <= c.minimum_distance)
                ++changed;
        }
    out.repeat = double(stable) / std::max<std::size_t>(1, out.cells.size());
    out.novelty = double(changed) / std::max(1, stable);
    return out;
}
double p95(std::vector<double> values) {
    if (values.empty())
        return 1.e6;
    std::sort(values.begin(), values.end());
    return values[static_cast<std::size_t>(std::ceil(.95 * values.size())) - 1];
}
}  // namespace

struct Localization::AdaptiveSession {
    double processed = -1., cutoff = 0., distance = 0., verify_start = 0.;
    int attempts = 0, version = 0;
    bool verifying = false;
    Eigen::Matrix4d last = Eigen::Matrix4d::Identity();
    std::vector<double> shifts, angles;
    std::uint64_t epoch = 0;
    double repeat = 0., novelty = 1.;
    int regions = 0;
};
std::string Localization::adaptiveReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool verified = config_.adaptive.policy == "legacy_auto" ?
        adaptiveRace() : coverage_verified_ && tracking_healthy_;
    const bool global_ready = verified && config_.adaptive.startup_uwb &&
        !config_.adaptive.regions.empty() && field_.transform && !field_.suspect &&
        state_.status() == LocalizationStatus::Normal && frontend_status_ == FrontendStatus::Active &&
        !reset_coordinator_.pending();
    return (adaptive_report_.empty() ? "mode=MAPPING" : adaptive_report_) +
           (config_.adaptive.startup_uwb ? startup_report_ : ";alignment=OFF") +
           (global_ready ? ";global_ready=true" : ";global_ready=false");
}
void Localization::advanceAdaptive() {
    const auto& c = config_.adaptive;
    if (c.enabled && c.policy != "legacy_auto") {
        advanceContinuous();
        return;
    }
    if (!c.enabled || adaptiveRace())
        return;
    Eigen::Matrix4d field;
    Keyframe now;
    std::vector<Keyframe> frames;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (trajectory_.empty() || state_.status() != LocalizationStatus::Normal ||
            reset_coordinator_.pending() || frontend_status_ != FrontendStatus::Active)
            return;
        if (!field_.transform || field_.suspect) return;
        field = *field_.transform;
        now = trajectory_.latest();
        if (now.epoch != active_epoch_)
            return;
        if (!adaptive_ || adaptive_->epoch != now.epoch) {
            adaptive_ = std::make_shared<AdaptiveSession>();
            adaptive_->epoch = now.epoch;
        }
        if (now.timestamp <= adaptive_->processed)
            return;
        adaptive_->processed = now.timestamp;
        if (!adaptive_->verifying)
            frames = trajectory_.snapshot();
    }
    auto& a = *adaptive_;
    bool activate = false;
    if (!a.verifying) {
        if (frames.size() >= static_cast<std::size_t>(c.min_frames)) {
            auto m = coverage(frames, c, field);
            a.repeat = m.repeat;
            a.novelty = m.novelty;
            a.regions = m.regions;
            if (a.repeat >= c.min_revisit && a.novelty <= c.max_novelty &&
                m.distance >= c.minimum_distance && a.regions == int(c.regions.size() / 3)) {
                prior_map_.clear();
                target_cache_.clear();
                for (const auto& k : frames) {
                    FrontendFrame f;
                    f.timestamp = k.timestamp;
                    f.epoch = k.epoch;
                    f.odom_pose = k.optimized_pose;
                    const auto cloud = k.cloud.load();
                    if (!cloud)
                        continue;
                    for (const auto& point : *cloud)
                        if (auto key = cell(point, k, c.voxel);
                            key && m.cells.at(*key).confirmed >= 0)
                            f.cloud_local->push_back(point);
                    if (f.cloud_local->size() >= 50)
                        prior_map_.add(f);
                }
                if (prior_map_.size() >= static_cast<std::size_t>(c.min_frames)) {
                    a.verifying = true;
                    a.cutoff = now.timestamp;
                    a.last = now.optimized_pose;
                    ++a.version;
                    a.distance = 0.;
                    a.verify_start = 0.;
                    a.attempts = 0;
                    a.shifts.clear();
                    a.angles.clear();
                }
            }
        }
    } else if (now.timestamp > a.cutoff) {
        // Disjoint retired submaps from the existing fixed-lag worker. No
        // overlapping history from the frozen map is supplied to the matcher.
        GlobalObservationWork w;
        w.runtime = now;
        w.predicted_map_pose = now.optimized_pose;
        w.prior_input.configured = true;
        auto& ref = w.source_snapshot.reference;
        ref.timestamp = now.timestamp;
        ref.epoch = now.epoch;
        ref.odom_pose = now.odom_pose;
        const auto geometry = now.cloud.load();
        if (!geometry || geometry->empty()) {
            a.verifying = false;
            return;
        }
        ref.cloud_local.reset(new Cloud(*geometry));
        w.source_snapshot.causal_history = {ref};
        tracking_.prepare(w);
        const auto measurement = tracking_.compute(w);
        const auto& quality = measurement.registration.quality;
        if (!a.attempts)
            a.verify_start = now.timestamp;
        ++a.attempts;
        const auto motion =
            (now.optimized_pose.block<2, 1>(0, 3) - a.last.block<2, 1>(0, 3)).norm();
        a.distance += motion;
        a.last = now.optimized_pose;
        const bool valid =
            measurement.evidence.disposition == ObservationDisposition::Measurement &&
            quality.observable && quality.correspondences_ok && quality.residual_ok &&
            quality.coverage_sectors >= 6;
        if (valid) {
            a.shifts.push_back(measurement.predicted_translation_delta);
            a.angles.push_back(measurement.predicted_rotation_delta_rad * 180. / M_PI);
        }
        const double dt = now.timestamp - a.verify_start;
        if ((dt >= c.verify_seconds && a.attempts >= 3 && a.distance >= c.verify_distance) ||
            dt > 3. * c.verify_seconds) {
            activate = valid && a.distance >= c.verify_distance && a.attempts >= 3 &&
                       double(a.shifts.size()) / a.attempts >= c.min_success &&
                       p95(a.shifts) <= c.translation_p95 && p95(a.angles) <= c.rotation_p95_deg &&
                       a.shifts.back() <= c.translation_p95 &&
                       a.angles.back() <= c.rotation_p95_deg;
            a.verifying = false;
        }
    }
    std::ostringstream msg;
    msg << "stamp=" << now.timestamp << ";version=" << a.version << ";cutoff=" << a.cutoff
        << ";revisit=" << a.repeat << ";novelty=" << a.novelty << ";regions=" << a.regions
        << ";attempts=" << a.attempts << ";accepted=" << a.shifts.size() << ";meters=" << a.distance
        << ";p95_m=" << p95(a.shifts) << ";p95_deg=" << p95(a.angles);
    withOutputCommit([&] {
        if (!field_.transform || field_.suspect || active_epoch_ != now.epoch || state_.status() != LocalizationStatus::Normal ||
            reset_coordinator_.pending() || frontend_status_ != FrontendStatus::Active ||
            trajectory_.empty() || trajectory_.latest().index != now.index) {
            a.verifying = false;
            return;
        }
        if (activate) {
            // Same odom gauge, graph and single TF writer throughout the handover.
            // Deliberately do not commit the shadow pose as an extra factor.
            rebuildMapDescriptors(descriptor_, prior_map_.snapshot());
            config_.loop.enabled = false;
            config_.prior_map_enabled = true;
            config_.keyframes.max_interval = .15;
            config_.keyframes.min_interval = 0.;
            last_lidar_observation_runtime_index_ = now.index;
            frames_.beginRecovery();
            adaptive_race_.store(true);
        }
        adaptive_report_ = std::string("mode=") +
                           (activate      ? "RACE"
                            : a.verifying ? "VERIFYING"
                                          : "MAPPING") +
                           ";" + msg.str();
        BACKEND_INFO_STREAM("adaptive " << adaptive_report_);
    });
}
}  // namespace backend

// Continuous mode owns no graph factors or TF writers. Only the maintenance
// callback mutates index, matcher and verification evidence. On a reset the
// shared session is replaced, so an outstanding calculation cannot commit.
namespace backend {
struct Localization::ContinuousSession {
    explicit ContinuousSession(const Config& cfg)
        : matcher(cfg), visited(cfg.adaptive.regions.size()/3, false),
          checked(visited.size(), false) {}
    // Guarded by Localization::mutex_.
    std::deque<FrontendFrame> input;
    std::deque<Keyframe> recent;
    std::uint64_t score_id = 0;
    std::int64_t score_rx = 0;
    std::uint64_t dropped = 0, received_revision = 0;
    std::int64_t received_ns = 0;
    Timestamp arrival;
    bool rollback = false, can_rollback = false;
    std::uint64_t field_generation = 0, checked_generation = 0;

    ReferenceIndex index;
    ReferenceIndex::Snapshot reference;
    ShadowMatcher matcher;
    ShadowScore score;
    std::vector<bool> visited, checked;
    // A holdout stays valid across unrelated loop closures only when its
    // own anchor still projects into the same required region.
    struct Check {
        int anchor = -1;
        Eigen::Vector4d point = Eigen::Vector4d::Zero();
    };
    std::vector<Check> checks = std::vector<Check>(checked.size());
    std::vector<double> shifts, angles;
    double last_score = -1.e30, last_build = -1.e30, last_stats = -1.e30;
    double repeat = 0., novelty = 1., distance = 0., verify_start = 0.;
    double score_ms = 0., build_ms = 0., stats_ms = 0.;
    int failures = 0, attempts = 0, loop = -1;
    int unconfirmed = 0;
    bool verifying = false, expired = false, had_field = false;
    Eigen::Matrix4d last_pose = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d reference_from_odom = Eigen::Matrix4d::Identity();

    void clearVerification() {
        verifying = false;
        unconfirmed = attempts = failures = 0;
        shifts.clear();
        angles.clear();
        distance = 0.;
        std::fill(checked.begin(), checked.end(), false);
        matcher.reset();
    }
};

void Localization::invalidateFieldCoverageLocked() {
    if (!continuous_) return;
    ++continuous_->field_generation;
    coverage_verified_ = tracking_healthy_ = false;
    read_only_.store(false);
    adaptive_report_ = "mode=MAPPING;tracking=UNAVAILABLE;coverage=UNKNOWN;"
                       "write_policy=CONTINUOUS;reason=field_reset";
}

void Localization::resetContinuousLocked() {
    continuous_.reset();
    read_only_.store(false);
    coverage_verified_ = tracking_healthy_ = false;
    const auto& c = config_.adaptive;
    if (c.enabled && c.policy != "legacy_auto") {
        continuous_ = std::make_shared<ContinuousSession>(config_);
        adaptive_report_ = "mode=MAPPING;tracking=UNAVAILABLE;coverage=UNKNOWN;"
                           "write_policy=CONTINUOUS;reason=waiting_for_submap";
    }
}

// Updated at the graph commit, independently of the history maintenance rate.
// A recent frame never becomes a scoring target just because it was nearby.
void Localization::refreshRecentLocked() {
    if (!continuous_ || trajectory_.empty()) return;
    auto& recent = continuous_->recent;
    const auto k = trajectory_.latest();
    if (k.epoch != active_epoch_) return;
    if (recent.empty() || recent.back().index != k.index) recent.push_back(k);
    while (recent.size() > static_cast<std::size_t>(config_.adaptive.recent_count))
        recent.pop_front();
    for (auto& view : recent) trajectory_.get(view.index, &view);
}

bool Localization::ingestRecent(const FrontendFrame& f, std::int64_t received_ns) {
    if (!config_.adaptive.shadow_enabled || !std::isfinite(f.timestamp) || f.timestamp < 0. ||
        !f.odom_pose.allFinite() || !f.cloud_local || f.cloud_local->empty()) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!continuous_ || active_epoch_ != f.epoch || reset_coordinator_.pending() ||
        frontend_status_ != FrontendStatus::Active || state_.status() != LocalizationStatus::Normal)
        return false;
    auto& s = *continuous_;
    auto& q = s.input;
    if (!q.empty() && f.timestamp <= q.back().timestamp) return false;
    // Keep a bounded time window. Normally expired points are not queue drops.
    while (!q.empty() && f.timestamp - q.front().timestamp > .10) q.pop_front();
    if (q.size() == 32) {
        q.pop_front();
        ++s.dropped;
    }
    q.push_back(f);
    s.received_ns = received_ns;
    s.arrival = clock_.nowSteadyTimestamp();
    s.received_revision = trajectory_.revision();
    return true;
}

bool Localization::requestReferenceRollback() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!continuous_ || !continuous_->can_rollback || continuous_->rollback ||
        reset_coordinator_.pending() || frontend_status_ != FrontendStatus::Active)
        return false;
    continuous_->rollback = true;
    return true;
}

namespace {
using Timer = std::chrono::steady_clock;
double elapsedMs(Timer::time_point begin) {
    return std::chrono::duration<double, std::milli>(Timer::now() - begin).count();
}
bool all(const std::vector<bool>& flags) {
    return !flags.empty() && std::all_of(flags.begin(), flags.end(), [](bool f){return f;});
}
bool covers(const AdaptiveConfig& c, std::size_t i, const Eigen::Vector2d& point) {
    return (point - Eigen::Vector2d(c.regions[3*i], c.regions[3*i+1])).norm() <= c.regions[3*i+2];
}
}

void Localization::advanceContinuous() {
    const auto& c = config_.adaptive;
    std::shared_ptr<ContinuousSession> session;
    std::vector<Keyframe> frames;
    std::vector<FrontendFrame> query;
    Eigen::Matrix4d field = Eigen::Matrix4d::Identity(), correction;
    bool aligned, frozen, rollback, do_stats, build, stale, score;
    std::uint64_t revision, epoch, field_generation;
    int anchor;
    Eigen::Matrix4d anchor_from_odom;
    std::int64_t rx;
    int loop;
    double stamp;
    std::size_t recent_count;
    double recent_distance = -1.;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        session = continuous_;
        if (!session || trajectory_.empty() || reset_coordinator_.pending() ||
            frontend_status_ != FrontendStatus::Active || state_.status() != LocalizationStatus::Normal)
            return;
        auto& s = *session;
        const auto last = trajectory_.latest();
        if (last.epoch != active_epoch_) return;
        epoch = active_epoch_;
        anchor = last.index;
        anchor_from_odom = last.odom_pose.inverse();
        field_generation = s.field_generation;
        revision = trajectory_.revision();
        loop = last_accepted_loop_index_;
        correction = poses_.transform();
        aligned = field_.transform.has_value() && !field_.suspect;
        if (aligned) field = *field_.transform;
        frozen = readOnly();
        const bool available = !s.input.empty();
        rx = s.received_ns;
        recent_count = s.recent.size();
        if (available) {
            const Eigen::Vector3d query_position =
                (correction * s.input.back().odom_pose).block<3, 1>(0, 3);
            for (const auto& k : s.recent) {
                const double d = (query_position - k.optimized_pose.block<3, 1>(0, 3)).norm();
                if (recent_distance < 0. || d < recent_distance) recent_distance = d;
            }
        }
        stale = available && (clock_.nowSteadyTimestamp() - s.arrival > c.query_timeout ||
                               last.timestamp - s.input.back().timestamp > c.query_timeout);
        stamp = available && !stale ? s.input.back().timestamp : last.timestamp;
        rollback = s.rollback;
        score = available && !stale && stamp - s.last_score >= c.score_period &&
                s.received_revision == revision && stamp >= last.timestamp;
        if (score) query.assign(s.input.begin(), s.input.end());
        do_stats = last.timestamp - s.last_stats >= c.statistics_period ||
                   (aligned && !s.had_field && !s.visited.empty());
        const bool recheck = loop != s.loop && !s.visited.empty() && aligned;
        build = c.shadow_enabled && !frozen && !s.verifying && score &&
                (!s.reference || stamp - s.last_build >= c.rebuild_period);
        if (!score && !do_stats && !rollback && (s.expired || !stale) &&
            s.had_field == aligned && loop == s.loop && field_generation == s.checked_generation) return;
        if (do_stats || build || rollback || recheck)
            frames = trajectory_.snapshot();
    }
    auto& s = *session;
    // A pinned verification uses its own fixed correction and reference. A
    // loop in the live graph must not start the holdout over every few seconds.
    const bool field_change = aligned != s.had_field || field_generation != s.checked_generation;
    s.checked_generation = field_generation;
    const bool new_loop = s.loop != loop;
    s.loop = loop;
    s.had_field = aligned;
    if (field_change || rollback || stale) {
        if (field_change || rollback) std::fill(s.visited.begin(), s.visited.end(), false);
        frozen = false;
        s.clearVerification();
        s.score = {};
    } else if (new_loop && !s.verifying) {
        for (std::size_t i = 0; i < s.checked.size(); ++i) {
            if (!s.checked[i]) continue;
            const auto& check = s.checks[i];
            auto it = std::lower_bound(frames.begin(), frames.end(), check.anchor,
                [](const Keyframe& k, int id){ return k.index < id; });
            s.checked[i] = it != frames.end() && it->index == check.anchor && it->epoch == epoch &&
                covers(c, i, (field * it->optimized_pose * check.point).head<2>());
        }
        s.last_build = -1.e30;
    }
    bool rolled_back = false;
    if (rollback) {
        auto old = s.index.rollback();
        if (old) {
            s.reference = old;
            rolled_back = true;
            build = score;
            s.last_build = -1.e30;
        }
    }
    if (!frames.empty()) {
        frames.erase(std::remove_if(frames.begin(), frames.end(),
            [epoch](const Keyframe& k){return k.epoch != epoch;}), frames.end());
    }
    if (new_loop && aligned && !s.visited.empty() && !frames.empty()) {
        // A loop can invalidate either of the two visits. Do not wait for
        // the next full-cloud statistics pass before revoking that evidence.
        s.visited = visitedRegions(frames, c, field);
        if (!all(s.visited) && s.verifying) s.clearVerification();
        for (std::size_t i = 0; i < s.visited.size(); ++i)
            if (!s.visited[i]) s.checked[i] = false;
    }
    if (do_stats && !frames.empty()) {
        const auto begin = Timer::now();
        const auto m = coverage(frames, c, field);
        s.repeat = m.repeat;
        s.novelty = m.novelty;
        s.last_stats = frames.back().timestamp;
        if (aligned && !s.verifying && !frozen) s.visited = m.visited;
        s.stats_ms = elapsedMs(begin);
    }
    const auto previous = s.reference;
    if (build && !frames.empty()) {
        const auto begin = Timer::now();
        auto snapshot = s.index.update(frames, revision, stamp, c);
        if (snapshot) {
            s.reference = snapshot;
            s.reference_from_odom = correction;
            s.last_build = stamp;
        }
        s.build_ms = elapsedMs(begin);
    }
    auto ref = s.reference;
    const bool protected_ref = ref && ref->protected_previous;
    const char* event = rolled_back ? "rollback" : "none";
    if (stale || !c.shadow_enabled || rollback) {
        s.score = {};
        s.score.reason = stale ? "query_timeout" : rollback ? "rollback" : "disabled";
    }
    s.expired = stale;
    if (score && ref && !rollback) {
        const auto begin = Timer::now();
        const auto& now = query.back();
        // Score in exactly the gauge of the immutable reference lease. Never
        // mix a newer loop correction into an older version.
        const Eigen::Matrix4d predicted = s.reference_from_odom * now.odom_pose;
        s.score = s.matcher.score(query, ref->history, predicted);
        s.last_score = stamp;
        s.score_rx = rx;
        ++s.score_id;
        s.score_ms = elapsedMs(begin);
        const auto& r = s.score;
        const bool good = r.accepted && r.translation <= c.translation_p95 &&
                          r.rotation_deg <= c.rotation_p95_deg;
        const Eigen::Vector2d xy = (field * predicted).block<2, 1>(0, 3);
        if (frozen) {
            // A geometrically valid recovery query is not a second loss while
            // the matcher accumulates fresh independent confirmations.
            s.failures = (good || r.reason == "confirming") ? 0 : s.failures + 1;
            // Bound alternating losses and warm-up frames as well. Allow
            // one isolated miss followed by a complete confirmation streak.
            s.unconfirmed = good ? 0 : s.unconfirmed + 1;
            if (s.failures >= c.loss_limit ||
                s.unconfirmed - (c.shadow_confirmations - 1) >= c.loss_limit) {
                frozen = false;
                event = "resume_mapping";
                s.clearVerification();
                s.last_build = -1.e30;
            }
        } else if (s.verifying) {
            ++s.attempts;
            s.distance += (predicted.block<2,1>(0,3) - s.last_pose.block<2,1>(0,3)).norm();
            s.last_pose = predicted;
            if (good) {
                s.shifts.push_back(r.translation);
                s.angles.push_back(r.rotation_deg);
                for (std::size_t i = 0; i < s.checked.size(); ++i)
                    if (covers(c, i, xy)) s.checked[i] = true;
            }
            const double dt = stamp - s.verify_start;
            if (dt >= c.verify_seconds && s.attempts >= 3 && s.distance >= c.verify_distance &&
                all(s.checked) && good && double(s.shifts.size()) / s.attempts >= c.min_success &&
                p95(s.shifts) <= c.translation_p95 && p95(s.angles) <= c.rotation_p95_deg) {
                frozen = true;
                s.verifying = false;
                event = "verified_read_only";
            } else if (dt > 3. * c.verify_seconds) {
                s.clearVerification();
                event = "verification_failed";
            }
        } else if (aligned && !protected_ref) {
            if (c.policy == "read_only" && all(s.visited) &&
                ref->history.size() >= static_cast<std::size_t>(c.min_frames) && good) {
                // Hold this version fixed. The trigger observation has no vote.
                // Keep the already warmed matcher. Verification itself counts
                // only subsequent disjoint queries against this fixed lease.
                s.unconfirmed = s.attempts = s.failures = 0;
                s.shifts.clear();
                s.angles.clear();
                std::fill(s.checked.begin(), s.checked.end(), false);
                s.distance = 0.;
                s.verify_start = stamp;
                s.last_pose = predicted;
                s.verifying = true;
            } else if (c.policy == "continuous" && good) {
                for (std::size_t i = 0; i < s.checked.size(); ++i)
                    if (s.visited[i] && covers(c, i, xy)) {
                        s.checked[i] = true;
                        s.checks[i] = {anchor, anchor_from_odom * now.odom_pose.col(3)};
                    }
            }
        }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (session != continuous_ || active_epoch_ != epoch || s.field_generation != field_generation ||
        reset_coordinator_.pending() ||
        frontend_status_ != FrontendStatus::Active || state_.status() != LocalizationStatus::Normal)
        return;
    if (rollback) {
        s.rollback = false;
        s.can_rollback = false;
    } else if (ref && previous && previous->version && ref->version != previous->version &&
               !protected_ref) s.can_rollback = true;
    if (frozen && !readOnly()) {
        const Eigen::Matrix4d change = (s.reference_from_odom * query.back().odom_pose).inverse() *
                                      (correction * query.back().odom_pose);
        if (revision != trajectory_.revision() || change.topRightCorner<3,1>().norm() >
            c.translation_p95 || radiansToDegrees(rotationAngleFromMatrix(change)) >
            c.rotation_p95_deg) {
            frozen = false;
            s.clearVerification();
            event = "graph_changed";
        }
    }
    if (readOnly() && !frozen) event = "resume_mapping";
    read_only_.store(frozen);
    const auto& r = s.score;
    tracking_healthy_ = !stale && r.accepted;
    coverage_verified_ = aligned && all(s.visited) && all(s.checked) &&
                         (c.policy == "continuous" || frozen);
    std::ostringstream report;
    report << std::setprecision(16)
           << "mode=" << (frozen ? "READ_ONLY" : s.verifying ? "VERIFYING" : "MAPPING")
           << ";epoch=" << epoch << ";stamp=" << stamp << ";received_ns=" << rx
           << ";score_id=" << s.score_id << ";score_stamp=" << (s.score_id ? s.last_score : 0.)
           << ";score_received_ns=" << s.score_rx
           << ";graph_version=" << revision << ";reference_graph=" << (ref ? ref->graph_revision : 0)
           << ";reference_version=" << (ref ? ref->version : 0)
           << ";cutoff=" << (ref ? ref->cutoff : 0.)
           << ";tracking=" << (tracking_healthy_ ? "TRACKING" : "UNAVAILABLE")
           << ";coverage=" << (s.visited.empty() || !aligned ? "UNKNOWN" :
                                coverage_verified_ ? "VERIFIED" : "INCOMPLETE")
           << ";write_policy=" << (frozen ? "READ_ONLY" : protected_ref ? "PROTECT" : "CONTINUOUS")
           << ";event=" << event << ";reason=" << r.reason << ";accepted=" << r.accepted
           << ";regions=" << std::count(s.visited.begin(), s.visited.end(), true)
           << ";checked=" << std::count(s.checked.begin(), s.checked.end(), true)
           << ";attempts=" << s.attempts << ";successes=" << s.shifts.size()
           << ";losses=" << s.failures << ";unconfirmed=" << s.unconfirmed
           << ";revisit=" << s.repeat << ";novelty=" << s.novelty
           << ";recent=" << recent_count << ";nearest_recent_m=" << recent_distance
           << ";history=" << (ref ? ref->history.size() : 0)
           << ";confirmed=" << (ref ? ref->confirmed_cells : 0)
           << ";pending=" << (ref ? ref->candidate_cells : 0)
           << ";candidates=" << r.candidates << ";source_frames=" << r.source_frames
           << ";points=" << r.source_points << ";matches=" << r.correspondences
           << ";ratio=" << r.ratio << ";nearest_ratio=" << r.nearest_ratio
           << ";sectors=" << r.sectors << ";rmse=" << r.rmse << ";rank=" << r.rank
           << ";gamma=" << r.gamma << ";weak_direction=" << r.weak_direction.transpose()
           << ";coverage_fallback=" << r.coverage_fallback << ";consistency=" << r.confirmations
           << ";iterations=" << r.iterations << ";shift_m=" << r.translation
           << ";rotation_deg=" << r.rotation_deg << ";score_ms=" << s.score_ms
           << ";build_ms=" << s.build_ms << ";stats_ms=" << s.stats_ms
           << ";queue=" << s.input.size() << ";dropped=" << s.dropped << ";references=";
    for (std::size_t i = 0; i < r.references.size(); ++i)
        report << (i ? "," : "") << r.references[i];
    adaptive_report_ = report.str();
}
}  // namespace backend
