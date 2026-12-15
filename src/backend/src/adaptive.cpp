// Adaptive handover. The maintenance thread owns candidate maps. Never reuse a
// source in the candidate it validates or feed shadow measurements to mapping.
#include <algorithm>
#include <cmath>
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
    std::unordered_map<Cell, Evidence, Hash> cells;
};
Cell cell(const PointType& p, const Keyframe& k, double resolution) {
    const V v = (k.optimized_pose.block<3, 3>(0, 0) * p.getVector3fMap().cast<double>() +
                 k.optimized_pose.block<3, 1>(0, 3)) /
                resolution;
    return {int(std::floor(v.x())), int(std::floor(v.y())), int(std::floor(v.z()))};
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
            auto& e = out.cells[cell(point, k, c.voxel)];
            if (e.first < 0)
                e.first = index;
            if (e.confirmed < 0 && k.timestamp - frames[e.first].timestamp >= 5. &&
                (p - xy[e.first]).norm() >= 1.)
                e.confirmed = index;
        }
    }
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
        if (passed[j])
            ++out.regions;
    }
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
    const bool global_ready = adaptiveRace() && config_.adaptive.startup_uwb &&
        !config_.adaptive.regions.empty() && field_.transform && !field_.suspect &&
        state_.status() == LocalizationStatus::Normal && frontend_status_ == FrontendStatus::Active &&
        !reset_coordinator_.pending();
    return (adaptive_report_.empty() ? "mode=MAPPING" : adaptive_report_) +
           (config_.adaptive.startup_uwb ? startup_report_ : ";alignment=OFF") +
           (global_ready ? ";global_ready=true" : ";global_ready=false");
}
void Localization::advanceAdaptive() {
    const auto& c = config_.adaptive;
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
                        if (m.cells.at(cell(point, k, c.voxel)).confirmed >= 0)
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
