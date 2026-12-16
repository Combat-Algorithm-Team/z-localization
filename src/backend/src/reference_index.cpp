/**
 * @file reference_index.cpp
 * @brief 维护独立于轨迹、回环和因子图的只读参考几何。
 */
#include "backend/reference_index.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "backend/config.hpp"

namespace backend {
namespace {
constexpr double kRevisitSeconds = 5.;
constexpr double kViewpointMeters = 1.;
constexpr std::size_t kNoView = std::numeric_limits<std::size_t>::max();

struct Cell {
    int x, y, z;
    bool operator==(const Cell& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct Hash {
    std::size_t operator()(Cell p) const {
        return p.x * 73856093u ^ p.y * 19349663u ^ p.z * 83492791u;
    }
};

// 一个统计体素再分成八格。旧格内出现的新几何不能仅凭旧格已确认就直接写入。
// 负坐标也按 floor 处理。过滤非有限点及网格越界，避免浮点转整数溢出。
template <typename F>
void visit(const Keyframe& frame, double resolution, F accept) {
    const auto cloud = frame.cloud.load();
    if (!cloud)
        return;
    for (const auto& p : *cloud) {
        const Eigen::Vector3d xyz =
            (frame.optimized_pose.topLeftCorner<3, 3>() * p.getVector3fMap().cast<double>() +
             frame.optimized_pose.block<3, 1>(0, 3)) / resolution;
        if (!xyz.allFinite() || xyz.cwiseAbs().maxCoeff() >= std::numeric_limits<int>::max())
            continue;
        accept(Cell{int(std::floor(xyz.x())), int(std::floor(xyz.y())), int(std::floor(xyz.z()))},
               p);
    }
}

bool separated(const Keyframe& a, const Keyframe& b) {
    return b.timestamp - a.timestamp >= kRevisitSeconds &&
           (b.optimized_pose.block<2, 1>(0, 3) - a.optimized_pose.block<2, 1>(0, 3)).norm() >=
               kViewpointMeters;
}

bool sameView(const Keyframe& a, const Keyframe& b) {
    return a.index == b.index && a.epoch == b.epoch && a.timestamp == b.timestamp &&
           a.optimized_pose == b.optimized_pose;
}
}  // namespace

struct ReferenceIndex::Impl {
    struct Vote {
        std::size_t first = kNoView;
        bool confirmed = false;
        // 未确认点只保留引用。某格第一次确认时，仅重建包含该格的已入选子图。
        std::vector<std::size_t> waiting;
    };
    struct View {
        Keyframe k;
        CloudBlock filtered;
        bool dirty = true, subscribed = false;
        std::size_t confirmed_at_filter = 0;
    };
    std::vector<View> views;
    std::unordered_map<Cell, Vote, Hash> cells;
    std::size_t confirmed = 0;
    double resolution = 0.;
    std::size_t stride = 0, recent = 0;
    std::uint64_t revision = 0;
    double last_stamp = -std::numeric_limits<double>::infinity();
    std::size_t protected_count = 0;

    void append(const Keyframe& k) {
        const auto i = views.size();
        views.push_back({k, {}, true, false, 0});
        visit(k, resolution, [&](Cell cell, const PointType&) {
            auto& v = cells[cell];
            if (v.first == kNoView)
                v.first = i;
            if (v.confirmed || !separated(views[v.first].k, k))
                return;
            v.confirmed = true;
            ++confirmed;
            for (const auto j : v.waiting)
                views[j].dirty = true;
            std::vector<std::size_t>().swap(v.waiting);
        });
    }

    Snapshot withdrawn;
    // Keep both geometry versions in local sensor coordinates. Reproject the
    // actual delta after loop changes, then require independent support for
    // every withdrawn addition. Seeing a wall common to both is insufficient.
    bool revalidated(const ReferenceSnapshot& restored) const {
        if (!withdrawn || !protected_count || protected_count >= views.size()) return false;
        using Cells = std::unordered_set<Cell, Hash>;
        auto projected = [&](const ReferenceSnapshot& snapshot) {
            Cells cells;
            for (auto k : snapshot.history) {
                auto v = std::lower_bound(views.begin(), views.end(), k.index,
                    [](const View& x, int id) { return x.k.index < id; });
                if (v == views.end() || v->k.index != k.index || v->k.timestamp != k.timestamp)
                    continue;
                k.optimized_pose = v->k.optimized_pose;
                visit(k, resolution, [&](Cell cell, const PointType&) { cells.insert(cell); });
            }
            return cells;
        };
        const auto& held = views[protected_count-1].k;
        if (!separated(held, views.back().k)) return false;
        Cells pending = projected(*withdrawn);
        for (const Cell& cell : projected(restored)) pending.erase(cell);
        const bool pose_only = pending.empty();
        if (pose_only) visit(held, resolution, [&](Cell cell, const PointType&) {
            pending.insert(cell);
        });
        if (pending.empty()) return false;
        for (auto i = protected_count; i < views.size(); ++i) {
            if (!separated(held, views[i].k)) continue;
            bool repeated = false;
            visit(views[i].k, resolution, [&](Cell cell, const PointType&) {
                if (pending.erase(cell)) repeated = true;
            });
            if ((pose_only && repeated) || pending.empty()) return true;
        }
        return false;
    }

    void select(std::size_t i, std::vector<Keyframe>& result) {
        auto& view = views[i];
        // 短期尾帧不注册长期反向引用，退出尾段后只留原图租约和元数据。
        const bool sparse = i % stride == 0;
        if (view.dirty || (!sparse && view.confirmed_at_filter != confirmed)) {
            Cloud::Ptr stable(new Cloud);
            visit(view.k, resolution, [&](Cell cell, const PointType& point) {
                auto& vote = cells.at(cell);
                if (vote.confirmed)
                    stable->push_back(point);
                else if (sparse && !view.subscribed &&
                         (vote.waiting.empty() || vote.waiting.back() != i))
                    vote.waiting.push_back(i);
            });
            view.filtered = stable->empty() ? CloudBlock{} : CloudBlock(stable);
            view.dirty = false;
            view.subscribed = true;
            view.confirmed_at_filter = confirmed;
        }
        if (view.filtered) {
            result.push_back(view.k);
            result.back().cloud = view.filtered;
        }
    }
};

ReferenceIndex::ReferenceIndex() : data_(new Impl) {}
ReferenceIndex::~ReferenceIndex() = default;

void ReferenceIndex::clear() {
    data_.reset(new Impl);
    current_.reset();
    previous_.reset();
}

ReferenceIndex::Snapshot ReferenceIndex::update(const std::vector<Keyframe>& frames,
                                                std::uint64_t graph_revision, double query_stamp,
                                                const AdaptiveConfig& c) {
    if (frames.empty() || !std::isfinite(query_stamp) || !(c.voxel > 0.) ||
        !std::isfinite(c.voxel) || c.recent_count <= 0 || c.reference_stride <= 0 ||
        !(c.isolation_seconds > 0.) || !std::isfinite(c.isolation_seconds) ||
        graph_revision < data_->revision)
        return {};
    const auto epoch = frames.back().epoch;
    if (current_ && current_->epoch != epoch) {
        if (graph_revision == data_->revision)
            return {};
        clear();
    }
    if (query_stamp < data_->last_stamp)
        return {};

    auto first = frames.end() - 1;
    while (first != frames.begin() && (first - 1)->epoch == epoch)
        --first;
    for (auto it = first; it != frames.end(); ++it) {
        if (!std::isfinite(it->timestamp) || !it->optimized_pose.allFinite() || it->index < 0 ||
            (it != first && ((it - 1)->timestamp >= it->timestamp || (it - 1)->index >= it->index)))
            return {};
    }
    auto out = std::make_shared<ReferenceSnapshot>();
    out->epoch = epoch;
    out->graph_revision = graph_revision;
    out->cutoff = query_stamp - c.isolation_seconds;
    const auto byTime = [](double t, const Keyframe& k) { return t < k.timestamp; };
    const auto received = std::upper_bound(first, frames.end(), query_stamp, byTime);
    if (received == first)
        return {};
    const auto recent = static_cast<std::size_t>(c.recent_count);
    const auto stride = static_cast<std::size_t>(c.reference_stride);
    out->recent.assign(received - std::min(recent, std::size_t(received - first)), received);
    const auto eligible = std::size_t(std::upper_bound(first, received, out->cutoff, byTime) - first);

    // 普通追加只读新增几何。回环重写历史位姿时，用同版图重新投票，不能把两个
    // 坐标版本的观察合在一起确认。旧快照的只读租约在重建期间始终有效。
    const double resolution = .5 * c.voxel;
    if (data_->resolution != resolution || data_->stride != stride || data_->recent != recent ||
        eligible < data_->views.size() ||
        !std::equal(data_->views.begin(), data_->views.end(), first,
                    [](const Impl::View& view, const Keyframe& k) { return sameView(view.k, k); })) {
        const auto limit = data_->protected_count;
        const auto withdrawn = data_->withdrawn;
        data_.reset(new Impl);
        data_->resolution = resolution;
        data_->stride = stride;
        data_->recent = recent;
        data_->protected_count = limit;
        data_->withdrawn = withdrawn;
    }
    auto& index = *data_;
    const auto old_count = index.views.size();
    for (auto i = old_count; i < eligible; ++i)
        index.append(first[i]);
    // 已经滑出末段且未按步长保留的帧不再持有过滤云。
    for (auto i = old_count - std::min(recent, old_count); i + recent < eligible && i < old_count; ++i)
        if (i % stride != 0)
            index.views[i].filtered = {};
    out->confirmed_cells = index.confirmed;
    out->candidate_cells = index.cells.size() - index.confirmed;
    for (std::size_t i = 0; i < eligible; ++i)
        if (i % stride == 0 || i + recent >= eligible)
            index.select(i, out->history);

    const bool have_old = current_ && !current_->history.empty();
    if (have_old && eligible > old_count && index.revalidated(*current_)) {
        index.protected_count = 0;
        index.withdrawn.reset();
    }
    // 整版丢失约束或显式回退时，只按一个共同锚点将旧快照整体换到当前图系。
    // 逐帧套用未经接受的图修正可能破坏旧版内部几何。
    // 缺失或不再满足隔离的旧帧绝不复用。候选投票仍继续，等待新的分离视角。
    if (have_old && (index.protected_count || out->history.empty())) {
        out->history.clear();
        Eigen::Matrix4d rebase = Eigen::Matrix4d::Identity();
        for (const auto& old : current_->history) {
            const auto it = std::lower_bound(first, first + eligible, old.index,
                                             [](const Keyframe& k, int id) { return k.index < id; });
            if (it == first + eligible || it->index != old.index || it->timestamp != old.timestamp)
                continue;
            if (out->history.empty() && old.optimized_pose != it->optimized_pose)
                rebase = it->optimized_pose * old.optimized_pose.inverse();
            out->history.push_back(old);
            out->history.back().optimized_pose = rebase * old.optimized_pose;
        }
        out->protected_previous = true;
    }
    index.last_stamp = query_stamp;
    index.revision = graph_revision;
    const bool unchanged = current_ && out->history.size() == current_->history.size() &&
        std::equal(out->history.begin(), out->history.end(), current_->history.begin(),
                   [](const Keyframe& a, const Keyframe& b) {
                       return sameView(a, b) && a.cloud.load() == b.cloud.load();
                   });
    if (unchanged)
        out->version = current_->version;
    else if (!out->history.empty()) {
        out->version = next_version_++;
        if (have_old && !out->protected_previous)
            previous_ = current_;
    }
    current_ = out;
    return current_;
}

ReferenceIndex::Snapshot ReferenceIndex::rollback() {
    if (!previous_)
        return {};
    data_->protected_count = data_->views.size();
    data_->withdrawn = current_;
    // 服务调用与下一次评分可能相隔多个周期。立刻标明回退保护，旧租约保持不变。
    auto restored = std::make_shared<ReferenceSnapshot>(*previous_);
    restored->protected_previous = true;
    previous_.reset();
    current_ = std::move(restored);
    return current_;
}
}  // namespace backend
