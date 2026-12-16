#include <gtest/gtest.h>

#include <initializer_list>
#include <limits>

#include "backend/config.hpp"
#include "backend/reference_index.hpp"

namespace backend {
namespace {
Keyframe view(int id, double time, double x, std::initializer_list<float> world = {.1f},
              std::uint64_t epoch = 2) {
    Keyframe k;
    k.index = id;
    k.epoch = epoch;
    k.timestamp = time;
    k.optimized_pose(0, 3) = x;
    Cloud::Ptr cloud(new Cloud);
    for (float p : world) {
        PointType local;
        local.x = p - x;
        local.y = .1f;
        local.z = .1f;
        cloud->push_back(local);
    }
    k.cloud = CloudBlock(cloud);
    return k;
}

AdaptiveConfig settings() {
    AdaptiveConfig c;
    c.voxel = .5;
    c.recent_count = 6;
    c.reference_stride = 5;
    c.isolation_seconds = 5.;
    return c;
}

TEST(ReferenceIndex, IsolatesBothEvidenceAndGeometryFromQuery) {
    ReferenceIndex index;
    const std::vector<Keyframe> f{view(4, 1., 0.), view(5, 6., 1.), view(6, 11., 2.)};
    const auto before = index.update(f, 10, 10.999, settings());
    ASSERT_TRUE(before);
    EXPECT_EQ(before->recent.size(), 2U);
    EXPECT_TRUE(before->history.empty());
    EXPECT_EQ(before->candidate_cells, 1U);
    const auto at = index.update(f, 10, 11., settings());
    ASSERT_TRUE(at);
    EXPECT_EQ(at->recent.size(), 3U);
    ASSERT_EQ(at->history.size(), 2U);
    EXPECT_DOUBLE_EQ(at->cutoff, 6.);
    EXPECT_EQ(at->history.front().index, 4);
    EXPECT_EQ(at->history.back().index, 5);
    EXPECT_EQ(at->confirmed_cells, 1U);
    EXPECT_TRUE(before->history.empty());
    EXPECT_FALSE(index.update(f, 9, 12., settings()));
    EXPECT_FALSE(index.update(f, 10, 10., settings()));
}

TEST(ReferenceIndex, RepeatedBeamsAndSingleViewpointAreNotIndependent) {
    ReferenceIndex index;
    std::vector<Keyframe> f{view(0, 0., 0., {.1f, .1f, .1f}), view(1, 4.99, 1.),
                            view(2, 6., .99)};
    const auto result = index.update(f, 1, 12., settings());
    ASSERT_TRUE(result);
    EXPECT_EQ(result->confirmed_cells, 0U);
    EXPECT_TRUE(result->history.empty());
}

TEST(ReferenceIndex, DeduplicatesStrideAndTailWithoutPruningGraph) {
    ReferenceIndex index;
    std::vector<Keyframe> f;
    for (int i = 0; i < 20; ++i)
        f.push_back(view(i + 100, i, i % 2));
    const auto result = index.update(f, 1, 19., settings());
    ASSERT_TRUE(result);
    ASSERT_EQ(result->recent.size(), 6U);
    EXPECT_EQ(result->recent.front().index, 114);
    EXPECT_EQ(result->recent.back().index, 119);
    std::vector<int> ids;
    for (const auto& k : result->history)
        ids.push_back(k.index);
    // P = [100,114], tail = [109,114]，110 只保留一次。
    EXPECT_EQ(ids, (std::vector<int>{100, 105, 109, 110, 111, 112, 113, 114}));
    EXPECT_EQ(f.size(), 20U);
    const auto again = index.update(f, 1, 19., settings());
    ASSERT_TRUE(again);
    EXPECT_EQ(again->version, result->version);
    EXPECT_EQ(again->history[0].cloud.load(), result->history[0].cloud.load());
}

TEST(ReferenceIndex, ProtectsConfirmedGeometryUntilConflictingSubcellIsRevisited) {
    ReferenceIndex index;
    const auto invalid = std::numeric_limits<float>::quiet_NaN();
    std::vector<Keyframe> f{view(0, 0., 0., {.1f, .4f, invalid}), view(1, 5., 1.)};
    const auto old = index.update(f, 3, 10., settings());
    ASSERT_TRUE(old);
    ASSERT_EQ(old->history.size(), 2U);
    EXPECT_EQ(old->candidate_cells, 1U);
    EXPECT_EQ(old->history.front().cloud.pointCount(), 1U);
    EXPECT_EQ(f.front().cloud.pointCount(), 3U);
    f.push_back(view(2, 10., 1.5, {.1f, .4f}));
    const auto next = index.update(f, 4, 15., settings());
    ASSERT_TRUE(next);
    EXPECT_GT(next->version, old->version);
    EXPECT_EQ(next->candidate_cells, 0U);
    EXPECT_EQ(next->history.front().cloud.pointCount(), 2U);
    EXPECT_EQ(old->history.front().cloud.pointCount(), 1U);
    const auto restored = index.rollback();
    ASSERT_TRUE(restored);
    EXPECT_EQ(restored->version, old->version);
    EXPECT_TRUE(restored->protected_previous);
    EXPECT_FALSE(old->protected_previous);
    EXPECT_FALSE(index.rollback());
    const auto held = index.update(f, 4, 16., settings());
    ASSERT_TRUE(held);
    EXPECT_TRUE(held->protected_previous);
    EXPECT_EQ(held->history.front().cloud.pointCount(), 1U);
    // Shared wall at .1, unrelated return at 3. Neither confirms withdrawn .4.
    f.push_back(view(3, 15., 0., {.1f, 3.f}));
    const auto unrelated = index.update(f, 5, 20., settings());
    ASSERT_TRUE(unrelated);
    EXPECT_TRUE(unrelated->protected_previous);
    f.push_back(view(4, 16., 0., {.4f}));
    const auto resumed = index.update(f, 6, 21., settings());
    ASSERT_TRUE(resumed);
    EXPECT_FALSE(resumed->protected_previous);
    EXPECT_GT(resumed->version, next->version);
}

TEST(ReferenceIndex, ReprojectsOneGraphRevisionAndNeverConfirmsAcrossReset) {
    ReferenceIndex index;
    std::vector<Keyframe> f{view(0, 0., 0.), view(1, 5., 1.)};
    const auto old = index.update(f, 1, 10., settings());
    ASSERT_TRUE(old);
    f.back().optimized_pose(0, 3) += 2.;
    const auto changed = index.update(f, 2, 10., settings());
    ASSERT_TRUE(changed);
    EXPECT_EQ(changed->graph_revision, 2U);
    EXPECT_EQ(changed->confirmed_cells, 0U);
    EXPECT_TRUE(changed->protected_previous);
    EXPECT_EQ(old->history.back().optimized_pose(0, 3), 1.);
    EXPECT_EQ(changed->history.back().optimized_pose(0, 3), 1.);
    // 同一刚体换基时保留旧几何关系，并使用当前图坐标。
    for (auto& k : f)
        k.optimized_pose(0, 3) += 8.;
    const auto rebased = index.update(f, 3, 10., settings());
    ASSERT_TRUE(rebased);
    EXPECT_TRUE(rebased->protected_previous);
    ASSERT_EQ(rebased->history.size(), 2U);
    EXPECT_EQ(rebased->history.front().optimized_pose(0, 3), 8.);
    EXPECT_EQ(rebased->history.back().optimized_pose(0, 3), 9.);
    f.push_back(view(2, 2., 1., {.1f}, 3));
    const auto fresh = index.update(f, 4, 8., settings());
    ASSERT_TRUE(fresh);
    EXPECT_TRUE(fresh->history.empty());
    ASSERT_EQ(fresh->recent.size(), 1U);
    EXPECT_EQ(fresh->recent.front().epoch, 3U);
    EXPECT_FALSE(index.rollback());
}

TEST(ReferenceIndex, IncrementalMatchesColdRebuildAcrossLoopClosures) {
    ReferenceIndex index;
    std::vector<Keyframe> frames;
    auto c = settings();
    for (int i = 0; i < 100; ++i) {
        const float wall = float(i % 17) + .05f;
        frames.push_back(view(3 * i, .8 * i, i % 4, {.05f, .05f, wall, -.1f}));
        if (i % 13 == 0)
            for (auto& k : frames)
                k.optimized_pose(1, 3) += .25;
        if (i == 52) {
            c.reference_stride = 3;
            c.recent_count = 4;
        }
        ReferenceIndex cold;
        const auto a = index.update(frames, i, i * .8 + .1, c);
        const auto b = cold.update(frames, i, i * .8 + .1, c);
        ASSERT_TRUE(a);
        ASSERT_TRUE(b);
        EXPECT_EQ(a->candidate_cells, b->candidate_cells);
        EXPECT_EQ(a->confirmed_cells, b->confirmed_cells);
        ASSERT_EQ(a->history.size(), b->history.size());
        for (std::size_t j = 0; j < a->history.size(); ++j) {
            const auto& x = a->history[j];
            const auto& y = b->history[j];
            EXPECT_EQ(x.index, y.index);
            EXPECT_LE(x.timestamp, a->cutoff);
            ASSERT_EQ(x.cloud.pointCount(), y.cloud.pointCount());
            for (std::size_t n = 0; n < x.cloud.pointCount(); ++n)
                EXPECT_EQ((*x.cloud.load())[n].x, (*y.cloud.load())[n].x);
        }
    }
}

TEST(ReferenceIndex, RefusesInvalidPolicyAndUnorderedInput) {
    ReferenceIndex index;
    auto c = settings();
    const auto f = std::vector<Keyframe>{view(2, 0., 1.)};
    EXPECT_FALSE(index.update({}, 1, 10., c));
    EXPECT_FALSE(index.update({f.front(), f.front()}, 2, 10., c));
    EXPECT_FALSE(index.update(f, 2, std::numeric_limits<double>::infinity(), c));
    c.isolation_seconds = 0.;
    EXPECT_FALSE(index.update(f, 2, 10., c));
    c = settings();
    c.reference_stride = 0;
    EXPECT_FALSE(index.update(f, 2, 10., c));
}
}  // namespace
}  // namespace backend
