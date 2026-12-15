#include <gtest/gtest.h>
#include <random>
#include "zlio/duet_input.hpp"
#include "zlio/recent_frame.hpp"

namespace zlio {
TEST(DualProfile, SeparatesExtrinsicsFromSmoother) {
    Config config;
    auto& d = config.duet;
    d.profile = DualProfile::Race;
    EXPECT_THROW(validateConfig(config), std::invalid_argument);
    d.enabled = true;
    for (bool legacy : {true, false}) {
        d.fixed_lag = legacy;
        d.profile = DualProfile::Race;
        EXPECT_FALSE(d.joint());
        EXPECT_FALSE(d.smooth());
        d.profile = DualProfile::Mapping;
        EXPECT_FALSE(d.joint());
        EXPECT_TRUE(d.smooth());
        d.profile = DualProfile::Adaptive;
        EXPECT_TRUE(d.smooth());
        EXPECT_FALSE(d.joint());
        EXPECT_FALSE(d.race());
        d.profile = DualProfile::Legacy;
        EXPECT_EQ(d.joint(), !legacy);
        EXPECT_EQ(d.smooth(), legacy);
    }
}
TEST(DualProfile, OnlyIntactLeftScansDuringInitialization) {
    DualInput merge;
    auto point=[](Time t, std::uint8_t id){ return Point{Vec3::Ones(),t,0,id}; };
    EXPECT_TRUE(merge.pushForOdometry({point(5,1)}, false, {}).empty());
    EXPECT_EQ(merge.pushForOdometry({point(1,0),point(9,0)},false,{}).size(),2u);
    EXPECT_TRUE(merge.pushForOdometry({point(8,1),point(11,1)},true,9).empty());
    auto scan=merge.pushForOdometry({point(9,0),point(10,0),point(11,0)},true,9);
    ASSERT_EQ(scan.size(),3u);
    EXPECT_EQ(scan.front().time,10);
    EXPECT_EQ(scan.back().sensor,1);
}
TEST(DualProfile, RecentCloudInLastFrameNoDuplicateTail) {
    RecentFrame buffer;
    FrameResult step;
    step.estimate.state.time=nanoseconds(.05);
    step.cloud={Vec3(1,0,0)};
    step.lidar_updated=true;
    step.matches=4;
    buffer.push(step);
    EXPECT_FALSE(buffer.take(false));
    EXPECT_THROW(buffer.push(step),InputDiscontinuity);
    step.begin=step.estimate.state.time;
    step.estimate.state.time=nanoseconds(.10);
    step.estimate.state.pose.position=Vec3(1,1,0);
    step.estimate.state.pose.rotation=Eigen::AngleAxisd(std::acos(-1.)/2,Vec3::UnitZ());
    buffer.push(step);
    auto frame=buffer.take(false);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->matches,8u);
    ASSERT_EQ(frame->cloud.size(),2u);
    EXPECT_LT((frame->cloud[0]-Vec3(-1,0,0)).norm(),1e-10);
    EXPECT_LT((frame->cloud[1]-Vec3(1,0,0)).norm(),1e-10);
    EXPECT_FALSE(buffer.take(true));
    buffer.push(step);
    EXPECT_TRUE(buffer.take(true));
    EXPECT_FALSE(buffer.take(true));
    buffer.push(step);
    step.begin=step.estimate.state.time;
    step.estimate.state.time+=nanoseconds(.05);
    step.lidar_updated=false;
    buffer.push(step);
    EXPECT_FALSE(buffer.take(true));
}
}

namespace zlio {
namespace {
Scan packetAt(std::uint8_t sensor, int ms) {
    return {Point{Vec3::UnitX(), nanoseconds(.001 * ms), 0, sensor}};
}

TEST(AdaptiveInput, ImuDeadlineFlushesPrimaryAndNeverReplaysRecoveryPoints) {
    AdaptiveInput guard(4096, .25, 3);
    guard.onImu(0);
    EXPECT_TRUE(guard.push(packetAt(0,100), true, 0).empty());
    EXPECT_TRUE(guard.push(packetAt(0,200), true, 0).empty());
    EXPECT_TRUE(guard.onImu(nanoseconds(.25)).empty());
    const auto primary = guard.onImu(nanoseconds(.251));
    ASSERT_EQ(primary.size(), 2U);
    EXPECT_EQ(primary.front().time, nanoseconds(.1));
    EXPECT_EQ(primary.back().time, nanoseconds(.2));
    EXPECT_STREQ(guard.status(), "primary_only");
    EXPECT_TRUE(guard.push(packetAt(1,100), true, 0).empty());
    guard.checkRecovery(nanoseconds(.2), [](const Scan&) {
        ADD_FAILURE() << "stale packet reached geometry gate";
        return true;
    });
    for (int ms = 300; ms <= 700; ms += 100) {
        auto time = nanoseconds(.001 * ms);
        guard.onImu(time);
        EXPECT_EQ(guard.push(packetAt(0,ms), true, 0).size(), 1U);
        EXPECT_TRUE(guard.push(packetAt(1,ms), true, 0).empty());
        guard.checkRecovery(time, [ms](const Scan&) { return ms != 400; });
        if (ms == 400) EXPECT_EQ(guard.consecutive(), 0U);
        if (ms == 600) EXPECT_STREQ(guard.status(), "checking");
    }
    EXPECT_STREQ(guard.status(), "dual");
    EXPECT_TRUE(guard.push(packetAt(1,700), true, 0).empty());
    EXPECT_TRUE(guard.push(packetAt(1,800), true, 0).empty());
    EXPECT_EQ(guard.push(packetAt(0,800), true, 0).size(), 2U);
}

TEST(AdaptiveInput, RandomizedLossAndArrivalOrderPreserveEveryPrimaryPoint) {
    std::mt19937 rng(12);
    for (int trial = 0; trial < 17; ++trial) {
        AdaptiveInput guard(2000, .25, 3);
        std::size_t primary = 0;
        Time through = 0;
        auto accept = [&](const Scan& scan) {
            for (const auto& p : scan) {
                ASSERT_GE(p.time, through);
                if (!p.sensor) {
                    ++primary;
                    ASSERT_EQ(p.time, static_cast<Time>(primary) * 2500000);
                }
                through = p.time;
            }
            guard.checkRecovery(through, [](const Scan&) { return true; });
        };
        for (int i = 0; i < 200; ++i) {
            const Time t = i * 100000000LL;
            for (int k = 1; k <= 10; ++k) accept(guard.onImu(t + k * 10000000));
            auto publish = [&](std::uint8_t source) {
                if (source && rng() % 100 <= 15) return;
                Scan scan;
                const auto offset = source ? (trial - 8) * 1000000 : 0;
                for (int k = 1; k <= 40; ++k)
                    scan.push_back({Vec3::UnitX(), t + k * 2500000 + offset, 0, source});
                accept(guard.push(std::move(scan), true, through));
            };
            const std::uint8_t first = rng() % 2;
            publish(first);
            publish(1 - first);
        }
        accept(guard.drain());
        EXPECT_EQ(primary, 8000U);
    }
}

TEST(AdaptiveInput, InvalidTimingNeverResetsPrimaryAndPrimaryImuFailureIsNotMasked) {
    EXPECT_THROW(AdaptiveInput(12, .51, 3), std::invalid_argument);
    EXPECT_THROW(AdaptiveInput(12, .25, 0), std::invalid_argument);
    AdaptiveInput guard(12, .25, 3);
    guard.onImu(0);
    EXPECT_TRUE(guard.push(packetAt(1,999), true, 0).empty());
    EXPECT_TRUE(guard.push(packetAt(0,100), true, 0).empty());
    EXPECT_EQ(guard.push(packetAt(1,100), true, 0).size(), 2U);
    EXPECT_TRUE(guard.push(packetAt(1,100), true, 0).empty());
    EXPECT_TRUE(guard.push(packetAt(0,200), true, 0).empty());
    EXPECT_EQ(guard.push(packetAt(0,400), true, 0).size(), 2U);
    EXPECT_STREQ(guard.status(), "primary_only");
    EXPECT_THROW(guard.push(packetAt(0,501), true, 0), InputDiscontinuity);
}
}  // namespace
}  // namespace zlio
