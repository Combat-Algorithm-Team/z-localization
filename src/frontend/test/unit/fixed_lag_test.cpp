#include <gtest/gtest.h>
#include "zlio/fixed_lag.hpp"
#include "zlio/state.hpp"

namespace zlio {
TEST(FixedLag, FastRotationTranslationAndRetirement) {
    Config cfg;
    FixedLag smoother(cfg);
    const double yaw_rate = 6., speed = 3.;
    const auto position = [=](double t) {return Vec3(speed*t,0.,0.);};
    const auto rotation = [=](double t) {return expRotation(Vec3(0.,0.,yaw_rate*t));};
    std::vector<Vec3> surfaces;
    for (int face=0; face<3; ++face) {
        for (int u=0; u<25; ++u) for (int v=0; v<25; ++v) {
            Vec3 p;
            p[face] = face==2 ? -.72 : 3.22;
            p[(face+1)%3] = .09*u-.9;
            p[(face+2)%3] = .09*v-.9;
            surfaces.push_back(p);
        }
    }
    int submaps = 0;
    double max_error = 0, max_angle = 0;
    for (int k=0; k<106; ++k) {
        LagPacket packet;
        packet.begin = nanoseconds(.02*k);
        auto& m = packet.measurements;
        m.end = nanoseconds(.02*(k+1));
        packet.endpoint.state.time = m.end;
        const double t = seconds(m.end);
        // A progressively biased front-end trajectory is only an initial guess.
        packet.endpoint.state.pose = {rotation(t)*expRotation(Vec3(0.,0.,.01*t)),position(t)+Vec3(0.,.05*t,0.)};
        packet.endpoint.state.velocity = Vec3(speed,.05,0.);
        if (k==0) for (const auto& p:surfaces)
            packet.seed.push_back({p,Mat3::Identity()*.0001,{}});
        for (int j=0; j<=4; ++j)
            m.imus.push_back({packet.begin+nanoseconds(j*.005),Vec3(0.,0.,yaw_rate),Vec3(0.,0.,cfg.gravity)});
        for (int j=0; j<180; ++j) {
            Point p;
            p.time = packet.begin+(j+1)*(m.end-packet.begin)/180;
            p.sensor = j%2;
            const double tau = seconds(p.time);
            p.position = rotation(tau).conjugate()*(surfaces[(173*j+113*k)%surfaces.size()]-position(tau));
            m.raw.push_back(p);
        }
        const Pose seed = packet.endpoint.state.pose;
        const auto out = smoother.push(std::move(packet));
        if (!out) continue;
        const auto& correction = out->smooth_from_raw;
        max_error = std::max(max_error,(correction.apply(seed.position)-position(t)).norm());
        max_angle = std::max(max_angle,rotation(t).angularDistance(correction.rotation*seed.rotation));
        if (!out->cloud.empty()) {
            ++submaps;
            const double tau = seconds(out->frozen.state.time);
            EXPECT_LT((out->frozen.state.pose.position-position(tau)).norm(),.025);
            EXPECT_GT(out->planes,0u);
            EXPECT_TRUE(out->frozen.covariance.allFinite());
        }
    }
    const auto tail = smoother.finish();
    ASSERT_FALSE(tail.empty());
    EXPECT_EQ(tail.back().frozen.state.time,nanoseconds(106*.02));
    EXPECT_GT(submaps,0);
    EXPECT_LT(max_error,.025);
    EXPECT_LT(max_angle,.01);
}
}  // namespace zlio
