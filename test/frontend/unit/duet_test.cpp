#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>
#include "zlio/duet_filter.hpp"
#include "zlio/duet_input.hpp"
#include "zlio/duet_runtime.hpp"
namespace zlio {
TEST(DuetMath, Full21ColumnDerivativeForBothSourcesWithMotionAndLeverArm) {
    JointState x; x.navigation.pose={expRotation(Vec3(.3,-.2,.7)),Vec3(2,1,-.5)};
    x.navigation.velocity=Vec3(1,2,3);x.navigation.gyro_bias=Vec3(.01,.02,.03);
    x.primary_from_secondary={expRotation(Vec3(.9,.1,-.05)),Vec3(.1,-.3,.2)};
    const Pose main{expRotation(Vec3(.02,.03,.04)),Vec3(.01,-.02,.04)};
    DuetPoint p; p.raw.position=Vec3(3,2,1);
    p.reference_from_acquisition={expRotation(Vec3(.04,-.02,.1)),Vec3(-.03,.02,0)};
    for(int source=0;source<2;++source) {
        p.raw.sensor=source; const auto H=duetPointJacobian(p,x,main);
        for(int j=0;j<21;++j) {
            Vec21 e=Vec21::Zero(); e[j]=1e-6;
            const auto a=jointRetract(x,e),b=jointRetract(x,-e);
            const Vec3 fd=(a.navigation.pose.apply(duetBodyPoint(p,main,a.primary_from_secondary))-
                          b.navigation.pose.apply(duetBodyPoint(p,main,b.primary_from_secondary)))/(2e-6);
            EXPECT_LT((H.col(j)-fd).norm(),2e-8)<<source<<":"<<j;
        }
    }
}
TEST(DuetMath, RetractionPriorAndResetCoordinates) {
    JointState x;x.navigation.pose.position=Vec3(2,-1,.5);
    x.primary_from_secondary.rotation=expRotation(Vec3(.8,-.1,.1));
    Vec21 d=Vec21::LinSpaced(-.09,.12); const auto y=jointRetract(x,d);
    EXPECT_LT((jointDifference(y,x)-d).norm(),1e-12);
    const auto J=jointReset(d);
    for(int j=0;j<21;++j) {
        Vec21 e=Vec21::Zero();e[j]=1e-6;
        const Vec21 fd=(jointDifference(jointRetract(x,d+e),y)-jointDifference(jointRetract(x,d-e),y))/(2e-6);
        EXPECT_LT((fd-J.col(j)).norm(),2e-8)<<j;
    }
}
TEST(DuetFilter, SecondaryResidualMovesSharedPoseAndCalibrationAndRetainsCrossCovariance) {
    DuetConfig config;config.enabled=true;config.translation_std=.3;
    JointFilter f(config);State state;f.reset(state,Mat15::Identity()*.01);
    auto update=f.updateJoint([](const JointState& x,const Mat21&) {
        JointObservation o;Vec21 h=Vec21::Zero();h[0]=h[18]=1;
        const double residual=x.navigation.pose.position.x()+x.primary_from_secondary.position.x()-.1;
        o.information=h*h.transpose()/1e-3;o.gradient=h*(residual/1e-3);o.count[1]=1;return o;
    },3,1e-8);
    ASSERT_TRUE(update.accepted);EXPECT_GT(f.state().pose.position.x(),0.);
    EXPECT_GT(f.extrinsic().position.x(),f.state().pose.position.x());
    EXPECT_LT(f.jointCovariance()(0,18),0.);
    const Mat21 old=f.jointCovariance(); const State before=f.state();
    Imu a,b;a.time=0;b.time=5000000;a.acceleration=b.acceleration=Vec3(0,0,9.81);
    a.angular_velocity=b.angular_velocity=Vec3(.2,.1,.3);
    const Mat15 F=Mat15::Identity()+.005*dynamicsJacobian(before,interpolateImu(a,b,2500000),Vec3(0,0,-9.81));
    f.predict(a,b,Vec3(0,0,-9.81),ImuNoise{});
    EXPECT_LT((f.jointCovariance().topRightCorner<15,6>()-F*old.topRightCorner<15,6>()).norm(),1e-13);
    EXPECT_LT((f.jointCovariance().bottomRightCorner<6,6>()-old.bottomRightCorner<6,6>()).norm(),1e-13);
    Eigen::SelfAdjointEigenSolver<Mat21> eig(f.jointCovariance());EXPECT_GT(eig.eigenvalues().minCoeff(),0.);
}
TEST(DuetFilter, RecoversPerturbedExtrinsicWithIndependentThreePlaneConstraints) {
    DuetConfig cfg;cfg.enabled=true;cfg.rotation_std=.1;cfg.translation_std=.1;
    cfg.primary_from_secondary={expRotation(Vec3(.04,-.025,.03)),Vec3(.02,-.03,.015)};
    JointFilter f(cfg);State x;f.reset(x,Mat15::Identity()*1e-10);
    for(int round=0;round<8;++round) f.updateJoint([](const JointState& x,const Mat21&) {
        JointObservation o;
        for(int axis=0;axis<3;++axis) for(int a=-2;a<=2;++a) for(int b=-2;b<=2;++b) {
            DuetPoint p;p.raw.sensor=1;p.raw.position=Vec3::Constant(1.);
            p.raw.position[(axis+1)%3]=a*.5;p.raw.position[(axis+2)%3]=b*.5;
            const Vec3 n=Vec3::Unit(axis);
            const double residual=n.dot(x.navigation.pose.apply(duetBodyPoint(p,Pose{},x.primary_from_secondary)))-1.;
            const Vec21 h=duetPointJacobian(p,x,Pose{}).transpose()*n;
            o.information+=h*h.transpose()/1e-4;o.gradient+=h*(residual/1e-4);++o.count[1];
        } return o;
    },5,1e-7);
    EXPECT_LT(f.extrinsic().position.norm(),2e-5);
    EXPECT_LT(logRotation(f.extrinsic().rotation).norm(),2e-5);
}
Point point(int source,Time t) {Point p;p.position=Vec3(1,2,3);p.sensor=source;p.time=t;return p;}
TEST(DuetInput, OppositeArrivalOrdersProduceSameSamplingOrderAndBoundedTail) {
    DualInput a,b;
    EXPECT_TRUE(a.push({point(0,10),point(0,30)}).empty());
    EXPECT_TRUE(b.push({point(1,15),point(1,25)}).empty());
    auto x=a.push({point(1,15),point(1,25)}), y=b.push({point(0,10),point(0,30)});
    ASSERT_EQ(x.size(),3u);ASSERT_EQ(y.size(),x.size());
    for(std::size_t i=0;i<x.size();++i){EXPECT_EQ(x[i].time,y[i].time);EXPECT_EQ(x[i].sensor,y[i].sensor);}
    EXPECT_EQ(a.size(),1u);EXPECT_EQ(b.size(),1u);
    EXPECT_THROW(a.push({point(0,20)}),InputDiscontinuity);
}
TEST(DuetInput, RejectsMissingSourceEmptyPacketsAndOverflow) {
    DualInput a(2);a.push({point(0,1),point(0,2)});
    EXPECT_THROW(a.push({point(1,1)}),InputDiscontinuity);
    DualInput b;EXPECT_THROW(b.push({}),InputDiscontinuity);
    b.push({point(0,1)});EXPECT_THROW(b.push({point(0,nanoseconds(2.))}),InputDiscontinuity);
}
TEST(DuetMap, CurrentPointsNeverMatchThemselvesAndRawSecondaryHistoryReprojects) {
    Config cfg;cfg.duet.enabled=true;cfg.sampling.initial_size=.02;cfg.sampling.minimum_size=.02;
    cfg.sampling.minimum_points=100;cfg.sampling.maximum_points=200;
    cfg.duet.history_seconds=2.;cfg.duet.maximum_history_points_per_sensor=1000;
    DuetRuntime runtime(cfg);JointFilter filter(cfg.duet);State state;state.time=100000000;
    filter.reset(state,Mat15::Identity()*1e-6);Trajectory trajectory;
    std::vector<WindowPoint> points;
    for(int i=1;i<=8;++i)for(int j=1;j<=8;++j) {
        Point p;p.position=Vec3(.05*i,.05*j,.2);p.time=state.time;p.sensor=1;points.push_back({p});
    }
    auto first=runtime.process({points.begin(),points.end()},filter,trajectory,0,.02);
    EXPECT_FALSE(first.accepted);EXPECT_EQ(first.matches[1],0u);EXPECT_GT(first.history[1],10u);
    // Changing the extrinsic should move the stored raw secondary plane too.
    filter.updateJoint([](const JointState& x,const Mat21&) {
        JointObservation o;Vec21 h=Vec21::Zero();h[20]=1;
        o.information=h*h.transpose()*1e8;o.gradient=h*((x.primary_from_secondary.position.z()-.08)*1e8);
        o.count[1]=1;return o;
    },3,1e-9);
    state=filter.state();state.time=200000000;
    // Advance through genuine IMU coverage without resetting the calibration.
    Imu a,b;a.time=100000000;b.time=200000000;a.acceleration=b.acceleration=Vec3(0,0,9.81);
    trajectory.append(filter.predict(a,b,Vec3(0,0,-9.81),cfg.noise));
    for(auto& p:points)p.point.time=state.time;
    auto next=runtime.process({points.begin(),points.end()},filter,trajectory,100000000,.02);
    EXPECT_GT(next.matches[1],10u);EXPECT_NEAR(filter.extrinsic().position.z(),.08,1e-4);
}
}

namespace zlio {
TEST(DuetInput, PrimaryOnlyStartupDoesNotWaitForOrSplitAgainstSecondary) {
    DualInput merge;
    EXPECT_TRUE(merge.pushForOdometry({point(1,9),point(1,99)},false,{}).empty());
    auto primary=merge.pushForOdometry({point(0,10),point(0,98),point(0,100)},false,{});
    ASSERT_EQ(primary.size(),3u);
    EXPECT_EQ(primary.back().time,100);
    EXPECT_EQ(merge.size(),0u);
    // Primary startup continues even if no secondary packet ever arrives.
    auto next=merge.pushForOdometry({point(0,110),point(0,200)},false,100);
    ASSERT_EQ(next.size(),2u);
    EXPECT_EQ(merge.size(),0u);
}
TEST(DuetInput, TrackingDropsOnlyStartupHistoryAndMergesBothArrivalOrders) {
    for(bool secondary_first : {false,true}) {
        DualInput merge;
        Scan primary{point(0,100),point(0,110),point(0,200)};
        Scan secondary{point(1,99),point(1,101),point(1,199)};
        EXPECT_TRUE(merge.pushForOdometry(secondary_first?secondary:primary,true,100).empty());
        auto first=merge.pushForOdometry(secondary_first?primary:secondary,true,100);
        ASSERT_EQ(first.size(),3u);
        EXPECT_EQ(first[0].time,101); EXPECT_EQ(first[1].time,110); EXPECT_EQ(first[2].time,199);
        EXPECT_EQ(merge.size(),1u);
        // Advancing posterior watermarks must not discard unconsumed live data.
        auto tail=merge.pushForOdometry({point(1,201),point(1,299)},true,250);
        ASSERT_EQ(tail.size(),1u); EXPECT_EQ(tail[0].time,200);
        auto next=merge.pushForOdometry({point(0,210),point(0,300)},true,250);
        ASSERT_EQ(next.size(),3u);
        EXPECT_EQ(next[0].time,201); EXPECT_EQ(next[1].time,210); EXPECT_EQ(next[2].time,299);
        EXPECT_EQ(merge.size(),1u);
        EXPECT_THROW(merge.pushForOdometry({point(0,250)},true,250),InputDiscontinuity);
    }
}
TEST(DuetInput, StartupHandoverRejectsInvalidSourceAndMissingBoundary) {
    DualInput merge;
    EXPECT_THROW(merge.pushForOdometry({},false,{}),InputDiscontinuity);
    EXPECT_THROW(merge.pushForOdometry({point(0,1),point(1,2)},false,{}),std::invalid_argument);
    EXPECT_THROW(merge.pushForOdometry({point(2,1)},false,{}),std::invalid_argument);
    EXPECT_THROW(merge.pushForOdometry({point(0,1)},true,{}),std::logic_error);
    EXPECT_TRUE(merge.pushForOdometry({point(1,99),point(1,100)},true,100).empty());
    EXPECT_EQ(merge.size(),0u);
}
} // namespace zlio
