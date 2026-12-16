// 验证先验恢复、常规跟踪、回环及 UWB 融合的完整提交。
#include "localization_fixture.hpp"

namespace backend {
namespace {
using testing::LocalizationFlow;

/// 验证先验重定位、后续跟踪及输出版本更新，同一几何观测只提交一次。
TEST_F(LocalizationFlow, PriorRecoveryAndTrackingCommitGeometryOnce) {
    const auto anchor = testing::scenePose(.2, -.1, .05, .05);
    config.startup_hint.T_map_sensor = testing::scenePose(.15, -.1, .05, .05);
    start(true);
    const auto prior_revision = prior.revision();
    auto first = frame(10, anchor, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(ingest(first));
    EXPECT_EQ(controller->status(), LocalizationStatus::Initializing);
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    EXPECT_LT((output(first).T_map_sensor - anchor).norm(), 2e-4);
    const Eigen::Matrix4d truth = anchor * testing::scenePose(.15, 0, 0, 0);
    auto next = frame(11, truth, testing::scenePose(.18, 0, 0, 0));
    ASSERT_TRUE(ingest(next));
    const auto prediction = output(next);
    maintain();
    const auto corrected = output(next);
    ASSERT_TRUE(corrected.valid);
    EXPECT_TRUE(corrected.pose_covariance_valid);
    EXPECT_LT((corrected.T_map_sensor - truth).norm(), .005);
    EXPECT_FALSE(controller->projectionIsCurrent(prediction));
    EXPECT_TRUE(controller->projectionIsCurrent(corrected));
    const auto covariance = corrected.pose_covariance;
    const auto revision = controller->snapshot().pose_revision;
    maintain();
    EXPECT_EQ(controller->snapshot().pose_revision, revision);
    EXPECT_LT((output(next).pose_covariance - covariance).norm(), 1e-12);
    EXPECT_EQ(prior.revision(), prior_revision);
}

/// 在恢复计算期间插入更新帧，检查恢复锚提交后按新帧运动传播输出。
TEST_F(LocalizationFlow, RecoveryPropagatesNewerFrameArrivingBeforeCommit) {
    config.startup_hint.T_map_sensor = Eigen::Matrix4d::Identity();
    config.registration_debug_enabled = true;
    start(true);
    auto first = frame(10, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity());
    auto next = frame(11, testing::scenePose(.2, 0, 0, 0), testing::scenePose(.2, 0, 0, 0));
    ASSERT_TRUE(ingest(first));
    bool received = false;
    visualization.before_commit = [&] { received = ingest(next); };
    maintain();
    ASSERT_TRUE(received);
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    EXPECT_DOUBLE_EQ(trajectory.latest().timestamp, first.timestamp);
    EXPECT_LT((output(next).T_map_sensor - next.odom_pose).norm(), 2e-4);
}

/// 手动重定位请求等待新恢复源，成功后保持先验地图内容与版本。
TEST_F(LocalizationFlow, LostManualRecoveryWaitsForNewDataAndKeepsPriorImmutable) {
    config.startup_hint.T_map_sensor = Eigen::Matrix4d::Identity();
    config.recovery.suspect_failures_before_lost = 1;
    config.recovery.automatic_when_lost = false;
    start(true);
    auto first = frame(10, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity());
    ASSERT_TRUE(ingest(first));
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    const auto prior_revision = prior.revision();
    auto sparse = frame(11, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity());
    sparse.cloud_local->resize(1);
    ASSERT_TRUE(ingest(sparse, Eigen::Vector3d(10, 0, 0)));
    EXPECT_EQ(controller->status(), LocalizationStatus::Suspect);
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Lost);
    auto next = frame(12, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity());
    ASSERT_TRUE(ingest(next));
    maintain();
    EXPECT_EQ(controller->status(), LocalizationStatus::Lost);
    ASSERT_TRUE(controller->requestManualRelocalization());
    maintain();
    EXPECT_EQ(controller->status(), LocalizationStatus::Lost);
    next.timestamp = 13;
    ASSERT_TRUE(ingest(next));
    maintain();
    EXPECT_EQ(controller->status(), LocalizationStatus::Normal);
    const auto restored = output(next);
    ASSERT_TRUE(restored.valid);
    EXPECT_TRUE(restored.pose_trusted);
    EXPECT_TRUE(restored.pose_covariance_valid);
    EXPECT_LT((restored.T_map_sensor - Eigen::Matrix4d::Identity()).norm(), 2e-4);
    EXPECT_FALSE(controller->requestManualRelocalization());
    EXPECT_EQ(prior.revision(), prior_revision);
}

/// 执行真实回环检索、几何验证和图提交，检查后续检索遵守冷却间隔。
TEST_F(LocalizationFlow, ActualLoopRetrievalVerificationAndGraphCommitRespectCooldown) {
    config.loop.enabled = true;
    config.loop.cooldown_keyframes = 2;
    config.loop.history_size = 1;
    config.loop.candidate_max_distance = 2;
    start(false);
    for (int index = 0; index < 4; ++index) {
        ASSERT_TRUE(
            ingest(frame(10 + index, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity())));
        maintain();
    }
    const auto edges = controller->visualization().loop_edges;
    ASSERT_EQ(edges.size(), 1U);
    EXPECT_EQ(edges.front().first, 2);
    EXPECT_LT(edges.front().second, edges.front().first);
    const auto revision = controller->snapshot().pose_revision;
    maintain();
    EXPECT_EQ(controller->snapshot().pose_revision, revision);
    const int accepted_index = edges.front().first;
    for (int index = 4; index < 7; ++index) {
        ASSERT_TRUE(
            ingest(frame(10 + index, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity())));
        maintain();
    }
    ASSERT_EQ(controller->visualization().loop_edges.size(), 1U);
    EXPECT_GT(controller->visualization().loop_edges.front().first, accepted_index);
    EXPECT_EQ(controller->visualization().loop_edges.front().first, 6);
    EXPECT_EQ(descriptor.size(), trajectory.size());
}

/// 拒绝不一致回环后，原里程计轨迹和正常跟踪状态保持不变。
TEST_F(LocalizationFlow, InconsistentLoopCannotRewriteOdometryOrDegradeTrackingHealth) {
    config.loop.enabled = true;
    config.loop.source.max_frames = 1;
    config.graph.odom_noise.translation_variance_per_second = 1e-6;
    config.graph.odom_noise.rotation_variance_per_second = 1e-6;
    start(false);
    FrontendFrame current;
    for (int index = 0; index < 4; ++index) {
        current =
            frame(10 + index, Eigen::Matrix4d::Identity(), testing::scenePose(.1 * index, 0, 0, 0));
        ASSERT_TRUE(ingest(current));
        maintain();
    }
    LoopWork candidate_work;
    candidate_work.latest = trajectory.latest();
    candidate_work.trajectory = trajectory.snapshot();
    candidate_work.candidates = descriptor.detectLatestCandidates();
    candidate_work.descriptor_level_with_odom_roll_pitch = descriptor.levelWithOdomRollPitch();
    LoopMatcher matcher({config.loop, config.relocalization.point_to_plane_config});
    ASSERT_TRUE(matcher.compute(candidate_work).selected);
    EXPECT_TRUE(controller->visualization().loop_edges.empty());
    EXPECT_EQ(controller->status(), LocalizationStatus::Normal);
    EXPECT_LT((output(current).T_map_sensor - current.odom_pose).norm(), 1e-10);
}

/// LiDAR 局部模型失效时立即进入恢复，同周期通过的 UWB 观测不能抵消该事件。
TEST_F(LocalizationFlow, InvalidLidarModelCannotBeHiddenByConsistentUwbEvidence) {
    config.startup_hint.T_map_sensor = Eigen::Matrix4d::Identity();
    config.uwb.enabled = true;
    start(true);
    ASSERT_TRUE(controller->ingestUwbPosition(10, Eigen::Vector3d::Zero()));
    ASSERT_TRUE(ingest(frame(10, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity())));
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    auto invalid_geometry =
        frame(11, testing::scenePose(300, 0, 0, 0), testing::scenePose(.1, 0, 0, 0));
    ASSERT_TRUE(controller->ingestUwbPosition(11, Eigen::Vector3d(.1, 0, 0)));
    ASSERT_TRUE(ingest(invalid_geometry));
    const auto before = output(invalid_geometry);
    maintain();
    EXPECT_EQ(controller->status(), LocalizationStatus::Suspect);
    const auto frozen = output(invalid_geometry);
    EXPECT_FALSE(frozen.pose_trusted);
    EXPECT_LT((frozen.T_map_sensor - before.T_map_sensor).norm(), 1e-10);
    EXPECT_FALSE(controller->projectionIsCurrent(before));
}

/// 通过先验地图位姿约束，联合标定原始 UWB 坐标并检查对齐结果。
TEST_F(LocalizationFlow, PriorTrackingCalibratesRawUwbCoordinatesFromIndependentAnchors) {
    config.startup_hint.T_map_sensor = Eigen::Matrix4d::Identity();
    config.uwb.enabled = true;
    config.uwb.use_z = false;
    config.uwb.estimate_zero_pose_online = true;
    config.uwb.estimate_time_offset_online = true;
    start(true);
    const auto T_map_uwb = testing::scenePose(1, -2, 0, .25);
    FrontendFrame current;
    for (int index = 0; index < 14; ++index) {
        const auto truth = testing::scenePose(.35 * index, .15 * (index % 3), 0, 0);
        const Eigen::Vector3d raw = T_map_uwb.block<3, 3>(0, 0).transpose() *
                                    (truth.block<3, 1>(0, 3) - T_map_uwb.block<3, 1>(0, 3));
        ASSERT_TRUE(controller->ingestUwbPosition(10 + index, raw));
        current = frame(10 + index, truth, truth);
        ASSERT_TRUE(ingest(current));
        maintain();
        ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    }
    const auto position = controller->latestUwbBodyPositionMap();
    ASSERT_TRUE(position);
    EXPECT_LT((position->head<2>() - current.odom_pose.block<2, 1>(0, 3)).norm(), .03);
    EXPECT_LT((output(current).T_map_sensor - current.odom_pose).norm(), .01);
}

/// UWB 启动对齐拒绝离群样本后，继续使用新观测建立可信定位。
TEST_F(LocalizationFlow, UwbBootstrapRejectsAnOutlierOnceThenAcceptsFreshEvidence) {
    config.innovation.conflicts_before_suspect = 2;
    config.uwb.enabled = true;
    config.uwb.use_z = false;
    config.uwb.antenna_position_sensor = Eigen::Vector3d(.3, .1, 0);
    start(false);
    const auto alignment = testing::scenePose(3, -2, 0, .3);
    FrontendFrame current;
    for (int index = 0; index < 12; ++index) {
        const auto odom = testing::scenePose(.5 * index, .15 * (index % 3), 0, 0);
        const Eigen::Matrix4d truth = alignment * odom;
        const Eigen::Vector3d antenna =
            truth.block<3, 3>(0, 0) * config.uwb.antenna_position_sensor + truth.block<3, 1>(0, 3);
        ASSERT_TRUE(controller->ingestUwbPosition(10 + index, antenna));
        current = frame(10 + index, truth, odom);
        ASSERT_TRUE(ingest(current));
        maintain();
    }
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    EXPECT_LT((output(current).T_map_sensor - alignment * current.odom_pose).norm(), 1e-4);
    current.timestamp = 22;
    ASSERT_TRUE(controller->ingestUwbPosition(22, Eigen::Vector3d(100, 100, 0)));
    ASSERT_TRUE(ingest(current));
    const auto before = output(current);
    maintain();
    EXPECT_EQ(controller->status(), LocalizationStatus::ObsDegraded);
    EXPECT_LT((output(current).T_map_sensor - before.T_map_sensor).norm(), 1e-10);
    const auto generation = controller->snapshot().localization.generation;
    maintain();
    EXPECT_EQ(controller->snapshot().localization.generation, generation);
    current.timestamp = 23;
    const Eigen::Matrix4d truth = alignment * current.odom_pose;
    const Eigen::Vector3d antenna =
        truth.block<3, 3>(0, 0) * config.uwb.antenna_position_sensor + truth.block<3, 1>(0, 3);
    ASSERT_TRUE(controller->ingestUwbPosition(23, antenna));
    ASSERT_TRUE(ingest(current));
    maintain();
    EXPECT_EQ(controller->status(), LocalizationStatus::Normal);
    EXPECT_TRUE(controller->latestUwbBodyPositionMap());
}

TEST_F(LocalizationFlow, RaceRequiresExplicitStartupPrior) {
    config.recovery.require_hint = true;
    EXPECT_THROW(start(true), std::invalid_argument);
}

TEST_F(LocalizationFlow, OdomHintMovesDuringTwoDisjointVotes) {
    config.recovery.require_hint = true;
    config.recovery.confirmations = 2;
    config.recovery.source.min_frames = 2;
    config.recovery.source.max_frames = 2;
    config.startup_hint.T_map_sensor = testing::scenePose(.02, 0., 0., .01);
    config.startup_hint.odom_origin = true;
    config.startup_hint.force_until_matched = true;
    config.startup_hint.max_translation = .09;
    start(true);
    for (int i = 0; i < 4; ++i) {
        auto pose = testing::scenePose(.3 + .05 * i, 0., 0., .01 * i);
        ASSERT_TRUE(ingest(frame(10. + .2 * i, pose, pose)));
        maintain();
        maintain();  // must not vote again on a duplicate source or overlapping window
        EXPECT_EQ(controller->status(),
                  i == 3 ? LocalizationStatus::Normal : LocalizationStatus::Initializing);
    }
}

TEST_F(LocalizationFlow, StartupTerminalBoundsRejectGeometricallyValidButDistantPose) {
    config.startup_hint.T_map_sensor = testing::scenePose(.12, 0., 0., 0.);
    config.startup_hint.odom_origin = true;
    config.startup_hint.force_until_matched = true;
    config.startup_hint.max_translation = .03;
    start(true);
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(
            ingest(frame(10. + i, Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity())));
        maintain();
        EXPECT_EQ(controller->status(), LocalizationStatus::Initializing);
        EXPECT_TRUE(trajectory.empty());
    }
}

TEST_F(LocalizationFlow, AdaptiveWithoutUwbKeepsIdentityDespiteNonIdentityGraph) {
    config.loop.enabled = true;
    config.adaptive.enabled = true;
    const auto hint = testing::scenePose(5., -3., .4, .6);
    config.startup_hint.T_map_sensor = hint;
    config.startup_hint.odom_origin = true;
    start(false);
    const auto p = testing::scenePose(1., 2., .1, -.2);
    auto f = frame(10., p, p);
    f.pose_covariance(0, 0) = .04;
    ASSERT_TRUE(ingest(f));
    maintain();
    ASSERT_FALSE(trajectory.empty());
    ASSERT_LT((trajectory.latest().optimized_pose - hint * p).norm(), 1.e-6);
    EXPECT_FALSE(controller->ingestStartupFix(10., Eigen::Vector3d::Zero(), 0));
    const auto synced = controller->project(f, Timestamp::fromSeconds(f.timestamp));
    ASSERT_TRUE(synced.should_publish_tf);
    for (const auto& result : {synced, output(f)}) {
        ASSERT_TRUE(result.valid);
        EXPECT_TRUE(result.T_map_odom.isIdentity(0.));
        EXPECT_TRUE(result.T_map_sensor.isApprox(p));
        EXPECT_TRUE(result.pose_covariance_valid);
        EXPECT_TRUE(result.pose_covariance.isApprox(f.pose_covariance));
    }
    const auto causal = output(f);
    EXPECT_EQ(causal.graph_anchor, trajectory.latest().index);
    EXPECT_EQ(causal.graph_revision, trajectory.revision());
    EXPECT_TRUE(causal.graph_pose.isApprox(hint * p, 1.e-6));
    auto early = f;
    early.timestamp -= .01;
    EXPECT_EQ(output(early).graph_anchor, -1);
    EXPECT_NE(controller->adaptiveReport().find("alignment=OFF"), std::string::npos);
}

TEST_F(LocalizationFlow, StartupUwbInterpolatesAntennaThenLatchesRepeatedConflicts) {
    config.loop.enabled = true;
    config.adaptive.enabled = config.adaptive.startup_uwb = true;
    auto& fit = config.adaptive.alignment;
    fit.min_pairs = 7;
    fit.holdout = 2;
    fit.min_span = 1.;
    fit.sigma_xy = .002;
    fit.radius = 2.;
    config.innovation.conflicts_before_suspect = 2;
    config.uwb.time_offset_seconds = -.15;
    config.uwb.odom_sync_tolerance = .03;
    config.uwb.antenna_position_sensor = Eigen::Vector3d(.31, -.12, .2);
    config.uwb.T_map_uwb_fixed = testing::scenePose(-2., 1., 0., -.1);
    start(false);
    // 保持局部图只有一帧，只用高频预测样本做时间配对。
    const auto first = frame(10., Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity());
    ASSERT_TRUE(ingest(first));
    ASSERT_FALSE(output(first).valid);
    ASSERT_FALSE(controller->mapSnapshot(false));
    const auto alignment = testing::scenePose(4., -2., 0., .4);
    const auto pose = [](double t) { return testing::scenePose(.6 * t, .2 * t, 0., .35 * t); };
    const Eigen::Matrix4d uwb_from_odom = config.uwb.T_map_uwb_fixed.inverse() * alignment;
    for (int i = 0; i < fit.min_pairs + 3; ++i) {
        SCOPED_TRACE(i);
        const double stamp = 10. + i, receipt = stamp + .15;
        const Eigen::Matrix4d u = uwb_from_odom * pose(i);
        Eigen::Vector3d raw =
            u.block<3, 3>(0, 0) * config.uwb.antenna_position_sensor + u.block<3, 1>(0, 3);
        if (i == fit.min_pairs || i == fit.min_pairs + 1)
            raw.x() += 8.;
        controller->ingestStartupPrediction(stamp - .02, pose(i - .02), 0);
        controller->ingestStartupPrediction(stamp, Eigen::Matrix4d::Identity(), 1);
        EXPECT_FALSE(controller->ingestStartupFix(receipt, raw, 1));
        ASSERT_TRUE(controller->ingestStartupFix(receipt, raw, 0));
        EXPECT_FALSE(controller->ingestStartupFix(receipt, raw, 0));
        EXPECT_FALSE(controller->ingestStartupFix(receipt - .02, raw, 0));
        maintain();
        if (i == fit.min_pairs - 1) {
            EXPECT_FALSE(controller->fieldFromGraph());  // 右端点尚未到达
        }
        controller->ingestStartupPrediction(stamp + .02, pose(i + .02), 0);
        maintain();
        if (i < fit.min_pairs - 1) {
            EXPECT_FALSE(controller->fieldFromGraph());
        } else if (i <= fit.min_pairs) {
            ASSERT_TRUE(controller->fieldFromGraph()) << controller->adaptiveReport();
            EXPECT_LT((*controller->fieldFromGraph() - alignment).norm(), 1.e-6);
            EXPECT_LT((output(first).T_map_odom - alignment).norm(), 1.e-6);
            const auto view = controller->mapSnapshot(false);
            ASSERT_TRUE(view);
            ASSERT_EQ(view->frames.size(), 1u);
            EXPECT_LT((view->frames.front().optimized_pose - alignment).norm(), 1.e-6);
            EXPECT_TRUE(trajectory.latest().optimized_pose.isIdentity(1.e-6));
        } else {
            EXPECT_EQ(controller->snapshot().localization.status, LocalizationStatus::Suspect);
            EXPECT_FALSE(controller->fieldFromGraph());
            EXPECT_FALSE(output(first).valid);
            EXPECT_FALSE(controller->mapSnapshot(false));
            EXPECT_NE(controller->adaptiveReport().find("alignment=SUSPECT"), std::string::npos);
        }
    }
    ASSERT_TRUE(controller->requestRealignment());
    EXPECT_FALSE(controller->fieldFromGraph());
    EXPECT_FALSE(controller->requestRealignment());
    maintain();
    EXPECT_NE(controller->adaptiveReport().find("alignment=WAITING"), std::string::npos);
    for (int i = 12; i < 12 + fit.min_pairs; ++i) {
        const Eigen::Matrix4d u = uwb_from_odom * pose(i);
        controller->ingestStartupPrediction(10. + i, pose(i), 0);
        ASSERT_TRUE(controller->ingestStartupFix(10. + i + .15,
            u.block<3, 3>(0, 0) * config.uwb.antenna_position_sensor + u.block<3, 1>(0, 3), 0));
        maintain();
    }
    ASSERT_TRUE(controller->fieldFromGraph()) << controller->adaptiveReport();
    EXPECT_TRUE(controller->fieldFromGraph()->isApprox(alignment, 1.e-6));
}

TEST_F(LocalizationFlow, AdaptiveStationaryOrUnvisitedRegionCannotActivate) {
    config.loop.enabled = true;
    config.adaptive.enabled = true;
    config.adaptive.min_frames = 4;
    config.adaptive.minimum_distance = 1.;
    config.adaptive.regions = {40., 40., 2.};
    start(false);
    for (int i = 0; i < 18; ++i) {
        auto p = testing::scenePose(i < 8 ? 0. : .4 * (i - 8), 0., 0., 0.);
        ASSERT_TRUE(ingest(frame(10. + i, p, p)));
        maintain();
        EXPECT_FALSE(controller->adaptiveRace());
        EXPECT_TRUE(prior.empty());
    }
}

TEST_F(LocalizationFlow, StartupAlignmentNeedsVerifiedFieldRegionsBeforeGlobalReady) {
    config.loop.enabled = true;
    auto& a = config.adaptive;
    a.enabled = a.startup_uwb = true;
    a.alignment.min_pairs = 5;
    a.alignment.holdout = 2;
    a.alignment.min_span = .1;
    a.alignment.sigma_xy = .002;
    a.alignment.radius = 2.;
    a.policy = "legacy_auto";
    a.min_frames = 6;
    a.voxel = .51;
    a.minimum_distance = 1.;
    a.verify_seconds = 2.;
    a.verify_distance = .5;
    // 车体只沿 odom 的 X 轴移动。必访区在场地坐标中，原始里程计永远到不了。
    a.regions = {12.5, -6., 2.};
    start(false);
    bool aligned_before_ready = false;
    for (int i = 0; i < 21 && !controller->adaptiveRace(); ++i) {
        const auto p = testing::scenePose(.3 * i, 0., 0., 0.);
        const double t = 10. + i;
        ASSERT_TRUE(ingest(frame(t, p, p)));
        controller->ingestStartupPrediction(t, p, 0);
        ASSERT_TRUE(controller->ingestStartupFix(t, Eigen::Vector3d(12. + .3 * i, -6., 0.), 0));
        maintain();
        if (controller->fieldFromGraph() && !controller->adaptiveRace()) {
            aligned_before_ready = true;
            EXPECT_NE(controller->adaptiveReport().find("global_ready=false"), std::string::npos);
        }
    }
    EXPECT_TRUE(aligned_before_ready);
    ASSERT_TRUE(controller->adaptiveRace()) << controller->adaptiveReport();
    EXPECT_NE(controller->adaptiveReport().find("global_ready=true"), std::string::npos);
}

TEST_F(LocalizationFlow, AdaptiveVerifiesNewGeometryThenFreezesWithoutReset) {
    config.loop.enabled = true;
    config.adaptive.enabled = true;
    auto& a = config.adaptive;
    a.policy = "legacy_auto";
    a.min_frames = 6;
    a.voxel = .51;
    a.minimum_distance = 1.;
    a.verify_seconds = 2.;
    a.verify_distance = .5;
    a.regions = {.5, 0., 2.};
    start(false);
    int verifying = 0;
    for (int i = 0; i < 21 && !controller->adaptiveRace(); ++i) {
        auto p = testing::scenePose(.3 * i, 0., 0., 0.);
        ASSERT_TRUE(ingest(frame(10. + i, p, p)));
        maintain();
        verifying += controller->adaptiveReport().find("mode=VERIFYING") != std::string::npos;
    }
    ASSERT_TRUE(controller->adaptiveRace()) << controller->adaptiveReport();
    EXPECT_GE(verifying, 3);
    EXPECT_FALSE(prior.empty());
    const auto revision = prior.revision();
    auto p = testing::scenePose(4., 0., 0., 0.);
    ASSERT_TRUE(ingest(frame(35., p, p)));
    maintain();
    EXPECT_EQ(prior.revision(), revision);
    EXPECT_TRUE(reset.requests.empty());
    EXPECT_EQ(controller->status(), LocalizationStatus::Normal);
}
TEST_F(LocalizationFlow, ContinuousSurvivesMaturityAndNeverSelfMatches) {
    config.loop.enabled = config.adaptive.enabled = true;
    auto& a = config.adaptive;
    a.min_frames = 3;
    a.min_revisit = .01;
    a.max_novelty = 1.;
    a.minimum_distance = 1.;
    a.statistics_period = 1.;
    a.voxel = .51;
    a.verify_seconds = 1.;
    a.verify_distance = .1;
    reset.available = true;
    start(false);
    EXPECT_NE(controller->adaptiveReport().find("write_policy=CONTINUOUS"), std::string::npos);
    EXPECT_NE(controller->adaptiveReport().find("tracking=UNAVAILABLE"), std::string::npos);
    for (int i = 0; i < 30; ++i) {
        auto pose = testing::scenePose(.25 * (i % 12), 0., 0., 0.);
        auto query = frame(11.1 + i, pose, pose);
        ASSERT_TRUE(ingest(frame(10. + i, pose, pose)));
        ASSERT_TRUE(controller->ingestRecent(query));
        EXPECT_FALSE(controller->ingestRecent(query));
        maintain();
        EXPECT_EQ(trajectory.size(), i+1u);
        EXPECT_FALSE(controller->adaptiveRace());
        EXPECT_FALSE(controller->readOnly());
        EXPECT_TRUE(prior.empty());
        EXPECT_NE(controller->adaptiveReport().find("coverage=UNKNOWN"), std::string::npos);
        if (i < 9) EXPECT_NE(controller->adaptiveReport().find("history=0;"), std::string::npos);
    }
    EXPECT_NE(controller->adaptiveReport().find("tracking=UNAVAILABLE"), std::string::npos);
    EXPECT_FALSE(controller->requestRealignment());
    ASSERT_TRUE(controller->requestReferenceRollback()) << controller->adaptiveReport();
    maintain();
    EXPECT_NE(controller->adaptiveReport().find("write_policy=PROTECT"), std::string::npos);
    EXPECT_FALSE(controller->requestReferenceRollback());
    ASSERT_TRUE(controller->requestCoordinatedReset(true));
    reply(FrontendResetOutcome::Completed, 1);
    EXPECT_NE(controller->adaptiveReport().find("coverage=UNKNOWN"), std::string::npos);
    auto pose = testing::scenePose(0., 0., 0., 0.);
    ASSERT_TRUE(ingest(frame(42., pose, pose, 1)));
    EXPECT_FALSE(controller->ingestRecent(frame(43., pose, pose, 0)));
    EXPECT_TRUE(controller->ingestRecent(frame(43., pose, pose, 1)));
    maintain();
    EXPECT_NE(controller->adaptiveReport().find("recent=1;"), std::string::npos);
    EXPECT_NE(controller->adaptiveReport().find("history=0;"), std::string::npos);
    EXPECT_FALSE(controller->requestReferenceRollback());
}

class ReadOnlyFlow : public LocalizationFlow {
protected:
    void reachReadOnly();
};

void ReadOnlyFlow::reachReadOnly() {
    config.loop.enabled = config.adaptive.enabled = true;
    auto& a = config.adaptive;
    // The standard 40 cm fixture has its eighth neighbour at 56.6 cm,
    // outside the 55 cm plane check. Sample the same six walls at 20 cm.
    world->clear();
    for (int i=-10; i<=10; ++i)
        for (int j=-10; j<=10; ++j) {
            const float x=.2f*i, y=.2f*j;
            for (const float sign : {-1.f, 1.f}) {
                world->push_back(PointType(x, y, sign*2.5f, 1.f));
                world->push_back(PointType(x, sign*3.f, y, 1.f));
                world->push_back(PointType(sign*4.f, x, y, 1.f));
            }
        }
    a.policy = "read_only";
    a.min_frames = 3;
    a.statistics_period = 1.;
    a.regions = {1., 0., 4.};
    a.verify_seconds = 3.;
    a.verify_distance = .3;
    a.voxel = .51;
    a.loss_limit = 2;
    start(false);
    int verified = 0;
    for (int i = 0; i < 42 && !controller->readOnly(); ++i) {
        const auto p = testing::scenePose(.25 * (i % 12), 0., 0., 0.);
        ASSERT_TRUE(ingest(frame(10.+i, p, p)));
        if (i >= 16) ASSERT_TRUE(controller->ingestRecent(frame(11.1+i, p, p)));
        maintain();
        if (i < 16) EXPECT_FALSE(controller->readOnly());
        verified += controller->adaptiveReport().find("mode=VERIFYING") != std::string::npos;
    }
    ASSERT_TRUE(controller->readOnly()) << controller->adaptiveReport();
    EXPECT_GE(verified, 3);
    EXPECT_FALSE(controller->adaptiveRace());
}

TEST_F(ReadOnlyFlow, AlternatingLossAndWarmupCannotHoldTheMapIndefinitely) {
    ASSERT_NO_FATAL_FAILURE(reachReadOnly());
    for (int i = 0; i < 4; ++i) {
        const auto p = testing::scenePose(i % 2 == 0 ? 24. : 1., 0., 0., 0.);
        ASSERT_TRUE(controller->ingestRecent(frame(54. + i, p, p)));
        maintain();
        ASSERT_EQ(controller->readOnly(), i < 3) << controller->adaptiveReport();
    }
    EXPECT_NE(controller->adaptiveReport().find("event=resume_mapping"), std::string::npos);
}

TEST_F(ReadOnlyFlow, ReadOnlyRequiresHeldOutRecentThenReopensWithoutReset) {
    ASSERT_NO_FATAL_FAILURE(reachReadOnly());
    const auto count = trajectory.size();
    // A single bad window followed by valid geometry and the matcher warmup
    // cannot release a read-only map.
    for (int i=0; i<5; ++i) {
        const auto p = testing::scenePose(i == 0 ? 24. : 1., 0., 0., 0.);
        ASSERT_TRUE(controller->ingestRecent(frame(54.+i, p, p)));
        maintain();
        ASSERT_TRUE(controller->readOnly()) << controller->adaptiveReport();
    }
    for (int i = 0; i < 2; ++i) {
        const auto p = testing::scenePose(24., 0., 0., 0.);
        ASSERT_TRUE(ingest(frame(60.+i, p, p)));
        EXPECT_EQ(trajectory.size(), count);
        ASSERT_TRUE(controller->ingestRecent(frame(61.1+i, p, p)));
        maintain();
        EXPECT_EQ(controller->readOnly(), i == 0);
    }
    EXPECT_NE(controller->adaptiveReport().find("event=resume_mapping"), std::string::npos);
    auto p = testing::scenePose(24.2, 0., 0., 0.);
    ASSERT_TRUE(ingest(frame(62., p, p)));
    EXPECT_EQ(trajectory.size(), count + 1);
    EXPECT_TRUE(reset.requests.empty());
    EXPECT_TRUE(output(frame(63., p, p)).T_map_odom.isIdentity(0.));
}

TEST_F(LocalizationFlow, ShadowTimeoutAndBoundedWindow) {
    config.loop.enabled = config.adaptive.enabled = true;
    start(false);
    auto p = Eigen::Matrix4d::Identity().eval();
    ASSERT_TRUE(ingest(frame(10., p, p)));
    for (int i=0; i<40; ++i)
        ASSERT_TRUE(controller->ingestRecent(frame(11. + .001*i, p, p)));
    maintain();
    EXPECT_NE(controller->adaptiveReport().find("queue=32;dropped=8;"), std::string::npos);
    maintain();
    EXPECT_NE(controller->adaptiveReport().find("reason=query_timeout;"), std::string::npos);
    EXPECT_TRUE(controller->ingestRecent(frame(14., p, p)));
    maintain();
    EXPECT_NE(controller->adaptiveReport().find("queue=1;"), std::string::npos);
}
}  // namespace
}  // namespace backend
