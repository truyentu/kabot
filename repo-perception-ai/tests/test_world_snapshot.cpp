#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <random>

namespace {
using robotperception::contracts::FrameEdge;
using robotperception::contracts::OrientedBoxObstacle;
using robotperception::contracts::PerceptionStatus;
using robotperception::scene_graph::MultiplySE3;
using robotperception::scene_graph::QuatWxyzToRotation3x3;
using robotperception::scene_graph::Rotation3x3ToQuatWxyz;
using robotperception::scene_graph::TransformPointSE3;
using robotperception::scene_graph::VerifyRigidTransformSE3;
using robotperception::scene_graph::WorldSnapshot;

std::array<double, 16> MakeRotZTrans(double yaw_rad, double tx, double ty, double tz) {
    const double c = std::cos(yaw_rad), s = std::sin(yaw_rad);
    return {c, -s, 0.0, tx, s, c, 0.0, ty, 0.0, 0.0, 1.0, tz, 0.0, 0.0, 0.0, 1.0};
}
}  // namespace

TEST(WorldSnapshotTest, RigidSE3ValidationAndInverseRejectsNonRigidAndNonFinite) {
    const auto tf = MakeRotZTrans(0.5235987755982988, 420.0, -150.0, 210.5);
    std::array<double, 16> inv{};
    double max_err = 1.0;
    ASSERT_TRUE(VerifyRigidTransformSE3(tf, inv, max_err));
    EXPECT_LE(max_err, 1e-12);
    const auto prod = MultiplySE3(tf, inv);
    EXPECT_NEAR(prod[0], 1.0, 1e-12);
    EXPECT_NEAR(prod[3], 0.0, 1e-11);
    EXPECT_NEAR(prod[7], 0.0, 1e-11);

    auto reflect = tf;
    reflect[0] = -reflect[0];
    reflect[4] = -reflect[4];
    EXPECT_FALSE(VerifyRigidTransformSE3(reflect, inv, max_err));

    auto scaled = tf;
    scaled[0] *= 1.05;
    EXPECT_FALSE(VerifyRigidTransformSE3(scaled, inv, max_err));

    auto nonfinite = tf;
    nonfinite[3] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(VerifyRigidTransformSE3(nonfinite, inv, max_err));

    auto huge_trans = tf;
    huge_trans[3] = 2.0e6;
    EXPECT_FALSE(VerifyRigidTransformSE3(huge_trans, inv, max_err));
}

TEST(WorldSnapshotTest, ChainedFrameGraphObstacleResolutionFreshnessAndFailClosedOut) {
    WorldSnapshot empty_snap{};
    EXPECT_FALSE(empty_snap.IsValid());
    EXPECT_TRUE(empty_snap.ToJsonString().empty());

    const double kPiHalf = 1.5707963267948966, kInvSqrt2 = 0.70710678118654752440;
    FrameEdge f_fix{"fixture", "base", MakeRotZTrans(0.0, 500.0, 100.0, 50.0)};
    FrameEdge f_wp{"workpiece", "fixture", MakeRotZTrans(kPiHalf, 20.0, -10.0, 15.0)};
    OrientedBoxObstacle obb{"clamp_01", "workpiece", "fixture", {30.0, 0.0, 25.0}, {40.0, 20.0, 30.0}, {kInvSqrt2, kInvSqrt2, 0.0, 0.0}};

    WorldSnapshot snap{};
    ASSERT_EQ(WorldSnapshot::BuildValidated(1000000000ULL, 7ULL, "calib_pub", {f_fix, f_wp}, {obb}, snap), PerceptionStatus::OK);
    ASSERT_TRUE(snap.IsValid());
    EXPECT_EQ(snap.SceneRevision(), 7ULL);

    std::array<double, 16> t_base_base{};
    ASSERT_TRUE(snap.ResolveTransformFromBase("base", t_base_base));
    EXPECT_NEAR(t_base_base[0], 1.0, 1e-12);
    EXPECT_NEAR(t_base_base[3], 0.0, 1e-12);

    std::array<double, 16> t_base_wp{};
    ASSERT_TRUE(snap.ResolveTransformFromBase("workpiece", t_base_wp));
    const auto p_base = TransformPointSE3(t_base_wp, {30.0, 0.0, 25.0});
    EXPECT_NEAR(p_base[0], 520.0, 1e-9);
    EXPECT_NEAR(p_base[1], 120.0, 1e-9);
    EXPECT_NEAR(p_base[2], 90.0, 1e-9);

    OrientedBoxObstacle base_obb{};
    ASSERT_TRUE(snap.ResolveObstacleInBase(0, base_obb));
    EXPECT_EQ(base_obb.frame_id, "base");
    EXPECT_NEAR(base_obb.center_mm[0], 520.0, 1e-9);
    EXPECT_NEAR(base_obb.center_mm[1], 120.0, 1e-9);
    EXPECT_NEAR(base_obb.center_mm[2], 90.0, 1e-9);
    std::array<double, 9> r_obb{};
    ASSERT_TRUE(QuatWxyzToRotation3x3(base_obb.quat_wxyz, r_obb));
    EXPECT_NEAR(r_obb[0], 0.0, 1e-9);
    EXPECT_NEAR(r_obb[3], 1.0, 1e-9);
    EXPECT_NEAR(r_obb[2], 1.0, 1e-9);
    EXPECT_NEAR(r_obb[7], 1.0, 1e-9);

    EXPECT_EQ(snap.CheckFreshness(1200000000ULL, 500000000ULL), PerceptionStatus::OK);
    EXPECT_EQ(snap.CheckFreshness(0ULL, 500000000ULL), PerceptionStatus::STALE_SNAPSHOT);
    EXPECT_EQ(snap.CheckFreshness(1200000000ULL, 0ULL), PerceptionStatus::STALE_SNAPSHOT);
    EXPECT_EQ(snap.CheckFreshness(1600000000ULL, 500000000ULL), PerceptionStatus::STALE_SNAPSHOT);
    EXPECT_EQ(snap.CheckFreshness(999999999ULL, 500000000ULL), PerceptionStatus::STALE_SNAPSHOT);

    // Cycle, duplicate frame_id, base-redefinition, missing-parent, bad OBB rejection preserves previous valid WorldSnapshot
    EXPECT_EQ(WorldSnapshot::BuildValidated(2000ULL, 8ULL, "calib_pub", {f_fix, f_fix}, {}, snap), PerceptionStatus::INVALID_FRAME_GRAPH);
    FrameEdge cyc_a{"fa", "fb", MakeRotZTrans(0.0, 0.0, 0.0, 0.0)};
    FrameEdge cyc_b{"fb", "fa", MakeRotZTrans(0.0, 0.0, 0.0, 0.0)};
    EXPECT_EQ(WorldSnapshot::BuildValidated(2000ULL, 8ULL, "calib_pub", {cyc_a, cyc_b}, {}, snap), PerceptionStatus::INVALID_FRAME_GRAPH);
    FrameEdge base_redef{"base", "fixture", MakeRotZTrans(0.0, 0.0, 0.0, 0.0)};
    EXPECT_EQ(WorldSnapshot::BuildValidated(2000ULL, 8ULL, "calib_pub", {base_redef}, {}, snap), PerceptionStatus::INVALID_FRAME_GRAPH);
    FrameEdge orphan{"wp_orphan", "missing_parent", MakeRotZTrans(0.0, 0.0, 0.0, 0.0)};
    EXPECT_EQ(WorldSnapshot::BuildValidated(2000ULL, 8ULL, "calib_pub", {orphan}, {}, snap), PerceptionStatus::INVALID_FRAME_GRAPH);
    OrientedBoxObstacle bad_obb{"bad_1", "base", "fixture", {0.0, 0.0, 0.0}, {-5.0, 10.0, 10.0}, {1.0, 0.0, 0.0, 0.0}};
    EXPECT_EQ(WorldSnapshot::BuildValidated(2000ULL, 8ULL, "calib_pub", {}, {bad_obb}, snap), PerceptionStatus::INVALID_OBB);
    EXPECT_EQ(snap.SceneRevision(), 7ULL);

    EXPECT_FALSE(robotperception::contracts::IsSafePerceptionId("CON"));
    EXPECT_FALSE(robotperception::contracts::IsSafePerceptionId("../escape"));
    EXPECT_TRUE(robotperception::contracts::IsSafePerceptionId("workpiece_01"));
}

TEST(WorldSnapshotTest, JsonRoundtripExplicitUnitsNegativeCasesAndFuzz) {
    WorldSnapshot src{};
    FrameEdge f_wp{"workpiece", "base", MakeRotZTrans(0.25, 610.0, -45.0, 120.0)};
    OrientedBoxObstacle tbl{"weld_table", "base", "table", {600.0, 0.0, -25.0}, {800.0, 600.0, 25.0}, {1.0, 0.0, 0.0, 0.0}};
    ASSERT_EQ(WorldSnapshot::BuildValidated(5000000ULL, 3ULL, "robotperception", {f_wp}, {tbl}, src), PerceptionStatus::OK);

    const std::string dumped = src.ToJsonString();
    WorldSnapshot dst{};
    ASSERT_EQ(WorldSnapshot::FromJsonString("\xEF\xBB\xBF" + dumped, dst), PerceptionStatus::OK);
    ASSERT_TRUE(dst.IsValid());
    EXPECT_EQ(dst.SceneRevision(), 3ULL);
    EXPECT_EQ(dst.TimestampNs(), 5000000ULL);
    ASSERT_EQ(dst.Obstacles().size(), 1u);
    EXPECT_EQ(dst.Obstacles()[0].obstacle_id, "weld_table");

    EXPECT_EQ(WorldSnapshot::FromJsonString(R"({"schema_version":"world-snapshot/9.9"})", dst), PerceptionStatus::UNSUPPORTED_VERSION);
    EXPECT_EQ(WorldSnapshot::FromJsonString(R"({"schema_version":"world-snapshot/0.1","ts_ns":1,"scene_revision":1,"producer":"p","frames":[],"obstacles":[]})", dst),
              PerceptionStatus::MISSING_OR_INVALID_UNITS);
    std::string with_nul = dumped;
    with_nul.push_back('\0');
    EXPECT_EQ(WorldSnapshot::FromJsonString(with_nul, dst), PerceptionStatus::PARSE_ERROR);
    EXPECT_EQ(dst.SceneRevision(), 3ULL);

    std::mt19937_64 rng(0xE501B9ULL);
    for (int i = 0; i < 500; ++i) {
        std::string fuzz((rng() % 180u) + 1u, '\0');
        for (char& ch : fuzz) ch = static_cast<char>(rng() & 0xFFu);
        WorldSnapshot tmp{};
        const auto st = WorldSnapshot::FromJsonString(fuzz, tmp);
        if (st != PerceptionStatus::OK) EXPECT_FALSE(tmp.IsValid());
    }
    for (int i = 0; i < 200; ++i) {
        const double ang = static_cast<double>(i) * 0.031;
        const std::array<double, 4> q{std::cos(ang * 0.5), 0.0, std::sin(ang * 0.5), 0.0};
        std::array<double, 9> r{};
        ASSERT_TRUE(QuatWxyzToRotation3x3(q, r));
        const auto q2 = Rotation3x3ToQuatWxyz(r);
        const double dot = std::fabs(q[0] * q2[0] + q[1] * q2[1] + q[2] * q2[2] + q[3] * q2[3]);
        EXPECT_NEAR(dot, 1.0, 1e-12);
    }
}
