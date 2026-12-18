#include "robotcontroller/planning/JointSplineSkillAndReworkPlanner.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <vector>
namespace {
using namespace robotcontroller;
using namespace robotcontroller::planning;

robotcore::config::RobotPackage LoadSkillPkg(int ext_axes = 0) {
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b19_u5_pkg_" + std::to_string(ticks) + "_" + std::to_string(ext_axes));
    std::filesystem::create_directories(dir); const auto p = dir / "robot.yaml";
    {
        std::ofstream out(p, std::ios::binary | std::ios::trunc);
        out << "name: " << (ext_axes == 2 ? "ma2010_d500_8axis" : (ext_axes == 1 ? "ma2010_1ext_7axis" : "ma2010_6axis"))
            << "\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
            << "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
            << "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            << "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            << "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n";
        if (ext_axes >= 1) {
            out << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: ["
                << "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}}";
            if (ext_axes >= 2) out << ",{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}";
            out << "]}\n";
        }
        out << "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    }
    robotcore::config::RobotPackage pkg{}; EXPECT_TRUE(robotcore::config::LoadRobotPackage(p.string(), pkg).ok); return pkg;
}
std::array<double, 11> HomeQ(const robotcore::config::RobotPackage& pkg) {
    std::array<double, 11> q{}; for (std::size_t i = 0; i < 6u; ++i) q[i] = pkg.kinematics.home_position[i]; return q;
}

// R3 Group 1: Unit Tests (6/7/8-Axis Joint Spline, $EX_AX_IGNORE, TIME_BLOCK, STOP 2 Path Brake & E7 + ADR-004 Lifecycle)
TEST(JointSplineSkillReworkUnit, MultiAxisJointSplineExAxIgnoreTimeBlockPayloadAndStop2PathBrake) {
    const auto pkg8 = LoadSkillPkg(2); const jobs::ToolFrameSnapshot tool8{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    robotcore::kinematics::PositionerConfigPod pos8{}; ASSERT_TRUE(BuildPositionerConfigFromPackage(pkg8, pos8));
    auto k0 = HomeQ(pkg8), k1 = k0, k2 = k0, k3 = k0;
    k0[6] = 0.08; k0[7] = -0.10; k1[0] += 0.12; k1[1] -= 0.06; k1[6] = 0.25; k1[7] = 0.15;
    k2[0] += 0.24; k2[2] += 0.08; k2[6] = 0.40; k2[7] = 0.30; k3[0] += 0.30; k3[3] -= 0.10; k3[6] = 0.50; k3[7] = 0.45;
    JointSplineJobRequest req{}; req.q_knots_rad = {k0, k1, k2, k3}; req.speed_scale = 0.65; req.external_axis_ignore_mask = 0x01u;
    req.use_time_blocks = true; req.segment_time_block_s = {0.35, 0.40, 0.35};
    JointSplineJobOutput out_full{}, out_derated{}, out_t1_nullpos{};
    ASSERT_EQ(PlanJointSplineMotionJob(pkg8, tool8, &pos8, req, false, out_full), jobs::MotionStatus::OK);
    for (const auto& qs : out_full.trajectory.q_steps) EXPECT_NEAR(qs[6], 0.08, 1.0e-9);
    EXPECT_NEAR(out_full.trajectory.q_steps.back()[7], 0.45, 1.0e-5);
    ASSERT_EQ(PlanJointSplineMotionJob(pkg8, tool8, nullptr, req, true, out_t1_nullpos), jobs::MotionStatus::OK);
    EXPECT_LE(out_t1_nullpos.max_tcp_speed_mm_s, 250.0);
    req.payload_velocity_scale = 0.50; req.payload_accel_jerk_scale = 0.25;
    ASSERT_EQ(PlanJointSplineMotionJob(pkg8, tool8, &pos8, req, false, out_derated), jobs::MotionStatus::OK);
    EXPECT_GT(out_derated.trajectory.q_steps.size(), out_full.trajectory.q_steps.size() * 15u / 10u);
    req.payload_velocity_scale = 0.10;
    EXPECT_EQ(PlanJointSplineMotionJob(pkg8, tool8, &pos8, req, false, out_derated), jobs::MotionStatus::SAFETY_REJECTED);

    PathBrakeTrajectoryOutput brk{};
    ASSERT_EQ(PlanStop2PathBrakeTrajectory(pkg8, tool8, out_t1_nullpos.core_plan, 0.40 * out_t1_nullpos.total_duration_s, true, brk), jobs::MotionStatus::OK);
    EXPECT_GT(brk.brake_steps, 0u); EXPECT_GT(brk.stopped_u, brk.trigger_u); EXPECT_LE(brk.max_on_curve_err_rad, 1.0e-9); EXPECT_LE(brk.max_tcp_speed_mm_s, 250.0);
    for (double v : brk.brake_trajectory.qd_steps.back()) EXPECT_EQ(v, 0.0);

    const auto pkg7 = LoadSkillPkg(1); const jobs::ToolFrameSnapshot tool7{"torch_default", "base", pkg7.safety.tcp_xyz_mm, pkg7.safety.tcp_rpy_rad};
    auto q7a = HomeQ(pkg7), q7b = q7a, q7c = q7a; q7b[6] = 0.40; q7c[6] = 0.80;
    JointSplineJobRequest req7{}; req7.q_knots_rad = {q7a, q7b, q7c}; req7.speed_scale = 1.0; JointSplineJobOutput out7{};
    ASSERT_EQ(PlanJointSplineMotionJob(pkg7, tool7, nullptr, req7, true, out7), jobs::MotionStatus::OK);
    EXPECT_LE(out7.max_tcp_speed_mm_s, 250.0);
}

TEST(JointSplineSkillReworkUnit, MachineTendE7LaserStandoffPauseBrakeDisarmAndApprovedCapReworkGate) {
    const auto pkg6 = LoadSkillPkg(0); const jobs::ToolFrameSnapshot tool6{"gripper_01", "base", pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad};
    auto p0 = HomeQ(pkg6), p1 = p0, p2 = p0, p3 = p0; p1[0] += 0.12; p1[1] -= 0.05; p2[0] += 0.22; p2[2] += 0.07; p3[0] += 0.10;
    TypedSkillRequest mt_req{}; mt_req.skill_id = "tend_cell_01"; mt_req.kind = TypedSkillKind::MACHINE_TEND_PICK_PLACE;
    mt_req.digital_out_mask64 = (1ULL << 4); mt_req.joint_spline.q_knots_rad = {p0, p1, p2, p3}; mt_req.joint_spline.speed_scale = 0.50;
    const std::vector<SubmitIoRule> conflicting_sub = {{"r_clash", "$OUT[5] = $IN[1]", SubmitRuleOp::COPY_IN, 1, 1, 5, false, SubmitStopMode::NONE}};
    const std::vector<SubmitIoRule> bad_pin0_sub = {{"r_bad", "$OUT[0] = $IN[1]", SubmitRuleOp::COPY_IN, 1, 1, 0, false, SubmitStopMode::NONE}};
    const std::vector<SubmitIoRule> clean_sub = {{"r_lamp", "$OUT[2] = $IN[1]", SubmitRuleOp::COPY_IN, 1, 1, 2, false, SubmitStopMode::NONE}};
    TypedSkillLifecycleRunner runner{};
    EXPECT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, true, mt_req, bad_pin0_sub), jobs::MotionStatus::INVALID_ARGUMENT);
    EXPECT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, true, mt_req, conflicting_sub), jobs::MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.Snapshot().conflict_out_mask64, (1ULL << 4));
    auto nan_req = mt_req; nan_req.joint_spline.q_knots_rad.front()[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, true, nan_req, clean_sub), jobs::MotionStatus::INVALID_ARGUMENT);
    ASSERT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, true, mt_req, clean_sub), jobs::MotionStatus::OK);
    EXPECT_FALSE(runner.Snapshot().arc_enabled); EXPECT_EQ(runner.Snapshot().weld_window_count, 0u);
    ASSERT_EQ(runner.StartSkill(), jobs::MotionStatus::OK); PathBrakeTrajectoryOutput brk{};
    ASSERT_EQ(runner.TriggerPausePathBrake(0.25, &brk), jobs::MotionStatus::OK);
    EXPECT_EQ(runner.Snapshot().state, SkillLifecycleState::PAUSED_PATH_BRAKE); EXPECT_LE(brk.max_on_curve_err_rad, 1.0e-9);
    ASSERT_EQ(runner.ResumeFromPause(), jobs::MotionStatus::OK); ASSERT_EQ(runner.MarkCompleted(), jobs::MotionStatus::OK);
    runner.LatchFault("gripper_air_loss"); EXPECT_FALSE(runner.ActiveTrajectory().valid);
    EXPECT_EQ(runner.RecoverFault(false), jobs::MotionStatus::SAFETY_REJECTED); ASSERT_EQ(runner.RecoverFault(true), jobs::MotionStatus::OK);

    const std::vector<std::array<double, 3>> knots6{{-920.0, -50.0, 960.0}, {-935.0, -15.0, 964.0}, {-935.0, 15.0, 964.0}, {-920.0, 50.0, 960.0}};
    TypedSkillRequest swp_req{}; swp_req.skill_id = "laser_sweep_01"; swp_req.kind = TypedSkillKind::POSTWELD_LASER_INSPECT_SWEEP;
    swp_req.inspect_knots_mm = knots6; swp_req.inspect_normal = {0.0, 0.0, 1.0}; swp_req.inspect_speed_mm_s = 40.0; swp_req.inspect_standoff_mm = 40.0;
    ASSERT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, true, swp_req, clean_sub), jobs::MotionStatus::OK);
    double min_scan_z = 1.0e9;
    for (const auto& qs : runner.ActiveTrajectory().q_steps) {
        robotcore::kinematics::FkTransform fk{}; ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg6.kinematics, {qs[0], qs[1], qs[2], qs[3], qs[4], qs[5]}, pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad, fk));
        min_scan_z = std::min(min_scan_z, fk[11]);
    }
    EXPECT_GE(min_scan_z, 999.5);
    ASSERT_EQ(runner.StartSkill(), jobs::MotionStatus::OK); PathBrakeTrajectoryOutput swp_brk{};
    ASSERT_EQ(runner.TriggerPausePathBrake(0.2505, &swp_brk), jobs::MotionStatus::OK);
    EXPECT_EQ(runner.Snapshot().state, SkillLifecycleState::PAUSED_PATH_BRAKE); ASSERT_EQ(runner.CancelSkill(), jobs::MotionStatus::OK);

    ASSERT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, true, mt_req, clean_sub), jobs::MotionStatus::OK);
    TypedSkillRequest rw_req{}; rw_req.skill_id = "cap_rework_01"; rw_req.kind = TypedSkillKind::APPROVED_CAP_REWORK_PASS;
    rw_req.rework = {"beadqa_01", "proposal", "REWORK_CAP_PROPOSAL", true, -0.35, 0.42, 40.0, 1.4, knots6, {0.0, 0.0, 1.0}};
    EXPECT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, false, rw_req, clean_sub), jobs::MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.Snapshot().state, SkillLifecycleState::IDLE); EXPECT_EQ(runner.StartSkill(), jobs::MotionStatus::UNCONFIGURED);
    rw_req.rework.review_status = "accepted"; rw_req.rework.quality_class = "REJECT_DEFECT";
    EXPECT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, false, rw_req, clean_sub), jobs::MotionStatus::SAFETY_REJECTED);
    rw_req.rework.quality_class = "REWORK_CAP_PROPOSAL"; rw_req.rework.rework_permitted = false;
    EXPECT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, false, rw_req, clean_sub), jobs::MotionStatus::SAFETY_REJECTED);
    rw_req.rework.rework_permitted = true;
    ASSERT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, true, rw_req, clean_sub), jobs::MotionStatus::OK);
    EXPECT_FALSE(runner.Snapshot().arc_enabled);
    ASSERT_EQ(runner.PreflightSkill(pkg6, tool6, nullptr, p0, false, rw_req, clean_sub), jobs::MotionStatus::OK);
    EXPECT_TRUE(runner.Snapshot().arc_enabled); EXPECT_TRUE(runner.Snapshot().trim_clamped);
    EXPECT_NEAR(runner.Snapshot().applied_travel_trim_ratio, -0.20, 1.0e-12); EXPECT_NEAR(runner.Snapshot().applied_wire_trim_ratio, 0.20, 1.0e-12);
    ASSERT_EQ(runner.StartSkill(), jobs::MotionStatus::OK); ASSERT_EQ(runner.TriggerPausePathBrake(0.3505, &swp_brk), jobs::MotionStatus::OK);
    EXPECT_FALSE(runner.Snapshot().arc_enabled);
}

// R3 Group 2: Property Tests (Zone & 8-Axis Non-Contact Workpiece OBB Collision Rejection)
TEST(JointSplineSkillReworkProperty, RejectsWorkspaceZonesAnd8AxisWorkpieceObbCollisionsFailClosed) {
    const auto pkg8 = LoadSkillPkg(2); const jobs::ToolFrameSnapshot tool8{"torch_default", "base", pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad};
    auto q0 = HomeQ(pkg8), q1 = q0, q2 = q0; q1[0] += 0.18; q2[0] += 0.35; robotcore::kinematics::FkTransform fk_mid{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg8.kinematics, {q1[0], q1[1], q1[2], q1[3], q1[4], q1[5]}, pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad, fk_mid));
    JointSplineJobRequest req{}; req.q_knots_rad = {q0, q1, q2}; req.speed_scale = 0.70;
    robotcore::safety::WorkspaceZoneSetPod zones{}; zones.cartesian_count = 1; zones.cartesian[0].id = 3; zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
    zones.cartesian[0].origin_xyz_mm = {fk_mid[3], fk_mid[7], fk_mid[11]}; zones.cartesian[0].min_xyz_mm = {-40.0, -40.0, -40.0}; zones.cartesian[0].max_xyz_mm = {40.0, 40.0, 40.0};
    JointSplineJobOutput z_out{}, c_out{};
    EXPECT_EQ(PlanJointSplineMotionJob(pkg8, tool8, nullptr, req, true, z_out, nullptr, 0ULL, {}, &zones), jobs::MotionStatus::SAFETY_REJECTED);
    ValidatedSceneView scene{}; scene.valid = true; scene.ts_ns = 1000ULL; scene.scene_revision = 1ULL;
    scene.obstacles_base.push_back({"wp_blk", "workpiece", {fk_mid[3], fk_mid[7], fk_mid[11] - 28.0}, {10.0, 10.0, 10.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
    EXPECT_EQ(PlanJointSplineMotionJob(pkg8, tool8, nullptr, req, true, c_out, &scene, 1000ULL), jobs::MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(c_out.collision.verdict, CollisionVerdict::OBB_COLLISION);
}

// R3 Group 3: Fuzz Tests (Malformed Joint Spline, Stop2 Brake & Skill Runner Inputs)
TEST(JointSplineSkillReworkFuzz, MalformedInputsNeverCrashAndFailClosed) {
    const auto pkg6 = LoadSkillPkg(0); const jobs::ToolFrameSnapshot tool6{"torch_default", "base", pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad};
    const auto q0 = HomeQ(pkg6); std::mt19937_64 rng(20261129ULL); std::uniform_real_distribution<double> dq(-0.18, 0.18);
    std::size_t valid_ok = 0; TypedSkillLifecycleRunner runner{};
    for (int i = 0; i < 60; ++i) {
        JointSplineJobRequest req{}; auto qa = q0, qb = q0;
        if (i % 6 == 0) qa[0] = std::numeric_limits<double>::quiet_NaN();
        else if (i % 6 == 1) qb[6] = 0.5;
        else if (i % 6 == 2) req.external_axis_ignore_mask = 0x03u;
        else if (i % 6 == 3) qb[0] = 99.0;
        else if (i % 6 == 4) {
            PathBrakeTrajectoryOutput brk{}; EXPECT_NE(PlanStop2PathBrakeTrajectory(pkg6, tool6, {}, -1.0, true, brk), jobs::MotionStatus::OK);
            TypedSkillRequest sreq{}; sreq.kind = TypedSkillKind::APPROVED_CAP_REWORK_PASS;
            EXPECT_NE(runner.PreflightSkill(pkg6, tool6, nullptr, q0, true, sreq), jobs::MotionStatus::OK); continue;
        } else {
            for (std::size_t j = 0; j < 6u; ++j) qb[j] += dq(rng);
            qb[0] += 0.05; req.q_knots_rad = {qa, qb}; req.speed_scale = 0.55; JointSplineJobOutput vout{};
            if (PlanJointSplineMotionJob(pkg6, tool6, nullptr, req, true, vout) == jobs::MotionStatus::OK) { ++valid_ok; EXPECT_LE(vout.max_tcp_speed_mm_s, 250.0); }
            continue;
        }
        req.q_knots_rad = {qa, qb}; JointSplineJobOutput out{};
        EXPECT_NE(PlanJointSplineMotionJob(pkg6, tool6, nullptr, req, (rng() & 1ULL) != 0ULL, out), jobs::MotionStatus::OK);
    }
    EXPECT_GT(valid_ok, 6u);
}

// R3 Group 4: Timing Tests (Deterministic Planning & STOP 2 Braking Latency)
TEST(JointSplineSkillReworkTiming, JointSplineAndStop2BrakePlanWithinBudget) {
    const auto pkg6 = LoadSkillPkg(0); const jobs::ToolFrameSnapshot tool6{"torch_default", "base", pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad};
    auto k0 = HomeQ(pkg6), k1 = k0, k2 = k0; k1[0] += 0.15; k2[0] += 0.30;
    JointSplineJobRequest req{}; req.q_knots_rad = {k0, k1, k2}; req.speed_scale = 0.60; JointSplineJobOutput out{};
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_EQ(PlanJointSplineMotionJob(pkg6, tool6, nullptr, req, false, out), jobs::MotionStatus::OK);
    PathBrakeTrajectoryOutput brk{}; ASSERT_EQ(PlanStop2PathBrakeTrajectory(pkg6, tool6, out.core_plan, 0.5 * out.total_duration_s, false, brk), jobs::MotionStatus::OK);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(ms, 250.0);
}
}  // namespace
