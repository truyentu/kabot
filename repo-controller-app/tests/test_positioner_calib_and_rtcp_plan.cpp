#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <bcrypt.h>
#pragma comment(lib, "bcrypt.lib")
#endif
#include <gtest/gtest.h>
#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/RtcpWeldPlanner.hpp"
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <vector>
namespace {
using namespace robotcontroller::planning; using namespace robotcontroller::jobs; using robotcontroller::adapters::MailboxFeedbackPort;
std::string Sha256FileHex(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary); if (!in.is_open()) return "";
    std::vector<uint8_t> msg((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>()); uint8_t dig[32]{};
#ifdef _WIN32
    if (BCryptHash(BCRYPT_SHA256_ALG_HANDLE, nullptr, 0, msg.empty() ? nullptr : msg.data(), static_cast<ULONG>(msg.size()), dig, 32) != 0) return "";
#endif
    char hex[65]{}; for (int i = 0; i < 32; ++i) std::snprintf(hex + 2 * i, 3, "%02x", dig[i]); return std::string(hex);
}
double MaxAbs11Arr(const double (&arr)[RT_MAX_JOINTS]) noexcept { double m = 0.0; for (double v : arr) m = std::max(m, std::fabs(v)); return m; }
std::filesystem::path Write8AxisYaml(const std::string& name, int ext_axes = 2) {
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "b14_u5"; std::filesystem::create_directories(dir);
    const auto p = dir / (name + ".yaml"); std::ofstream out(p, std::ios::binary | std::ios::trunc);
    out << "name: ma2010_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\nexternal_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [";
    for (int k = 0; k < ext_axes; ++k) out << (k > 0 ? "," : "") << "{name: E" << (k + 1) << ", type: rotary, origin_xyz_mm: [0, 0, " << (k == 0 ? 260 : 0) << "], origin_rpy_deg: [0, 0, 0], axis: " << (k == 0 ? "[0, -1, 0]" : "[0, 0, -1]") << ", home_deg: 0, limits: {q_min_deg: " << (k == 0 ? -135 : -200) << ", q_max_deg: " << (k == 0 ? 135 : 200) << ", max_velocity_deg_s: " << (k == 0 ? 80 : 160) << ", max_acceleration_deg_s2: " << (k == 0 ? 240 : 480) << ", max_jerk_deg_s3: " << (k == 0 ? 1200 : 2400) << "}}";
    out << "]}\nsafety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    return p;
}
}  // namespace
TEST(PositionerCalibRtcpUnit, LegacySha256ThreePhaseCalibRegistry8AxisMotionAndDynamicObb) {
#ifdef _WIN32
    EXPECT_EQ(Sha256FileHex("E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/calibration/PositionerCalibrationService.cpp"), "11560fad61aa3208dc86786eb79eb126817b792b485b4b9f6b049e18ae1b96c0");
    EXPECT_EQ(Sha256FileHex("E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/motion/CoordinatedMotion.cpp"), "40eea5ab105a0e62fc676a2af6c1ee5b2b3191b4111cb68dd63bd736ee62cb86");
#endif
    MailboxFeedbackPort mb{}; ASSERT_TRUE(mb.StartWorker()); mb.SetInitialJointPose11({0.0, -0.30, 0.55, 0.0, -1.25, 0.0, -0.06, 0.08, 0.0, 0.0, 0.0});
    MotionSimRunner runner(mb); EXPECT_EQ(runner.LoadRobotPackageFromFile(Write8AxisYaml("pkg9_reject", 3).u8string()), MotionStatus::INVALID_CONFIG);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(Write8AxisYaml("pkg8").u8string()), MotionStatus::OK);
    EXPECT_NEAR(runner.CurrentAllJointPositions()[6], -0.06, 1e-6); EXPECT_NEAR(runner.CurrentAllJointPositions()[7], 0.08, 1e-6);
    ASSERT_EQ(runner.StartHoming(0.25, "h1"), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(12000), MotionStatus::OK); ASSERT_TRUE(runner.IsHomed());
    ASSERT_EQ(runner.StartJogJoint(6, 0.05, 0.20, "jog-e1"), MotionStatus::OK);
    for (int k = 0; k < 2000 && runner.State() != RunnerState::IDLE; ++k) { if ((k % 50) == 0) ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
    EXPECT_NEAR(runner.CurrentAllJointPositions()[6], 0.05, 1e-6);
    ASSERT_EQ(runner.StartJogCartesian(4.0, -3.0, 2.0, 0.20, "jog-cart8"), MotionStatus::OK);
    for (int k = 0; k < 2000 && runner.State() != RunnerState::IDLE; ++k) { if ((k % 50) == 0) ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
    EXPECT_NEAR(runner.CurrentAllJointPositions()[6], 0.05, 1e-6);
    auto q6_goal = runner.CurrentJointPositions(); q6_goal[0] += 0.008; robotcore::trajectory::JointPtp6Plan ptp6{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(runner.T1Limits(), {runner.CurrentJointPositions(), q6_goal, 0.24}, ptp6), robotcore::trajectory::Ptp6PlanStatus::OK);
    ASSERT_EQ(runner.StartPlannedTrajectory(ptp6, "ptp6_on_8"), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(20000), MotionStatus::OK); EXPECT_NEAR(runner.CurrentAllJointPositions()[6], 0.05, 1e-6);
    auto ptp_goal = runner.CurrentAllJointPositions(); ptp_goal[6] = 0.0; ptp_goal[7] = 0.0; robotcore::trajectory::JointPtpNPlan ptp8{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtpN(runner.T1LimitsN(), {runner.CurrentAllJointPositions(), ptp_goal, 0.24, 8, {}}, ptp8), robotcore::trajectory::PtpNPlanStatus::OK);
    ASSERT_EQ(runner.StartPlannedMultiAxisTrajectory(ptp8, "ptp8"), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(8000), MotionStatus::OK); EXPECT_NEAR(runner.CurrentAllJointPositions()[6], 0.0, 1e-6);
    ASSERT_EQ(runner.StartHoming(0.25, "h2"), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(12000), MotionStatus::OK);
    ASSERT_EQ(runner.StartJogCartesian(0.0, 0.0, 35.0, 0.20, "standoff"), MotionStatus::OK);
    for (int k = 0; k < 2000 && runner.State() != RunnerState::IDLE; ++k) { if ((k % 50) == 0) ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
    PositionerCalibrationSession cal{}; ASSERT_EQ(cal.Reset(runner.Package()), CalibrationStatus::OK);
    ASSERT_EQ(cal.StartPhase(PosCalibPhase::POSITIONER_BASE), CalibrationStatus::OK);
    ASSERT_EQ(cal.RecordPoint({-980.0, 5.0, 845.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({-880.0, 5.0, 845.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({-980.0, 105.0, 845.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.FinishPhase(), CalibrationStatus::OK);
    ASSERT_EQ(cal.StartPhase(PosCalibPhase::POSITIONER_BASE), CalibrationStatus::OK);
    ASSERT_EQ(cal.RecordPoint({-980.0, 0.0, 840.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({-880.0, 0.0, 840.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({-980.0, 100.0, 840.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.FinishPhase(), CalibrationStatus::OK);
    robotcore::kinematics::PositionerFkResultPod fk0{}; ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(cal.Config(), 0.0, 0.0, fk0), robotcore::kinematics::PositionerStatus::OK);
    const std::array<double, 3> o_fp{fk0.world_to_faceplate[3] + 10.0, fk0.world_to_faceplate[7] - 10.0, fk0.world_to_faceplate[11]};
    ASSERT_EQ(cal.StartPhase(PosCalibPhase::WORKPIECE_FRAME), CalibrationStatus::OK);
    ASSERT_EQ(cal.RecordPoint(o_fp, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({o_fp[0] + 120.0, o_fp[1], o_fp[2]}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({o_fp[0], o_fp[1] + 120.0, o_fp[2]}, 0.0, 0.0), CalibrationStatus::OK);
    ASSERT_EQ(cal.FinishPhase(), CalibrationStatus::OK); EXPECT_TRUE(cal.Status().workpiece_calibrated);
    ASSERT_EQ(cal.StartPhase(PosCalibPhase::POSITIONER_BASE), CalibrationStatus::OK);
    ASSERT_EQ(cal.RecordPoint({-980.0, 0.0, 840.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({-880.0, 0.0, 840.0}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({-980.0, 100.0, 840.0}, 0.0, 0.0), CalibrationStatus::OK);
    ASSERT_EQ(cal.FinishPhase(), CalibrationStatus::OK); EXPECT_FALSE(cal.Status().workpiece_calibrated);
    ASSERT_EQ(cal.StartPhase(PosCalibPhase::WORKPIECE_FRAME), CalibrationStatus::OK);
    ASSERT_EQ(cal.RecordPoint(o_fp, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({o_fp[0] + 120.0, o_fp[1], o_fp[2]}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.RecordPoint({o_fp[0], o_fp[1] + 120.0, o_fp[2]}, 0.0, 0.0), CalibrationStatus::OK); ASSERT_EQ(cal.FinishPhase(), CalibrationStatus::OK);
    ASSERT_EQ(cal.StartPhase(PosCalibPhase::VERIFICATION, 0.5, 3), CalibrationStatus::OK);
    const std::array<double, 3> ref_fp{40.0, -25.0, 15.0};
    for (double ang : {0.0, 0.25, -0.35}) { robotcore::kinematics::PositionerFkResultPod fka{}; ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(cal.Config(), ang, -0.5 * ang, fka), robotcore::kinematics::PositionerStatus::OK); const auto& m = fka.world_to_faceplate; ASSERT_EQ(cal.RecordPoint({m[0] * ref_fp[0] + m[1] * ref_fp[1] + m[2] * ref_fp[2] + m[3], m[4] * ref_fp[0] + m[5] * ref_fp[1] + m[6] * ref_fp[2] + m[7], m[8] * ref_fp[0] + m[9] * ref_fp[1] + m[10] * ref_fp[2] + m[11]}, ang, -0.5 * ang), CalibrationStatus::OK); }
    PersistedPositionerCalib saved{}, loaded{}, refl{}; ASSERT_EQ(cal.FinishPhase(&saved), CalibrationStatus::OK); EXPECT_TRUE(saved.verified && saved.max_verify_deviation_mm < 1e-6);
    refl = saved; refl.workpiece_mount[0] = -refl.workpiece_mount[0]; EXPECT_EQ(cal.ApplyPersisted(refl), CalibrationStatus::INVALID_TRANSFORM);
    const auto reg_dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b14_u5_reg_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(reg_dir); { std::ofstream tmp(reg_dir / "positioner_calib_rev_000001.json.tmp", std::ios::binary); tmp << "orphan"; }
    PositionerCalibRegistry reg(reg_dir); EXPECT_EQ(reg.Save(refl), CalibrationStatus::INVALID_TRANSFORM); ASSERT_EQ(reg.Save(saved), CalibrationStatus::OK); EXPECT_EQ(reg.Revision(), 2u);
    ASSERT_EQ(reg.LoadLatest(loaded), CalibrationStatus::OK);
    { std::ofstream bad(reg_dir / "positioner_calib_rev_000003.json", std::ios::binary); bad << "{\"schema_version\":123}"; }
    EXPECT_EQ(reg.LoadLatest(loaded), CalibrationStatus::PARSE_ERROR);
    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    robotcontroller::welding::WeaveConfig wv{}; wv.pattern = robotcontroller::welding::WeavePattern::SINUSOIDAL; wv.amplitude_mm = 1.5; wv.wavelength_mm = 12.0;
    RtcpWeldPlanOutput neg_out{}, plan_out{}, rot_clear{}, rot_col{}, stale_out{};
    EXPECT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, cal.Config(), {{-20.0, 0.0, 10.0}, {25.0, 0.0, 10.0}}, {0.0, 0.0, 1.0}, wv, runner.CurrentAllJointPositions(), 260.0, true, neg_out), MotionStatus::MODE_FORBIDDEN);
    auto bad_q = runner.CurrentAllJointPositions(); bad_q[8] = 0.01;
    EXPECT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, cal.Config(), {{-20.0, 0.0, 10.0}, {25.0, 0.0, 10.0}}, {0.0, 0.0, 1.0}, wv, bad_q, 35.0, true, neg_out), MotionStatus::INVALID_ARGUMENT);
    ValidatedSceneView wp_scene{1000ULL, 1ULL, {{"wp_plate", "workpiece", {o_fp[0] + 2.5, o_fp[1], o_fp[2] + 2.0}, {30.0, 20.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    ASSERT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, cal.Config(), {{-20.0, 0.0, 10.0}, {25.0, 0.0, 10.0}}, {0.0, 0.0, 1.0}, wv, runner.CurrentAllJointPositions(), 35.0, true, plan_out, &wp_scene, 1500ULL), MotionStatus::OK);
    EXPECT_EQ(plan_out.collision.verdict, CollisionVerdict::CLEAR); EXPECT_LE(plan_out.max_tcp_speed_mm_s, 250.0);
    ValidatedSceneView clamp_scene{1000ULL, 2ULL, {{"pos_clamp", "fixture", {o_fp[0] + 58.0, o_fp[1], o_fp[2] + 55.0}, {14.0, 40.0, 16.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    EXPECT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, cal.Config(), {{-10.0, 0.0, 10.0}, {10.0, 0.0, 10.0}}, {0.0, 0.0, 1.0}, {}, runner.CurrentAllJointPositions(), 35.0, true, rot_clear, &clamp_scene, 1500ULL), MotionStatus::OK);
    EXPECT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, cal.Config(), {{-10.0, 0.0, 10.0}, {10.0, 0.0, 10.0}}, {0.6, 0.0, 0.8}, {}, runner.CurrentAllJointPositions(), 35.0, true, rot_col, &clamp_scene, 1500ULL), MotionStatus::PLAN_FAILED);
    EXPECT_EQ(rot_col.collision.verdict, CollisionVerdict::OBB_COLLISION);
    EXPECT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, cal.Config(), {{-10.0, 0.0, 10.0}, {10.0, 0.0, 10.0}}, {0.0, 0.0, 1.0}, {}, runner.CurrentAllJointPositions(), 35.0, true, stale_out, &clamp_scene, 5000000000ULL), MotionStatus::PLAN_FAILED);
    EXPECT_EQ(stale_out.collision.verdict, CollisionVerdict::SCENE_STALE);
    ASSERT_EQ(runner.StartMultiAxisDiscreteTrajectory(plan_out.trajectory, "rtcp-exec"), MotionStatus::OK); bool held = false;
    for (int k = 0; k < 25000 && runner.State() != RunnerState::IDLE; ++k) { if (k == 80) ASSERT_EQ(runner.SetSpeedOverride(0.0), MotionStatus::OK); if (k == 420) { held = (MaxAbs11Arr(mb.ReadFeedback(runner.CurrentTimeNs()).qd) < 1e-9); ASSERT_EQ(runner.SetSpeedOverride(1.0), MotionStatus::OK); } ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
    EXPECT_TRUE(held && runner.State() == RunnerState::IDLE); mb.StopWorker();
}
TEST(PositionerCalibRtcpProperty, CurvedContinuousE1E2RtcpAndWristSingularitySatisfyAllInvariants) {
    SimulatedFeedbackPort sim{}; MotionSimRunner runner(sim); ASSERT_EQ(runner.LoadRobotPackageFromFile(Write8AxisYaml("pkg8_prop").u8string()), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{}; ASSERT_TRUE(BuildPositionerConfigFromPackage(runner.Package(), pcfg));
    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    const std::vector<std::array<double, 3>> curved_pts{{-25.0, -6.0, 12.0}, {0.0, 4.0, 14.0}, {25.0, -4.0, 12.0}};
    const std::vector<std::array<double, 3>> curved_norms{{-0.15, -0.15, std::sqrt(1.0 - 0.045)}, {-0.28, 0.0, std::sqrt(1.0 - 0.0784)}, {-0.20, 0.20, std::sqrt(1.0 - 0.08)}};
    RtcpWeldPlanOutput dyn_out{}; ASSERT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, pcfg, curved_pts, curved_norms[0], {}, runner.CurrentAllJointPositions(), 30.0, false, dyn_out, nullptr, 0ULL, {}, &curved_norms), MotionStatus::OK);
    EXPECT_LT(dyn_out.max_gravity_residual_deg, 1e-2); EXPECT_GT(std::hypot(dyn_out.trajectory.q_steps[dyn_out.seam_end_step][6] - dyn_out.trajectory.q_steps[dyn_out.seam_start_step][6], dyn_out.trajectory.q_steps[dyn_out.seam_end_step][7] - dyn_out.trajectory.q_steps[dyn_out.seam_start_step][7]), 0.35);
    double max_ext_qd = 0.0; for (std::size_t k = dyn_out.seam_start_step; k <= dyn_out.seam_end_step; ++k) max_ext_qd = std::max({max_ext_qd, std::fabs(dyn_out.trajectory.qd_steps[k][6]), std::fabs(dyn_out.trajectory.qd_steps[k][7])});
    EXPECT_GT(max_ext_qd, 0.02); for (int j = 0; j < 11; ++j) EXPECT_DOUBLE_EQ(dyn_out.trajectory.qd_steps.back()[static_cast<std::size_t>(j)], 0.0);
    for (const auto& qs : dyn_out.trajectory.q_steps) for (int j = 8; j < 11; ++j) EXPECT_DOUBLE_EQ(qs[static_cast<std::size_t>(j)], 0.0);
    std::array<double, 6> q_ws{}; robotcore::kinematics::FkTransform fk_ws{}; bool got_ws = false;
    for (double x_try : {-600.0, -500.0, -420.0, 420.0, 500.0, 600.0}) for (double z_try : {80.0, 180.0, 300.0, 1240.0}) {
        if (got_ws) break; const robotcore::kinematics::FkTransform tgt{-1, 0, 0, x_try, 0, 1, 0, 0.0, 0, 0, -1, z_try, 0, 0, 0, 1}; robotcore::kinematics::PieperIkSolutionSet sset{};
        if (robotcore::kinematics::SolvePieperIk6(runner.Package().kinematics, tgt, tool.tcp_xyz_mm, tool.tcp_rpy_rad, sset) != robotcore::kinematics::PieperIkStatus::OK) continue;
        for (uint8_t b = 0; b < sset.count; ++b) if (sset.solutions[b].valid && std::fabs(sset.solutions[b].q[4]) >= 0.03 && std::fabs(sset.solutions[b].q[4]) <= 0.14) {
            bool lim_ok = true; for (std::size_t j = 0; j < 6u; ++j) if (sset.solutions[b].q[j] < runner.Package().safety.q_min[j] + 0.15 || sset.solutions[b].q[j] > runner.Package().safety.q_max[j] - 0.15) lim_ok = false;
            if (lim_ok) { q_ws = sset.solutions[b].q; fk_ws = tgt; got_ws = true; break; }
        }
    }
    ASSERT_TRUE(got_ws); auto pcfg_ws = pcfg; pcfg_ws.base_xyz_mm = {fk_ws[3], fk_ws[7], fk_ws[11] - 380.0}; RtcpWeldPlanOutput ws_out{};
    ASSERT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, pcfg_ws, {{-12.0, -6.0, 0.0}, {12.0, 6.0, 0.0}}, {0.0, 0.0, 1.0}, {}, {q_ws[0], q_ws[1], q_ws[2], q_ws[3], q_ws[4], q_ws[5], 0, 0, 0, 0, 0}, 35.0, false, ws_out), MotionStatus::OK);
    EXPECT_GT(ws_out.wrist_override_steps, 0u);
}
TEST(PositionerCalibRtcpFuzz, TenThousandAdversarialExecutorCalibAndPlannerInputsFailClosed) {
    SimulatedFeedbackPort sim{}; MotionSimRunner runner(sim); ASSERT_EQ(runner.LoadRobotPackageFromFile(Write8AxisYaml("pkg8_fuzz").u8string()), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{}; ASSERT_TRUE(BuildPositionerConfigFromPackage(runner.Package(), pcfg));
    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    RtcpWeldPlanOutput base_plan{}; ASSERT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, pcfg, {{-10.0, 0.0, 12.0}, {10.0, 0.0, 12.0}}, {0.0, 0.0, 1.0}, {}, runner.CurrentAllJointPositions(), 40.0, false, base_plan), MotionStatus::OK);
    auto nan_pkg = runner.Package(); nan_pkg.safety.qd_max[0] = std::numeric_limits<double>::quiet_NaN();
    MultiAxisStepExecutor nan_ex{}, base_ex{}; EXPECT_EQ(nan_ex.Init(nan_pkg, base_plan.trajectory, runner.CurrentAllJointPositions(), false, 1.0), MotionStatus::INVALID_CONFIG);
    ASSERT_EQ(base_ex.Init(runner.Package(), base_plan.trajectory, runner.CurrentAllJointPositions(), false, 1.0), MotionStatus::OK);
    uint64_t st = 0xB1405CAFEULL; auto rng = [&]() { st ^= st >> 12; st ^= st << 25; st ^= st >> 27; return st * 2685821657736338717ULL; };
    for (int i = 0; i < 10000; ++i) {
        MultiAxisStepExecutor ex = base_ex; auto fb_q = runner.CurrentAllJointPositions(); std::array<double, 11> fb_qd{};
        double ov = (static_cast<double>(rng() % 2000ULL) - 500.0) / 1000.0; const uint64_t mode = rng() & 7ULL;
        if (mode == 0ULL) ov = std::numeric_limits<double>::quiet_NaN(); else if (mode == 1ULL) fb_q[rng() % 8ULL] += 0.05;
        else if (mode == 2ULL) fb_q[8u + (rng() % 3ULL)] = 0.1; else if (mode == 3ULL) { const uint64_t b = rng(); std::memcpy(&fb_qd[rng() % 11ULL], &b, 8); }
        robotcore::rt::TrackerStepOutputN so{}; if (ex.Step(fb_q, fb_qd, ov, so) == robotcore::rt::TrackerStatus::OK) for (int j = 0; j < 11; ++j) EXPECT_TRUE(std::isfinite(so.target_q[static_cast<std::size_t>(j)]) && std::isfinite(so.target_qd[static_cast<std::size_t>(j)]));
        if ((i % 100) == 0) {
            PositionerCalibrationSession cal{}; ASSERT_EQ(cal.Reset(runner.Package()), CalibrationStatus::OK); ASSERT_EQ(cal.StartPhase(PosCalibPhase::POSITIONER_BASE), CalibrationStatus::OK);
            std::array<double, 3> p0{0, 0, 0}, p1{1, 0, 0}, p2{2, 0, 0}; if ((rng() & 1ULL) != 0ULL) { const uint64_t b = rng(); std::memcpy(&p1[0], &b, 8); }
            (void)cal.RecordPoint(p0, 0, 0); (void)cal.RecordPoint(p1, 0, 0); (void)cal.RecordPoint(p2, 0, 0); EXPECT_NE(cal.FinishPhase(), CalibrationStatus::OK);
            std::array<double, 3> n_wp{0.0, 0.0, (rng() & 1ULL) ? 0.0 : 5.0}; auto q_in = runner.CurrentAllJointPositions();
            if ((rng() & 3ULL) == 0ULL) { const uint64_t b = rng(); std::memcpy(&q_in[rng() % 11ULL], &b, 8); }
            RtcpWeldPlanOutput out{}; EXPECT_NE(PlanRtcpContinuousWeld(runner.Package(), tool, pcfg, {{-10.0, 0.0, 12.0}, {10.0, 0.0, 12.0}}, n_wp, {}, q_in, 35.0, true, out), MotionStatus::OK);
        }
    }
}
TEST(PositionerCalibRtcpTiming, PlanRtcpSeamUnder15MsAndStepUnder10UsP50And15UsP99) {
    SimulatedFeedbackPort sim{}; MotionSimRunner runner(sim); ASSERT_EQ(runner.LoadRobotPackageFromFile(Write8AxisYaml("pkg8_timing").u8string()), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "h-tim"), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(12000), MotionStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{}; ASSERT_TRUE(BuildPositionerConfigFromPackage(runner.Package(), pcfg));
    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    RtcpWeldPlanOutput pre{}, out{}; ASSERT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, pcfg, {{-12.0, 0.0, 32.0}, {12.0, 0.0, 32.0}}, {0.0, 0.0, 1.0}, {}, runner.CurrentAllJointPositions(), 60.0, false, pre), MotionStatus::OK);
    const auto q_seam0 = pre.trajectory.q_steps[pre.seam_start_step]; const auto t0 = std::chrono::steady_clock::now();
    ASSERT_EQ(PlanRtcpContinuousWeld(runner.Package(), tool, pcfg, {{-12.0, 0.0, 32.0}, {12.0, 0.0, 32.0}}, {0.0, 0.0, 1.0}, {}, q_seam0, 60.0, false, out), MotionStatus::OK);
    const auto plan_us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count();
    MultiAxisStepExecutor ex{}; ASSERT_EQ(ex.Init(runner.Package(), out.trajectory, q_seam0, false, 1.0), MotionStatus::OK);
    auto q = q_seam0; std::array<double, 11> qd{}; std::vector<int64_t> step_ns; step_ns.reserve(10000);
    for (int i = 0; i < 10000; ++i) {
        if (ex.IsFinished()) { ASSERT_EQ(ex.Init(runner.Package(), out.trajectory, q_seam0, false, 1.0), MotionStatus::OK); q = q_seam0; qd = {}; }
        robotcore::rt::TrackerStepOutputN so{}; const auto s0 = std::chrono::steady_clock::now(); ASSERT_EQ(ex.Step(q, qd, 0.9, so), robotcore::rt::TrackerStatus::OK);
        step_ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - s0).count()); q = so.target_q; qd = so.target_qd;
    }
    std::sort(step_ns.begin(), step_ns.end()); std::cout << "RTCP_PLAN_US=" << plan_us << " STEP_P50_NS=" << step_ns[5000] << " STEP_P99_NS=" << step_ns[9900] << std::endl;
    EXPECT_LT(plan_us, 15000); EXPECT_LT(step_ns[5000], 10000); EXPECT_LT(step_ns[9900], 15000);
}
