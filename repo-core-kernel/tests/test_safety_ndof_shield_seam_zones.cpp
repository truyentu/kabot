#define EIGEN_NO_MALLOC
#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/rt/RtSeamCorrection.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcore;
using namespace robotcore::kinematics;
using namespace robotcore::safety;

std::string WriteTempYaml(const std::string& filename, const std::string& body) {
    const auto dir = std::filesystem::path("E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B20-NDOF-MORPHOLOGY-3TO11-V4/u2_tmp_yaml");
    std::filesystem::create_directories(dir);
    const auto path = dir / filename;
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out << body;
    out.close();
    return path.u8string();
}

UrdfChain11Pod MakePpprr5Chain() {
    UrdfChain11Pod c{};
    c.arm_dof = 5; c.ext_dof = 0; c.configured = 1;
    c.family = KinematicFamily::GANTRY_CARTESIAN_3_TO_5;
    c.task_mask = TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
    c.joints[0] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -0.5, 3.0, JointKind::PRISMATIC, {}};
    c.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -0.5, 2.0, JointKind::PRISMATIC, {}};
    c.joints[2] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -1.0, 0.5, JointKind::PRISMATIC, {}};
    c.joints[3] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -1.5, 1.5, JointKind::REVOLUTE, {}};
    c.joints[4] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.5, 1.5, JointKind::REVOLUTE, {}};
    c.flange_xyz_mm = {0, 0, -100.0};
    c.flange_rpy_rad = {PI, 0.0, 0.0};
    return c;
}

SafetyConfig MakeSafetyCfgForChain(const UrdfChain11Pod& ch, bool allow_seam = true) {
    SafetyConfig sc{};
    sc.num_joints = static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof);
    sc.num_external_axes = static_cast<int>(ch.ext_dof);
    sc.cycle_ns = 1000000ULL; sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = Strictness::HARD_REJECT;
    sc.check_velocity = true; sc.check_acceleration = true; sc.check_cartesian = true;
    sc.check_singularity = true; sc.check_process = true;
    sc.kinematics_configured = true; sc.allow_seam_offset = allow_seam;
    for (int i = 0; i < sc.num_joints; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const bool pris = (ch.joints[u].kind == JointKind::PRISMATIC);
        sc.q_min[u] = ch.joints[u].q_min;
        sc.q_max[u] = ch.joints[u].q_max;
        sc.qd_max[u] = pris ? 1.5 : 3.0;
        sc.qdd_max[u] = pris ? 6.0 : 15.0;
    }
    sc.tcp_xyz_mm = {0.0, 0.0, 120.0}; sc.tcp_rpy_rad = {0.0, 0.0, 0.0};
    sc.workspace_x_min = -1000.0; sc.workspace_x_max = 4000.0;
    sc.workspace_y_min = -1000.0; sc.workspace_y_max = 3000.0;
    sc.workspace_z_min = -1500.0; sc.workspace_z_max = 2500.0;
    sc.sigma_min_threshold = 0.02; sc.jacobian_linear_scale_mm = 1000.0;
    sc.torch_angle_max_deg = 70.0; sc.travel_speed_max_mm_s = 2500.0; sc.wire_feed_max_mm_min = 18000.0;
    sc.work_normal = {0.0, 0.0, -1.0};
    return sc;
}

SafetyInput MakeCleanInput(const std::array<double, 11>& q) {
    SafetyInput in{};
    in.current_q = q; in.target_q = q;
    in.timestamp_ns = 10000000ULL; in.last_feedback_ns = 10000000ULL; in.command_ts_ns = 10000000ULL;
    in.estop_active = false; in.servo_fault = false; in.collision_detected = false;
    in.wire_feed_mm_min = 5000.0;
    return in;
}
}  // namespace

TEST(NdofShieldSeamZonesUnit, AllViolationCodesPpprr5dAcceptVs6dRejectAndSeamMixedClamp) {
    static_assert(sizeof(SafetyConfig) == 792 && alignof(SafetyConfig) == 8);
    static_assert(sizeof(RtCommandV1) == 256 && sizeof(RtFeedbackV1) == 320);

    const auto ppprr = MakePpprr5Chain();
    const auto sc5 = MakeSafetyCfgForChain(ppprr, true);
    const auto m5 = BuildSafetyKinematicsModel(ppprr);
    SafetyShield shield5(sc5, m5);

    const std::array<double, 11> q5{0.8, 0.4, -0.2, 0.15, -0.15};
    auto ok_in = MakeCleanInput(q5);
    const auto v_ok = shield5.Verify(ok_in);
    EXPECT_EQ(v_ok.verdict, Verdict::ACCEPT);
    EXPECT_EQ(v_ok.primary_violation, ViolationCode::NONE);

    // CRITICAL ADR-009 Gate: PPPRR 5-DOF accepts under XYZ_TOOL_AXIS_5DOF, rejects SINGULARITY under SE3_6DOF!
    auto m5_bad6d = m5;
    m5_bad6d.task_mask = TaskSpaceMask::SE3_6DOF;
    SafetyShield shield5_6d(sc5, m5_bad6d);
    const auto v_6d = shield5_6d.Verify(ok_in);
    EXPECT_EQ(v_6d.verdict, Verdict::REJECT);
    EXPECT_EQ(v_6d.primary_violation, ViolationCode::SINGULARITY);

    // Every SafetyShield ViolationCode on N-DOF path:
    {
        auto in = ok_in; in.estop_active = true;
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::E_STOP);
    }
    {
        auto in = ok_in; in.servo_fault = true;
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::SERVO_FAULT);
    }
    {
        auto in = ok_in; in.collision_detected = true;
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::COLLISION);
    }
    {
        auto bad_m = m5; bad_m.joint_kinds[0] = JointKind::REVOLUTE;  // mismatches PRISMATIC chain11.joints[0]
        EXPECT_EQ(SafetyShield(sc5, bad_m).Verify(ok_in).primary_violation, ViolationCode::INVALID_CONFIG);
    }
    {
        auto in = ok_in; in.target_q[5] = 0.01;  // inactive slot on 5-DOF -> fail-closed INVALID_INPUT
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::INVALID_INPUT);
    }
    {
        auto in = ok_in; in.last_feedback_ns = 1000000ULL;
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::STALE_FEEDBACK);
    }
    {
        auto in = ok_in; in.command_ts_ns = 1000000ULL;
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::STALE_COMMAND);
    }
    {
        auto in = ok_in; in.target_q[0] = 3.05;  // > q_max 3.0 m
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::JOINT_POS_LIMIT);
    }
    {
        auto in = ok_in; in.target_q[0] = q5[0] + 0.002;  // 2.0 m/s > 1.5 m/s
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::JOINT_VEL_LIMIT);
    }
    {
        auto in = ok_in; in.target_q[0] = q5[0] + 0.0005; in.target_qd[0] = 0.5;  // 500 m/s^2 > 6.0 m/s^2
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::JOINT_ACC_LIMIT);
    }
    {
        auto sc_box = sc5; sc_box.workspace_x_max = 500.0;  // q5[0]=0.8 m -> x ~ 800 mm > 500 mm
        EXPECT_EQ(SafetyShield(sc_box, m5).Verify(ok_in).primary_violation, ViolationCode::CARTESIAN_LIMIT);
    }
    {
        auto in = ok_in; in.wire_feed_mm_min = 25000.0;
        EXPECT_EQ(shield5.Verify(in).primary_violation, ViolationCode::PROCESS_LIMIT);
    }
    // Soft-clamp mode check on 5-DOF prismatic:
    {
        auto sc_soft = sc5; sc_soft.strictness = Strictness::SOFT_CLAMP;
        auto in = ok_in; in.target_q[0] = q5[0] + 0.002; in.current_qd[0] = 1.498;
        const auto vs = SafetyShield(sc_soft, m5).Verify(in);
        EXPECT_EQ(vs.verdict, Verdict::CLAMP);
        EXPECT_LE(std::abs(vs.clamped_qd[0]), sc_soft.qd_max[0] + 1e-12);
    }

    // RtSeamCorrector mixed-unit cap: 0.010 m (10 mm) on PRISMATIC vs 0.35 rad on REVOLUTE!
    std::array<double, 11> dq_seam{};
    const float huge_trans[6] = {80.0f, -80.0f, 50.0f, 0.0f, 0.0f, 0.0f};
    ASSERT_TRUE(rt::RtSeamCorrector::ComputeDesiredSeamJointOffsetNdof(sc5, m5, q5, huge_trans, dq_seam));
    for (int i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(std::abs(dq_seam[static_cast<std::size_t>(i)]), rt::kMaxSeamJointOffsetM);
    const float huge_ori[6] = {0.0f, 0.0f, 0.0f, 0.8f, -0.8f, 0.0f};
    ASSERT_TRUE(rt::RtSeamCorrector::ComputeDesiredSeamJointOffsetNdof(sc5, m5, q5, huge_ori, dq_seam));
    for (int i = 0; i < 3; ++i) EXPECT_LE(std::abs(dq_seam[static_cast<std::size_t>(i)]), rt::kMaxSeamJointOffsetM + 1e-12);
    for (int i = 3; i < 5; ++i) EXPECT_DOUBLE_EQ(std::abs(dq_seam[static_cast<std::size_t>(i)]), rt::kMaxSeamJointOffsetRad);

    // Closed-loop RtCycle with 5-DOF PPPRR + valid 4 mm seam X offset:
    rt::RtCycle cycle5(sc5, m5);
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
    fb.seq = 1; fb.ts_ns = 10000000ULL; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (int i = 0; i < 5; ++i) fb.q[i] = q5[static_cast<std::size_t>(i)];
    RtCommandV1 cmd{};
    cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0};
    cmd.seq = 1; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = 10000000ULL; cmd.override_pct = 1.0f;
    cmd.seam_offset_enabled = 1u; cmd.seam_offset[0] = 4.0f;
    for (int i = 0; i < 5; ++i) cmd.q[i] = q5[static_cast<std::size_t>(i)];
    const auto prep = cycle5.Prepare(cmd, fb, 10000000ULL);
    EXPECT_TRUE(prep.publish);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
    EXPECT_GT(prep.command.q[0], q5[0]);
    EXPECT_EQ(prep.command.q[5], 0.0);

    // ABI header corruption -> RT_V_INVALID_ABI:
    auto bad_fb = fb; bad_fb.header.magic = 0u;
    EXPECT_EQ(cycle5.Prepare(cmd, bad_fb, 10000000ULL).safety.violation_code, RT_V_INVALID_ABI);
}

TEST(NdofShieldSeamZonesUnit, UrdfNdofPackageLoaderAndWorkspaceZones3To11Dof) {
    const std::string gantry_yaml = R"(
name: gantry_ppprr_5dof
kinematics:
  convention: urdf_ndof
  family: gantry_cartesian
  task_space_mask: xyz_tool_axis_5dof
  ik_solver: numerical
  tcp_xyz_mm: [0.0, 0.0, 120.0]
  tcp_rpy_deg: [0.0, 0.0, 0.0]
  urdf:
    flange_xyz_mm: [0.0, 0.0, -100.0]
    flange_rpy_deg: [180.0, 0.0, 0.0]
  joints:
    - name: X_axis
      type: prismatic
      axis: [1.0, 0.0, 0.0]
      home_mm: 500.0
      limits: { q_min_mm: -500.0, q_max_mm: 3000.0, max_velocity_mm_s: 1500.0, max_acceleration_mm_s2: 5000.0, max_jerk_mm_s3: 25000.0 }
    - name: Y_axis
      type: prismatic
      axis: [0.0, 1.0, 0.0]
      home_mm: 300.0
      limits: { q_min_mm: -500.0, q_max_mm: 2000.0, max_velocity_mm_s: 1500.0, max_acceleration_mm_s2: 5000.0, max_jerk_mm_s3: 25000.0 }
    - name: Z_axis
      type: prismatic
      axis: [0.0, 0.0, 1.0]
      home_mm: -100.0
      limits: { q_min_mm: -1000.0, q_max_mm: 500.0, max_velocity_mm_s: 1000.0, max_acceleration_mm_s2: 4000.0, max_jerk_mm_s3: 20000.0 }
    - name: B_tilt
      type: revolute
      axis: [1.0, 0.0, 0.0]
      home_deg: 0.0
      limits: { q_min_deg: -90.0, q_max_deg: 90.0, max_velocity_deg_s: 180.0, max_acceleration_deg_s2: 720.0, max_jerk_deg_s3: 3600.0 }
    - name: C_tilt
      type: revolute
      axis: [0.0, 1.0, 0.0]
      home_deg: 0.0
      limits: { q_min_deg: -90.0, q_max_deg: 90.0, max_velocity_deg_s: 180.0, max_acceleration_deg_s2: 720.0, max_jerk_deg_s3: 3600.0 }
safety:
  strictness: hard_reject
  check_velocity: true
  check_acceleration: true
  check_cartesian: true
  check_singularity: true
  check_process: true
  allow_seam_offset: true
  cycle_ns: 1000000
  stale_feedback_ns: 5000000
  stale_command_ns: 2000000
  workspace_x_min: -1000.0
  workspace_x_max: 4000.0
  workspace_y_min: -1000.0
  workspace_y_max: 3000.0
  workspace_z_min: -1500.0
  workspace_z_max: 2000.0
  sigma_min_threshold: 0.02
  jacobian_linear_scale_mm: 1000.0
  torch_angle_max_deg: 75.0
  travel_speed_max_mm_s: 2500.0
  wire_feed_max_mm_min: 18000.0
  work_normal: [0.0, 0.0, -1.0]
)";
    config::RobotPackage pkg5{};
    const auto st5 = config::LoadRobotPackage(WriteTempYaml("gantry5.yaml", gantry_yaml), pkg5);
    ASSERT_TRUE(st5.ok) << st5.message;
    EXPECT_EQ(pkg5.safety.num_joints, 5);
    EXPECT_NEAR(pkg5.safety.q_max[0], 3.0, 1e-12);   // 3000 mm -> 3.0 SI m!
    EXPECT_NEAR(pkg5.safety.qd_max[0], 1.5, 1e-12);  // 1500 mm/s -> 1.5 SI m/s!
    EXPECT_NEAR(pkg5.kinematics.home_position[0], 0.5, 1e-12);
    EXPECT_EQ(pkg5.ndof_urdf.configured, 1u);
    EXPECT_EQ(pkg5.ndof_urdf.task_mask, TaskSpaceMask::XYZ_TOOL_AXIS_5DOF);

    // 9-DOF Workcell (6R + 1 prismatic track + 2R positioner):
    const std::string wc9_yaml = R"(
name: workcell_9dof
kinematics:
  convention: urdf_ndof
  family: ext_track_and_positioner
  tcp_xyz_mm: [0.0, 0.0, 140.0]
  tcp_rpy_deg: [0.0, 0.0, 0.0]
  joints:
    - { name: J1, type: revolute, origin_xyz_mm: [0, 0, 450], axis: [0, 0, 1], limits: { q_min_deg: -170, q_max_deg: 170, max_velocity_deg_s: 180, max_acceleration_deg_s2: 600 } }
    - { name: J2, type: revolute, origin_xyz_mm: [150, 0, 0], axis: [0, 1, 0], limits: { q_min_deg: -110, q_max_deg: 130, max_velocity_deg_s: 160, max_acceleration_deg_s2: 500 } }
    - { name: J3, type: revolute, origin_xyz_mm: [0, 0, 760], axis: [0, 1, 0], limits: { q_min_deg: -120, q_max_deg: 150, max_velocity_deg_s: 180, max_acceleration_deg_s2: 600 } }
    - { name: J4, type: revolute, origin_xyz_mm: [200, 0, 150], axis: [1, 0, 0], limits: { q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 300, max_acceleration_deg_s2: 900 } }
    - { name: J5, type: revolute, origin_xyz_mm: [640, 0, 0], axis: [0, 1, 0], home_deg: 25.0, limits: { q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 300, max_acceleration_deg_s2: 900 } }
    - { name: J6, type: revolute, origin_xyz_mm: [100, 0, 0], axis: [1, 0, 0], limits: { q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 450, max_acceleration_deg_s2: 1200 } }
external_axes:
  base_xyz_mm: [2200.0, 500.0, 300.0]
  faceplate_xyz_mm: [0.0, 0.0, 60.0]
  joints:
    - { name: E1_track, type: prismatic, role: track, axis: [1, 0, 0], home_mm: 1200.0, limits: { q_min_mm: 0.0, q_max_mm: 3000.0, max_velocity_mm_s: 1200.0, max_acceleration_mm_s2: 3500.0 } }
    - { name: E2_tilt, type: rotary, role: positioner, origin_xyz_mm: [0, 0, 200], axis: [0, 1, 0], limits: { q_min_deg: -90, q_max_deg: 90, max_velocity_deg_s: 90, max_acceleration_deg_s2: 300 } }
    - { name: E3_spin, type: rotary, role: positioner, origin_xyz_mm: [0, 0, 100], axis: [0, 0, 1], limits: { q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 600 } }
safety:
  strictness: hard_reject
  check_velocity: true
  check_acceleration: true
  check_cartesian: true
  check_singularity: true
  check_process: true
  cycle_ns: 1000000
  stale_feedback_ns: 5000000
  stale_command_ns: 2000000
  workspace_x_min: -1000.0
  workspace_x_max: 5500.0
  workspace_y_min: -2500.0
  workspace_y_max: 2500.0
  workspace_z_min: -500.0
  workspace_z_max: 3000.0
  sigma_min_threshold: 0.01
  jacobian_linear_scale_mm: 1000.0
  torch_angle_max_deg: 180.0
  travel_speed_max_mm_s: 2500.0
  wire_feed_max_mm_min: 18000.0
  work_normal: [0.0, 0.0, 1.0]
)";
    config::RobotPackage pkg9{};
    const auto st9 = config::LoadRobotPackage(WriteTempYaml("wc9.yaml", wc9_yaml), pkg9);
    ASSERT_TRUE(st9.ok) << st9.message;
    EXPECT_EQ(pkg9.safety.num_joints, 9);
    EXPECT_EQ(pkg9.safety.num_external_axes, 3);
    EXPECT_EQ(pkg9.ndof_urdf.ext_track_count, 1u);
    EXPECT_EQ(pkg9.external_axes[0].kind, config::ExternalAxisKind::PRISMATIC);
    EXPECT_NEAR(pkg9.external_axes[0].home_rad, 1.2, 1e-12);  // 1200 mm -> 1.2 SI m!

    // Out-of-scope topologies fail closed with LoadError::UNSUPPORTED:
    for (const char* bad_fam : {"delta", "parallel", "dual_arm"}) {
        std::string bad = gantry_yaml;
        const auto pos = bad.find("gantry_cartesian");
        bad.replace(pos, std::string("gantry_cartesian").size(), bad_fam);
        config::RobotPackage tmp{};
        const auto st = config::LoadRobotPackage(WriteTempYaml(std::string("bad_") + bad_fam + ".yaml", bad), tmp);
        EXPECT_FALSE(st.ok);
        EXPECT_EQ(st.error, config::LoadError::UNSUPPORTED);
    }

    // WorkspaceZoneMonitor on 5-DOF Gantry & 9-DOF Workcell (including prismatic axis zone in SI m):
    WorkspaceZoneSetPod zones{};
    zones.cartesian_count = 1;
    zones.cartesian[0].id = 1;
    zones.cartesian[0].mode = ZoneMode::INSIDE_STOP;
    zones.cartesian[0].min_xyz_mm = {450.0, 250.0, -400.0};
    zones.cartesian[0].max_xyz_mm = {550.0, 350.0, -250.0};
    zones.axis_count = 1;
    zones.axis[0].id = 2;
    zones.axis[0].mode = ZoneMode::OUTSIDE_STOP;
    zones.axis[0].axis_mask = 0x0001u;  // X_axis prismatic in SI m
    zones.axis[0].min_rad[0] = -0.2;
    zones.axis[0].max_rad[0] = 2.0;

    ASSERT_TRUE(IsValidWorkspaceZoneSet(pkg5.safety, pkg5.ndof_urdf, zones));
    // At home {0.5, 0.3, -0.1, 0, 0}, TCP is (500, 300, -320) -> inside keep-out box 1!
    const auto rep_hit = EvaluateWorkspaceZones(pkg5.safety, pkg5.ndof_urdf, zones, {0.5, 0.3, -0.1, 0.0, 0.0});
    EXPECT_EQ(rep_hit.verdict, ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    EXPECT_EQ(rep_hit.violated_zone_id, 1u);

    // Move X to 1.0 m -> clear of box 1 & inside axis zone [-0.2, 2.0]:
    const auto rep_clear = EvaluateWorkspaceZones(pkg5.safety, pkg5.ndof_urdf, zones, {1.0, 0.3, -0.1, 0.0, 0.0});
    EXPECT_EQ(rep_clear.verdict, ZoneVerdict::CLEAR);

    // Move X to 2.5 m -> violates prismatic axis zone 2!
    const auto rep_ax = EvaluateWorkspaceZones(pkg5.safety, pkg5.ndof_urdf, zones, {2.5, 0.3, -0.1, 0.0, 0.0});
    EXPECT_EQ(rep_ax.verdict, ZoneVerdict::AXIS_ZONE_VIOLATION);
    EXPECT_EQ(rep_ax.violated_zone_id, 2u);

    // Non-DH sentinel on urdf_ndof (including 9-DOF 6+3): legacy 6R-DH Shield & Zone overloads fail closed!
    EXPECT_EQ(pkg9.safety.dh[0].sign, 0.0);
    EXPECT_EQ(SafetyShield(pkg9.safety).Verify(MakeCleanInput({0, 0, 0, 0, 0.4, 0, 1.2, 0, 0})).primary_violation,
              ViolationCode::INVALID_CONFIG);
    EXPECT_EQ(EvaluateWorkspaceZones(pkg9.safety, zones, {0, 0, 0, 0, 0.4, 0, 1.2, 0, 0}).verdict,
              ZoneVerdict::INVALID_CONFIG);

    // Mismatched home_deg on prismatic or home_mm on revolute fails closed with LoadError::INVALID_VALUE:
    {
        std::string bad_hd = gantry_yaml;
        bad_hd.replace(bad_hd.find("home_mm: 500.0"), std::string("home_mm: 500.0").size(), "home_deg: 500.0");
        config::RobotPackage tmp{};
        const auto st = config::LoadRobotPackage(WriteTempYaml("bad_home_deg_pris.yaml", bad_hd), tmp);
        EXPECT_FALSE(st.ok);
        EXPECT_EQ(st.error, config::LoadError::INVALID_VALUE);
    }

    // Rotary external track (role: track, type: rotary) rotating +90 deg into keep-out box is caught by WorkspaceZoneMonitor!
    UrdfChain11Pod rot_trk = pkg5.ndof_urdf;
    rot_trk.ext_dof = 1; rot_trk.ext_track_count = 1;
    rot_trk.joints[5] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -PI, PI, JointKind::REVOLUTE, {}};
    SafetyConfig sc_rt = pkg5.safety; sc_rt.num_joints = 6; sc_rt.num_external_axes = 1;
    sc_rt.q_min[5] = -PI; sc_rt.q_max[5] = PI; sc_rt.qd_max[5] = 2.0; sc_rt.qdd_max[5] = 6.0;
    WorkspaceZoneSetPod rzones{}; rzones.cartesian_count = 1;
    rzones.cartesian[0] = {7u, ZoneMode::INSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-100, 900, -400}, {100, 1100, -200}};
    EXPECT_EQ(EvaluateWorkspaceZones(sc_rt, rot_trk, rzones, {1.0, 0.0, -0.1, 0.0, 0.0, 0.0}).verdict, ZoneVerdict::CLEAR);
    const auto rep_rot = EvaluateWorkspaceZones(sc_rt, rot_trk, rzones, {1.0, 0.0, -0.1, 0.0, 0.0, 0.5 * PI});
    EXPECT_EQ(rep_rot.verdict, ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    EXPECT_EQ(rep_rot.violated_zone_id, 7u);
}

TEST(NdofShieldSeamZonesProperty, Seam20PctResidualAuthorityCapAndMonotoneDecayAcrossMixedJoints) {
    const auto ppprr = MakePpprr5Chain();
    const auto sc5 = MakeSafetyCfgForChain(ppprr, true);
    const auto m5 = BuildSafetyKinematicsModel(ppprr);
    rt::RtCycle cycle(sc5, m5);

    std::array<double, 11> q_cur{0.6, 0.3, -0.15, 0.1, -0.1};
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
    fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    RtCommandV1 cmd{};
    cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0};
    cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f;
    for (int i = 0; i < 5; ++i) { fb.q[i] = q_cur[static_cast<std::size_t>(i)]; cmd.q[i] = q_cur[static_cast<std::size_t>(i)]; }

    uint64_t now = 10000000ULL;
    for (uint32_t step = 1; step <= 120; ++step) {
        now += sc5.cycle_ns;
        fb.seq = step; fb.ts_ns = now;
        cmd.seq = step; cmd.ts_ns = now;
        cmd.seam_offset_enabled = (step <= 20) ? 1u : 0u;
        cmd.seam_offset[0] = (step <= 20) ? 5.0f : 0.0f;
        cmd.seam_offset[1] = (step <= 20) ? -4.0f : 0.0f;
        const auto prep = cycle.Prepare(cmd, fb, now);
        ASSERT_TRUE(prep.publish);
        ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        for (int i = 0; i < 5; ++i) {
            const double v_step = std::abs(prep.command.q[i] - fb.q[i]) / 1e-3;
            EXPECT_LE(v_step, rt::kMaxRtResidualAuthorityRatio * sc5.qd_max[static_cast<std::size_t>(i)] + 1e-9);
            EXPECT_LE(std::abs(cycle.GetSeamState().ActiveArmDq(static_cast<std::size_t>(i))),
                      (i < 3 ? rt::kMaxSeamJointOffsetM : rt::kMaxSeamJointOffsetRad) + 1e-12);
            fb.q[i] = prep.command.q[i]; fb.qd[i] = prep.command.qd[i];
        }
    }
    EXPECT_NEAR(fb.q[0], q_cur[0], 1e-5);
}

TEST(NdofShieldSeamZonesFuzz, TenThousandAdversarialShieldSeamAndZoneInputsFailClosed) {
    const auto ppprr = MakePpprr5Chain();
    const auto sc5 = MakeSafetyCfgForChain(ppprr, true);
    const auto m5 = BuildSafetyKinematicsModel(ppprr);
    SafetyShield shield(sc5, m5);
    rt::RtCycle cycle(sc5, m5);
    WorkspaceZoneSetPod zones{};
    zones.cartesian_count = 1;
    zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-900, -900, -1400}, {3500, 2500, 2000}};

    std::mt19937_64 rng(0xB2002F022ULL);
    std::uniform_real_distribution<double> uni(-5.0, 5.0);
    for (int it = 0; it < 10000; ++it) {
        SafetyInput in{};
        in.timestamp_ns = 10000000ULL; in.last_feedback_ns = 10000000ULL; in.command_ts_ns = 10000000ULL;
        in.estop_active = (it % 19 == 0);
        in.servo_fault = (it % 23 == 0);
        for (int j = 0; j < 11; ++j) {
            const double v = (it % 17 == 0 && j == (it % 11)) ? std::numeric_limits<double>::quiet_NaN()
                           : ((j < 5 || it % 13 == 0) ? uni(rng) : 0.0);
            in.current_q[static_cast<std::size_t>(j)] = v;
            in.target_q[static_cast<std::size_t>(j)] = v + 0.0005 * uni(rng);
        }
        const auto verd = shield.Verify(in);
        for (double cq : verd.clamped_q) EXPECT_TRUE(std::isfinite(cq));
        for (double cqd : verd.clamped_qd) EXPECT_TRUE(std::isfinite(cqd));
        if (verd.verdict == Verdict::REJECT) {
            for (double cq : verd.clamped_q) EXPECT_EQ(cq, 0.0);
        }
        const auto zr = EvaluateWorkspaceZones(sc5, ppprr, zones, in.current_q);
        EXPECT_TRUE(std::isfinite(zr.signed_margin_mm_or_rad));
    }
}

TEST(NdofShieldSeamZonesTiming, SafetyShieldNdofVerifyUnder10UsP50And50UsP99) {
    const auto ppprr = MakePpprr5Chain();
    const auto sc5 = MakeSafetyCfgForChain(ppprr, true);
    const auto m5 = BuildSafetyKinematicsModel(ppprr);
    SafetyShield shield(sc5, m5);
    auto in = MakeCleanInput({0.8, 0.4, -0.2, 0.15, -0.15});

    constexpr std::size_t kSamples = 5000;
    std::vector<double> us(kSamples, 0.0);
    for (int w = 0; w < 200; ++w) {
        const double dq = 2e-6 * std::sin(0.05 * w);
        in.target_q[0] = 0.8 + dq; in.target_qd[0] = dq * 1000.0;
        (void)shield.Verify(in);
    }
    for (std::size_t i = 0; i < kSamples; ++i) {
        const double dq = 2e-6 * std::sin(0.01 * static_cast<double>(i));
        in.target_q[0] = 0.8 + dq; in.target_qd[0] = dq * 1000.0;
        const auto t0 = std::chrono::steady_clock::now();
        const auto v = shield.Verify(in);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(v.verdict, Verdict::ACCEPT);
        us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
    }
    std::sort(us.begin(), us.end());
    const double p50 = us[kSamples / 2], p99 = us[(kSamples * 99) / 100];
    std::cout << "[B20-U2 TIMING] shield_ndof_us p50=" << p50 << " p99=" << p99 << std::endl;
    EXPECT_LT(p50, 10.0);
    EXPECT_LT(p99, 50.0);
}
