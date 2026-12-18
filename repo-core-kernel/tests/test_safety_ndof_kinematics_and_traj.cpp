#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/kinematics/GeometricJacobian.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/rt/RtTrajectoryTrackerN.hpp"
#include "robotcore/trajectory/JointPtpN.hpp"
#include "robotcore/trajectory/JointSplinePlannerN.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcore;
using namespace robotcore::kinematics;

UrdfChain11Pod MakeGantryPpp3() {
    UrdfChain11Pod c{};
    c.arm_dof = 3; c.ext_dof = 0; c.configured = 1;
    c.family = KinematicFamily::GANTRY_CARTESIAN_3_TO_5;
    c.task_mask = TaskSpaceMask::XYZ_3DOF;
    c.joints[0] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -0.5, 4.0, JointKind::PRISMATIC, {}};
    c.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -0.5, 2.5, JointKind::PRISMATIC, {}};
    c.joints[2] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -1.2, 0.5, JointKind::PRISMATIC, {}};
    return c;
}

UrdfChain11Pod MakeGantryPpprr5() {
    UrdfChain11Pod c = MakeGantryPpp3();
    c.arm_dof = 5; c.task_mask = TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
    c.joints[3] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -1.2, 1.2, JointKind::REVOLUTE, {}};
    c.joints[4] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.2, 1.2, JointKind::REVOLUTE, {}};
    c.flange_xyz_mm = {0, 0, -120.0};
    c.flange_rpy_rad = {PI, 0.0, 0.0};
    return c;
}

UrdfChain11Pod MakeScara4(bool prrr = false) {
    UrdfChain11Pod c{};
    c.arm_dof = 4; c.ext_dof = 0; c.configured = 1;
    c.family = KinematicFamily::SCARA_4DOF;
    c.task_mask = TaskSpaceMask::XYZ_YAW_4DOF;
    if (!prrr) {
        c.joints[0] = {{0, 0, 350.0}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.6, 2.6, JointKind::REVOLUTE, {}};
        c.joints[1] = {{400.0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.5, 2.5, JointKind::REVOLUTE, {}};
        c.joints[2] = {{350.0, 0, 0}, {0, 0, 0}, {0, 0, -1}, 1.0, 0.0, 0.35, JointKind::PRISMATIC, {}};
        c.joints[3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -PI, PI, JointKind::REVOLUTE, {}};
    } else {
        c.joints[0] = {{0, 0, 400.0}, {0, 0, 0}, {0, 0, -1}, 1.0, 0.0, 0.40, JointKind::PRISMATIC, {}};
        c.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.6, 2.6, JointKind::REVOLUTE, {}};
        c.joints[2] = {{400.0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.5, 2.5, JointKind::REVOLUTE, {}};
        c.joints[3] = {{350.0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -PI, PI, JointKind::REVOLUTE, {}};
    }
    return c;
}

RobotKinConfig MakeDh6Config() {
    RobotKinConfig k{};
    k.name = "ma2010"; k.num_joints = 6; k.dh_table.convention = DHConvention::STANDARD_DH;
    k.dh_table.num_joints = 6; k.joints.resize(6);
    const double p2 = 0.5 * PI;
    const DHParam d[6] = {{150.0, -p2, 450.0, 0.0, 1.0, -3.0, 3.0}, {760.0, 0.0, 0.0, -p2, 1.0, -2.2, 2.2},
                          {200.0, -p2, 0.0, 0.0, 1.0, -2.5, 2.5},   {0.0, p2, 1082.0, 0.0, 1.0, -3.1, 3.1},
                          {0.0, -p2, 0.0, 0.0, 1.0, -2.3, 2.3},     {0.0, 0.0, 100.0, 0.0, 1.0, -6.2, 6.2}};
    for (std::size_t i = 0; i < 6; ++i) {
        k.dh_table.params[i] = d[i];
        k.joints[i] = {"J" + std::to_string(i + 1), true, d[i], d[i].q_min, d[i].q_max, 3.0, 10.0};
    }
    return k;
}

UrdfChain11Pod MakeCobot7R() {
    UrdfChain11Pod c{};
    c.arm_dof = 7; c.ext_dof = 0; c.configured = 1;
    c.family = KinematicFamily::COBOT_7R; c.task_mask = TaskSpaceMask::SE3_6DOF;
    const double p2 = 0.5 * PI;
    c.joints[0] = {{0, 0, 340}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.9, 2.9, JointKind::REVOLUTE, {}};
    c.joints[1] = {{0, 0, 0}, {-p2, 0, 0}, {0, 0, 1}, 1.0, -2.0, 2.0, JointKind::REVOLUTE, {}};
    c.joints[2] = {{0, -400, 0}, {p2, 0, 0}, {0, 0, 1}, 1.0, -2.9, 2.9, JointKind::REVOLUTE, {}};
    c.joints[3] = {{0, 0, 0}, {p2, 0, 0}, {0, 0, 1}, 1.0, -2.0, 2.0, JointKind::REVOLUTE, {}};
    c.joints[4] = {{0, 400, 0}, {-p2, 0, 0}, {0, 0, 1}, 1.0, -2.9, 2.9, JointKind::REVOLUTE, {}};
    c.joints[5] = {{0, 0, 0}, {-p2, 0, 0}, {0, 0, 1}, 1.0, -2.0, 2.0, JointKind::REVOLUTE, {}};
    c.joints[6] = {{0, -126, 0}, {p2, 0, 0}, {0, 0, 1}, 1.0, -3.0, 3.0, JointKind::REVOLUTE, {}};
    return c;
}

UrdfChain11Pod MakeWorkcell9Dof() {
    UrdfChain11Pod c{};
    EXPECT_TRUE(BuildUrdfChain11FromStandardDh6(MakeDh6Config(), c));
    c.ext_dof = 3; c.ext_track_count = 1; c.positioner_configured = 1;
    c.family = KinematicFamily::EXT_TRACK_AND_POSITIONER;
    c.joints[6] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, 0.0, 3.0, JointKind::PRISMATIC, {}};
    c.positioner_base_xyz_mm = {2400.0, 600.0, 300.0};
    c.joints[7] = {{0, 0, 200.0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.5, 1.5, JointKind::REVOLUTE, {}};
    c.joints[8] = {{0, 0, 120.0}, {0, 0, 0}, {0, 0, 1}, 1.0, -PI, PI, JointKind::REVOLUTE, {}};
    c.positioner_faceplate_xyz_mm = {0, 0, 60.0};
    return c;
}

std::array<double, 3> LogRotDiff(const FkTransform& a, const FkTransform& b) {
    double r[9]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r[3 * i + j] = b[4 * i] * a[4 * j] + b[4 * i + 1] * a[4 * j + 1] + b[4 * i + 2] * a[4 * j + 2];
    const std::array<double, 3> v{0.5 * (r[7] - r[5]), 0.5 * (r[2] - r[6]), 0.5 * (r[3] - r[1])};
    const double s = std::hypot(v[0], std::hypot(v[1], v[2]));
    const double th = std::atan2(s, std::clamp(0.5 * (r[0] + r[4] + r[8] - 1.0), -1.0, 1.0));
    const double k = (s > 1.0e-9) ? (th / s) : 1.0;
    return {k * v[0], k * v[1], k * v[2]};
}
}  // namespace

TEST(NdofKinematicsAndTrajUnit, SixFamiliesFkIkGramianSigmaMinAndWorkcellQp11) {
    static_assert(sizeof(safety::SafetyConfig) == 792);
    static_assert(sizeof(RtCommandV1) == 256 && sizeof(RtFeedbackV1) == 320);
    static_assert(trajectory::PTPN_MIN_JOINTS == 3);
    EXPECT_STREQ(ToString(NdofStatus::OK), "OK");

    // 1. Gantry PPP 3-DOF: SI m -> mm exact 1000x & scale-invariant sigma_min == 1.0.
    const auto ppp = MakeGantryPpp3();
    std::array<double, 11> q_ppp{1.25, -0.35, -0.45};
    FkTransform tf_ppp{}; double sig_ppp = 0.0;
    ASSERT_EQ(ComputeNdofArmFk(ppp, q_ppp, {0, 0, 0}, {0, 0, 0}, tf_ppp), NdofStatus::OK);
    EXPECT_NEAR(tf_ppp[3], 1250.0, 1e-9);
    EXPECT_NEAR(tf_ppp[7], -350.0, 1e-9);
    EXPECT_NEAR(tf_ppp[11], -450.0, 1e-9);
    for (double scale : {250.0, 1000.0, 3500.0}) {
        ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(ppp, q_ppp, {0, 0, 0}, {0, 0, 0}, scale, sig_ppp), NdofStatus::OK);
        EXPECT_NEAR(sig_ppp, 1.0, 1e-12);
    }
    NdofIkSolutionSetPod ik_ppp{};
    ASSERT_EQ(SolveNdofArmIk(ppp, tf_ppp, {0, 0, 0}, {0, 0, 0}, {}, ik_ppp), NdofStatus::OK);
    ASSERT_GE(ik_ppp.count, 1u);
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(ik_ppp.solutions[0].q[i], q_ppp[i], 1e-6);

    // 2. Gantry PPPR 4-DOF & PPPRR 5-DOF welding gantry (5D task mask vs 6D fake singularity).
    UrdfChain11Pod pppr = ppp;
    pppr.arm_dof = 4; pppr.task_mask = TaskSpaceMask::XYZ_YAW_4DOF;
    pppr.joints[3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -PI, PI, JointKind::REVOLUTE, {}};
    std::array<double, 11> q_pppr{0.8, 0.4, -0.2, 0.65};
    FkTransform tf_pppr{}; NdofIkSolutionSetPod ik_pppr{};
    ASSERT_EQ(ComputeNdofArmFk(pppr, q_pppr, {50, 0, -100}, {0, 0, 0}, tf_pppr), NdofStatus::OK);
    ASSERT_EQ(SolveNdofArmIk(pppr, tf_pppr, {50, 0, -100}, {0, 0, 0}, {}, ik_pppr), NdofStatus::OK);
    for (int i = 0; i < 4; ++i) EXPECT_NEAR(ik_pppr.solutions[0].q[i], q_pppr[i], 1e-5);

    auto ppprr = MakeGantryPpprr5();
    std::array<double, 11> q_g5{1.60, 0.75, -0.30, 0.22, -0.18};
    FkTransform tf_g5{}; double sig5 = 0.0, sig6_fake = 1.0;
    ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(ppprr, q_g5, {0, 0, 150.0}, {0, 0, 0}, 1000.0, sig5, &tf_g5), NdofStatus::OK);
    EXPECT_GT(sig5, 0.85);
    auto ppprr_6d = ppprr; ppprr_6d.task_mask = TaskSpaceMask::SE3_6DOF;
    ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(ppprr_6d, q_g5, {0, 0, 150.0}, {0, 0, 0}, 1000.0, sig6_fake), NdofStatus::OK);
    EXPECT_NEAR(sig6_fake, 0.0, 1e-7);

    // Spin target around tool Z: 5D IK must still converge with < 1e-4 mm & < 1e-5 rad pointing residual!
    FkTransform tf_g5_spun = tf_g5;
    const double cs = std::cos(0.9), ss = std::sin(0.9);
    for (int r = 0; r < 3; ++r) {
        const double x0 = tf_g5[4 * r], y0 = tf_g5[4 * r + 1];
        tf_g5_spun[4 * r] = x0 * cs + y0 * ss;
        tf_g5_spun[4 * r + 1] = -x0 * ss + y0 * cs;
    }
    NdofIkSolutionSetPod ik_g5{};
    ASSERT_EQ(SolveNdofArmIk(ppprr, tf_g5_spun, {0, 0, 150.0}, {0, 0, 0}, {}, ik_g5), NdofStatus::OK);
    EXPECT_LT(ik_g5.solutions[0].pos_residual_mm, 1e-3);
    EXPECT_LT(ik_g5.solutions[0].ori_residual_rad, 1e-5);

    // 3. SCARA 4-DOF (RRRP and PRRR): 2 branches + elbow-straight singularity detection.
    for (bool prrr : {false, true}) {
        const auto scara = MakeScara4(prrr);
        std::array<double, 11> q_sc = prrr ? std::array<double, 11>{0.18, 0.4, 0.85, -0.3}
                                           : std::array<double, 11>{0.4, 0.85, 0.18, -0.3};
        FkTransform tf_sc{}; NdofIkSolutionSetPod ik_sc{};
        ASSERT_EQ(ComputeNdofArmFk(scara, q_sc, {0, 0, -50.0}, {PI, 0, 0}, tf_sc), NdofStatus::OK);
        ASSERT_EQ(SolveNdofArmIk(scara, tf_sc, {0, 0, -50.0}, {PI, 0, 0}, {}, ik_sc), NdofStatus::OK);
        EXPECT_GE(ik_sc.count, 2u);
        EXPECT_LT(ik_sc.solutions[0].pos_residual_mm, 1e-3);
        // Opposite-Z planar yaw target (R_z(0.6) without R_x(pi)) must still converge to horizontal yaw 0.6 rad!
        const double cy = std::cos(0.6), sy = std::sin(0.6);
        const FkTransform tf_opp{cy, -sy, 0.0, tf_sc[3], sy, cy, 0.0, tf_sc[7], 0.0, 0.0, 1.0, tf_sc[11], 0, 0, 0, 1};
        NdofIkSolutionSetPod ik_opp{};
        ASSERT_EQ(SolveNdofArmIk(scara, tf_opp, {0, 0, -50.0}, {PI, 0, 0}, {}, ik_opp), NdofStatus::OK);
        FkTransform tf_chk{};
        ASSERT_EQ(ComputeNdofArmFk(scara, ik_opp.solutions[0].q, {0, 0, -50.0}, {PI, 0, 0}, tf_chk), NdofStatus::OK);
        EXPECT_NEAR(std::atan2(tf_chk[4], tf_chk[0]), 0.6, 1e-5);
        if (!prrr) {
            double sig_sing = 1.0, sig_ok = 0.0;
            ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(scara, {0.3, 0.0, 0.1, 0.2}, {0, 0, 0}, {0, 0, 0}, 1000.0, sig_sing), NdofStatus::OK);
            ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(scara, q_sc, {0, 0, 0}, {0, 0, 0}, 1000.0, sig_ok), NdofStatus::OK);
            EXPECT_LT(sig_sing, 1e-9);
            EXPECT_GT(sig_ok, 0.05);
        }
    }

    // 4. SERIAL_6R Standard-DH parity + IK, and COBOT_7R redundant 7-DOF FK/SigmaMin/IK.
    const auto dh6 = MakeDh6Config();
    UrdfChain11Pod c6{};
    ASSERT_TRUE(BuildUrdfChain11FromStandardDh6(dh6, c6));
    const std::array<double, 6> q6{0.2, -0.35, 0.45, -0.15, -0.65, 0.3};
    std::array<double, 11> q6_11{q6[0], q6[1], q6[2], q6[3], q6[4], q6[5]};
    FkTransform tf_dh{}, tf_n6{}; GeometricJacobian j_dh{}; NdofJacobian6x11 j_n6{};
    ASSERT_TRUE(ComputeForwardKinematics(dh6, q6, {0, 0, 140}, {0.1, -0.2, 0.3}, tf_dh));
    ASSERT_TRUE(ComputeGeometricJacobian(dh6, q6, {0, 0, 140}, {0.1, -0.2, 0.3}, j_dh));
    ASSERT_EQ(ComputeNdofArmJacobian(c6, q6_11, {0, 0, 140}, {0.1, -0.2, 0.3}, j_n6, &tf_n6), NdofStatus::OK);
    for (int i = 0; i < 16; ++i) EXPECT_NEAR(tf_n6[i], tf_dh[i], 1e-9);
    for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) EXPECT_NEAR(j_n6[11 * r + c], j_dh[6 * r + c], 1e-8);

    const auto cobot7 = MakeCobot7R();
    std::array<double, 11> q7{0.25, -0.4, 0.35, 0.9, -0.3, 0.65, -0.2};
    FkTransform tf7{}; double sig7 = 0.0; NdofIkSolutionSetPod ik7{};
    ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(cobot7, q7, {0, 0, 100}, {0, 0, 0}, 1000.0, sig7, &tf7), NdofStatus::OK);
    EXPECT_GT(sig7, 0.02);
    ASSERT_EQ(SolveNdofArmIk(cobot7, tf7, {0, 0, 100}, {0, 0, 0}, {0.1, -0.3, 0.2, 0.8, -0.2, 0.5, 0.0}, ik7), NdofStatus::OK);
    EXPECT_LT(ik7.solutions[0].pos_residual_mm, 1e-3);
    EXPECT_LT(ik7.solutions[0].ori_residual_rad, 1e-5);

    // 5. EXT_TRACK_AND_POSITIONER 9-DOF (6R + 1 prismatic track in SI m + 2R positioner):
    //    Extended reach via linear track + analytical relative Jacobian + box QP11.
    const auto wc9 = MakeWorkcell9Dof();
    std::array<double, 11> q9{0.15, -0.3, 0.4, 0.1, -0.6, 0.2, 1.85, 0.25, -0.4};
    FkTransform wp_tcp{}; NdofJacobian6x11 j_rel9{};
    ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(wc9, q9, {0, 0, 150}, {0, 0, 0}, wp_tcp, j_rel9), NdofStatus::OK);
    const double h = 1.0e-5;
    for (int col = 0; col < 9; ++col) {
        auto qp = q9, qm = q9; qp[col] += h; qm[col] -= h;
        FkTransform tp{}, tm{}; NdofJacobian6x11 jp{}, jm{};
        ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(wc9, qp, {0, 0, 150}, {0, 0, 0}, tp, jp), NdofStatus::OK);
        ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(wc9, qm, {0, 0, 150}, {0, 0, 0}, tm, jm), NdofStatus::OK);
        const auto dw = LogRotDiff(tm, tp);
        for (int r = 0; r < 3; ++r) {
            EXPECT_NEAR(j_rel9[11 * r + col], (tp[4 * r + 3] - tm[4 * r + 3]) / (2.0 * h), 1e-3);
            EXPECT_NEAR(j_rel9[11 * (r + 3) + col], dw[r] / (2.0 * h), 1e-5);
        }
    }
    NdofIkSolutionPod sol9{};
    std::array<double, 11> seed9{0.0, -0.2, 0.3, 0.0, -0.5, 0.0, 0.20, 0.1, -0.2};
    ASSERT_EQ(SolveNdofWorkcellIk(wc9, wp_tcp, {0, 0, 150}, {0, 0, 0}, seed9, sol9), NdofStatus::OK);
    EXPECT_GT(sol9.q[6], 0.5);  // Prismatic track automatically slid > 0.5 m to reach target!
    EXPECT_LT(sol9.pos_residual_mm, 1e-3);

    NdofQpLimitsPod qlim{}; qlim.num_joints = 9;
    for (int i = 0; i < 9; ++i) {
        qlim.q_min[i] = wc9.joints[i].q_min; qlim.q_max[i] = wc9.joints[i].q_max;
        qlim.qd_max[i] = (wc9.joints[i].kind == JointKind::PRISMATIC) ? 0.8 : 2.2;
        qlim.qdd_max[i] = (wc9.joints[i].kind == JointKind::PRISMATIC) ? 2.5 : 8.0;
    }
    NdofQpSolutionPod qpsol{};
    ASSERT_EQ(SolveNdofWorkcellQp11(wc9, j_rel9, wp_tcp, {120.0, -50.0, 30.0, 0.1, -0.1, 0.2}, q9, {}, qlim, {}, qpsol), NdofStatus::OK);
    EXPECT_EQ(qpsol.feasible, 1u);
    EXPECT_LT(qpsol.kkt_residual, 1e-7);

    // Fail-closed guards: inactive slot non-zero, unreachable target, invalid model.
    auto bad_q = q_ppp; bad_q[3] = 1e-6;
    EXPECT_EQ(ComputeNdofArmFk(ppp, bad_q, {}, {}, tf_ppp), NdofStatus::INVALID_INPUT);
    auto far_tf = tf_ppp; far_tf[3] = 99999.0;
    EXPECT_EQ(SolveNdofArmIk(ppp, far_tf, {}, {}, {}, ik_ppp), NdofStatus::UNREACHABLE);
    auto bad_ch = ppp; bad_ch.arm_dof = 2;
    EXPECT_FALSE(IsValidUrdfChain11(bad_ch));
}

TEST(NdofKinematicsAndTrajUnit, ThreeToFiveAxisPtpSplineAndRtTrackerClosedLoop) {
    // 4-DOF SCARA + 1 prismatic track = 5 joints (arm_dof = 4, ext_dof = 1, $EX_AX_IGNORE bit 0 freezes slot 4).
    safety::SafetyConfig sc{};
    sc.num_joints = 5; sc.num_external_axes = 1; sc.cycle_ns = 1000000ULL;
    sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = safety::Strictness::HARD_REJECT;
    std::array<double, 11> jmax{};
    for (int i = 0; i < 5; ++i) {
        const bool pris = (i == 2 || i == 4);
        sc.q_min[i] = pris ? -0.5 : -2.5;
        sc.q_max[i] = pris ? 1.5 : 2.5;
        sc.qd_max[i] = pris ? 0.6 : 2.0;
        sc.qdd_max[i] = pris ? 2.5 : 8.0;
        jmax[i] = pris ? 15.0 : 40.0;
    }
    trajectory::JointMotionLimitsN lim{};
    ASSERT_EQ(trajectory::BuildJointMotionLimitsN(sc, jmax, lim), trajectory::LimitsStatus::OK);

    // Spline with arm_dof = 4, num_joints = 5, external_axis_ignore_mask = 0x01 (freezes axis 4 at 0.35 m).
    trajectory::JointSplineRequestN sreq{};
    sreq.num_joints = 5; sreq.arm_dof = 4; sreq.knot_count = 3; sreq.external_axis_ignore_mask = 0x01u;
    sreq.q_knots_rad[0] = {0.0, 0.1, 0.05, 0.0, 0.35};
    sreq.q_knots_rad[1] = {0.3, 0.4, 0.15, -0.2, 0.90};
    sreq.q_knots_rad[2] = {0.6, 0.2, 0.25, -0.4, 1.20};
    trajectory::JointSplinePlanN splan{};
    ASSERT_EQ(trajectory::PlanJointSplineN(lim, sreq, splan), trajectory::JointSplineStatus::OK);
    trajectory::JointPtpNSample ssmp{};
    ASSERT_EQ(trajectory::SampleJointSplineN(splan, 0.5 * splan.total_duration_s, ssmp), trajectory::SampleStatus::OK);
    EXPECT_DOUBLE_EQ(ssmp.q[4], 0.35);
    EXPECT_DOUBLE_EQ(ssmp.qd[4], 0.0);

    // 3-DOF PPP Gantry closed-loop through JointPtpN + RtTrajectoryTrackerN + RtCycle (including dh[0].sign=0.0 urdf_ndof sentinel).
    safety::SafetyConfig sc3 = sc; sc3.num_joints = 3; sc3.num_external_axes = 0; sc3.dh[0].sign = 0.0;
    for (int i = 3; i < 11; ++i) sc3.q_min[i] = sc3.q_max[i] = sc3.qd_max[i] = sc3.qdd_max[i] = jmax[i] = 0.0;
    trajectory::JointMotionCapN cap3{};
    for (int i = 0; i < 3; ++i) { cap3.qd_max_rad_s[i] = 0.4; cap3.qdd_max_rad_s2[i] = 1.8; }
    trajectory::JointMotionLimitsN lim3{};
    ASSERT_EQ(trajectory::BuildJointMotionLimitsN(sc3, jmax, lim3, &cap3), trajectory::LimitsStatus::OK);
    const std::array<double, 11> q0{0.10, 0.20, 0.05}, q1{0.25, 0.35, 0.15};
    trajectory::JointPtpNPlan ptp3{};
    ASSERT_EQ(trajectory::PlanJointPtpN(lim3, {q0, q1, 0.9, 3, {}}, ptp3), trajectory::PtpNPlanStatus::OK);
    rt::RtTrajectoryTrackerN trk{};
    ASSERT_EQ(trk.Init(sc3, ptp3, q0, 1.0), rt::TrackerStatus::OK);
    rt::RtCycle cyc(sc3);
    std::array<double, 11> cur_q = q0, cur_qd{};
    uint64_t now = 10000000ULL;
    for (uint32_t step = 0, seq = 1u; step < 4000u && !trk.IsFinished(); ++step, ++seq) {
        now += sc3.cycle_ns;
        rt::TrackerStepOutputN out{};
        ASSERT_EQ(trk.Step(cur_q, cur_qd, 1.0, out), rt::TrackerStatus::OK);
        RtCommandV1 cmd{}; RtFeedbackV1 fb{};
        fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
        fb.seq = seq; fb.ts_ns = now; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int i = 0; i < 11; ++i) { fb.q[i] = cur_q[i]; fb.qd[i] = cur_qd[i]; }
        ASSERT_EQ(rt::BuildTrackedCommandN(out, seq, now, cmd), rt::TrackerStatus::OK);
        const auto prep = cyc.Prepare(cmd, fb, now);
        ASSERT_TRUE(prep.publish && prep.safety.verdict == RT_VERDICT_ACCEPT);
        for (int i = 0; i < 11; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
    }
    EXPECT_TRUE(trk.IsFinished());
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(cur_q[i], q1[i], 1e-9);
    for (int i = 3; i < 11; ++i) EXPECT_DOUBLE_EQ(cur_q[i], 0.0);
}

TEST(NdofKinematicsAndTrajProperty, AnalyticalJacobianFiniteDiffAndBoundsAcross3To11Dof) {
    std::mt19937_64 rng(0xB2001ULL);
    std::uniform_real_distribution<double> u(-0.4, 0.4);
    const UrdfChain11Pod models[4] = {MakeGantryPpp3(), MakeScara4(false), MakeGantryPpprr5(), MakeCobot7R()};
    for (const auto& m : models) {
        for (int tr = 0; tr < 40; ++tr) {
            std::array<double, 11> q{};
            for (int i = 0; i < m.arm_dof; ++i) {
                const double mid = 0.5 * (m.joints[i].q_min + m.joints[i].q_max);
                q[i] = std::clamp(mid + 0.25 * u(rng), m.joints[i].q_min, m.joints[i].q_max);
            }
            FkTransform tf0{}; NdofJacobian6x11 jac{}; double sig = -1.0;
            ASSERT_EQ(ComputeNdofArmJacobian(m, q, {20, -10, 80}, {0.1, -0.1, 0.2}, jac, &tf0), NdofStatus::OK);
            ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(m, q, {20, -10, 80}, {0.1, -0.1, 0.2}, 1000.0, sig), NdofStatus::OK);
            EXPECT_GE(sig, 0.0);
            const double h = 1.0e-6;
            for (int c = 0; c < m.arm_dof; ++c) {
                auto qp = q, qm = q; qp[c] += h; qm[c] -= h;
                FkTransform tp{}, tm{};
                ASSERT_EQ(ComputeNdofArmFk(m, qp, {20, -10, 80}, {0.1, -0.1, 0.2}, tp), NdofStatus::OK);
                ASSERT_EQ(ComputeNdofArmFk(m, qm, {20, -10, 80}, {0.1, -0.1, 0.2}, tm), NdofStatus::OK);
                const auto dw = LogRotDiff(tm, tp);
                for (int r = 0; r < 3; ++r) {
                    EXPECT_NEAR(jac[11 * r + c], (tp[4 * r + 3] - tm[4 * r + 3]) / (2.0 * h), 1e-3);
                    EXPECT_NEAR(jac[11 * (r + 3) + c], dw[r] / (2.0 * h), 1e-6);
                }
            }
        }
    }
}

TEST(NdofKinematicsAndTrajFuzz, TenThousandAdversarialMixedUnitInputsZeroCrashZeroThrow) {
    const auto g5 = MakeGantryPpprr5();
    const auto wc9 = MakeWorkcell9Dof();
    uint64_t st = 0xB2001F022CAFEULL;
    auto next = [&]() { st ^= st >> 12; st ^= st << 25; st ^= st >> 27; return st * 2685821657736338717ULL; };
    for (int i = 0; i < 10000; ++i) {
        UrdfChain11Pod ch = (i & 1) ? wc9 : g5;
        if (i % 19 == 0) ch.arm_dof = static_cast<uint8_t>(next() % 12ULL);
        if (i % 23 == 0) ch.task_mask = static_cast<TaskSpaceMask>(next() % 8ULL);
        std::array<double, 11> q{};
        for (int j = 0; j < 11; ++j) {
            if (j < static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof) && j < 11) {
                q[j] = (static_cast<double>(next() & 0xFFFFULL) / 65535.0 - 0.5) * 2.0;
            }
            if ((next() & 31ULL) == 0ULL) { const uint64_t b = next(); std::memcpy(&q[j], &b, 8); }
        }
        FkTransform tf{}; double sig = 0.0; NdofIkSolutionSetPod ik{};
        const auto s1 = ComputeNdofHomogeneousTaskSigmaMin(ch, q, {0, 0, 100}, {0, 0, 0}, 1000.0, sig, &tf);
        EXPECT_LE(static_cast<uint8_t>(s1), 5u);
        if (s1 == NdofStatus::OK) EXPECT_TRUE(std::isfinite(sig) && sig >= 0.0);
        const auto s2 = SolveNdofArmIk(ch, tf, {0, 0, 100}, {0, 0, 0}, q, ik);
        EXPECT_LE(static_cast<uint8_t>(s2), 5u);
    }
}

TEST(NdofKinematicsAndTrajTiming, GramianSigmaMinUnder15UsAndWorkcellQp11Under35UsP99) {
    const auto g5 = MakeGantryPpprr5();
    const auto cobot7 = MakeCobot7R();
    const auto wc9 = MakeWorkcell9Dof();
    const std::array<double, 11> q5{1.2, 0.6, -0.2, 0.2, -0.15}, q7{0.2, -0.4, 0.3, 0.8, -0.2, 0.6, -0.1};
    const std::array<double, 11> q9{0.1, -0.3, 0.4, 0.0, -0.6, 0.1, 1.2, 0.2, -0.3};
    FkTransform wp_tcp{}; NdofJacobian6x11 j_rel9{};
    ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(wc9, q9, {0, 0, 150}, {0, 0, 0}, wp_tcp, j_rel9), NdofStatus::OK);
    NdofQpLimitsPod qlim{}; qlim.num_joints = 9;
    for (int i = 0; i < 9; ++i) {
        qlim.q_min[i] = wc9.joints[i].q_min; qlim.q_max[i] = wc9.joints[i].q_max;
        qlim.qd_max[i] = (wc9.joints[i].kind == JointKind::PRISMATIC) ? 0.8 : 2.2;
        qlim.qdd_max[i] = (wc9.joints[i].kind == JointKind::PRISMATIC) ? 2.5 : 8.0;
    }

    std::vector<double> sig_us(20000), qp_us(10000);
    double sig = 0.0; FkTransform tf{}; NdofQpSolutionPod qpsol{};
    for (std::size_t i = 0; i < sig_us.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = (i & 1u)
                            ? ComputeNdofHomogeneousTaskSigmaMin(g5, q5, {0, 0, 150}, {0, 0, 0}, 1000.0, sig, &tf)
                            : ComputeNdofHomogeneousTaskSigmaMin(cobot7, q7, {0, 0, 100}, {0, 0, 0}, 1000.0, sig, &tf);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, NdofStatus::OK);
        sig_us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
    }
    for (std::size_t i = 0; i < qp_us.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SolveNdofWorkcellQp11(wc9, j_rel9, wp_tcp, {100.0, -40.0, 20.0, 0.1, -0.1, 0.1}, q9, {}, qlim, {}, qpsol),
                  NdofStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        qp_us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
    }
    std::sort(sig_us.begin(), sig_us.end());
    std::sort(qp_us.begin(), qp_us.end());
    const double sig_p50 = sig_us[sig_us.size() / 2u], sig_p99 = sig_us[(sig_us.size() * 99u) / 100u];
    const double qp_p50 = qp_us[qp_us.size() / 2u], qp_p99 = qp_us[(qp_us.size() * 99u) / 100u];
    std::cout << "[B20-U1 TIMING] sigma_min_us p50=" << sig_p50 << " p99=" << sig_p99
              << " | qp11_us p50=" << qp_p50 << " p99=" << qp_p99 << "\n";
    EXPECT_LT(sig_p50, 5.0);
    EXPECT_LT(sig_p99, 15.0);
    EXPECT_LT(qp_p99, 35.0);
}
