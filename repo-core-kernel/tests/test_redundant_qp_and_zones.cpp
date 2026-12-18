#include "robotcore/kinematics/RedundantWorkcellQp8.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <vector>
namespace {
using namespace robotcore::kinematics;
using namespace robotcore::safety;
constexpr double kPi = 3.14159265358979323846;
constexpr double Deg(double d) { return d * (kPi / 180.0); }
constexpr FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
RobotKinConfig MakeMa2010(bool offset_wrist = false) {
    RobotKinConfig c{}; c.name = offset_wrist ? "UR10e_Cobot" : "MA2010"; c.num_joints = 6;
    c.dh_table.convention = DHConvention::STANDARD_DH; c.dh_table.num_joints = 6;
    c.wrist_type = offset_wrist ? WristType::OFFSET : WristType::SPHERICAL;
    c.ik_solver = offset_wrist ? IKSolverType::NUMERICAL : IKSolverType::ANALYTICAL;
    const double a[6] = {150.0, 760.0, 200.0, 0.0, 0.0, 0.0}, al[6] = {-90.0, 0.0, -90.0, 90.0, -90.0, 0.0};
    const double d[6] = {450.0, 0.0, 0.0, 1082.0, offset_wrist ? 115.0 : 0.0, 100.0}, th[6] = {0.0, -90.0, 0.0, 0.0, 0.0, 0.0};
    c.joints.resize(6);
    for (int i = 0; i < 6; ++i) {
        c.dh_table.params[i] = {a[i], Deg(al[i]), d[i], Deg(th[i]), 1.0, Deg(-175.0), Deg(175.0)};
        c.joints[i] = {"J" + std::to_string(i + 1), true, c.dh_table.params[i], Deg(-175.0), Deg(175.0), Deg(180.0), Deg(500.0)};
    }
    return c;
}
SafetyConfig MakeSafety8(const RobotKinConfig& kin) {
    SafetyConfig sc{}; sc.num_joints = 8; sc.num_external_axes = 2; sc.kinematics_configured = true;
    sc.tcp_xyz_mm = {0.0, 0.0, 180.0}; sc.tcp_rpy_rad = {0.0, Deg(25.0), 0.0};
    for (int i = 0; i < 6; ++i) { const auto& d = kin.dh_table.params[i]; sc.dh[i] = {d.a, d.alpha, d.d, d.theta_offset, d.sign}; sc.q_min[i] = d.q_min; sc.q_max[i] = d.q_max; sc.qd_max[i] = 3.0; sc.qdd_max[i] = 10.0; }
    sc.q_min[6] = Deg(-135.0); sc.q_max[6] = Deg(135.0); sc.qd_max[6] = 1.4; sc.qdd_max[6] = 5.0;
    sc.q_min[7] = Deg(-200.0); sc.q_max[7] = Deg(200.0); sc.qd_max[7] = 2.8; sc.qdd_max[7] = 8.0;
    return sc;
}
WorkcellQpLimits8Pod MakeLimits8(const SafetyConfig& sc) {
    WorkcellQpLimits8Pod lim{};
    for (std::size_t i = 0; i < 8; ++i) { lim.q_min_rad[i] = sc.q_min[i]; lim.q_max_rad[i] = sc.q_max[i]; lim.qd_max_rad_s[i] = sc.qd_max[i]; lim.qdd_max_rad_s2[i] = sc.qdd_max[i]; }
    return lim;
}
std::array<double, 3> LogRotDiff(const FkTransform& base_t, const FkTransform& pert_t) {
    double r[9]{};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r[3 * i + j] = pert_t[4 * i] * base_t[4 * j] + pert_t[4 * i + 1] * base_t[4 * j + 1] + pert_t[4 * i + 2] * base_t[4 * j + 2];
    const std::array<double, 3> v{0.5 * (r[7] - r[5]), 0.5 * (r[2] - r[6]), 0.5 * (r[3] - r[1])};
    const double s = std::hypot(v[0], std::hypot(v[1], v[2])), th = std::atan2(s, std::clamp(0.5 * (r[0] + r[4] + r[8] - 1.0), -1.0, 1.0)), k = (s > 1.0e-9) ? (th / s) : 1.0;
    return {k * v[0], k * v[1], k * v[2]};
}
}  // namespace
TEST(RedundantQpAndZonesUnit, FiftyPosturesAnalyticalJacobianAndFullZoneBranchCoverage) {
    static_assert(sizeof(SafetyConfig) == 792, "SafetyConfig ABI size must remain 792 bytes");
    EXPECT_STREQ(ToString(WorkcellQpStatus::OK), "OK"); EXPECT_STREQ(ToString(ZoneVerdict::INVALID_CONFIG), "INVALID_CONFIG"); EXPECT_STREQ(ToString(ZoneMode::INSIDE_PERMITTED), "INSIDE_PERMITTED");
    std::mt19937_64 rng(424242ULL); std::uniform_real_distribution<double> u_q(-1.1, 1.1);
    auto pos = MakeDefaultD500PositionerConfig(); pos.workpiece_mount = {1, 0, 0, 85.0, 0, 1, 0, -40.0, 0, 0, 1, 60.0, 0, 0, 0, 1}; pos.pash_d1_mm = 500.0; pos.pash_d2_mm = 120.0;
    const FkTransform w2rb{0.984807753, -0.173648178, 0.0, 120.0, 0.173648178, 0.984807753, 0.0, -55.0, 0.0, 0.0, 1.0, 30.0, 0, 0, 0, 1};
    const std::array<double, 3> n_wp{0.2, -0.3, 0.9327379053088816};
    for (int p = 0; p < 50; ++p) {
        const auto kin = MakeMa2010((p % 2) == 1); const auto sc = MakeSafety8(kin);
        pos.mode = (p % 3 == 0) ? PositionerChainMode::PASHKEVICH : PositionerChainMode::URDF_CHAIN;
        std::array<double, 8> q8{}; for (double& v : q8) v = u_q(rng);
        RelativeJacobian6x8 j_rel{}; FkTransform wp0{};
        ASSERT_EQ(ComputeRelativeWorkcellJacobian8(kin, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pos, w2rb, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]}, q8[6], q8[7], j_rel, &wp0), WorkcellQpStatus::OK);
        const double h = 2.0e-5;
        for (int col = 0; col < 8; ++col) {
            auto eval_wp = [&](double delta) { auto qp = q8; qp[col] += delta; FkTransform arm_fk{}, out_wp{}; EXPECT_TRUE(ComputeForwardKinematics(kin, {qp[0], qp[1], qp[2], qp[3], qp[4], qp[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, arm_fk)); EXPECT_EQ(TransformRobotBasePoseToWorkpiece(pos, w2rb, arm_fk, qp[6], qp[7], out_wp), PositionerStatus::OK); return out_wp; };
            const auto tp = eval_wp(+h), tm = eval_wp(-h), tp2 = eval_wp(+2.0 * h), tm2 = eval_wp(-2.0 * h);
            const auto rp = LogRotDiff(wp0, tp), rm = LogRotDiff(wp0, tm), rp2 = LogRotDiff(wp0, tp2), rm2 = LogRotDiff(wp0, tm2);
            for (int r = 0; r < 3; ++r) {
                const auto idx = static_cast<std::size_t>(4 * r + 3);
                EXPECT_NEAR(j_rel[8 * r + col], (-tp2[idx] + 8.0 * tp[idx] - 8.0 * tm[idx] + tm2[idx]) / (12.0 * h), 1.0e-7);
                EXPECT_NEAR(j_rel[8 * (3 + r) + col], (-rp2[r] + 8.0 * rp[r] - 8.0 * rm[r] + rm2[r]) / (12.0 * h), 1.0e-7);
            }
        }
        GravityJacobian2x8 j_grav{}; std::array<double, 2> g_err{}; PositionerFkResultPod pfk0{};
        ASSERT_EQ(ComputePositionerFk(pos, q8[6], q8[7], pfk0, false), PositionerStatus::OK);
        const auto& tw = pfk0.world_to_workpiece;
        const std::array<double, 3> nw0{tw[0] * n_wp[0] + tw[1] * n_wp[1] + tw[2] * n_wp[2], tw[4] * n_wp[0] + tw[5] * n_wp[1] + tw[6] * n_wp[2], tw[8] * n_wp[0] + tw[9] * n_wp[1] + tw[10] * n_wp[2]};
        const std::array<double, 3> rref = (std::abs(nw0[0]) < 0.9) ? std::array<double, 3>{1, 0, 0} : std::array<double, 3>{0, 1, 0};
        std::array<double, 3> t1{nw0[1] * rref[2] - nw0[2] * rref[1], nw0[2] * rref[0] - nw0[0] * rref[2], nw0[0] * rref[1] - nw0[1] * rref[0]};
        const double t1l = std::hypot(t1[0], std::hypot(t1[1], t1[2])); t1 = {t1[0] / t1l, t1[1] / t1l, t1[2] / t1l};
        const std::array<double, 3> t2{nw0[1] * t1[2] - nw0[2] * t1[1], nw0[2] * t1[0] - nw0[0] * t1[2], nw0[0] * t1[1] - nw0[1] * t1[0]};
        ASSERT_EQ(ComputeWorkcellGravityJacobian8(pos, n_wp, {0, 0, -1}, q8[6], q8[7], j_grav, g_err), WorkcellQpStatus::OK);
        for (int c = 0; c < 6; ++c) { EXPECT_DOUBLE_EQ(j_grav[c], 0.0); EXPECT_DOUBLE_EQ(j_grav[8 + c], 0.0); }
        for (int k = 0; k < 2; ++k) {
            auto nw_at = [&](double de) { PositionerFkResultPod pf{}; EXPECT_EQ(ComputePositionerFk(pos, q8[6] + (k == 0 ? de : 0), q8[7] + (k == 1 ? de : 0), pf, false), PositionerStatus::OK); const auto& m = pf.world_to_workpiece; return std::array<double, 3>{m[0] * n_wp[0] + m[1] * n_wp[1] + m[2] * n_wp[2], m[4] * n_wp[0] + m[5] * n_wp[1] + m[6] * n_wp[2], m[8] * n_wp[0] + m[9] * n_wp[1] + m[10] * n_wp[2]}; };
            const auto np = nw_at(+h), nm = nw_at(-h);
            EXPECT_NEAR(j_grav[6 + k], ((np[0] - nm[0]) * t1[0] + (np[1] - nm[1]) * t1[1] + (np[2] - nm[2]) * t1[2]) / (2.0 * h), 1.0e-7);
            EXPECT_NEAR(j_grav[14 + k], ((np[0] - nm[0]) * t2[0] + (np[1] - nm[1]) * t2[1] + (np[2] - nm[2]) * t2[2]) / (2.0 * h), 1.0e-7);
        }
    }
    pos = MakeDefaultD500PositionerConfig(); GravityJacobian2x8 jg_anti{}; std::array<double, 2> ge_anti{}, ge_90{};
    ASSERT_EQ(ComputeWorkcellGravityJacobian8(pos, {0, 0, -1}, {0, 0, -1}, 0.0, 0.0, jg_anti, ge_anti), WorkcellQpStatus::OK);
    EXPECT_GT(std::abs(jg_anti[6] * ge_anti[0] + jg_anti[14] * ge_anti[1]), 2.5);
    ASSERT_EQ(ComputeWorkcellGravityJacobian8(pos, {1, 0, 0}, {0, 0, -1}, 0.0, 0.0, jg_anti, ge_90), WorkcellQpStatus::OK);
    EXPECT_NEAR(std::hypot(ge_90[0], ge_90[1]), 0.5 * kPi, 1.0e-9);
    const auto kin = MakeMa2010(false); const auto sc = MakeSafety8(kin); const auto lim = MakeLimits8(sc); WorkcellQpSolutionPod bad_sol{};
    EXPECT_EQ(SolveRedundantWorkcellQp8({}, {}, {}, {}, {0, 0, lim.q_max_rad[2] - 1.0e-4, 0, -0.5, 0, 0, 0}, {0, 0, 0.5, 0, 0, 0, 0, 0}, lim, {}, bad_sol), WorkcellQpStatus::INFEASIBLE_BOUNDS);
    RelativeJacobian6x8 huge_j{}; huge_j.fill(1.0e160);
    EXPECT_EQ(SolveRedundantWorkcellQp8(huge_j, {}, {1e150, 0, 0, 0, 0, 0}, {}, {}, {}, lim, {}, bad_sol), WorkcellQpStatus::INVALID_INPUT);
    EXPECT_EQ(bad_sol.feasible, 0u);
    auto bad_pos = pos; bad_pos.e1.q_min_rad = 2.0; bad_pos.e1.q_max_rad = 2.5; LockedTcpStepResultPod bad_lk{};
    EXPECT_EQ(SolvePositionerLockedTcpStep8(kin, sc.tcp_xyz_mm, sc.tcp_rpy_rad, bad_pos, kId4, kId4, {}, {}, 0.01, 0.0, lim, {}, bad_lk), WorkcellQpStatus::OUT_OF_LIMITS);
    bad_pos.e1.q_min_rad = 2.5; bad_pos.e1.q_max_rad = 2.0;
    EXPECT_EQ(SolvePositionerLockedTcpStep8(kin, sc.tcp_xyz_mm, sc.tcp_rpy_rad, bad_pos, kId4, kId4, {}, {}, 0.01, 0.0, lim, {}, bad_lk), WorkcellQpStatus::INVALID_INPUT);
    const std::array<double, 11> q11{0.0, 0.0, 0.0, 0.0, -0.5, 0.0, 0.1, -0.2, 0.0, 0.0, 0.0};
    FkTransform tcp_fk{}, fl_fk{};
    ASSERT_TRUE(ComputeForwardKinematics(kin, {0, 0, 0, 0, -0.5, 0}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, tcp_fk));
    ASSERT_TRUE(ComputeForwardKinematics(kin, {0, 0, 0, 0, -0.5, 0}, {0, 0, 0}, {0, 0, 0}, fl_fk));
    WorkspaceZoneSetPod zs{}; auto sc_bad = sc; sc_bad.kinematics_configured = false;
    EXPECT_EQ(EvaluateWorkspaceZones(sc_bad, zs, q11).verdict, ZoneVerdict::INVALID_CONFIG);
    zs.cartesian_count = 9; EXPECT_FALSE(IsValidWorkspaceZoneSet(sc, zs));
    zs = {}; zs.axis_count = 1; zs.axis[0] = {1u, ZoneMode::INSIDE_STOP, 0x0100u, {}, {}, {}}; EXPECT_FALSE(IsValidWorkspaceZoneSet(sc, zs));
    zs = {}; zs.cartesian_count = 1; zs.cartesian[0] = {9u, ZoneMode::OUTSIDE_STOP, false, {}, {0, 0, 0}, {0, 0, 0}, {-50, -50, -50}, {50, 50, 50}};
    EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q11).violated_zone_id, 9u);
    zs.cartesian[0] = {4u, ZoneMode::INSIDE_STOP, true, {}, {fl_fk[3], fl_fk[7], fl_fk[11]}, {0, 0, 0}, {-15, -15, -15}, {15, 15, 15}};
    EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q11).point_kind, MonitoredPointKind::FLANGE);
    zs.cartesian_count = 2;
    zs.cartesian[0] = {7u, ZoneMode::INSIDE_PERMITTED, false, {}, {tcp_fk[3], tcp_fk[7], tcp_fk[11]}, {0, 0, 0}, {-40, -40, -40}, {40, 40, 40}};
    zs.cartesian[1] = {8u, ZoneMode::INSIDE_PERMITTED, true, {}, {2200, 0, 500}, {0, 0, 0}, {-40, -40, -40}, {40, 40, 40}};
    EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q11).verdict, ZoneVerdict::CLEAR);
    zs.cartesian[0].check_flange_and_wrist = true; zs.cartesian[1].origin_xyz_mm = {fl_fk[3], fl_fk[7], fl_fk[11]};
    EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q11).verdict, ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    zs.cartesian_count = 0; zs.axis_count = 2;
    zs.axis[0] = {5u, ZoneMode::OUTSIDE_STOP, 0x0040u, {}, {}, {}}; zs.axis[0].min_rad[6] = 0.2; zs.axis[0].max_rad[6] = 0.5;
    EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q11).violated_zone_id, 5u);
    zs.axis[0].min_rad[6] = -0.5; zs.axis[0].max_rad[6] = 0.5;
    zs.axis[1] = {6u, ZoneMode::INSIDE_PERMITTED, 0x0080u, {}, {}, {}}; zs.axis[1].min_rad[7] = 0.1; zs.axis[1].max_rad[7] = 0.3;
    EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q11).violated_zone_id, 6u);
    zs.axis[1].min_rad[7] = -0.5; EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q11).verdict, ZoneVerdict::CLEAR);
    auto q_bad = q11; q_bad[9] = 0.01; EXPECT_EQ(EvaluateWorkspaceZones(sc, zs, q_bad).verdict, ZoneVerdict::INVALID_INPUT);
}
TEST(RedundantQpAndZonesProperty, BoxKktOptimalityAndLockedTcpPositionerJog) {
    std::mt19937_64 rng(20261126ULL); std::uniform_real_distribution<double> u_ang(-0.8, 0.8), u_tw(-180.0, 180.0), u_w(-0.6, 0.6);
    const auto kin = MakeMa2010(false); const auto sc = MakeSafety8(kin); const auto lim = MakeLimits8(sc);
    const auto pos = MakeDefaultD500PositionerConfig(); WorkcellQpConfigPod qp_cfg{};
    for (int trial = 0; trial < 150; ++trial) {
        std::array<double, 8> q8{}, qd8{}; for (int i = 0; i < 8; ++i) { q8[i] = u_ang(rng); qd8[i] = 0.2 * u_ang(rng); }
        if (trial % 10 == 0) q8[4] = 0.0;
        if (trial % 15 == 0) { q8[2] = lim.q_max_rad[2] - 1.0e-4; qd8[2] = std::min(qd8[2], 0.05); }
        RelativeJacobian6x8 j_rel{}; GravityJacobian2x8 j_grav{}; std::array<double, 2> g_err{};
        ASSERT_EQ(ComputeRelativeWorkcellJacobian8(kin, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pos, kId4, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]}, q8[6], q8[7], j_rel), WorkcellQpStatus::OK);
        ASSERT_EQ(ComputeWorkcellGravityJacobian8(pos, {0, 0, 1}, {0, 0, -1}, q8[6], q8[7], j_grav, g_err), WorkcellQpStatus::OK);
        WorkcellQpSolutionPod sol{};
        ASSERT_EQ(SolveRedundantWorkcellQp8(j_rel, j_grav, {u_tw(rng), u_tw(rng), u_tw(rng), u_w(rng), u_w(rng), u_w(rng)}, {4.0 * g_err[0], 4.0 * g_err[1]}, q8, qd8, lim, qp_cfg, sol), WorkcellQpStatus::OK);
        EXPECT_LT(sol.kkt_residual, 1.0e-8);
        for (int i = 0; i < 8; ++i) {
            const double lo = std::max({-lim.qd_max_rad_s[i], (lim.q_min_rad[i] - q8[i]) / qp_cfg.dt_s, qd8[i] - lim.qdd_max_rad_s2[i] * qp_cfg.dt_s});
            const double hi = std::min({+lim.qd_max_rad_s[i], (lim.q_max_rad[i] - q8[i]) / qp_cfg.dt_s, qd8[i] + lim.qdd_max_rad_s2[i] * qp_cfg.dt_s});
            EXPECT_GE(sol.dq_rad_s[i], lo - 1.0e-12); EXPECT_LE(sol.dq_rad_s[i], hi + 1.0e-12);
            EXPECT_GE(sol.next_q_rad[i], lim.q_min_rad[i] - 1.0e-12); EXPECT_LE(sol.next_q_rad[i], lim.q_max_rad[i] + 1.0e-12);
        }
    }
    for (bool offset : {false, true}) {
        const auto r_kin = MakeMa2010(offset); const auto r_sc = MakeSafety8(r_kin); const auto r_lim = MakeLimits8(r_sc);
        std::array<double, 8> q_cur{0.15, -0.25, 0.35, 0.05, -0.65, 0.10, 0.0, 0.0}, qd_cur{};
        FkTransform arm0{}, locked_wp_tcp{};
        ASSERT_TRUE(ComputeForwardKinematics(r_kin, {q_cur[0], q_cur[1], q_cur[2], q_cur[3], q_cur[4], q_cur[5]}, r_sc.tcp_xyz_mm, r_sc.tcp_rpy_rad, arm0));
        ASSERT_EQ(TransformRobotBasePoseToWorkpiece(pos, kId4, arm0, q_cur[6], q_cur[7], locked_wp_tcp), PositionerStatus::OK);
        WorkcellQpConfigPod jog_cfg = qp_cfg; jog_cfg.dt_s = 0.02;
        for (int step = 0; step < 36; ++step) {
            LockedTcpStepResultPod lr{};
            ASSERT_EQ(SolvePositionerLockedTcpStep8(r_kin, r_sc.tcp_xyz_mm, r_sc.tcp_rpy_rad, pos, kId4, locked_wp_tcp, q_cur, qd_cur, 0.004, -0.003, r_lim, jog_cfg, lr), WorkcellQpStatus::OK);
            EXPECT_LT(lr.tcp_pos_err_mm, 0.02); EXPECT_LT(lr.tcp_ori_err_rad, 1.0e-4);
            std::array<double, 8> q_next{lr.q_arm_rad[0], lr.q_arm_rad[1], lr.q_arm_rad[2], lr.q_arm_rad[3], lr.q_arm_rad[4], lr.q_arm_rad[5], lr.e1_rad, lr.e2_rad};
            for (int i = 0; i < 8; ++i) qd_cur[i] = (q_next[i] - q_cur[i]) / jog_cfg.dt_s;
            q_cur = q_next;
        }
        EXPECT_GT(q_cur[6], 0.12);
    }
}
TEST(RedundantQpAndZonesFuzz, TenThousandAdversarialInputsZeroCrashFailClosed) {
    std::mt19937_64 rng(987654321ULL); std::uniform_real_distribution<double> u(-5.0, 5.0);
    const auto kin = MakeMa2010(false); const auto sc = MakeSafety8(kin); const auto lim = MakeLimits8(sc);
    for (int i = 0; i < 10000; ++i) {
        WorkspaceZoneSetPod zs{}; zs.cartesian_count = 1; zs.axis_count = 1;
        zs.cartesian[0] = {1u, static_cast<ZoneMode>(i % 5), (i % 2) == 0, {}, {800, 0, 500}, {0.1, -0.2, 0.3}, {-100, -100, -100}, {100, 100, 100}};
        zs.axis[0] = {2u, static_cast<ZoneMode>((i + 1) % 5), static_cast<uint16_t>(i & 0x01FFu), {}, {-2, -2, -2, -2, -2, -2, -2, -2, 0, 0, 0}, {2, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0}};
        std::array<double, 11> q11{}; for (int j = 0; j < 8; ++j) q11[j] = u(rng);
        if (i % 17 == 0) q11[i % 8] = std::numeric_limits<double>::quiet_NaN();
        if (i % 23 == 0) q11[i % 8] = (i % 46 == 0) ? std::numeric_limits<double>::infinity() : 1.0e300;
        EXPECT_TRUE(std::isfinite(EvaluateWorkspaceZones(sc, zs, q11).signed_margin_mm_or_rad));
        RelativeJacobian6x8 jr{}; GravityJacobian2x8 jg{};
        for (double& v : jr) v = (i % 29 == 0) ? 1.0e160 : u(rng);
        for (double& v : jg) v = u(rng);
        if (i % 19 == 0) jr[i % 48] = std::numeric_limits<double>::quiet_NaN();
        WorkcellQpSolutionPod sol{};
        const auto qs = SolveRedundantWorkcellQp8(jr, jg, {10, -5, 8, 0.1, -0.1, 0.05}, {0.1, -0.1}, {q11[0], q11[1], q11[2], q11[3], q11[4], q11[5], q11[6], q11[7]}, {}, lim, {}, sol);
        if (qs == WorkcellQpStatus::OK) EXPECT_TRUE(std::isfinite(sol.objective_cost) && std::isfinite(sol.kkt_residual) && sol.feasible == 1u);
        else EXPECT_EQ(sol.feasible, 0u);
    }
}
TEST(RedundantQpAndZonesTiming, Sub25usQpAndSub3usZonesLatency) {
    const auto kin = MakeMa2010(false); const auto sc = MakeSafety8(kin); const auto lim = MakeLimits8(sc);
    const auto pos = MakeDefaultD500PositionerConfig(); const std::array<double, 8> q8{0.1, -0.2, 0.3, -0.1, -0.5, 0.2, 0.25, -0.35}, qd8{};
    RelativeJacobian6x8 j_rel{}; GravityJacobian2x8 j_grav{}; std::array<double, 2> g_err{};
    ASSERT_EQ(ComputeRelativeWorkcellJacobian8(kin, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pos, kId4, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]}, q8[6], q8[7], j_rel), WorkcellQpStatus::OK);
    ASSERT_EQ(ComputeWorkcellGravityJacobian8(pos, {0, 0, 1}, {0, 0, -1}, q8[6], q8[7], j_grav, g_err), WorkcellQpStatus::OK);
    std::vector<double> qp_us; qp_us.reserve(10000); WorkcellQpSolutionPod sol{};
    for (int w = 0; w < 256; ++w) (void)SolveRedundantWorkcellQp8(j_rel, j_grav, {120.0, -40.0, 15.0, 0.2, -0.1, 0.3}, g_err, q8, qd8, lim, {}, sol);
    for (int i = 0; i < 10000; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        for (int b = 0; b < 4; ++b) ASSERT_EQ(SolveRedundantWorkcellQp8(j_rel, j_grav, {120.0, -40.0, 15.0, 0.2, -0.1, 0.3}, g_err, q8, qd8, lim, {}, sol), WorkcellQpStatus::OK);
        qp_us.push_back(0.25 * std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(qp_us.begin(), qp_us.end()); EXPECT_LT(qp_us[9900], 25.0);
    WorkspaceZoneSetPod zs{}; zs.cartesian_count = 4;
    for (uint8_t k = 0; k < 4; ++k) zs.cartesian[k] = {static_cast<uint8_t>(k + 1), ZoneMode::INSIDE_STOP, true, {}, {1800.0 + 100.0 * k, 0, 500}, {0, 0, 0.2 * k}, {-80, -80, -80}, {80, 80, 80}};
    zs.axis_count = 2; zs.axis[0] = {1u, ZoneMode::OUTSIDE_STOP, 0x00FFu, {}, {-4, -4, -4, -4, -4, -4, -4, -4, 0, 0, 0}, {4, 4, 4, 4, 4, 4, 4, 4, 0, 0, 0}};
    zs.axis[1] = {2u, ZoneMode::INSIDE_STOP, 0x00C0u, {}, {0, 0, 0, 0, 0, 0, 2.0, 2.0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 2.3, 2.3, 0, 0, 0}};
    const std::array<double, 11> q11{0.1, -0.2, 0.3, -0.1, -0.5, 0.2, 0.25, -0.35, 0, 0, 0};
    for (int w = 0; w < 256; ++w) (void)EvaluateWorkspaceZones(sc, zs, q11);
    std::vector<double> zn_us; zn_us.reserve(10000);
    for (int i = 0; i < 10000; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        for (int b = 0; b < 8; ++b) ASSERT_EQ(EvaluateWorkspaceZones(sc, zs, q11).verdict, ZoneVerdict::CLEAR);
        zn_us.push_back(0.125 * std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(zn_us.begin(), zn_us.end()); EXPECT_LT(zn_us[9900], 3.0);
}
