#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/NumericalIk6.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

using namespace robotcore::kinematics;
namespace {
using Vec6 = std::array<double, 6>;
using Vec3 = std::array<double, 3>;
double PosErrMm(const FkTransform& a, const FkTransform& b) noexcept {
    return std::hypot(a[3] - b[3], std::hypot(a[7] - b[7], a[11] - b[11]));
}
double OriErrRad(const FkTransform& a, const FkTransform& b) noexcept {
    double R[3][3]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) R[i][j] += a[4 * k + i] * b[4 * k + j];
    const double sx = 0.5 * (R[2][1] - R[1][2]), sy = 0.5 * (R[0][2] - R[2][0]), sz = 0.5 * (R[1][0] - R[0][1]);
    return std::atan2(std::hypot(sx, std::hypot(sy, sz)), std::clamp(0.5 * (R[0][0] + R[1][1] + R[2][2] - 1.0), -1.0, 1.0));
}
RobotKinConfig BuildRobot(const char* name, WristType wrist, IKSolverType solver, const std::array<DHParam, 6>& p) {
    RobotKinConfig cfg;
    cfg.name = name; cfg.num_joints = 6; cfg.dh_table.convention = DHConvention::STANDARD_DH;
    cfg.dh_table.num_joints = 6; cfg.dh_table.params = p; cfg.wrist_type = wrist; cfg.ik_solver = solver;
    cfg.joints.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        cfg.joints[i].is_revolute = true; cfg.joints[i].dh = p[i];
        cfg.joints[i].min_limit = p[i].q_min; cfg.joints[i].max_limit = p[i].q_max;
    }
    return cfg;
}
RobotKinConfig MakeUr10eOffsetCobot(IKSolverType solver = IKSolverType::AUTO) {
    return BuildRobot("ur10e_cobot_weld", WristType::OFFSET, solver, {{
        {0.0, PI / 2, 180.70, 0.0, +1, -2 * PI, 2 * PI}, {-612.7, 0.0, 0.0, 0.0, +1, -PI, PI},
        {-571.55, 0.0, 0.0, 0.0, +1, -2.8, 2.8}, {0.0, PI / 2, 174.15, 0.0, +1, -2 * PI, 2 * PI},
        {0.0, -PI / 2, 119.85, 0.0, +1, -2 * PI, 2 * PI}, {0.0, 0.0, 116.55, 0.0, +1, -2 * PI, 2 * PI}}});
}
RobotKinConfig MakeHollowWristCobot(IKSolverType solver = IKSolverType::AUTO) {
    return BuildRobot("fr10_hollow_wrist", WristType::NON_SPHERICAL, solver, {{
        {0.0, PI / 2, 165.0, 0.0, -1, -3.05, 3.05}, {-700.0, 0.0, 0.0, 0.0, +1, -2.60, 2.60},
        {-580.0, DegToRad(85.0), 0.0, 0.0, +1, -2.60, 2.60}, {42.0, PI / 2, 135.0, 0.0, +1, -3.05, 3.05},
        {0.0, -PI / 2, 110.0, 0.0, +1, -2.90, 2.90}, {0.0, 0.0, 105.0, 0.0, -1, -3.14, 3.14}}});
}
RobotKinConfig MakeKukaKr6R900(IKSolverType solver = IKSolverType::AUTO) {
    return BuildRobot("kuka_kr6_r900", WristType::SPHERICAL, solver, {{
        {25.0, -PI / 2, 400.0, 0.0, +1, DegToRad(-170), DegToRad(170)},
        {455.0, 0.0, 0.0, -PI / 2, +1, DegToRad(-190), DegToRad(45)},
        {35.0, PI / 2, 0.0, 0.0, +1, DegToRad(-120), DegToRad(156)},
        {0.0, -PI / 2, 420.0, 0.0, +1, DegToRad(-185), DegToRad(185)},
        {0.0, PI / 2, 0.0, 0.0, +1, DegToRad(-120), DegToRad(120)},
        {0.0, 0.0, 80.0, 0.0, +1, DegToRad(-350), DegToRad(350)}}});
}
RobotKinConfig MakeYaskawaGp110(IKSolverType solver = IKSolverType::AUTO) {
    return BuildRobot("yaskawa_gp110", WristType::SPHERICAL, solver, {{
        {320.0, -PI / 2, 540.0, 0.0, +1, DegToRad(-180), DegToRad(180)},
        {870.0, 0.0, 0.0, -PI / 2, +1, DegToRad(-90), DegToRad(155)},
        {235.0, -PI / 2, 0.0, 0.0, -1, DegToRad(-80), DegToRad(90)},
        {0.0, PI / 2, 1020.0, 0.0, -1, DegToRad(-360), DegToRad(360)},
        {0.0, -PI / 2, 0.0, 0.0, -1, DegToRad(-125), DegToRad(125)},
        {0.0, 0.0, 175.0, 0.0, -1, DegToRad(-360), DegToRad(360)}}});
}
}  // namespace

// Group 1 (Unit): ADR-005 dispatch rules, AnalyticalCompatible, O(1) NormalizeAngle, and YAML loader checks.
TEST(NumericalIkDispatch, UnitDispatchSelectionNormalizationAndYamlValidation) {
    const auto kr6_auto = MakeKukaKr6R900(IKSolverType::AUTO);
    const auto kr6_num = MakeKukaKr6R900(IKSolverType::NUMERICAL);
    const auto ur10_auto = MakeUr10eOffsetCobot(IKSolverType::AUTO);
    const auto ur10_ana = MakeUr10eOffsetCobot(IKSolverType::ANALYTICAL);
    const auto fr10_auto = MakeHollowWristCobot(IKSolverType::AUTO);

    RobotKinConfig mod_empty{}; mod_empty.dh_table.convention = DHConvention::MODIFIED_DH;
    EXPECT_FALSE(mod_empty.AnalyticalCompatible());
    EXPECT_TRUE(kr6_auto.AnalyticalCompatible()); EXPECT_FALSE(kr6_num.AnalyticalCompatible());
    EXPECT_FALSE(ur10_auto.AnalyticalCompatible()); EXPECT_FALSE(fr10_auto.AnalyticalCompatible());
    EXPECT_EQ(SelectEffectiveIkSolver(kr6_auto), IKSolverType::ANALYTICAL);
    EXPECT_EQ(SelectEffectiveIkSolver(kr6_num), IKSolverType::NUMERICAL);
    EXPECT_EQ(SelectEffectiveIkSolver(ur10_auto), IKSolverType::NUMERICAL);
    EXPECT_EQ(SelectEffectiveIkSolver(fr10_auto), IKSolverType::NUMERICAL);
    EXPECT_EQ(SelectEffectiveIkSolver(ur10_ana), IKSolverType::AUTO);

    FkTransform id_tf{1,0,0,400, 0,1,0,100, 0,0,1,300, 0,0,0,1};
    PieperIkSolutionSet s_sent{}; s_sent.count = 3; s_sent.solutions[0].valid = true;
    WeldingPieperIkResult w_sent{}; w_sent.valid = true; w_sent.psi_rad = 1.23;
    const Vec6 q0{}; const Vec3 z3{};
    EXPECT_EQ(SolveRobotIk6(ur10_ana, id_tf, z3, z3, s_sent, &q0), PieperIkStatus::UNSUPPORTED_GEOMETRY);
    EXPECT_EQ(SolveWeldingRobotIk6(ur10_ana, id_tf, z3, z3, q0, w_sent), PieperIkStatus::UNSUPPORTED_GEOMETRY);
    EXPECT_EQ(s_sent.count, 3u); EXPECT_DOUBLE_EQ(w_sent.psi_rad, 1.23);

    EXPECT_NEAR(NormalizeAngle(3.0 * PI + 0.25), -PI + 0.25, 1e-12);
    EXPECT_NEAR(NormalizeAngle(1.0e15), NormalizeAngle(std::remainder(1.0e15, 2.0 * PI)), 1e-12);
    EXPECT_TRUE(std::isnan(NormalizeAngle(std::numeric_limits<double>::quiet_NaN())));
    EXPECT_TRUE(std::isinf(NormalizeAngle(std::numeric_limits<double>::infinity())));

    // Unique timestamped directory in OS temp; zero file deletions per workspace zero-deletion policy.
    const auto uniq = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto tmp_dir = std::filesystem::temp_directory_path() / ("b15_u1_yaml_" + uniq);
    std::filesystem::create_directories(tmp_dir);
    const auto make_yaml = [](const char* solver, const char* wrist, double d5_mm) {
        return std::string("name: test_cobot\nkinematics:\n  convention: standard_dh\n  ik_solver: ") + solver +
               "\n  wrist_type: " + wrist +
               "\n  tcp_xyz_mm: [0, 0, 120]\n  tcp_rpy_deg: [0, 15, 0]\n  home_position_deg: [0, -45, 45, 0, 45, 0]\n  joints:\n"
               "    - {name: j1, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 180, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}}\n"
               "    - {name: j2, revolute: true, dh: {a_mm: -612, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}}\n"
               "    - {name: j3, revolute: true, dh: {a_mm: -571, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -160, q_max_deg: 160, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}}\n"
               "    - {name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 174, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}\n"
               "    - {name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: " + std::to_string(d5_mm) +
               ", theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}\n"
               "    - {name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 116, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}\n"
               "safety:\n  cycle_ns: 1000000\n  stale_feedback_ns: 5000000\n  stale_command_ns: 2000000\n  strictness: hard_reject\n"
               "  check_velocity: true\n  check_acceleration: true\n  check_cartesian: true\n  check_singularity: true\n  check_process: true\n"
               "  workspace_x_min: -2500\n  workspace_x_max: 2500\n  workspace_y_min: -2500\n  workspace_y_max: 2500\n  workspace_z_min: -2500\n  workspace_z_max: 2500\n"
               "  sigma_min_threshold: 0.001\n  jacobian_linear_scale_mm: 1000\n  torch_angle_max_deg: 90\n  travel_speed_max_mm_s: 150\n  wire_feed_max_mm_min: 12000\n  work_normal: [0, 0, 1]\n";
    };
    const auto p_ok = (tmp_dir / "cobot_auto.yaml").string();
    const auto p_bad1 = (tmp_dir / "cobot_ana_offset.yaml").string();
    const auto p_bad2 = (tmp_dir / "cobot_ana_sph_d5.yaml").string();
    { std::ofstream f(p_ok); f << make_yaml("auto", "offset", 120.0); }
    { std::ofstream f(p_bad1); f << make_yaml("analytical", "offset", 120.0); }
    { std::ofstream f(p_bad2); f << make_yaml("analytical", "spherical", 120.0); }

    robotcore::config::RobotPackage pkg_ok{}, pkg_bad{}; pkg_bad.kinematics.name = "unchanged_sentinel";
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(p_ok, pkg_ok).ok);
    EXPECT_EQ(SelectEffectiveIkSolver(pkg_ok.kinematics), IKSolverType::NUMERICAL);
    for (const auto& bp : {p_bad1, p_bad2}) {
        const auto st_bad = robotcore::config::LoadRobotPackage(bp, pkg_bad);
        EXPECT_FALSE(st_bad.ok); EXPECT_EQ(st_bad.error, robotcore::config::LoadError::INVALID_VALUE);
        EXPECT_EQ(pkg_bad.kinematics.name, "unchanged_sentinel");
    }
}

// Group 2 (Property): Multi-robot FK <-> IK round-trip, exact pi Log(SO3), unseeded multi-branch & welding spin.
TEST(NumericalIkDispatch, PropertyMultiRobotRoundTripExactPiAndMultiBranch) {
    const Vec3 tcp_xyz{25.0, -12.0, 145.0}, tcp_rpy{DegToRad(10.0), DegToRad(22.0), DegToRad(-15.0)};
    const std::vector<RobotKinConfig> robots = {
        MakeUr10eOffsetCobot(IKSolverType::AUTO), MakeHollowWristCobot(IKSolverType::AUTO),
        MakeKukaKr6R900(IKSolverType::NUMERICAL), MakeYaskawaGp110(IKSolverType::NUMERICAL),
        MakeKukaKr6R900(IKSolverType::AUTO), MakeYaskawaGp110(IKSolverType::AUTO)};

    for (double delta_j6 : {PI, PI - 1.0e-9}) {
        const auto cobot = MakeUr10eOffsetCobot(IKSolverType::AUTO);
        const Vec6 q_exact{0.3, -1.0, 1.2, -0.4, 0.9, -0.5};
        Vec6 q_pi_seed = q_exact; q_pi_seed[5] += delta_j6;
        FkTransform tf_pi{}; NumericalIkSolutionPod sol_pi{};
        ASSERT_TRUE(ComputeForwardKinematics(cobot, q_exact, {0.0, 0.0, 120.0}, {0.0, 0.0, 0.0}, tf_pi));
        ASSERT_EQ(SolveNumericalIk6(cobot, tf_pi, {0.0, 0.0, 120.0}, {0.0, 0.0, 0.0}, q_pi_seed, sol_pi), PieperIkStatus::OK);
        EXPECT_LT(sol_pi.pos_residual_mm, 1.0e-3); EXPECT_LT(sol_pi.ori_residual_rad, 1.0e-5);
    }

    // Unseeded multi-branch (reference_q == nullptr) finds >= 2 distinct valid branches & sorts when seeded.
    for (const auto& mb_cfg : {MakeUr10eOffsetCobot(IKSolverType::AUTO), MakeHollowWristCobot(IKSolverType::AUTO)}) {
        const Vec6 q_nom{-0.4, -0.9, 1.1, -0.2, 0.85, 0.3};
        FkTransform tf_mb{};
        ASSERT_TRUE(ComputeForwardKinematics(mb_cfg, q_nom, tcp_xyz, tcp_rpy, tf_mb));
        PieperIkSolutionSet unseeded{}, seeded{};
        ASSERT_EQ(SolveRobotIk6(mb_cfg, tf_mb, tcp_xyz, tcp_rpy, unseeded, nullptr), PieperIkStatus::OK);
        EXPECT_GE(unseeded.count, 2u);
        ASSERT_EQ(SolveRobotIk6(mb_cfg, tf_mb, tcp_xyz, tcp_rpy, seeded, &q_nom), PieperIkStatus::OK);
        double d0 = 0.0, d1 = 0.0;
        for (std::size_t j = 0; j < 6; ++j) {
            d0 += (seeded.solutions[0].q[j] - q_nom[j]) * (seeded.solutions[0].q[j] - q_nom[j]);
            if (seeded.count > 1u) d1 += (seeded.solutions[1].q[j] - q_nom[j]) * (seeded.solutions[1].q[j] - q_nom[j]);
        }
        if (seeded.count > 1u) EXPECT_LE(d0, d1 + 1e-12);
    }

    std::mt19937_64 rng(0xB1501C0B07ULL);
    for (const auto& cfg : robots) {
        SCOPED_TRACE(cfg.name);
        for (int s = 0; s < 30; ++s) {
            Vec6 q_true{}, q_seed{};
            for (std::size_t j = 0; j < 6; ++j) {
                std::uniform_real_distribution<double> dist(cfg.dh_table.params[j].q_min * 0.65, cfg.dh_table.params[j].q_max * 0.65);
                std::uniform_real_distribution<double> pert(-0.22, 0.22);
                q_true[j] = dist(rng);
                q_seed[j] = std::clamp(q_true[j] + pert(rng), cfg.dh_table.params[j].q_min, cfg.dh_table.params[j].q_max);
            }
            FkTransform target{};
            ASSERT_TRUE(ComputeForwardKinematics(cfg, q_true, tcp_xyz, tcp_rpy, target));
            IKSolverType used = IKSolverType::AUTO;
            PieperIkSolutionSet set{};
            ASSERT_EQ(SolveRobotIk6(cfg, target, tcp_xyz, tcp_rpy, set, &q_seed, &used), PieperIkStatus::OK);
            EXPECT_EQ(used, SelectEffectiveIkSolver(cfg));
            for (uint8_t k = 0; k < set.count; ++k) {
                FkTransform chk{};
                ASSERT_TRUE(ComputeForwardKinematics(cfg, set.solutions[k].q, tcp_xyz, tcp_rpy, chk));
                EXPECT_LT(PosErrMm(target, chk), 1.0e-3);
                EXPECT_LT(OriErrRad(target, chk), 1.0e-5);
            }
            WeldingPieperIkResult weld_res{}; IKSolverType w_used = IKSolverType::AUTO;
            ASSERT_EQ(SolveWeldingRobotIk6(cfg, target, tcp_xyz, tcp_rpy, q_seed, weld_res, 0.1, &w_used), PieperIkStatus::OK);
            FkTransform w_chk{};
            ASSERT_TRUE(ComputeForwardKinematics(cfg, weld_res.solution.q, tcp_xyz, tcp_rpy, w_chk));
            EXPECT_LT(PosErrMm(target, w_chk), 1.0e-3);
            EXPECT_GT(target[2] * w_chk[2] + target[6] * w_chk[6] + target[10] * w_chk[10], 1.0 - 1.0e-8);
        }
    }
}

// Group 3 (Fuzz 10k & Fail-Closed): Strict NO_SOLUTION_IN_LIMITS, boundary residual recheck, max_iterations cap & 10k fuzz.
TEST(NumericalIkDispatch, Fuzz10kAndStrictLimitClassification) {
    const auto cobot = MakeUr10eOffsetCobot(IKSolverType::AUTO);
    const Vec3 tcp_xyz{0.0, 0.0, 120.0}, tcp_rpy{0.0, 0.0, 0.0};
    const Vec6 home{0.1, -0.9, 1.15, -0.3, 0.9, 0.1};

    FkTransform far_tf{}, valid_tf{};
    ASSERT_TRUE(PoseToFkTransform(10000.0, 0.0, 500.0, 1.0, 0.0, 0.0, 0.0, far_tf));
    ASSERT_TRUE(ComputeForwardKinematics(cobot, home, tcp_xyz, tcp_rpy, valid_tf));

    // Narrow limits excluding all reachable configurations -> exact NO_SOLUTION_IN_LIMITS with sentinels preserved.
    auto narrow = cobot;
    for (std::size_t j = 0; j < 6; ++j) { narrow.dh_table.params[j].q_min = 0.45; narrow.dh_table.params[j].q_max = 0.50; }
    const Vec6 narrow_seed{0.47, 0.47, 0.47, 0.47, 0.47, 0.47};
    NumericalIkSolutionPod n_sent{}; n_sent.valid = true; n_sent.q.fill(7.7);
    PieperIkSolutionSet s_sent{}; s_sent.count = 4; s_sent.solutions[0].valid = true;
    WeldingPieperIkResult w_sent{}; w_sent.valid = true; w_sent.psi_rad = -2.5;
    EXPECT_EQ(SolveNumericalIk6(narrow, valid_tf, tcp_xyz, tcp_rpy, narrow_seed, n_sent), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    EXPECT_EQ(SolveRobotIk6(narrow, valid_tf, tcp_xyz, tcp_rpy, s_sent, &narrow_seed), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    EXPECT_EQ(SolveWeldingRobotIk6(narrow, valid_tf, tcp_xyz, tcp_rpy, narrow_seed, w_sent), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    EXPECT_TRUE(n_sent.valid); EXPECT_DOUBLE_EQ(n_sent.q[0], 7.7);
    EXPECT_EQ(s_sent.count, 4u); EXPECT_TRUE(w_sent.valid);

    // Near-boundary 8e-7 rad clamp exceeding tight pos_tol_mm=1e-4 mm must NOT return stale residual OK!
    auto bnd = MakeYaskawaGp110(IKSolverType::NUMERICAL);
    bnd.dh_table.params[1].q_max = home[1] - 8.0e-7;  // 8e-7 rad * ~1500 mm > 1e-4 mm tight tolerance
    NumericalIkConfigPod tight_cfg{}; tight_cfg.pos_tol_mm = 1.0e-4; tight_cfg.max_iterations = 6;
    FkTransform gp_tf{};
    ASSERT_TRUE(ComputeForwardKinematics(MakeYaskawaGp110(IKSolverType::NUMERICAL), home, tcp_xyz, tcp_rpy, gp_tf));
    NumericalIkSolutionPod bnd_sol{}; bnd_sol.valid = true;
    const auto bst = SolveNumericalIk6(bnd, gp_tf, tcp_xyz, tcp_rpy, home, bnd_sol, tight_cfg);
    if (bst == PieperIkStatus::OK) {
        FkTransform b_chk{};
        ASSERT_TRUE(ComputeForwardKinematics(bnd, bnd_sol.q, tcp_xyz, tcp_rpy, b_chk));
        EXPECT_LE(PosErrMm(gp_tf, b_chk), tight_cfg.pos_tol_mm);
        EXPECT_LE(bnd_sol.iterations, tight_cfg.max_iterations);
    } else {
        EXPECT_EQ(bst, PieperIkStatus::NO_SOLUTION_IN_LIMITS);
        EXPECT_TRUE(bnd_sol.valid);
    }

    // 10,000 randomized fuzz cases with non-zero valid=true sentinels across Numerical & Unified dispatch.
    std::mt19937_64 rng(0xF022B1501ULL);
    std::uniform_real_distribution<double> u(-4000.0, 4000.0);
    std::size_t ok_cnt = 0, fail_cnt = 0;
    for (int i = 0; i < 10000; ++i) {
        FkTransform tf{};
        Vec6 seed{0.1, -0.8, 1.0, -0.2, 0.8, 0.1};
        if (i % 5 == 0) {
            Vec6 rq{seed[0] + 1e-4 * u(rng), seed[1], seed[2], seed[3], seed[4], seed[5]};
            for (std::size_t j = 0; j < 6; ++j) rq[j] = std::clamp(rq[j], -1.5, 1.5);
            (void)ComputeForwardKinematics(cobot, rq, tcp_xyz, tcp_rpy, tf);
        } else {
            tf = {1, 0, 0, u(rng), 0, 1, 0, u(rng), 0, 0, 1, u(rng), 0, 0, 0, 1};
            if (i % 7 == 0) tf[i % 16] = std::numeric_limits<double>::quiet_NaN();
            else if (i % 11 == 0) tf[0] = 2.5;
            else if (i % 13 == 0) seed[i % 6] = std::numeric_limits<double>::infinity();
        }
        NumericalIkSolutionPod out{}; out.valid = true; out.q.fill(9.5);
        const auto st = SolveNumericalIk6(cobot, tf, tcp_xyz, tcp_rpy, seed, out);
        if (st == PieperIkStatus::OK) {
            ++ok_cnt;
            for (std::size_t j = 0; j < 6; ++j) {
                ASSERT_TRUE(std::isfinite(out.q[j]));
                EXPECT_GE(out.q[j], cobot.dh_table.params[j].q_min);
                EXPECT_LE(out.q[j], cobot.dh_table.params[j].q_max);
            }
        } else {
            ++fail_cnt;
            EXPECT_TRUE(out.valid);
            EXPECT_DOUBLE_EQ(out.q[0], 9.5);
        }
        if (i < 500) {
            PieperIkSolutionSet rset{}; rset.count = 6;
            if (SolveRobotIk6(cobot, far_tf, tcp_xyz, tcp_rpy, rset, &seed) != PieperIkStatus::OK) EXPECT_EQ(rset.count, 6u);
        }
    }
    EXPECT_GT(ok_cnt, 0u);
    EXPECT_GT(fail_cnt, 0u);
}

// Group 4 (Timing): Single-seed NumericalIk6 p99 < 250 us on hollow/offset-wrist cobot.
TEST(NumericalIkDispatch, TimingSingleSeedUnder250UsBudget) {
    const auto cobot = MakeUr10eOffsetCobot(IKSolverType::AUTO);
    const Vec3 tcp_xyz{0.0, 0.0, 120.0}, tcp_rpy{0.0, 0.1, 0.0};
    constexpr std::size_t N = 2000;
    std::vector<uint64_t> ns_samples; ns_samples.reserve(N);
    const Vec6 q_base{0.2, -0.9, 1.2, -0.4, 1.0, -0.3};
    for (std::size_t i = 0; i < N; ++i) {
        Vec6 q_target = q_base;
        q_target[0] += 0.15 * std::sin(0.01 * static_cast<double>(i));
        q_target[1] += 0.10 * std::cos(0.013 * static_cast<double>(i));
        q_target[4] += 0.12 * std::sin(0.017 * static_cast<double>(i));
        FkTransform tf{};
        ASSERT_TRUE(ComputeForwardKinematics(cobot, q_target, tcp_xyz, tcp_rpy, tf));
        NumericalIkSolutionPod sol{};
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = SolveNumericalIk6(cobot, tf, tcp_xyz, tcp_rpy, q_base, sol);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, PieperIkStatus::OK);
        ns_samples.push_back(static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()));
    }
    std::sort(ns_samples.begin(), ns_samples.end());
    const double p50_us = static_cast<double>(ns_samples[N / 2]) * 1e-3;
    const double p99_us = static_cast<double>(ns_samples[(N * 99) / 100]) * 1e-3;
    std::cout << "[B15-U1 TIMING] NumericalIk6 single-seed p50_us=" << p50_us << " p99_us=" << p99_us << "\n";
    EXPECT_LT(p99_us, 250.0);
}
