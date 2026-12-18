#include <gtest/gtest.h>
#include "robotcore/kinematics/PositionerKinematics.hpp"
#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/config/RobotPackageLoader.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <limits>
#include <vector>

namespace {
using namespace robotcore::kinematics;
FkTransform EigenToFk(const Eigen::Matrix4d& m) {
    FkTransform t{}; for (int k = 0; k < 16; ++k) t[static_cast<size_t>(k)] = m(k / 4, k % 4); return t;
}
Eigen::Matrix4d FkToEigen(const FkTransform& t) {
    Eigen::Matrix4d m; for (int k = 0; k < 16; ++k) m(k / 4, k % 4) = t[static_cast<size_t>(k)]; return m;
}
PositionerJacobian6x2 FiniteDiffJacobian(const PositionerConfigPod& cfg, double e1, double e2) {
    constexpr double h = 1e-6;
    PositionerFkResultPod f0{}, e1p{}, e1m{}, e2p{}, e2m{};
    ComputePositionerFk(cfg, e1, e2, f0, false);
    ComputePositionerFk(cfg, e1 + h, e2, e1p, false); ComputePositionerFk(cfg, e1 - h, e2, e1m, false);
    ComputePositionerFk(cfg, e1, e2 + h, e2p, false); ComputePositionerFk(cfg, e1, e2 - h, e2m, false);
    const Eigen::Matrix3d R0 = FkToEigen(f0.world_to_faceplate).block<3, 3>(0, 0);
    auto col_fd = [&](const PositionerFkResultPod& fp, const PositionerFkResultPod& fm, int col, PositionerJacobian6x2& J) {
        for (int r = 0; r < 3; ++r) J[static_cast<size_t>(2 * r + col)] = (fp.faceplate_xyz_mm[r] - fm.faceplate_xyz_mm[r]) / (2.0 * h);
        const Eigen::Matrix3d S = ((FkToEigen(fp.world_to_faceplate).block<3, 3>(0, 0) -
                                    FkToEigen(fm.world_to_faceplate).block<3, 3>(0, 0)) / (2.0 * h)) * R0.transpose();
        J[static_cast<size_t>(6 + col)] = 0.5 * (S(2, 1) - S(1, 2));
        J[static_cast<size_t>(8 + col)] = 0.5 * (S(0, 2) - S(2, 0));
        J[static_cast<size_t>(10 + col)] = 0.5 * (S(1, 0) - S(0, 1));
    };
    PositionerJacobian6x2 J{}; col_fd(e1p, e1m, 0, J); col_fd(e2p, e2m, 1, J); return J;
}
}  // namespace

TEST(PositionerKinUnit, UrdfAndPashkevichFkJacobianAndCustomConfigNoOverwrite) {
    EXPECT_STREQ(ToString(PositionerStatus::OK), "OK");
    const PositionerConfigPod d500 = MakeDefaultD500PositionerConfig();
    PositionerFkResultPod fk0{}, fk90{}, fkc{};
    ASSERT_EQ(ComputePositionerFk(d500, 0.0, 0.0, fk0), PositionerStatus::OK);
    EXPECT_NEAR(fk0.faceplate_xyz_mm[0], 1500.0, 1e-9);
    EXPECT_NEAR(fk0.faceplate_xyz_mm[2], 530.0, 1e-9);
    ASSERT_EQ(ComputePositionerFk(d500, DegToRad(90.0), 0.0, fk90), PositionerStatus::OK);
    EXPECT_NEAR(fk90.faceplate_xyz_mm[0], 1350.0, 1e-9);
    EXPECT_NEAR(fk90.faceplate_xyz_mm[2], 380.0, 1e-9);
    EXPECT_EQ(ComputePositionerFk(d500, DegToRad(140.0), 0.0, fk90, true), PositionerStatus::OUT_OF_LIMITS);
    EXPECT_EQ(ComputePositionerFk(d500, DegToRad(140.0), 0.0, fk90, false), PositionerStatus::OK);

    PositionerConfigPod custom = d500;
    custom.base_xyz_mm = {800.0, -200.0, 50.0}; custom.e1.origin_xyz_mm = {0.0, 0.0, 250.0};
    custom.e1.axis = {1.0, 0.0, 0.0}; custom.e2.axis = {0.0, 0.0, 1.0}; custom.faceplate_xyz_mm = {0.0, 0.0, 100.0};
    ASSERT_EQ(ComputePositionerFk(custom, 0.0, 0.0, fkc), PositionerStatus::OK);
    EXPECT_NEAR(fkc.faceplate_xyz_mm[2], 400.0, 1e-9);

    PositionerConfigPod pash = d500;
    pash.mode = PositionerChainMode::PASHKEVICH; pash.base_xyz_mm = {0.0, 0.0, 0.0};
    pash.pash_a1_mm = 1500.0; pash.pash_d1_mm = 100.0; pash.pash_alpha_rad = DegToRad(90.0);
    pash.pash_a2_mm = 40.0; pash.pash_d2_mm = 380.0;
    const PositionerConfigPod* cfgs[] = {&d500, &custom, &pash};
    for (const auto* cfg_ptr : cfgs) {
        PositionerJacobian6x2 J_ana{};
        ASSERT_EQ(ComputePositionerJacobian(*cfg_ptr, 0.35, -0.65, J_ana), PositionerStatus::OK);
        const auto J_fd = FiniteDiffJacobian(*cfg_ptr, 0.35, -0.65);
        for (size_t k = 0; k < 12; ++k) EXPECT_NEAR(J_ana[k], J_fd[k], (k < 6) ? 1e-5 : 1e-8);
    }
}

TEST(PositionerKinUnit, GravityAnalyticalBoundedGeodesicDlsConeLimitsAndPiDls) {
    PositionerConfigPod d500 = MakeDefaultD500PositionerConfig();
    Eigen::Matrix4d mount = Eigen::Matrix4d::Identity();
    mount.block<3, 3>(0, 0) = Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    mount(0, 3) = 50.0; d500.workpiece_mount = EigenToFk(mount);

    const Eigen::Vector3d n_wp = Eigen::Vector3d(0.5, -0.5, std::sqrt(0.5)).normalized();
    PositionerGravitySolutionsPod sols{};
    ASSERT_EQ(SolvePositionerGravityAnalytical(d500, {n_wp.x(), n_wp.y(), n_wp.z()}, {0.0, 0.0, -1.0}, sols), PositionerStatus::OK);
    ASSERT_GE(sols.valid_in_limits_count, 2u);

    PositionerIkConfigPod ik_cfg{}; ik_cfg.e1_max_vel_rad_s = 0.5; ik_cfg.e2_max_vel_rad_s = 1.0;
    PositionerIkSolutionPod best{}, step{}, dls{}, tight_sol{}, cone_sol{};
    ASSERT_EQ(SolvePositionerGravityBest(d500, {n_wp.x(), n_wp.y(), n_wp.z()}, 0.4, -0.4, ik_cfg, best), PositionerStatus::OK);
    EXPECT_TRUE(best.converged && best.within_limits && best.residual_rad < 1e-9);
    ASSERT_EQ(SolveConstrainedPositionerStep(d500, {n_wp.x(), n_wp.y(), n_wp.z()}, 0.0, 0.0, 0.01, ik_cfg, step), PositionerStatus::OK);
    EXPECT_LE(std::abs(step.e1_rad), 0.5 * 0.01 + 1e-12);
    EXPECT_EQ(SolveConstrainedPositionerStep(d500, {n_wp.x(), n_wp.y(), n_wp.z()}, DegToRad(140.0), 0.0, 0.01, ik_cfg, step), PositionerStatus::OUT_OF_LIMITS);

    const PositionerConfigPod d500_id = MakeDefaultD500PositionerConfig();
    ASSERT_EQ(SolvePositionerGravityBest(d500_id, {0.0, 0.0, 1.0}, 0.0, 1.15, ik_cfg, best), PositionerStatus::OK);
    EXPECT_NEAR(best.e2_rad, 1.15, 1e-12);
    PositionerConfigPod wide = d500_id; wide.e1.q_min_rad = wide.e2.q_min_rad = -10.0; wide.e1.q_max_rad = wide.e2.q_max_rad = 10.0;
    ASSERT_EQ(SolvePositionerGravityBest(wide, {n_wp.x(), n_wp.y(), n_wp.z()}, 6.1, -6.1, ik_cfg, best), PositionerStatus::OK);
    EXPECT_TRUE(best.converged && std::hypot(best.e1_rad - 6.1, best.e2_rad + 6.1) < 3.5);

    PositionerConfigPod tight = d500_id;
    tight.e1.q_min_rad = DegToRad(-20.0); tight.e1.q_max_rad = DegToRad(20.0);
    tight.e2.q_min_rad = DegToRad(-10.0); tight.e2.q_max_rad = DegToRad(10.0);
    const std::array<double, 3> n45{std::sin(DegToRad(45.0)), 0.0, std::cos(DegToRad(45.0))};
    EXPECT_EQ(SolvePositionerGravityBest(tight, n45, 0.0, 0.0, ik_cfg, tight_sol), PositionerStatus::OUT_OF_LIMITS);
    EXPECT_FALSE(tight_sol.converged);
    EXPECT_NEAR(tight_sol.e1_rad, DegToRad(20.0), 1e-4);  // +20 deg around -Y tilts +X/+Z toward +Z to residual 25 deg
    EXPECT_NEAR(tight_sol.residual_rad, DegToRad(25.0), 1e-4);

    PositionerConfigPod cone = d500_id;
    cone.mode = PositionerChainMode::PASHKEVICH; cone.pash_alpha_rad = DegToRad(30.0);
    EXPECT_EQ(SolvePositionerGravityBest(cone, {1.0, 0.0, 0.0}, 0.7, 0.0, ik_cfg, cone_sol), PositionerStatus::NOT_CONVERGED);
    EXPECT_FALSE(cone_sol.converged);
    EXPECT_NEAR(cone_sol.e1_rad, 0.7, 1e-9);
    EXPECT_NEAR(cone_sol.residual_rad, DegToRad(60.0), 1e-4);

    PositionerFkResultPod target_pi{};
    ASSERT_EQ(ComputePositionerFk(d500_id, 0.0, PI, target_pi), PositionerStatus::OK);
    ASSERT_EQ(SolvePositionerOrientationDls(d500_id, target_pi.world_to_faceplate, 0.0, 0.0, ik_cfg, dls), PositionerStatus::OK);
    EXPECT_TRUE(dls.converged && dls.residual_rad < 1e-5);
}

TEST(PositionerKinUnit, ClosedLoopRtcpAndSe3OrthogonalityGuards) {
    const auto pkg_path = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "robot_package_8axis_valid.yaml";
    robotcore::config::RobotPackage pkg;
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(pkg_path.u8string(), pkg).ok);
    const PositionerConfigPod d500 = MakeDefaultD500PositionerConfig();
    Eigen::Matrix4d T_world_rb = Eigen::Matrix4d::Identity(), wp_pose_eig = Eigen::Matrix4d::Identity();
    T_world_rb(0, 3) = 100.0; T_world_rb(1, 3) = -50.0;
    wp_pose_eig.block<3, 3>(0, 0) = Eigen::AngleAxisd(PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
    wp_pose_eig(0, 3) = -200.0; wp_pose_eig(1, 3) = 60.0; wp_pose_eig(2, 3) = 80.0;
    const FkTransform world_rb = EigenToFk(T_world_rb), wp_pose = EigenToFk(wp_pose_eig);

    FkTransform bad_refl = wp_pose, bad_bot = wp_pose, huge = wp_pose, out_tf{};
    bad_refl[0] = -bad_refl[0]; bad_bot[15] = 2.0; huge[3] = 1e308;
    PositionerConfigPod huge_cfg = d500; huge_cfg.base_xyz_mm[0] = 1e308;
    EXPECT_EQ(TransformWorkpiecePoseToRobotBase(d500, world_rb, bad_refl, 0.0, 0.0, out_tf), PositionerStatus::INVALID_INPUT);
    EXPECT_EQ(TransformRobotBasePoseToWorkpiece(d500, bad_bot, wp_pose, 0.0, 0.0, out_tf), PositionerStatus::INVALID_INPUT);
    EXPECT_EQ(TransformWorkpiecePoseToRobotBase(huge_cfg, world_rb, huge, 0.0, 0.0, out_tf), PositionerStatus::INVALID_INPUT);

    for (double deg : {-25.0, 0.0, 25.0}) {
        const double e1 = DegToRad(deg * 0.5), e2 = DegToRad(deg);
        FkTransform rb_pose{}, wp_back{}, arm_tcp{}, tcp_in_wp{};
        ASSERT_EQ(TransformWorkpiecePoseToRobotBase(d500, world_rb, wp_pose, e1, e2, rb_pose), PositionerStatus::OK);
        ASSERT_EQ(TransformRobotBasePoseToWorkpiece(d500, world_rb, rb_pose, e1, e2, wp_back), PositionerStatus::OK);
        for (size_t k = 0; k < 16; ++k) EXPECT_NEAR(wp_back[k], wp_pose[k], 1e-9);
        WeldingPieperIkResult wik{};
        ASSERT_EQ(SolveWeldingPieperIk6(pkg.kinematics, rb_pose, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad,
                                        {PI, 0.3, -0.2, 0.0, 0.5, 0.0}, wik), PieperIkStatus::OK);
        ASSERT_TRUE(ComputeForwardKinematics(pkg.kinematics, wik.solution.q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, arm_tcp));
        ASSERT_EQ(TransformRobotBasePoseToWorkpiece(d500, world_rb, arm_tcp, e1, e2, tcp_in_wp), PositionerStatus::OK);
        EXPECT_NEAR(tcp_in_wp[3], wp_pose[3], 1e-5);
        EXPECT_NEAR(tcp_in_wp[11], wp_pose[11], 1e-5);
    }
}

TEST(PositionerKinProperty, FiveHundredRandomNormalsAndPosesMaintainSe3AndGravityInvariants) {
    const PositionerConfigPod d500 = MakeDefaultD500PositionerConfig();
    uint32_t seed = 0xB1402u;
    auto rand_s = [&]() { seed = 1664525u * seed + 1013904223u; return (static_cast<double>(seed) / UINT32_MAX) * 2.0 - 1.0; };
    const PositionerIkConfigPod ik_cfg{};
    for (int i = 0; i < 500; ++i) {
        Eigen::Vector3d n(rand_s(), rand_s(), std::abs(rand_s()) + 0.15); n.normalize();
        PositionerIkSolutionPod sol{}; PositionerFkResultPod fk{};
        ASSERT_EQ(SolvePositionerGravityBest(d500, {n.x(), n.y(), n.z()}, 0.0, 0.0, ik_cfg, sol), PositionerStatus::OK);
        ASSERT_EQ(ComputePositionerFk(d500, sol.e1_rad, sol.e2_rad, fk), PositionerStatus::OK);
        const Eigen::Matrix3d R = FkToEigen(fk.world_to_workpiece).block<3, 3>(0, 0);
        EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
        EXPECT_NEAR((R * n).z(), 1.0, 1e-7);
    }
}

TEST(PositionerKinFuzz, TenThousandAdversarialConfigsAndInputsFailClosedNoCrash) {
    uint64_t s = 0xCAFEBABEB1402ULL;
    auto next = [&]() { s ^= s >> 12; s ^= s << 25; s ^= s >> 27; return s * 2685821657736338717ULL; };
    const PositionerConfigPod base = MakeDefaultD500PositionerConfig();
    const FkTransform id{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    for (int i = 0; i < 10000; ++i) {
        PositionerConfigPod cfg = base; PositionerIkConfigPod ik_cfg{};
        double e1 = 0.1, e2 = -0.2; std::array<double, 3> n{0.2, -0.3, 0.9};
        if ((next() & 3ULL) == 0ULL) { const uint64_t b = next(); std::memcpy(&e1, &b, 8); }
        if ((next() & 3ULL) == 0ULL) { const uint64_t b = next(); std::memcpy(&n[0], &b, 8); }
        if ((next() & 7ULL) == 0ULL) cfg.e1.axis = {0.0, 0.0, 0.0};
        if ((next() & 7ULL) == 0ULL) cfg.workpiece_mount[0] = 5.0;
        if ((next() & 15ULL) == 0ULL) ik_cfg.convergence_tol_rad = std::numeric_limits<double>::infinity();
        PositionerFkResultPod fk{}; PositionerJacobian6x2 jac{};
        PositionerIkSolutionPod sol{}, dls{}, stp{}; FkTransform tf{};
        if (ComputePositionerFk(cfg, e1, e2, fk) == PositionerStatus::OK) EXPECT_TRUE(std::isfinite(fk.faceplate_xyz_mm[0]));
        if (ComputePositionerJacobian(cfg, e1, e2, jac) == PositionerStatus::OK) EXPECT_TRUE(std::isfinite(jac[0]));
        if (SolvePositionerGravityBest(cfg, n, e1, e2, ik_cfg, sol) == PositionerStatus::OK)
            EXPECT_TRUE(std::isfinite(sol.e1_rad) && sol.within_limits && sol.converged);
        EXPECT_LE(static_cast<uint8_t>(SolvePositionerOrientationDls(cfg, id, e1, e2, ik_cfg, dls)), 4u);
        EXPECT_LE(static_cast<uint8_t>(SolveConstrainedPositionerStep(cfg, n, e1, e2, 0.01, ik_cfg, stp)), 4u);
        if (TransformWorkpiecePoseToRobotBase(cfg, id, id, e1, e2, tf) == PositionerStatus::OK) EXPECT_TRUE(std::isfinite(tf[3]));
        if (TransformRobotBasePoseToWorkpiece(cfg, id, id, e1, e2, tf) == PositionerStatus::OK) EXPECT_TRUE(std::isfinite(tf[3]));
    }
}

TEST(PositionerKinTiming, FkJacobianAndGravityBestUnder10UsP99) {
    const PositionerConfigPod d500 = MakeDefaultD500PositionerConfig();
    const PositionerIkConfigPod ik_cfg{};
    std::vector<int64_t> ns; ns.reserve(50000); uint32_t ok_cnt = 0;
    for (int i = 0; i < 50000; ++i) {
        const double a = static_cast<double>(i & 63) * 0.01;
        const std::array<double, 3> n{0.3 * std::cos(a), 0.3 * std::sin(a), 0.9539392014169457};
        PositionerIkSolutionPod sol{}; PositionerFkResultPod fk{}; PositionerJacobian6x2 jac{};
        const auto t0 = std::chrono::steady_clock::now();
        const auto st1 = SolvePositionerGravityBest(d500, n, 0.1, -0.1, ik_cfg, sol);
        const auto st2 = ComputePositionerFk(d500, sol.e1_rad, sol.e2_rad, fk);
        const auto st3 = ComputePositionerJacobian(d500, sol.e1_rad, sol.e2_rad, jac);
        const auto t1 = std::chrono::steady_clock::now();
        if (st1 == PositionerStatus::OK && st2 == PositionerStatus::OK && st3 == PositionerStatus::OK) ++ok_cnt;
        ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    ASSERT_EQ(ok_cnt, 50000u);
    std::sort(ns.begin(), ns.end());
    std::cout << "POS_KIN_COMBINED_NS p50=" << ns[25000] << " p99=" << ns[49500] << " max=" << ns.back() << std::endl;
    EXPECT_LT(ns[49500], 10000);
}
