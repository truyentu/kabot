#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/kinematics/NumericalIk6.hpp"
#include "robotcore/kinematics/UrdfForwardKinematics.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {
using namespace robotcore::kinematics;
using namespace robotcore::config;

static_assert(sizeof(robotcore::safety::SafetyConfig) == 792, "SafetyConfig ABI size must stay 792 bytes");

struct SpecJoint {
    const char* name;
    double a, alpha_deg, d, theta_off_deg, sign, qmin_deg, qmax_deg;
    std::array<double, 3> urdf_xyz, urdf_rpy_deg, urdf_axis;
};

struct RobotFamilySpec {
    const char* name;
    const char* wrist;
    const char* solver;
    IKSolverType expected_solver;
    std::array<double, 6> home_deg;
    std::array<double, 3> tcp_xyz, tcp_rpy_deg, flange_xyz, flange_rpy_deg;
    std::array<SpecJoint, 6> joints;
    bool explicit_world_urdf;
};

std::string WriteTempYaml(const std::string& filename, const std::string& body) {
    const auto dir = std::filesystem::temp_directory_path() / "b16_u1_urdf_verify";
    std::filesystem::create_directories(dir);
    const auto path = dir / filename;
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out << body;
    return path.u8string();
}

std::string BuildRobotYaml(const RobotFamilySpec& s, bool include_urdf, double j3_axis_scale = 1.0, int max_urdf_joints = 6) {
    UrdfChain6Pod canonical{};
    RobotKinConfig tmp{};
    tmp.num_joints = 6; tmp.dh_table.num_joints = 6; tmp.dh_table.convention = DHConvention::STANDARD_DH;
    tmp.joints.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        const auto& j = s.joints[i];
        tmp.dh_table.params[i] = {j.a, DegToRad(j.alpha_deg), j.d, DegToRad(j.theta_off_deg),
                                  j.sign, DegToRad(j.qmin_deg), DegToRad(j.qmax_deg)};
        tmp.joints[i].is_revolute = true; tmp.joints[i].dh = tmp.dh_table.params[i];
    }
    if (!s.explicit_world_urdf && include_urdf) (void)BuildCanonicalUrdfFromStandardDh6(tmp, canonical);

    std::ostringstream os;
    os.precision(15);
    os << "name: \"" << s.name << "\"\nkinematics:\n  convention: standard_dh\n  ik_solver: " << s.solver
       << "\n  wrist_type: " << s.wrist << "\n  tcp_xyz_mm: [" << s.tcp_xyz[0] << ", " << s.tcp_xyz[1] << ", " << s.tcp_xyz[2]
       << "]\n  tcp_rpy_deg: [" << s.tcp_rpy_deg[0] << ", " << s.tcp_rpy_deg[1] << ", " << s.tcp_rpy_deg[2]
       << "]\n  home_position_deg: [" << s.home_deg[0] << ", " << s.home_deg[1] << ", " << s.home_deg[2] << ", "
       << s.home_deg[3] << ", " << s.home_deg[4] << ", " << s.home_deg[5] << "]\n";
    if (include_urdf) {
        const auto fx = s.explicit_world_urdf ? s.flange_xyz : canonical.flange_xyz_mm;
        const auto fr = s.explicit_world_urdf ? s.flange_rpy_deg
            : std::array<double, 3>{RadToDeg(canonical.flange_rpy_rad[0]), RadToDeg(canonical.flange_rpy_rad[1]), RadToDeg(canonical.flange_rpy_rad[2])};
        os << "  urdf:\n    flange_xyz_mm: [" << fx[0] << ", " << fx[1] << ", " << fx[2] << "]\n"
           << "    flange_rpy_deg: [" << fr[0] << ", " << fr[1] << ", " << fr[2] << "]\n"
           << "    pos_tol_mm: 0.01\n    ori_tol_rad: 0.0001\n";
    }
    os << "  joints:\n";
    for (std::size_t i = 0; i < 6; ++i) {
        const auto& j = s.joints[i];
        os << "    - name: " << j.name << "\n      revolute: true\n      dh: { a_mm: " << j.a << ", alpha_deg: " << j.alpha_deg
           << ", d_mm: " << j.d << ", theta_offset_deg: " << j.theta_off_deg << ", sign: " << j.sign << " }\n"
           << "      limits: { q_min_deg: " << j.qmin_deg << ", q_max_deg: " << j.qmax_deg
           << ", max_velocity_deg_s: 180, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000 }\n";
        if (include_urdf && static_cast<int>(i) < max_urdf_joints) {
            const auto uxyz = s.explicit_world_urdf ? j.urdf_xyz : canonical.joints[i].origin_xyz_mm;
            const auto urpy = s.explicit_world_urdf ? j.urdf_rpy_deg
                : std::array<double, 3>{RadToDeg(canonical.joints[i].origin_rpy_rad[0]),
                                        RadToDeg(canonical.joints[i].origin_rpy_rad[1]),
                                        RadToDeg(canonical.joints[i].origin_rpy_rad[2])};
            auto uax = s.explicit_world_urdf ? j.urdf_axis : canonical.joints[i].axis;
            if (i == 2) for (double& c : uax) c *= j3_axis_scale;
            os << "      urdf:\n        origin_xyz_mm: [" << uxyz[0] << ", " << uxyz[1] << ", " << uxyz[2] << "]\n"
               << "        origin_rpy_deg: [" << urpy[0] << ", " << urpy[1] << ", " << urpy[2] << "]\n"
               << "        axis: [" << uax[0] << ", " << uax[1] << ", " << uax[2] << "]\n";
        }
    }
    os << "safety:\n  strictness: hard_reject\n  check_velocity: true\n  check_acceleration: true\n"
       << "  check_cartesian: true\n  check_singularity: true\n  check_process: true\n  cycle_ns: 1000000\n"
       << "  stale_feedback_ns: 5000000\n  stale_command_ns: 2000000\n  workspace_x_min: -3000\n  workspace_x_max: 3000\n"
       << "  workspace_y_min: -3000\n  workspace_y_max: 3000\n  workspace_z_min: -1500\n  workspace_z_max: 3000\n"
       << "  sigma_min_threshold: 0.001\n  jacobian_linear_scale_mm: 1000\n  torch_angle_max_deg: 180\n"
       << "  travel_speed_max_mm_s: 2000\n  wire_feed_max_mm_min: 25000\n  work_normal: [0, 0, 1]\n";
    return os.str();
}

std::vector<RobotFamilySpec> SevenIndustrialRobots() {
    return {
        {"Yaskawa_MA2010", "spherical", "auto", IKSolverType::ANALYTICAL, {0, -15, -15, 0, -30, 0},
         {0, 0, 150}, {0, 15, 0}, {100, 0, 0}, {0, -90, 180}, {{
             {"J1", 150, -90, 505, 0, 1, -180, 180, {0, 0, 505}, {0, 0, 0}, {0, 0, 1}},
             {"J2", 760, 0, 0, -90, 1, -105, 155, {150, 0, 0}, {0, 0, 0}, {0, 1, 0}},
             {"J3", 200, -90, 0, 0, -1, -86, 160, {0, 0, 760}, {0, 0, 0}, {0, -1, 0}},
             {"J4", 0, 90, 1082, 0, -1, -150, 150, {0, 0, 200}, {0, 0, 0}, {-1, 0, 0}},
             {"J5", 0, -90, 0, 0, -1, -135, 90, {1082, 0, 0}, {0, 0, 0}, {0, -1, 0}},
             {"J6", 0, 0, 100, 0, -1, -210, 210, {0, 0, 0}, {0, 0, 0}, {-1, 0, 0}}}}, true},
        {"Yaskawa_GP12", "spherical", "auto", IKSolverType::ANALYTICAL, {0, -10, -20, 0, -25, 0},
         {0, 0, 120}, {0, 0, 0}, {100, 0, 0}, {0, -90, 180}, {{
             {"J1", 155, -90, 450, 0, 1, -170, 170, {0, 0, 450}, {0, 0, 0}, {0, 0, 1}},
             {"J2", 614, 0, 0, -90, 1, -90, 155, {155, 0, 0}, {0, 0, 0}, {0, 1, 0}},
             {"J3", 200, -90, 0, 0, -1, -85, 150, {0, 0, 614}, {0, 0, 0}, {0, -1, 0}},
             {"J4", 0, 90, 640, 0, -1, -200, 200, {640, 0, 200}, {0, 0, 0}, {-1, 0, 0}},
             {"J5", 0, -90, 0, 0, -1, -150, 150, {0, 0, 0}, {0, 0, 0}, {0, -1, 0}},
             {"J6", 0, 0, 100, 0, -1, -360, 360, {0, 0, 0}, {0, 0, 0}, {-1, 0, 0}}}}, true},
        {"KUKA_KR10_R1420", "spherical", "auto", IKSolverType::ANALYTICAL, {0, -45, 45, 0, 30, 0},
         {0, 0, 110}, {0, 10, 0}, {}, {}, {{
             {"A1", 25, -90, 400, 0, -1, -170, 170, {}, {}, {}}, {"A2", 560, 0, 0, -90, 1, -185, 65, {}, {}, {}},
             {"A3", 25, -90, 0, 0, 1, -137, 163, {}, {}, {}}, {"A4", 0, 90, 515, 0, -1, -185, 185, {}, {}, {}},
             {"A5", 0, -90, 0, 0, 1, -120, 120, {}, {}, {}}, {"A6", 0, 0, 90, 0, -1, -350, 350, {}, {}, {}}}}, false},
        {"KUKA_KR6_R900", "spherical", "auto", IKSolverType::ANALYTICAL, {0, -45, 45, 0, 25, 0},
         {0, 0, 95}, {0, 0, 0}, {}, {}, {{
             {"A1", 25, -90, 400, 0, 1, -170, 170, {}, {}, {}}, {"A2", 455, 0, 0, -90, 1, -190, 45, {}, {}, {}},
             {"A3", 35, 90, 0, 0, 1, -120, 156, {}, {}, {}}, {"A4", 0, -90, 420, 0, 1, -185, 185, {}, {}, {}},
             {"A5", 0, 90, 0, 0, 1, -120, 120, {}, {}, {}}, {"A6", 0, 0, 80, 0, 1, -350, 350, {}, {}, {}}}}, false},
        {"UR5e_Cobot", "offset", "auto", IKSolverType::NUMERICAL, {0, -75, 85, -100, -90, 0},
         {0, 0, 120}, {0, 0, 0}, {}, {}, {{
             {"J1", 0, 90, 162.5, 0, 1, -360, 360, {}, {}, {}}, {"J2", -425, 0, 0, 0, 1, -360, 360, {}, {}, {}},
             {"J3", -392.2, 0, 0, 0, 1, -360, 360, {}, {}, {}}, {"J4", 0, 90, 133.3, 0, 1, -360, 360, {}, {}, {}},
             {"J5", 0, -90, 99.7, 0, 1, -360, 360, {}, {}, {}}, {"J6", 0, 0, 99.6, 0, 1, -360, 360, {}, {}, {}}}}, false},
        {"UR10e_Cobot", "offset", "auto", IKSolverType::NUMERICAL, {0, -80, 90, -100, -90, 0},
         {0, 0, 140}, {0, 12, 0}, {}, {}, {{
             {"J1", 0, 90, 180.7, 0, 1, -360, 360, {}, {}, {}}, {"J2", -612.7, 0, 0, 0, 1, -360, 360, {}, {}, {}},
             {"J3", -571.55, 0, 0, 0, 1, -360, 360, {}, {}, {}}, {"J4", 0, 90, 174.15, 0, 1, -360, 360, {}, {}, {}},
             {"J5", 0, -90, 119.85, 0, 1, -360, 360, {}, {}, {}}, {"J6", 0, 0, 116.55, 0, 1, -360, 360, {}, {}, {}}}}, false},
        {"Generic_6Axis_R800", "spherical", "auto", IKSolverType::ANALYTICAL, {0, -60, 60, 0, 30, 0},
         {0, 0, 80}, {0, 0, 0}, {}, {}, {{
             {"J1", 50, -90, 330, 0, 1, -180, 180, {}, {}, {}}, {"J2", 330, 0, 0, -90, 1, -180, 60, {}, {}, {}},
             {"J3", 40, 90, 0, 0, 1, -120, 150, {}, {}, {}}, {"J4", 0, -90, 320, 0, 1, -180, 180, {}, {}, {}},
             {"J5", 0, 90, 0, 0, 1, -120, 120, {}, {}, {}}, {"J6", 0, 0, 80, 0, 1, -360, 360, {}, {}, {}}}}, false}};
}
}  // namespace

TEST(UrdfFk7RobotR3Test, UnitValidationAndFailClosedAxisSignMismatch) {
    const auto specs = SevenIndustrialRobots();
    RobotPackage preserved{};
    preserved.kinematics.name = "sentinel_unchanged";

    const LoadStatus bad_sign = LoadRobotPackage(WriteTempYaml("ma2010_bad_sign.yaml", BuildRobotYaml(specs[0], true, -1.0)), preserved);
    EXPECT_FALSE(bad_sign.ok);
    EXPECT_EQ(bad_sign.error, LoadError::INVALID_VALUE);
    EXPECT_EQ(preserved.kinematics.name, "sentinel_unchanged");

    const LoadStatus non_unit = LoadRobotPackage(WriteTempYaml("ma2010_nonunit.yaml", BuildRobotYaml(specs[0], true, 2.0)), preserved);
    EXPECT_FALSE(non_unit.ok);
    EXPECT_EQ(non_unit.error, LoadError::INVALID_VALUE);

    const LoadStatus partial = LoadRobotPackage(WriteTempYaml("ma2010_partial.yaml", BuildRobotYaml(specs[0], true, 1.0, 3)), preserved);
    EXPECT_FALSE(partial.ok);
    EXPECT_EQ(partial.error, LoadError::MISSING_FIELD);
    EXPECT_EQ(preserved.kinematics.name, "sentinel_unchanged");

    RobotPackage no_urdf{};
    ASSERT_TRUE(LoadRobotPackage(WriteTempYaml("ma2010_nourdf.yaml", BuildRobotYaml(specs[0], false)), no_urdf).ok);
    EXPECT_FALSE(no_urdf.urdf.configured);

    UrdfChain6Pod invalid_chain{};
    FkTransform tf{}; GeometricJacobian jac{};
    EXPECT_FALSE(IsValidUrdfChain6(invalid_chain));
    EXPECT_FALSE(ComputeUrdfForwardKinematics6(invalid_chain, {}, {0, 0, 0}, {0, 0, 0}, tf));
    EXPECT_FALSE(ComputeUrdfGeometricJacobian6(invalid_chain, {}, {0, 0, 0}, {0, 0, 0}, jac));
}

TEST(UrdfFk7RobotR3Test, PropertySevenIndustrialRobotsDhVsUrdfSub001MmAndIkRoundtrip) {
    const auto specs = SevenIndustrialRobots();
    ASSERT_EQ(specs.size(), 7u);
    for (const auto& s : specs) {
        RobotPackage pkg{};
        const LoadStatus st = LoadRobotPackage(WriteTempYaml(std::string(s.name) + ".yaml", BuildRobotYaml(s, true)), pkg);
        ASSERT_TRUE(st.ok) << s.name << ": " << st.message;
        ASSERT_TRUE(pkg.urdf.configured) << s.name;
        EXPECT_EQ(SelectEffectiveIkSolver(pkg.kinematics), s.expected_solver) << s.name;

        UrdfDhParityReportPod rep{};
        ASSERT_TRUE(VerifyDhAgainstUrdf6(pkg.kinematics, pkg.urdf, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, rep)) << s.name;
        EXPECT_TRUE(rep.valid);
        EXPECT_GE(rep.samples_checked, 34u);
        EXPECT_LT(rep.max_pos_err_mm, 0.01) << s.name;
        EXPECT_LT(rep.max_ori_err_rad, 1.0e-4) << s.name;

        std::array<double, 6> q_test{};
        for (std::size_t j = 0; j < 6; ++j) q_test[j] = DegToRad(s.home_deg[j]) + 0.12 * ((j % 2 == 0) ? 1.0 : -1.0);
        GeometricJacobian jac_dh{}, jac_urdf{};
        ASSERT_TRUE(ComputeGeometricJacobian(pkg.kinematics, q_test, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac_dh));
        ASSERT_TRUE(ComputeUrdfGeometricJacobian6(pkg.urdf, q_test, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac_urdf));
        for (std::size_t idx = 0; idx < 36; ++idx) EXPECT_NEAR(jac_urdf[idx], jac_dh[idx], 1.0e-7) << s.name;

        FkTransform target_urdf{}, check_urdf{};
        ASSERT_TRUE(ComputeUrdfForwardKinematics6(pkg.urdf, q_test, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, target_urdf));
        PieperIkSolutionSet sols{};
        IKSolverType used = IKSolverType::AUTO;
        ASSERT_EQ(SolveRobotIk6(pkg.kinematics, target_urdf, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, sols, &q_test, &used),
                  PieperIkStatus::OK) << s.name;
        EXPECT_EQ(used, s.expected_solver);
        ASSERT_GT(sols.count, 0u);
        ASSERT_TRUE(ComputeUrdfForwardKinematics6(pkg.urdf, sols.solutions[0].q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, check_urdf));
        EXPECT_LT(std::hypot(check_urdf[3] - target_urdf[3], std::hypot(check_urdf[7] - target_urdf[7], check_urdf[11] - target_urdf[11])), 0.01);
    }
}

TEST(UrdfFk7RobotR3Test, Fuzz10kRandomInputsZeroCrashNoThrow) {
    const auto specs = SevenIndustrialRobots();
    RobotPackage pkg{};
    ASSERT_TRUE(LoadRobotPackage(WriteTempYaml("ma2010_fuzz.yaml", BuildRobotYaml(specs[0], true)), pkg).ok);
    std::mt19937_64 rng(0xB1601F022ULL);
    std::uniform_real_distribution<double> uni(-10.0, 10.0);
    const double specials[] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity(), 1.0e308};
    for (int iter = 0; iter < 10000; ++iter) {
        UrdfChain6Pod c = pkg.urdf;
        std::array<double, 6> q{};
        for (std::size_t j = 0; j < 6; ++j) q[j] = uni(rng);
        if (iter % 5 == 0) q[static_cast<std::size_t>(iter % 6)] = specials[iter % 4];
        if (iter % 7 == 0) c.joints[static_cast<std::size_t>(iter % 6)].axis = {0.0, 0.0, 0.0};
        if (iter % 11 == 0) c.flange_xyz_mm[0] = specials[(iter / 11) % 4];
        FkTransform tf{99.0}; GeometricJacobian jac{99.0};
        if (ComputeUrdfForwardKinematics6(c, q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, tf)) {
            for (double v : tf) ASSERT_TRUE(std::isfinite(v));
        } else { EXPECT_DOUBLE_EQ(tf[0], 99.0); }
        if (ComputeUrdfGeometricJacobian6(c, q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac)) {
            for (double v : jac) ASSERT_TRUE(std::isfinite(v));
        } else { EXPECT_DOUBLE_EQ(jac[0], 99.0); }
    }
}

TEST(UrdfFk7RobotR3Test, TimingUrdfFkAndJacobianUnder15UsP99) {
    const auto specs = SevenIndustrialRobots();
    RobotPackage pkg{};
    ASSERT_TRUE(LoadRobotPackage(WriteTempYaml("ma2010_bench.yaml", BuildRobotYaml(specs[0], true)), pkg).ok);
    constexpr std::size_t kSamples = 5000;
    std::vector<uint64_t> ns_samples(kSamples, 0ULL);
    FkTransform tf{}; GeometricJacobian jac{};
    for (std::size_t i = 0; i < kSamples; ++i) {
        const double s = 0.0002 * static_cast<double>(i);
        const std::array<double, 6> q{0.2 + s, -0.4 + 0.5 * s, -0.3 - 0.3 * s, 0.1 + s, -0.5, 0.3 - s};
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = ComputeUrdfForwardKinematics6(pkg.urdf, q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, tf) &&
                        ComputeUrdfGeometricJacobian6(pkg.urdf, q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_TRUE(ok);
        ns_samples[i] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    std::sort(ns_samples.begin(), ns_samples.end());
    const double p50_us = static_cast<double>(ns_samples[kSamples / 2]) * 1.0e-3;
    const double p99_us = static_cast<double>(ns_samples[(kSamples * 99) / 100]) * 1.0e-3;
    std::cout << "[U1_URDF_TIMING] p50_us=" << p50_us << " p99_us=" << p99_us << "\n";
    EXPECT_LT(p99_us, 15.0);
}
