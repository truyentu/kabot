#include "robotcontroller/planning/AdvancedCalibrationSolvers.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <gtest/gtest.h>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcontroller::planning;
using robotcore::kinematics::FkTransform;
constexpr double kPi = 3.14159265358979323846;

FkTransform MakeSe3(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]);
    const double cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
    const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp,     cp * sr,                cp * cr,                xyz[2],
            0.0,     0.0,                    0.0,                    1.0};
}
FkTransform Mul4(const FkTransform& a, const FkTransform& b) {
    FkTransform c{};
    for (int r = 0; r < 4; ++r)
        for (int col = 0; col < 4; ++col)
            for (int k = 0; k < 4; ++k) c[4 * r + col] += a[4 * r + k] * b[4 * k + col];
    return c;
}
FkTransform Inv4(const FkTransform& t) {
    return {t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]),
            t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]),
            t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0, 0, 0, 1};
}
std::array<double, 3> Xform(const FkTransform& t, const std::array<double, 3>& p) {
    return {t[0] * p[0] + t[1] * p[1] + t[2] * p[2] + t[3],
            t[4] * p[0] + t[5] * p[1] + t[6] * p[2] + t[7],
            t[8] * p[0] + t[9] * p[1] + t[10] * p[2] + t[11]};
}
double RotErrDeg(const FkTransform& a, const FkTransform& b) {
    const FkTransform m = Mul4(Inv4(a), b);
    const double s = 0.5 * std::hypot(m[9] - m[6], std::hypot(m[2] - m[8], m[4] - m[1]));
    return std::atan2(s, std::clamp(0.5 * (m[0] + m[5] + m[10] - 1.0), -1.0, 1.0)) * (180.0 / kPi);
}
std::filesystem::path UniqueDir(const char* tag) {
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    auto p = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / (std::string(tag) + "_" + std::to_string(ticks));
    std::filesystem::create_directories(p);
    return p;
}
}  // namespace

TEST(AdvancedCalibrationSolversTest, UnitTcpAbcBaseIndirectHandEyeAndLegacyParity) {
    robotcore::config::RobotPackage pkg{};
    const auto ls = robotcore::config::LoadRobotPackage(
        std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg);
    ASSERT_TRUE(ls.ok) << ls.message;
    const auto orig_safety_xyz = pkg.safety.tcp_xyz_mm;

    const std::array<double, 3> tcp_xyz{35.0, -12.5, 180.0}, tcp_rpy{0.32, -0.45, 1.10};
    const std::array<double, 6> q_ref{0.10, -0.75, 0.85, 0.15, 0.65, -0.25};
    FkTransform t_bt1{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_ref, tcp_xyz, tcp_rpy, t_bt1));
    const std::array<double, 3> p_pin{t_bt1[3], t_bt1[7], t_bt1[11]};

    auto make_abc_pose = [&](const std::array<double, 3>& pin_in_tool, const std::array<double, 3>& delta_rpy) {
        FkTransform r_wt = Mul4({t_bt1[0], t_bt1[1], t_bt1[2], 0, t_bt1[4], t_bt1[5], t_bt1[6], 0,
                                 t_bt1[8], t_bt1[9], t_bt1[10], 0, 0, 0, 0, 1}, MakeSe3({0, 0, 0}, delta_rpy));
        const auto off = Xform(r_wt, pin_in_tool);
        r_wt[3] = p_pin[0] - off[0]; r_wt[7] = p_pin[1] - off[1]; r_wt[11] = p_pin[2] - off[2];
        robotcore::kinematics::PieperIkSolutionSet sols{};
        EXPECT_EQ(robotcore::kinematics::SolveRobotIk6(pkg.kinematics, r_wt, tcp_xyz, tcp_rpy, sols, &q_ref),
                  robotcore::kinematics::PieperIkStatus::OK);
        EXPECT_GT(sols.count, 0u);
        return sols.solutions[0].q;
    };
    const auto q_negx = make_abc_pose({-45.0, 0.0, 0.0}, {0.0, -0.12, 0.18});
    const auto q_negy = make_abc_pose({-15.0, -42.0, 0.0}, {-0.15, 0.08, -0.20});

    TcpOrientationAbcResult abc{};
    ASSERT_EQ(SolveTcpOrientationAbc2Point(pkg, tcp_xyz, q_ref, q_negx, q_negy, abc), CalibrationStatus::OK);
    EXPECT_EQ(abc.preserved_tcp_xyz_mm, tcp_xyz);
    EXPECT_EQ(pkg.safety.tcp_xyz_mm, orig_safety_xyz);
    EXPECT_LE(abc.roundtrip_frobenius, 1.0e-12);
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(abc.tcp_rpy_rad[i], tcp_rpy[i], 1.0e-9);

    // Read-only legacy KSS §5.10.2.4 formula parity check.
    FkTransform tf1{}, tf2{}, tf3{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_ref, {0, 0, 0}, {0, 0, 0}, tf1));
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_negx, {0, 0, 0}, {0, 0, 0}, tf2));
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_negy, {0, 0, 0}, {0, 0, 0}, tf3));
    const auto pin_f2 = Xform(Inv4(tf2), Xform(tf1, tcp_xyz));
    const auto pin_f3 = Xform(Inv4(tf3), Xform(tf1, tcp_xyz));
    std::array<double, 3> vx{tcp_xyz[0] - pin_f2[0], tcp_xyz[1] - pin_f2[1], tcp_xyz[2] - pin_f2[2]};
    std::array<double, 3> vy{tcp_xyz[0] - pin_f3[0], tcp_xyz[1] - pin_f3[1], tcp_xyz[2] - pin_f3[2]};
    const double dx = std::hypot(vx[0], std::hypot(vx[1], vx[2]));
    const std::array<double, 3> ux{vx[0] / dx, vx[1] / dx, vx[2] / dx};
    const std::array<double, 3> cz{ux[1] * vy[2] - ux[2] * vy[1], ux[2] * vy[0] - ux[0] * vy[2], ux[0] * vy[1] - ux[1] * vy[0]};
    const double dz = std::hypot(cz[0], std::hypot(cz[1], cz[2]));
    const std::array<double, 3> uz{cz[0] / dz, cz[1] / dz, cz[2] / dz};
    const std::array<double, 3> uy{uz[1] * ux[2] - uz[2] * ux[1], uz[2] * ux[0] - uz[0] * ux[2], uz[0] * ux[1] - uz[1] * ux[0]};
    const std::array<double, 9> r_leg{ux[0], uy[0], uz[0], ux[1], uy[1], uz[1], ux[2], uy[2], uz[2]};
    for (int i = 0; i < 9; ++i) EXPECT_NEAR(abc.r_flange_tcp[i], r_leg[i], 1.0e-12);

    const auto q_short = make_abc_pose({-3.0, 0.0, 0.0}, {0.0, 0.0, 0.1});
    const auto q_col = make_abc_pose({-40.0, -2.0, 0.0}, {0.0, 0.0, -0.1});
    EXPECT_EQ(SolveTcpOrientationAbc2Point(pkg, tcp_xyz, q_ref, q_short, q_negy, abc), CalibrationStatus::DEGENERATE_POSES);
    EXPECT_EQ(SolveTcpOrientationAbc2Point(pkg, tcp_xyz, q_ref, q_negx, q_col, abc), CalibrationStatus::DEGENERATE_POSES);

    // 4-point coplanar & 5-point 3D Base Indirect Kabsch.
    const FkTransform t_bw_true = MakeSe3({620.0, -180.0, 240.0}, {0.18, -0.22, 0.65});
    const std::vector<std::array<double, 3>> cad4{{0, 0, 0}, {220, 0, 0}, {0, 160, 0}, {220, 160, 0}};
    std::vector<std::array<double, 3>> tcp4;
    for (const auto& c : cad4) tcp4.push_back(Xform(t_bw_true, c));
    BaseIndirectResult base_res{};
    ASSERT_EQ(SolveBaseIndirectKabsch("fixture_a", cad4, tcp4, base_res), CalibrationStatus::OK);
    EXPECT_LT(base_res.max_error_mm, 1.0e-9);
    for (int i = 0; i < 16; ++i) EXPECT_NEAR(base_res.frame.transform_parent_to_frame[i], t_bw_true[i], 1.0e-9);
    for (double gp : {0.5 * kPi, -0.5 * kPi, 0.5 * kPi - 8.0e-10, 0.5 * kPi - 1.0e-5, -0.5 * kPi + 8.0e-10}) {
        const FkTransform t_gl = MakeSe3({600.0, -150.0, 220.0}, {0.35, gp, 1.20});
        std::vector<std::array<double, 3>> tcp_gl; for (const auto& c : cad4) tcp_gl.push_back(Xform(t_gl, c));
        ASSERT_EQ(SolveBaseIndirectKabsch("fixture_gl", cad4, tcp_gl, base_res), CalibrationStatus::OK);
        EXPECT_LT(RotErrDeg(base_res.frame.transform_parent_to_frame, t_gl), 1.0e-7);
    }
    EXPECT_EQ(SolveBaseIndirectKabsch("fixture_a", {cad4[0], cad4[1], cad4[2]}, {tcp4[0], tcp4[1], tcp4[2]}, base_res), CalibrationStatus::INSUFFICIENT_POINTS);
    EXPECT_EQ(SolveBaseIndirectKabsch("base", cad4, tcp4, base_res), CalibrationStatus::INVALID_ARGUMENT);

    // Hand-Eye AX = XB from joints + SensorCalibRegistry append-only staging (0 deletions).
    const FkTransform x_true = MakeSe3({65.0, -25.0, 110.0}, {0.12, 0.38, -0.55});
    const FkTransform t_bt_stat = MakeSe3({780.0, 40.0, 120.0}, {-0.10, 0.15, 0.40});
    const std::vector<std::array<double, 6>> q_seq{
        {0.00, -0.70, 0.80, 0.00, 0.60, 0.00}, {0.25, -0.60, 0.75, 0.45, 0.35, -0.50},
        {-0.22, -0.82, 0.90, -0.40, 0.85, 0.55}, {0.15, -0.55, 0.65, -0.55, 0.45, 0.70},
        {-0.18, -0.68, 0.88, 0.60, 0.75, -0.65}, {0.08, -0.78, 0.70, 0.20, 0.95, 0.85}};
    std::vector<std::array<double, 16>> st_seq;
    for (const auto& qk : q_seq) {
        FkTransform t_bf{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, qk, {0, 0, 0}, {0, 0, 0}, t_bf));
        st_seq.push_back(Mul4(Inv4(x_true), Mul4(Inv4(t_bf), t_bt_stat)));
    }
    PersistedSensorCalib he{};
    ASSERT_EQ(SolveHandEyeAxXbFromJoints(pkg, "seam_laser_01", q_seq, st_seq, he), CalibrationStatus::OK);
    EXPECT_TRUE(he.calibrated);
    EXPECT_LT(he.rms_residual_mm, 1.0e-6);
    for (int i = 0; i < 16; ++i) EXPECT_NEAR(he.T_flange_sensor[i], x_true[i], 1.0e-6);

    const auto reg_dir = UniqueDir("u4_sensor_reg");
    SensorCalibRegistry reg(reg_dir);
    PersistedSensorCalib loaded{};
    EXPECT_EQ(reg.LoadLatest(loaded), CalibrationStatus::NOT_FOUND);
    ASSERT_EQ(reg.Save(he), CalibrationStatus::OK);
    EXPECT_EQ(reg.Revision(), 1ULL);
    he.sensor_id = "seam_laser_02";
    ASSERT_EQ(reg.Save(he), CalibrationStatus::OK);
    EXPECT_EQ(reg.Revision(), 2ULL);
    EXPECT_TRUE(std::filesystem::exists(reg_dir / "sensor_calib_rev_000001.json"));
    EXPECT_TRUE(std::filesystem::exists(reg_dir / "sensor_calib_rev_000002.json"));
    { std::ofstream stray(reg_dir / "sensor_calib_rev_000003.json.tmp"); stray << "{partial"; }
    ASSERT_EQ(reg.LoadLatest(loaded), CalibrationStatus::OK);
    EXPECT_EQ(loaded.sensor_id, "seam_laser_02");
    { std::ofstream uv(reg_dir / "sensor_calib_rev_000003.json"); uv << "{\"schema_version\":\"sensor-calib/0.2\"}"; }
    EXPECT_EQ(reg.LoadLatest(loaded), CalibrationStatus::UNSUPPORTED_VERSION);
    { std::ofstream pe(reg_dir / "sensor_calib_rev_000004.json"); pe << "{\"schema_version\":\"sensor-calib/0.1\",\"revision\":99}"; }
    EXPECT_EQ(reg.LoadLatest(loaded), CalibrationStatus::PARSE_ERROR);
}

TEST(AdvancedCalibrationSolversTest, PropertyNoisySe3AndMirrorReflectionRejection) {
    std::mt19937 rng(20261126u);
    std::uniform_real_distribution<double> n_mm(-0.12, 0.12), n_rad(-0.0012, 0.0012), ang(-0.6, 0.6);
    const std::vector<std::array<double, 3>> cad{{0, 0, 0}, {250, 0, 0}, {40, 180, 0}, {240, 190, 65}, {120, 90, -40}};
    for (int trial = 0; trial < 30; ++trial) {
        const FkTransform t_true = MakeSe3({500.0 + 5.0 * trial, -200.0 + 4.0 * trial, 150.0}, {ang(rng), ang(rng) * 0.5, ang(rng)});
        std::vector<std::array<double, 3>> tcp_noisy, tcp_reflected;
        for (const auto& c : cad) {
            auto p = Xform(t_true, c);
            tcp_noisy.push_back({p[0] + n_mm(rng), p[1] + n_mm(rng), p[2] + n_mm(rng)});
            tcp_reflected.push_back({-p[0], p[1], p[2]});
        }
        BaseIndirectResult res{};
        ASSERT_EQ(SolveBaseIndirectKabsch("wp_frame", cad, tcp_noisy, res), CalibrationStatus::OK);
        EXPECT_LT(res.rms_error_mm, 0.5);
        std::array<double, 16> inv{}; double id_err = 1.0;
        EXPECT_TRUE(robotcontroller::adapters::VerifyRigidTransformAndInverse(res.frame.transform_parent_to_frame, inv, id_err));
        EXPECT_EQ(SolveBaseIndirectKabsch("wp_frame", cad, tcp_reflected, res), CalibrationStatus::HIGH_RESIDUAL);

        const FkTransform x_true = MakeSe3({55.0, -30.0, 95.0}, {0.20, -0.35, 0.50});
        const FkTransform t_targ = MakeSe3({800.0, 20.0, 100.0}, {0.05, -0.10, 0.25});
        std::vector<std::array<double, 16>> bf_seq, st_seq, bf_trans_only, st_trans_only, bf_1ax, st_1ax;
        for (int k = 0; k < 6; ++k) {
            const FkTransform bf = MakeSe3({550.0 + 35.0 * k, -100.0 + 40.0 * (k % 3), 380.0 + 25.0 * (k % 2)},
                                           {0.45 * std::sin(1.1 * k), 0.40 * std::cos(0.9 * k), -0.5 + 0.35 * k});
            const FkTransform noise = MakeSe3({n_mm(rng), n_mm(rng), n_mm(rng)}, {n_rad(rng), n_rad(rng), n_rad(rng)});
            bf_seq.push_back(bf); st_seq.push_back(Mul4(Mul4(Inv4(x_true), Mul4(Inv4(bf), t_targ)), noise));
            const FkTransform bf_tr = MakeSe3({550.0 + 40.0 * k, -50.0 + 20.0 * k, 400.0}, {0.1, -0.2, 0.3});
            bf_trans_only.push_back(bf_tr); st_trans_only.push_back(Mul4(Inv4(x_true), Mul4(Inv4(bf_tr), t_targ)));
            const FkTransform bf_1 = MakeSe3({550.0 + 25.0 * k, -40.0 + 15.0 * (k % 2), 390.0 + 10.0 * k}, {0.0, 0.0, 0.28 * k});
            bf_1ax.push_back(bf_1); st_1ax.push_back(Mul4(Inv4(x_true), Mul4(Inv4(bf_1), t_targ)));
        }
        PersistedSensorCalib he{};
        ASSERT_EQ(SolveHandEyeAxXb("laser_01", bf_seq, st_seq, he), CalibrationStatus::OK);
        EXPECT_LT(std::hypot(he.T_flange_sensor[3] - x_true[3], std::hypot(he.T_flange_sensor[7] - x_true[7], he.T_flange_sensor[11] - x_true[11])), 0.6);
        EXPECT_LT(RotErrDeg(he.T_flange_sensor, x_true), 0.25);
        EXPECT_EQ(SolveHandEyeAxXb("laser_01", bf_trans_only, st_trans_only, he), CalibrationStatus::DEGENERATE_POSES);
        EXPECT_EQ(SolveHandEyeAxXb("laser_01", bf_1ax, st_1ax, he), CalibrationStatus::DEGENERATE_POSES);
    }
}

TEST(AdvancedCalibrationSolversTest, FuzzMalformedNonFiniteAndDegenerateInputs) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(
        std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);
    std::mt19937 rng(991177u);
    std::uniform_real_distribution<double> val(-500.0, 500.0);
    const double bad_vals[] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -1.0e305};
    for (int i = 0; i < 5000; ++i) {
        const double bad = bad_vals[i % 3];
        TcpOrientationAbcResult abc{};
        std::array<double, 6> q1{val(rng), 0, 0, 0, 0, 0}, q2 = q1;
        q1[static_cast<std::size_t>(i % 6)] = (i % 2 == 0) ? bad : q1[static_cast<std::size_t>(i % 6)];
        EXPECT_NE(SolveTcpOrientationAbc2Point(pkg, {10, 20, 30}, q1, q2, q2, abc), CalibrationStatus::OK);

        std::vector<std::array<double, 3>> c4(4, {10.0, 20.0, 30.0}), p4(4, {val(rng), val(rng), val(rng)});
        if (i % 4 == 0) p4[1][0] = bad;
        BaseIndirectResult br{};
        EXPECT_NE(SolveBaseIndirectKabsch((i % 5 == 0) ? "CON" : "f1", c4, p4, br), CalibrationStatus::OK);

        std::vector<std::array<double, 16>> m4(4, MakeSe3({10, 20, 30}, {0.1, 0.2, 0.3}));
        if (i % 3 == 0) { m4[2][0] = -m4[2][0]; m4[2][4] = -m4[2][4]; m4[2][8] = -m4[2][8]; }  // det(R) = -1 orthogonal reflection
        if (i % 3 == 1) m4[1][15] = 2.0;
        PersistedSensorCalib he{};
        EXPECT_NE(SolveHandEyeAxXb("s1", m4, m4, he), CalibrationStatus::OK);
    }
}

TEST(AdvancedCalibrationSolversTest, TimingSolverP99Under150Microseconds) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(
        std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);
    const FkTransform x_true = MakeSe3({65.0, -25.0, 110.0}, {0.12, 0.38, -0.55});
    const FkTransform t_targ = MakeSe3({780.0, 40.0, 120.0}, {-0.10, 0.15, 0.40});
    std::vector<std::array<double, 16>> bf_seq, st_seq;
    for (int k = 0; k < 6; ++k) {
        const FkTransform bf = MakeSe3({550.0 + 30.0 * k, -80.0 + 35.0 * (k % 3), 390.0 + 20.0 * (k % 2)},
                                       {0.4 * std::sin(1.2 * k), 0.35 * std::cos(0.8 * k), -0.4 + 0.3 * k});
        bf_seq.push_back(bf);
        st_seq.push_back(Mul4(Inv4(x_true), Mul4(Inv4(bf), t_targ)));
    }
    std::vector<double> us;
    us.reserve(1000);
    PersistedSensorCalib he{};
    for (int i = 0; i < 1000; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = SolveHandEyeAxXb("seam_laser_01", bf_seq, st_seq, he);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, CalibrationStatus::OK);
        us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us.begin(), us.end());
    EXPECT_LT(us[990], 150.0) << "p99_us=" << us[990];
}
