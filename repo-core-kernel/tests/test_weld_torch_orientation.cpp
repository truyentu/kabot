#include <gtest/gtest.h>
#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/WeldTorchOrientation.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcore::kinematics;
constexpr double kPi = 3.14159265358979323846, kDeg = kPi / 180.0;

RobotKinConfig MakeMA2010() {
    RobotKinConfig cfg;
    cfg.name = "ma2010";
    cfg.num_joints = 6;
    cfg.dh_table.convention = DHConvention::STANDARD_DH;
    cfg.dh_table.num_joints = 6;
    cfg.dh_table.params = {{
        {150.0, -90.0 * kDeg, 505.0, 0.0, +1.0, -3.1416, 3.1416},
        {760.0, 0.0, 0.0, -90.0 * kDeg, +1.0, -1.8326, 2.7052},
        {200.0, -90.0 * kDeg, 0.0, 0.0, -1.0, -1.5009, 2.7925},
        {0.0, 90.0 * kDeg, 1082.0, 0.0, -1.0, -2.6180, 2.6180},
        {0.0, -90.0 * kDeg, 0.0, 0.0, -1.0, -2.3562, 1.5708},
        {0.0, 0.0, 100.0, 0.0, -1.0, -3.6652, 3.6652},
    }};
    cfg.joints.resize(6);
    for (int i = 0; i < 6; ++i) { cfg.joints[i].is_revolute = true; cfg.joints[i].dh = cfg.dh_table.params[i]; }
    return cfg;
}

void ExpectRigidPose(const WeldTorchPosePod& p, double tol = 1e-11) {
    ASSERT_TRUE(p.valid);
    for (double v : p.pose_matrix) ASSERT_TRUE(std::isfinite(v));
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const double d = p.pose_matrix[i] * p.pose_matrix[j] + p.pose_matrix[4 + i] * p.pose_matrix[4 + j] +
                             p.pose_matrix[8 + i] * p.pose_matrix[8 + j];
            EXPECT_NEAR(d, (i == j) ? 1.0 : 0.0, tol);
        }
    }
    const auto& m = p.pose_matrix;
    const double det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) +
                       m[2] * (m[4] * m[9] - m[5] * m[8]);
    EXPECT_NEAR(det, 1.0, tol);
    EXPECT_DOUBLE_EQ(m[12], 0.0); EXPECT_DOUBLE_EQ(m[13], 0.0); EXPECT_DOUBLE_EQ(m[14], 0.0); EXPECT_DOUBLE_EQ(m[15], 1.0);
    FkTransform fq{};
    ASSERT_TRUE(PoseToFkTransform(p.tcp_xyz_mm[0], p.tcp_xyz_mm[1], p.tcp_xyz_mm[2],
                                  p.quat_wxyz[0], p.quat_wxyz[1], p.quat_wxyz[2], p.quat_wxyz[3], fq));
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 4; ++c) EXPECT_NEAR(fq[4 * r + c], m[4 * r + c], 1e-9);
    const double cr = std::cos(p.rpy_zyx_rad[0]), sr = std::sin(p.rpy_zyx_rad[0]);
    const double cp = std::cos(p.rpy_zyx_rad[1]), sp = std::sin(p.rpy_zyx_rad[1]);
    const double cy = std::cos(p.rpy_zyx_rad[2]), sy = std::sin(p.rpy_zyx_rad[2]);
    EXPECT_NEAR(cy * cp, m[0], 1e-9); EXPECT_NEAR(sy * cp, m[4], 1e-9); EXPECT_NEAR(-sp, m[8], 1e-9);
    EXPECT_NEAR(cy * sp * cr + sy * sr, m[2], 1e-9); EXPECT_NEAR(sy * sp * cr - cy * sr, m[6], 1e-9);
    EXPECT_NEAR(cp * cr, m[10], 1e-9);
    EXPECT_NEAR(p.approach_dir[0], m[2], 1e-12); EXPECT_NEAR(p.approach_dir[1], m[6], 1e-12); EXPECT_NEAR(p.approach_dir[2], m[10], 1e-12);
}

TEST(WeldTorchOrientationTest, UnitDarbouxFramesOutwardStickoutAndFailClosedSentinels) {
    const std::array<std::array<double, 3>, 3> pts{{{0.0, 0.0, 0.0}, {50.0, 0.0, 0.0}, {100.0, 0.0, 0.0}}};
    const std::array<std::array<double, 3>, 3> nrms{{{0.0, 0.0, 1.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, 1.0}}};
    std::array<SeamFramePod, 3> frames{};
    ASSERT_EQ(BuildSeamFramesFromPath(pts.data(), nrms.data(), 3, frames.data(), 3), TorchOrientStatus::OK);
    SeamFramePod single{};
    ASSERT_EQ(BuildSeamFrame(pts[0], pts[1], pts[2], {0.0, 0.0, 1.0}, single), TorchOrientStatus::OK);
    EXPECT_NEAR(single.origin_mm[0], 50.0, 1e-12);

    WeldTorchPosePod pose0{};
    ASSERT_EQ(ApplySeamFrameTorchAngles(single, {0.0, 0.0, 0.0, 15.0}, pose0), TorchOrientStatus::OK);
    ExpectRigidPose(pose0);
    EXPECT_NEAR(pose0.approach_dir[2], -1.0, 1e-12);
    EXPECT_NEAR(pose0.tcp_xyz_mm[2], +15.0, 1e-12);

    // Sentinel non-mutation on all error codes + extreme finite overflow (1.5e308) + count < 2 + zero normal + NaN.
    const auto frames_bak = frames;
    const auto single_bak = single;
    const auto pose_bak = pose0;
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const std::array<std::array<double, 3>, 3> zero_nrms{{{0.0, 0.0, 1.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}};
    const std::array<std::array<double, 3>, 3> nan_nrms{{{0.0, 0.0, 1.0}, {0.0, nan_v, 1.0}, {0.0, 0.0, 1.0}}};
    const std::array<std::array<double, 3>, 3> huge_nrms{{{1.5e308, 1.5e308, 1.5e308}, {0, 0, 1}, {0, 0, 1}}};
    EXPECT_EQ(BuildSeamFramesFromPath(pts.data(), nrms.data(), 1, frames.data(), 3), TorchOrientStatus::INVALID_INPUT);
    EXPECT_EQ(BuildSeamFramesFromPath(pts.data(), zero_nrms.data(), 3, frames.data(), 3), TorchOrientStatus::DEGENERATE_GEOMETRY);
    EXPECT_EQ(BuildSeamFramesFromPath(pts.data(), nan_nrms.data(), 3, frames.data(), 3), TorchOrientStatus::INVALID_INPUT);
    EXPECT_EQ(BuildSeamFramesFromPath(pts.data(), huge_nrms.data(), 3, frames.data(), 3), TorchOrientStatus::INVALID_INPUT);
    EXPECT_EQ(BuildSeamFramesFromPath(pts.data(), nrms.data(), 3, frames.data(), 2), TorchOrientStatus::BUFFER_TOO_SMALL);
    EXPECT_EQ(std::memcmp(frames.data(), frames_bak.data(), sizeof(frames)), 0);
    EXPECT_EQ(BuildSeamFrame(pts[0], pts[1], pts[2], {0.0, 0.0, 0.0}, single), TorchOrientStatus::DEGENERATE_GEOMETRY);
    EXPECT_EQ(std::memcmp(&single, &single_bak, sizeof(single)), 0);
    EXPECT_EQ(ApplySeamFrameTorchAngles(single, {0.0, 0.0, 0.0, -0.1}, pose0), TorchOrientStatus::INVALID_INPUT);
    EXPECT_EQ(ComputeWeldTorchPose({{0, 0, 0}, {0, 0, 1}, {0, 0, 1}, {1.5e308, 1.5e308, 1.5e308}}, {0.0, 2.0, 0.0, 15.0}, pose0),
              TorchOrientStatus::INVALID_INPUT);
    EXPECT_EQ(std::memcmp(&pose0, &pose_bak, sizeof(pose0)), 0);
    EXPECT_STREQ(ToString(TorchOrientStatus::DEGENERATE_GEOMETRY), "DEGENERATE_GEOMETRY");
}

TEST(WeldTorchOrientationTest, UnitBisectorVertical3GOverridesAndClosedLoopRtCycle) {
    std::array<double, 3> bis{9.0, 9.0, 9.0}, butt_bis{}, hinted_bis{};
    ASSERT_EQ(ComputeSeamBisector({0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}, bis), TorchOrientStatus::OK);
    EXPECT_NEAR(bis[1], -1.0 / std::sqrt(2.0), 1e-12);
    EXPECT_NEAR(bis[2], +1.0 / std::sqrt(2.0), 1e-12);
    const auto bis_bak = bis;
    EXPECT_EQ(ComputeSeamBisector({1.5e308, 1.5e308, 0.0}, {1.5e308, 1.5e308, 0.0}, bis), TorchOrientStatus::INVALID_INPUT);
    EXPECT_EQ(ComputeSeamBisector({0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, bis), TorchOrientStatus::DEGENERATE_GEOMETRY);
    EXPECT_EQ(bis, bis_bak);
    ASSERT_EQ(ComputeSeamBisector({1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, butt_bis), TorchOrientStatus::OK);
    ASSERT_EQ(ComputeSeamBisector({0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, hinted_bis, {1.0, 0.0, 0.0}), TorchOrientStatus::OK);
    EXPECT_NEAR(hinted_bis[2], 1.0, 1e-12);

    // 3G vertical weld at exact gimbal lock (cp = 0) and near gimbal lock (cp = 1e-5).
    WeldTorchPosePod p_gimbal{}, p_near_gimbal{};
    ASSERT_EQ(ComputeWeldTorchPose({{500, 0, 300}, {1, 0, 0}, {1, 0, 0}, {0, 0, 1}}, {0, 0, 0, 15.0}, p_gimbal), TorchOrientStatus::OK);
    ASSERT_EQ(ComputeWeldTorchPose({{500, 0, 300}, {1, 0, 0}, {1, 0, 0}, {1e-5, 0, 1}}, {0, 0, 0, 15.0}, p_near_gimbal), TorchOrientStatus::OK);
    ExpectRigidPose(p_gimbal, 1e-11);
    ExpectRigidPose(p_near_gimbal, 1e-11);

    // Unnormalized huge tangent (6e16, 8e16, 1) + 1e200 override + antipodal (dot < 0) + collinear SLERP + NaN normal_a guard.
    std::array<WeldSeamPointSpec, 3> tricky{{{{400, 0, 300}, {0, 0, 1}, {0, 0, 1}, {6e16, 8e16, 1.0}},
                                             {{420, 0, 300}, {0, 0, 1}, {0, 0, 1}, {1.0, 0.0, 0.0}},
                                             {{440, 0, 300}, {0, 0, 1}, {0, 0, 1}, {6e16, 8e16, 1.0}}}};
    std::array<WeldTorchPosePod, 3> tricky_out{};
    ASSERT_EQ(ComputeWeldTorchPathWithOverride(tricky.data(), 3, {0, 0, kPi * 0.95, 12.0},
                                               {0.6e200, 0.8e200, 0.0}, {-0.6, -0.8, 0.0}, tricky_out.data(), 3),
              TorchOrientStatus::OK);
    for (const auto& p : tricky_out) ExpectRigidPose(p, 1e-9);
    const auto tricky_bak = tricky_out;
    tricky[1].normal_a[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputeWeldTorchPathWithOverride(tricky.data(), 3, {0, 0, 0, 12.0}, {0, 0, 1}, {0, 0, 1}, tricky_out.data(), 3),
              TorchOrientStatus::INVALID_INPUT);
    EXPECT_EQ(std::memcmp(tricky_out.data(), tricky_bak.data(), sizeof(tricky_out)), 0);

    // Closed-loop MA2010 Welding IK + RtCycle SafetyShield check across 5 SLERP poses.
    std::array<WeldSeamPointSpec, 5> path{};
    for (std::size_t i = 0; i < 5; ++i) path[i] = {{900.0 + 12.0 * i, 0.0, 450.0}, {0, 0, 1}, {0, 0, 1}, {1, 0, 0}};
    std::array<WeldTorchPosePod, 5> out_path{};
    ASSERT_EQ(ComputeWeldTorchPathWithOverride(path.data(), 5, {5.0 * kDeg, 5.0 * kDeg, 0.0, 12.0},
                                               {0.0, -0.15, 0.98868599666}, {0.0, 0.15, 0.98868599666}, out_path.data(), 5),
              TorchOrientStatus::OK);
    const auto cfg = MakeMA2010();
    robotcore::safety::SafetyConfig scfg;
    scfg.num_joints = 6; scfg.q_min.fill(-3.7); scfg.q_max.fill(3.7); scfg.qd_max.fill(3.0); scfg.qdd_max.fill(20.0);
    robotcore::rt::RtCycle cycle(scfg);
    std::array<double, 6> q_seed{0.0, 0.25, -0.35, 0.0, -0.8, 0.0};
    for (std::size_t i = 0; i < 5; ++i) {
        ExpectRigidPose(out_path[i]);
        EXPECT_GT(out_path[i].tcp_xyz_mm[2], path[i].position_mm[2]);
        WeldingPieperIkResult ik_res{};
        ASSERT_EQ(SolveWeldingPieperIk6(cfg, out_path[i].pose_matrix, {0, 0, 150.0}, {0, 0, 0}, q_seed, ik_res), PieperIkStatus::OK);
        q_seed = ik_res.solution.q;
        RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, 1, sizeof(cmd), 0}; cmd.seq = static_cast<uint32_t>(i + 1u);
        cmd.ts_ns = 1000000000ULL + i * 1000000ULL; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0;
        RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, 1, sizeof(fb), 0}; fb.seq = cmd.seq; fb.ts_ns = cmd.ts_ns;
        fb.status_flags = RT_STATUS_IDLE; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (std::size_t j = 0; j < 6; ++j) { cmd.q[j] = ik_res.solution.q[j]; fb.q[j] = ik_res.solution.q[j]; }
        const auto prep = cycle.Prepare(cmd, fb, cmd.ts_ns);
        ASSERT_TRUE(prep.publish); EXPECT_NE(prep.command.opcode, RT_OP_HOLD);
    }
}

TEST(WeldTorchOrientationTest, PropertyAndFuzz10kFailClosedAndTiming) {
    std::mt19937_64 rng(0xB1301F02ULL);
    std::uniform_real_distribution<double> coord(-800.0, 800.0), unit_d(-1.0, 1.0), ang(-1.2, 1.2), stick(0.0, 35.0);

    for (int i = 0; i < 500; ++i) {
        const std::array<std::array<double, 3>, 2> pts{{{coord(rng), coord(rng), coord(rng)}, {coord(rng), coord(rng), coord(rng)}}};
        const std::array<std::array<double, 3>, 2> nrms{{{unit_d(rng), unit_d(rng), unit_d(rng) + 1.5}, {unit_d(rng), unit_d(rng), 2.0}}};
        std::array<SeamFramePod, 2> sfs{};
        ASSERT_EQ(BuildSeamFramesFromPath(pts.data(), nrms.data(), 2, sfs.data(), 2), TorchOrientStatus::OK);
        const TorchAngleSpec a{ang(rng), ang(rng), ang(rng), stick(rng)};
        WeldTorchPosePod out_sf{}, out_sp{};
        ASSERT_EQ(ApplySeamFrameTorchAngles(sfs[0], a, out_sf), TorchOrientStatus::OK);
        ExpectRigidPose(out_sf);
        WeldSeamPointSpec sp{pts[0], nrms[0], {unit_d(rng), unit_d(rng) - 1.2, unit_d(rng) + 1.2}, {1.0 + 0.2 * unit_d(rng), unit_d(rng), 0.1}};
        ASSERT_EQ(ComputeWeldTorchPose(sp, a, out_sp), TorchOrientStatus::OK);
        ExpectRigidPose(out_sp);
        EXPECT_NEAR((out_sp.tcp_xyz_mm[0] - sp.position_mm[0]) * (-out_sp.approach_dir[0]) +
                        (out_sp.tcp_xyz_mm[1] - sp.position_mm[1]) * (-out_sp.approach_dir[1]) +
                        (out_sp.tcp_xyz_mm[2] - sp.position_mm[2]) * (-out_sp.approach_dir[2]),
                    a.stickout_mm, 1e-9);
    }

    const double nan_v = std::numeric_limits<double>::quiet_NaN(), inf_v = std::numeric_limits<double>::infinity();
    for (int f = 0; f < 10000; ++f) {
        WeldSeamPointSpec sp{{coord(rng), coord(rng), coord(rng)}, {unit_d(rng), unit_d(rng), unit_d(rng)},
                             {unit_d(rng), unit_d(rng), unit_d(rng)}, {unit_d(rng), unit_d(rng), unit_d(rng)}};
        TorchAngleSpec a{ang(rng), ang(rng), ang(rng), stick(rng) - 5.0};
        if (f % 7 == 0) sp.normal_a = {0.0, 0.0, 0.0};
        if (f % 11 == 0) sp.tangent = {1.5e308, 1.5e308, 1.5e308};
        if (f % 13 == 0) sp.position_mm[1] = nan_v;
        if (f % 17 == 0) a.work_angle_rad = inf_v;
        WeldTorchPosePod sent{}; sent.valid = true; sent.tcp_xyz_mm = {77.0, -88.0, 99.0};
        const auto sent_bak = sent;
        if (ComputeWeldTorchPose(sp, a, sent) == TorchOrientStatus::OK) ExpectRigidPose(sent, 1e-9);
        else EXPECT_EQ(std::memcmp(&sent, &sent_bak, sizeof(sent)), 0);
        std::array<WeldSeamPointSpec, 2> path2{sp, sp};
        std::array<WeldTorchPosePod, 2> out2{sent_bak, sent_bak};
        const std::array<double, 3> ov = (f % 19 == 0) ? std::array<double, 3>{1.5e308, 1.5e308, 0.0} : std::array<double, 3>{1e200, 0, 0};
        if (ComputeWeldTorchPathWithOverride(path2.data(), 2, a, ov, {0, 0, 0}, out2.data(), 2) == TorchOrientStatus::OK) {
            ExpectRigidPose(out2[0], 1e-9); ExpectRigidPose(out2[1], 1e-9);
        } else {
            EXPECT_EQ(std::memcmp(&out2[0], &sent_bak, sizeof(sent_bak)), 0);
        }
    }

    const WeldSeamPointSpec bench_sp{{500.0, 20.0, 300.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}};
    const TorchAngleSpec bench_ang{0.2, 0.1, -0.3, 15.0};
    WeldTorchPosePod bench_out{};
    for (int w = 0; w < 200; ++w) ASSERT_EQ(ComputeWeldTorchPose(bench_sp, bench_ang, bench_out), TorchOrientStatus::OK);
    std::vector<double> samples_us(5000);
    for (std::size_t k = 0; k < samples_us.size(); ++k) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(ComputeWeldTorchPose(bench_sp, bench_ang, bench_out), TorchOrientStatus::OK);
        samples_us[k] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    std::sort(samples_us.begin(), samples_us.end());
    std::cout << "[TIMING] torch_orient_p50_us=" << samples_us[2500] << " torch_orient_p99_us=" << samples_us[4950] << "\n";
    EXPECT_LT(samples_us[4950], 10.0);
}
}  // namespace
