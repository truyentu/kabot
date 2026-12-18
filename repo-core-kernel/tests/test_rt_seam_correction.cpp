#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/rt/RtSeamCorrection.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

using namespace robotcore;

static_assert(sizeof(safety::SafetyConfig) == 792 && alignof(safety::SafetyConfig) == 8);
static_assert(offsetof(safety::SafetyConfig, kinematics_configured) == 390);
static_assert(offsetof(safety::SafetyConfig, allow_seam_offset) == 391);
static_assert(offsetof(safety::SafetyConfig, dh) == 392);

namespace {
class StrictAbiDriveSim {
public:
    StrictAbiDriveSim(const safety::SafetyConfig& sc, const std::array<double, 6>& q_init) noexcept : sc_(sc) {
        fb_.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtFeedbackV1), 0};
        fb_.status_flags = RT_STATUS_IDLE; fb_.safety.verdict = RT_VERDICT_ACCEPT;
        for (int i = 0; i < sc_.num_joints && i < 6; ++i) fb_.q[i] = q_init[static_cast<std::size_t>(i)];
    }
    RtFeedbackV1 Step(const RtCommandV1* c, uint64_t now_ns) noexcept {
        ++fb_.seq; fb_.ts_ns = now_ns;
        for (double& v : fb_.qd) v = 0.0;
        if (!c) return fb_;
        uint16_t err = RT_V_NONE;
        const double dt = static_cast<double>(sc_.cycle_ns) * 1e-9;
        if (c->header.magic != RT_MAGIC_V1 || c->header.abi_version != RT_ABI_VERSION_V1 ||
            c->header.struct_size != sizeof(RtCommandV1) || c->header.reserved != 0) err = RT_V_INVALID_ABI;
        else if (c->opcode != RT_OP_SETPOINT && c->opcode != RT_OP_HOLD) err = RT_V_INVALID_INPUT;
        else if (c->seam_offset_enabled != 0 || !std::isfinite(c->override_pct) || c->override_pct != 1.0f) err = RT_V_INVALID_INPUT;
        else if (have_cmd_ && (c->seq - fb_.last_cmd_seq == 0 || c->seq - fb_.last_cmd_seq >= UINT32_C(0x80000000))) err = RT_V_STALE_COMMAND;
        for (float x : c->seam_offset) if (!std::isfinite(x) || x != 0.0f) err = RT_V_INVALID_INPUT;
        for (int i = sc_.num_joints; i < RT_MAX_JOINTS; ++i) if (c->q[i] != 0.0 || c->qd[i] != 0.0) err = RT_V_INVALID_INPUT;
        if (err == RT_V_NONE && c->opcode == RT_OP_SETPOINT) {
            for (int i = 0; i < sc_.num_joints; ++i) {
                if (c->q[i] < sc_.q_min[i] || c->q[i] > sc_.q_max[i]) err = RT_V_POSITION;
                else if (std::abs(c->qd[i]) > sc_.qd_max[i] || std::abs((c->q[i] - fb_.q[i]) / dt) > sc_.qd_max[i] + 1e-12) err = RT_V_VELOCITY;
            }
        }
        if (err == RT_V_NONE) {
            have_cmd_ = true; fb_.last_cmd_seq = c->seq;
            if (c->opcode == RT_OP_SETPOINT) for (int i = 0; i < sc_.num_joints; ++i) { fb_.q[i] = c->q[i]; fb_.qd[i] = c->qd[i]; }
            fb_.status_flags = (c->opcode == RT_OP_HOLD) ? RT_STATUS_SAFETY_HOLD : RT_STATUS_RUNNING;
            fb_.safety.verdict = RT_VERDICT_ACCEPT; fb_.safety.violation_code = RT_V_NONE;
        } else {
            fb_.status_flags = RT_STATUS_SAFETY_HOLD | RT_STATUS_FAULT;
            fb_.safety.verdict = RT_VERDICT_REJECT; fb_.safety.violation_code = err;
        }
        return fb_;
    }
private:
    safety::SafetyConfig sc_{}; RtFeedbackV1 fb_{}; bool have_cmd_ = false;
};

safety::SafetyConfig MakeSeamSafetyConfig(bool allow_seam = true) {
    safety::SafetyConfig c{};
    c.num_joints = 6; c.cycle_ns = 1000000ULL; c.stale_feedback_ns = 5000000ULL; c.stale_command_ns = 2000000ULL;
    c.strictness = safety::Strictness::HARD_REJECT;
    c.check_velocity = true; c.check_acceleration = true; c.check_cartesian = true; c.check_singularity = true; c.check_process = true;
    c.kinematics_configured = true; c.allow_seam_offset = allow_seam;
    c.q_min = {-3.14, -2.0, -2.5, -3.14, -2.2, -6.28, 0, 0, 0, 0, 0};
    c.q_max = { 3.14,  2.0,  2.5,  3.14,  2.2,  6.28, 0, 0, 0, 0, 0};
    c.qd_max = {3.0, 2.5, 3.0, 5.0, 5.0, 8.0, 0, 0, 0, 0, 0};
    c.qdd_max = {12.0, 10.0, 12.0, 20.0, 20.0, 30.0, 0, 0, 0, 0, 0};
    const double p2 = kinematics::PI / 2.0;
    c.dh = {{{150.0, -p2,  505.0,  0.0, +1.0}, {760.0, 0.0,    0.0, -p2, +1.0},
             {200.0, -p2,    0.0,  0.0, -1.0}, {  0.0,  p2, 1082.0, 0.0, -1.0},
             {  0.0, -p2,    0.0,  0.0, -1.0}, {  0.0, 0.0,  100.0, 0.0, -1.0}}};
    c.tcp_xyz_mm = {0.0, 0.0, 120.0}; c.tcp_rpy_rad = {0.0, 0.0, 0.0};
    c.workspace_x_min = -3000.0; c.workspace_x_max = 3000.0; c.workspace_y_min = -3000.0; c.workspace_y_max = 3000.0;
    c.workspace_z_min = -1000.0; c.workspace_z_max = 3000.0;
    c.sigma_min_threshold = 0.005; c.jacobian_linear_scale_mm = 1000.0;
    c.torch_angle_max_deg = 180.0; c.travel_speed_max_mm_s = 1500.0; c.wire_feed_max_mm_min = 15000.0; c.work_normal = {0.0, 0.0, 1.0};
    return c;
}

kinematics::RobotKinConfig MakeMatchingKinConfig(const safety::SafetyConfig& sc) {
    kinematics::RobotKinConfig k{};
    k.name = "ma2010_seam"; k.num_joints = 6; k.dh_table.convention = kinematics::DHConvention::STANDARD_DH;
    k.dh_table.num_joints = 6; k.joints.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        k.dh_table.params[i] = {sc.dh[i].a_mm, sc.dh[i].alpha_rad, sc.dh[i].d_mm, sc.dh[i].theta_offset_rad, sc.dh[i].sign, sc.q_min[i], sc.q_max[i]};
        k.joints[i].is_revolute = true; k.joints[i].dh = k.dh_table.params[i];
        k.joints[i].min_limit = sc.q_min[i]; k.joints[i].max_limit = sc.q_max[i];
    }
    return k;
}

RtCommandV1 MakeCmd(uint32_t seq, uint64_t ts_ns, const std::array<double, 6>& q_nom) {
    RtCommandV1 c{};
    c.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(c), 0};
    c.seq = seq; c.opcode = RT_OP_SETPOINT; c.ts_ns = ts_ns; c.override_pct = 1.0f;
    for (std::size_t i = 0; i < 6; ++i) c.q[i] = q_nom[i];
    return c;
}
}  // namespace

TEST(RtSeamCorrection, UnitAbiLayoutEnvelopeGuardsVelocityShieldHoldAndYaml) {
    EXPECT_FALSE(safety::SafetyConfig{}.allow_seam_offset);
    const std::array<double, 6> q0{0.0, -0.3, 0.4, 0.0, -0.6, 0.0};
    auto sc_off = MakeSeamSafetyConfig(false), sc_on = MakeSeamSafetyConfig(true);
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
    fb.seq = 1; fb.ts_ns = 1000000000ULL; fb.status_flags = RT_STATUS_IDLE; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (std::size_t i = 0; i < 6; ++i) fb.q[i] = q0[i];

    rt::RtCycle cyc_off(sc_off), cyc_on(sc_on);
    auto cmd = MakeCmd(1, fb.ts_ns, q0); cmd.seam_offset_enabled = 1; cmd.seam_offset[1] = 1.5f;
    const auto r_off = cyc_off.Prepare(cmd, fb, fb.ts_ns);
    EXPECT_EQ(r_off.safety.verdict, RT_VERDICT_REJECT);
    EXPECT_EQ(r_off.safety.violation_code, RT_V_INVALID_INPUT);
    EXPECT_EQ(r_off.command.opcode, RT_OP_HOLD);

    cmd = MakeCmd(1, fb.ts_ns, q0); cmd.seam_offset_enabled = 1; cmd.seam_offset[2] = 5.5f;
    const auto r_env = cyc_on.Prepare(cmd, fb, fb.ts_ns);
    EXPECT_EQ(r_env.safety.verdict, RT_VERDICT_REJECT);
    EXPECT_EQ(r_env.safety.violation_code, RT_V_PROCESS);
    EXPECT_FALSE(cyc_on.GetSeamState().active);

    cmd = MakeCmd(2, fb.ts_ns + 1000000ULL, q0); fb.seq = 2; fb.ts_ns = cmd.ts_ns;
    cmd.seam_offset_enabled = 1; cmd.seam_offset[3] = 0.095f;
    EXPECT_EQ(cyc_on.Prepare(cmd, fb, fb.ts_ns).safety.violation_code, RT_V_PROCESS);

    // cmd.qd > qd_max must still be rejected by SafetyShield (RT_V_VELOCITY) even when seam_offset_enabled == 1!
    cmd = MakeCmd(3, fb.ts_ns + 1000000ULL, q0); fb.seq = 3; fb.ts_ns = cmd.ts_ns;
    cmd.seam_offset_enabled = 1; cmd.seam_offset[1] = 1.0f; cmd.qd[0] = 10.0;
    const auto r_vel = cyc_on.Prepare(cmd, fb, fb.ts_ns);
    EXPECT_EQ(r_vel.safety.verdict, RT_VERDICT_REJECT);
    EXPECT_EQ(r_vel.safety.violation_code, RT_V_VELOCITY);
    EXPECT_FALSE(cyc_on.GetSeamState().active);

    // Valid seam step followed by RT_OP_HOLD preserves active_dq_rad and zeros active_dqd_rad_s; MIXED clamp stays bounded.
    cmd = MakeCmd(4, fb.ts_ns + 1000000ULL, q0); fb.seq = 4; fb.ts_ns = cmd.ts_ns;
    cmd.seam_offset_enabled = 1; cmd.seam_offset[1] = 2.0f;
    const auto r_ok = cyc_on.Prepare(cmd, fb, fb.ts_ns);
    ASSERT_EQ(r_ok.safety.verdict, RT_VERDICT_ACCEPT);
    const auto dq_after_step = cyc_on.GetSeamState().active_dq_rad;
    for (int i = 0; i < 6; ++i) { fb.q[i] = r_ok.command.q[i]; fb.qd[i] = r_ok.command.qd[i]; }
    cmd = MakeCmd(5, fb.ts_ns + 1000000ULL, q0); fb.seq = 5; fb.ts_ns = cmd.ts_ns; cmd.opcode = RT_OP_HOLD;
    (void)cyc_on.Prepare(cmd, fb, fb.ts_ns);
    EXPECT_EQ(cyc_on.GetSeamState().active_dq_rad, dq_after_step);
    for (double v : cyc_on.GetSeamState().active_dqd_rad_s) EXPECT_DOUBLE_EQ(v, 0.0);

    auto sc_mix = MakeSeamSafetyConfig(true); sc_mix.strictness = safety::Strictness::MIXED;
    rt::RtCycle cyc_mix(sc_mix);
    for (int i = 0; i < 6; ++i) { fb.q[i] = q0[i]; fb.qd[i] = 0.0; }
    fb.seq = 10; fb.ts_ns = 2000000000ULL;
    cmd = MakeCmd(10, fb.ts_ns, {0.5, -0.3, 0.4, 0.0, -0.6, 0.0}); cmd.seam_offset_enabled = 1; cmd.seam_offset[1] = 2.0f;
    const auto r_clmp = cyc_mix.Prepare(cmd, fb, fb.ts_ns);
    EXPECT_EQ(r_clmp.safety.verdict, RT_VERDICT_CLAMP);
    for (double dq : cyc_mix.GetSeamState().active_dq_rad) EXPECT_LE(std::abs(dq), 0.35);

    const auto tmp_dir = std::filesystem::temp_directory_path() / ("b15_u2_yaml_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(tmp_dir);
    const std::string base_yaml =
        "name: seam_bot\nkinematics:\n  convention: standard_dh\n  ik_solver: auto\n  wrist_type: spherical\n"
        "  tcp_xyz_mm: [0, 0, 100]\n  tcp_rpy_deg: [0, 0, 0]\n  joints:\n"
        "    - {name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360}}\n"
        "    - {name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300}}\n"
        "    - {name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300}}\n"
        "    - {name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480}}\n"
        "    - {name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480}}\n"
        "    - {name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600}}\n"
        "safety:\n  cycle_ns: 1000000\n  stale_feedback_ns: 5000000\n  stale_command_ns: 2000000\n  strictness: hard_reject\n"
        "  check_velocity: true\n  check_acceleration: true\n  check_cartesian: true\n  check_singularity: true\n  check_process: true\n"
        "  workspace_x_min: -3000\n  workspace_x_max: 3000\n  workspace_y_min: -3000\n  workspace_y_max: 3000\n  workspace_z_min: -3000\n  workspace_z_max: 3000\n"
        "  sigma_min_threshold: 0.001\n  jacobian_linear_scale_mm: 1000\n  torch_angle_max_deg: 90\n  travel_speed_max_mm_s: 100\n  wire_feed_max_mm_min: 12000\n  work_normal: [0, 0, 1]\n";
    const auto p_def = (tmp_dir / "seam_def.yaml").string(), p_true = (tmp_dir / "seam_true.yaml").string(), p_bad = (tmp_dir / "seam_bad.yaml").string();
    { std::ofstream f(p_def); f << base_yaml; }
    { std::ofstream f(p_true); f << base_yaml << "  allow_seam_offset: true\n"; }
    { std::ofstream f(p_bad); f << base_yaml << "  allow_seam_offset: 123\n"; }
    config::RobotPackage pkg_d{}, pkg_t{}, pkg_b{};
    ASSERT_TRUE(config::LoadRobotPackage(p_def, pkg_d).ok); EXPECT_FALSE(pkg_d.safety.allow_seam_offset);
    ASSERT_TRUE(config::LoadRobotPackage(p_true, pkg_t).ok); EXPECT_TRUE(pkg_t.safety.allow_seam_offset);
    EXPECT_FALSE(config::LoadRobotPackage(p_bad, pkg_b).ok);
}

TEST(RtSeamCorrection, PropertyClosedLoopTracking20PctCapAndSmoothDecayToZero) {
    const auto sc = MakeSeamSafetyConfig(true);
    const auto kin = MakeMatchingKinConfig(sc);
    std::array<double, 6> q_nom{0.1, -0.35, 0.45, 0.0, -0.65, 0.1};
    StrictAbiDriveSim drive(sc, q_nom);
    rt::RtCycle cycle(sc);
    uint64_t now_ns = 1000000000ULL; uint32_t seq = 0;
    RtFeedbackV1 fb = drive.Step(nullptr, now_ns);
    std::array<double, 6> prev_dqd{};
    bool saw_clamp_20pct = false;

    for (int step = 0; step < 250; ++step) {
        now_ns += sc.cycle_ns;
        const double w_nom = (step < 100) ? (0.08 * std::sin(kinematics::PI * static_cast<double>(step) / 100.0)) : 0.0;
        q_nom[0] += w_nom * 0.001;
        auto cmd = MakeCmd(++seq, now_ns, q_nom);
        cmd.qd[0] = w_nom; cmd.seam_offset_enabled = 1; cmd.seam_offset[1] = 3.0f; cmd.seam_offset[2] = -2.0f;
        const auto prep = cycle.Prepare(cmd, fb, now_ns);
        ASSERT_TRUE(prep.publish); ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        EXPECT_EQ(prep.command.seam_offset_enabled, 0u);
        for (float v : prep.command.seam_offset) EXPECT_FLOAT_EQ(v, 0.0f);
        const auto& st = cycle.GetSeamState();
        if (st.clamped_20pct) saw_clamp_20pct = true;
        for (std::size_t j = 0; j < 6; ++j) {
            EXPECT_LE(std::abs(st.active_dqd_rad_s[j]), 0.20 * sc.qd_max[j] + 1e-12);
            EXPECT_LE(std::abs(st.active_dqd_rad_s[j] - prev_dqd[j]) / 0.001, 0.20 * sc.qdd_max[j] + 1e-9);
        }
        prev_dqd = st.active_dqd_rad_s;
        fb = drive.Step(&prep.command, now_ns);
        ASSERT_EQ(fb.safety.verdict, RT_VERDICT_ACCEPT);
    }
    EXPECT_TRUE(saw_clamp_20pct); EXPECT_TRUE(cycle.GetSeamState().active);

    const auto saved_st = cycle.GetSeamState();
    auto stale_cmd = MakeCmd(seq, now_ns - 5000000ULL, q_nom);
    stale_cmd.seam_offset_enabled = 1; stale_cmd.seam_offset[0] = 4.0f;
    const auto r_stale = cycle.Prepare(stale_cmd, fb, now_ns);
    EXPECT_FALSE(r_stale.publish); EXPECT_EQ(cycle.GetSeamState().active_dq_rad, saved_st.active_dq_rad);

    kinematics::FkTransform nom_fk{}, shifted_fk{};
    std::array<double, 6> q_shifted{fb.q[0], fb.q[1], fb.q[2], fb.q[3], fb.q[4], fb.q[5]};
    ASSERT_TRUE(kinematics::ComputeForwardKinematics(kin, q_nom, sc.tcp_xyz_mm, sc.tcp_rpy_rad, nom_fk));
    ASSERT_TRUE(kinematics::ComputeForwardKinematics(kin, q_shifted, sc.tcp_xyz_mm, sc.tcp_rpy_rad, shifted_fk));
    EXPECT_NEAR(shifted_fk[3] - nom_fk[3], 0.0, 0.05);
    EXPECT_NEAR(shifted_fk[7] - nom_fk[7], 3.0, 0.05);
    EXPECT_NEAR(shifted_fk[11] - nom_fk[11], -2.0, 0.05);

    for (int step = 0; step < 220; ++step) {
        now_ns += sc.cycle_ns;
        const auto prep = cycle.Prepare(MakeCmd(++seq, now_ns, q_nom), fb, now_ns);
        ASSERT_TRUE(prep.publish); ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        const auto& st = cycle.GetSeamState();
        for (std::size_t j = 0; j < 6; ++j) {
            EXPECT_LE(std::abs(st.active_dqd_rad_s[j]), 0.20 * sc.qd_max[j] + 1e-12);
            EXPECT_LE(std::abs(st.active_dqd_rad_s[j] - prev_dqd[j]) / 0.001, 0.20 * sc.qdd_max[j] + 1e-9);
        }
        prev_dqd = st.active_dqd_rad_s;
        fb = drive.Step(&prep.command, now_ns);
        ASSERT_EQ(fb.safety.verdict, RT_VERDICT_ACCEPT);
    }
    EXPECT_FALSE(cycle.GetSeamState().active);
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(fb.q[i], q_nom[i], 1e-6);
}

TEST(RtSeamCorrection, Fuzz10kNeverBypassesSafetyShieldOrCorruptsServoCommand) {
    const auto sc = MakeSeamSafetyConfig(true);
    rt::RtCycle cycle(sc);
    const std::array<double, 6> q0{0.0, -0.3, 0.4, 0.0, -0.6, 0.0};
    uint64_t now_ns = 1000000000ULL; uint32_t seq = 0, fb_seq = 0;
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
    fb.status_flags = RT_STATUS_IDLE; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (std::size_t i = 0; i < 6; ++i) fb.q[i] = q0[i];

    std::mt19937_64 rng(0xB1502F022ULL);
    std::uniform_real_distribution<float> u(-8.0f, 8.0f);
    std::size_t accept_cnt = 0, seam_accept_cnt = 0, reject_cnt = 0;
    for (int k = 0; k < 10000; ++k) {
        now_ns += sc.cycle_ns; fb.seq = ++fb_seq; fb.ts_ns = now_ns;
        fb.status_flags = (k % 29 == 0) ? RT_STATUS_ESTOP : RT_STATUS_IDLE;
        auto cmd = MakeCmd(++seq, now_ns, q0);
        cmd.seam_offset_enabled = static_cast<uint8_t>(k % 4 == 0 ? 0 : (k % 17 == 0 ? 2 : 1));
        if (cmd.seam_offset_enabled != 0) {
            for (int a = 0; a < 3; ++a) { cmd.seam_offset[a] = u(rng); cmd.seam_offset[a + 3] = u(rng) * 0.01f; }
            if (k % 23 == 0) cmd.seam_offset[k % 6] = std::numeric_limits<float>::quiet_NaN();
        }
        const auto prep = cycle.Prepare(cmd, fb, now_ns);
        ASSERT_TRUE(prep.publish);
        EXPECT_EQ(prep.command.seam_offset_enabled, 0u);
        for (float x : prep.command.seam_offset) EXPECT_FLOAT_EQ(x, 0.0f);
        if (prep.safety.verdict == RT_VERDICT_ACCEPT) {
            ++accept_cnt;
            if (cmd.seam_offset_enabled == 1u) ++seam_accept_cnt;
            EXPECT_NE(fb.status_flags & RT_STATUS_ESTOP, RT_STATUS_ESTOP);
            for (std::size_t i = 0; i < 6; ++i) {
                ASSERT_TRUE(std::isfinite(prep.command.q[i]) && std::isfinite(prep.command.qd[i]));
                EXPECT_GE(prep.command.q[i], sc.q_min[i]); EXPECT_LE(prep.command.q[i], sc.q_max[i]);
                EXPECT_LE(std::abs(prep.command.qd[i]), sc.qd_max[i]);
                fb.q[i] = prep.command.q[i]; fb.qd[i] = prep.command.qd[i];
            }
        } else {
            ++reject_cnt; EXPECT_EQ(prep.command.opcode, RT_OP_HOLD);
            for (double& v : fb.qd) v = 0.0;
        }
    }
    EXPECT_GT(accept_cnt, 0u); EXPECT_GT(seam_accept_cnt, 0u); EXPECT_GT(reject_cnt, 0u);
}

TEST(RtSeamCorrection, TimingRtCyclePrepareWithSeamOffsetUnder25Us) {
    const auto sc = MakeSeamSafetyConfig(true);
    rt::RtCycle cycle(sc);
    const std::array<double, 6> q0{0.05, -0.35, 0.45, 0.0, -0.65, 0.05};
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
    fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (std::size_t i = 0; i < 6; ++i) fb.q[i] = q0[i];

    constexpr std::size_t kWarmup = 256, N = 5000;
    std::vector<uint64_t> ns_samples; ns_samples.reserve(N);
    uint64_t now_ns = 1000000000ULL;
    for (std::size_t k = 0; k < kWarmup + N; ++k) {
        now_ns += sc.cycle_ns;
        fb.seq = static_cast<uint32_t>(k + 1u); fb.ts_ns = now_ns;
        auto cmd = MakeCmd(static_cast<uint32_t>(k + 1u), now_ns, q0);
        cmd.seam_offset_enabled = 1;
        cmd.seam_offset[1] = static_cast<float>(2.0 * std::sin(0.01 * static_cast<double>(k)));
        cmd.seam_offset[2] = static_cast<float>(1.5 * std::cos(0.01 * static_cast<double>(k)));
        const auto t0 = std::chrono::steady_clock::now();
        const auto prep = cycle.Prepare(cmd, fb, now_ns);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        for (std::size_t i = 0; i < 6; ++i) { fb.q[i] = prep.command.q[i]; fb.qd[i] = prep.command.qd[i]; }
        if (k >= kWarmup) ns_samples.push_back(static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()));
    }
    std::sort(ns_samples.begin(), ns_samples.end());
    const double p50_us = static_cast<double>(ns_samples[N / 2]) * 1e-3;
    const double p99_us = static_cast<double>(ns_samples[(N * 99) / 100]) * 1e-3;
    std::cout << "[B15-U2 TIMING] RtCycle+SeamOffset p50_us=" << p50_us << " p99_us=" << p99_us << "\n";
    EXPECT_LT(p99_us, 25.0);
}
