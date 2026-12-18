#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/trajectory/JointPtp6.hpp"
#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <random>
#include <stdexcept>
#include <string>

using namespace robotcore::config;
using namespace robotcore::kinematics;
using namespace robotcore::trajectory;
using namespace robotcore::safety;
using namespace robotcore::rt;

namespace {

std::string ValidFixturePath() {
    return (std::filesystem::path(__FILE__).parent_path() / "fixtures" / "robot_package_valid.yaml").string();
}

std::string ReadFile(const std::string& path) {
    std::ifstream in(path);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

void ReplaceOnce(std::string& text, const std::string& from, const std::string& to) {
    const auto pos = text.find(from);
    ASSERT_NE(pos, std::string::npos);
    text.replace(pos, from.size(), to);
}

class TempYaml {
public:
    explicit TempYaml(const char* name) {
        std::random_device rd;
        for (int attempt = 0; attempt < 16; ++attempt) {
            const auto dir = std::filesystem::temp_directory_path() /
                ("e1-trj-cfg-" + std::to_string(rd()) + "-" + std::to_string(rd()));
            if (std::filesystem::create_directory(dir)) { dir_ = dir; path = dir / name; return; }
        }
        throw std::runtime_error("cannot reserve unique temp dir");
    }
    ~TempYaml() {
        std::error_code ec;
        EXPECT_TRUE(std::filesystem::remove(path, ec));
        EXPECT_FALSE(ec) << ec.message();
        EXPECT_TRUE(std::filesystem::remove(dir_, ec));
        EXPECT_FALSE(ec) << ec.message();
    }
    bool Write(const std::string& content) const {
        std::ofstream out(path); out << content; out.close(); return !out.fail();
    }
    std::filesystem::path path;
private:
    std::filesystem::path dir_;
};

RtCommandV1 MakeSetpointCmd(const std::array<double, 6>& q, const std::array<double, 6>& qd,
                            uint32_t seq, uint64_t ts_ns) {
    RtCommandV1 cmd{};
    cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(cmd)), 0};
    cmd.seq = seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = ts_ns; cmd.override_pct = 1.0f;
    for (std::size_t i = 0; i < 6; ++i) { cmd.q[i] = q[i]; cmd.qd[i] = qd[i]; }
    return cmd;
}

RtFeedbackV1 MakeRunningFeedback(const std::array<double, 6>& q, const std::array<double, 6>& qd,
                                 uint32_t seq, uint64_t ts_ns) {
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(fb)), 0};
    fb.seq = seq; fb.status_flags = RT_STATUS_RUNNING; fb.ts_ns = ts_ns;
    fb.safety.verdict = RT_VERDICT_ACCEPT; fb.safety.violation_code = RT_V_NONE;
    for (std::size_t i = 0; i < 6; ++i) { fb.q[i] = q[i]; fb.qd[i] = qd[i]; }
    return fb;
}

void RunClosedLoopAndExpectAllAccept(const RobotPackage& pkg, const JointMotionLimits6& lim,
                                     const JointPtp6Plan& plan, const std::array<double, 6>& q0,
                                     const std::array<double, 6>& q1, std::array<double, 6>& final_q_out) {
    RtCycle cycle(pkg.safety);
    std::array<double, 6> cur_q = q0, cur_qd{};
    uint64_t now_ns = 1000000000ULL;
    for (uint64_t k = 0; k <= plan.num_steps; ++k) {
        now_ns += pkg.safety.cycle_ns;
        const uint32_t seq = static_cast<uint32_t>(k + 1);
        JointPtp6Sample sp{};
        ASSERT_EQ(SampleJointPtp6Step(plan, k, sp), SampleStatus::OK);
        const auto fb = MakeRunningFeedback(cur_q, cur_qd, seq, now_ns);
        const auto cmd = MakeSetpointCmd(sp.q, sp.qd, seq, now_ns);
        const PreparedCycle prep = cycle.Prepare(cmd, fb, now_ns);
        ASSERT_TRUE(prep.publish) << "step=" << k;
        ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT)
            << "step=" << k << " violation=" << prep.safety.violation_code;
        ASSERT_EQ(prep.command.opcode, RT_OP_SETPOINT);
        for (std::size_t i = 0; i < 6; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
    }
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(cur_q[i], q1[i], 1e-12);
        EXPECT_LE(std::abs(cur_qd[i]), (1.0 / 6.0) * lim.qddd_max_rad_s3[i] * lim.dt_s * lim.dt_s + 1e-12);
    }
    // Settle cycle confirms exact zero velocity at rest.
    now_ns += pkg.safety.cycle_ns;
    const uint32_t settle_seq = static_cast<uint32_t>(plan.num_steps + 2);
    const auto settle = cycle.Prepare(
        MakeSetpointCmd(q1, {}, settle_seq, now_ns),
        MakeRunningFeedback(cur_q, cur_qd, settle_seq, now_ns), now_ns);
    ASSERT_TRUE(settle.publish);
    ASSERT_EQ(settle.safety.verdict, RT_VERDICT_ACCEPT);
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_DOUBLE_EQ(settle.command.qd[i], 0.0);
        final_q_out[i] = settle.command.q[i];
    }
}

}  // namespace

TEST(PackagePtp6Integration, EndToEndYamlToJointMotionLimitsPtp6AndAllFiveSafetyGates) {
    static_assert(sizeof(SafetyConfig) == 792, "SafetyConfig layout must remain 792 bytes");
    static_assert(std::is_trivially_copyable_v<MotionLimitsConfig>);
    static_assert(std::is_nothrow_move_assignable_v<RobotPackage>);

    RobotPackage pkg;
    ASSERT_TRUE(LoadRobotPackage(ValidFixturePath(), pkg).ok);
    ASSERT_TRUE(pkg.motion.has_jerk_limits);
    ASSERT_TRUE(pkg.safety.check_velocity && pkg.safety.check_acceleration &&
                pkg.safety.check_cartesian && pkg.safety.check_singularity && pkg.safety.check_process);
    ASSERT_EQ(pkg.safety.strictness, Strictness::HARD_REJECT);

    // Cap joint speeds so TCP linear travel speed stays well inside YAML travel_speed_max_mm_s (100 mm/s).
    const JointMotionCap6 cap{{0.04, 0.04, 0.04, 0.06, 0.06, 0.08}, {0.2, 0.2, 0.2, 0.3, 0.3, 0.4}};
    JointMotionLimits6 lim{};
    ASSERT_EQ(BuildJointMotionLimits6(pkg.safety, pkg.motion.max_jerk_rad_s3, lim, &cap), LimitsStatus::OK);
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_DOUBLE_EQ(lim.qddd_max_rad_s3[i], pkg.motion.max_jerk_rad_s3[i]);
        EXPECT_DOUBLE_EQ(lim.qd_max_rad_s[i], cap.qd_max_rad_s[i]);
    }

    // Nonsingular trajectory with torch Z pointing well within 90 deg of base +Z work_normal.
    const std::array<double, 6> q0{0.05, 0.40, 0.10, 0.05, 0.50, -0.10};
    const std::array<double, 6> q1{0.15, 0.50, 0.20, -0.10, 0.60, 0.15};
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, {q0, q1, 0.99}, plan), Ptp6PlanStatus::OK);
    ASSERT_GT(plan.num_steps, 100u);

    std::array<double, 6> final_q{};
    ASSERT_NO_FATAL_FAILURE(RunClosedLoopAndExpectAllAccept(pkg, lim, plan, q0, q1, final_q));
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(final_q[i], q1[i], 1e-12);
}

TEST(PackagePtp6Integration, EndToEndCartesianPieperIkToPtp6RtCycleAndShield) {
    RobotPackage pkg;
    ASSERT_TRUE(LoadRobotPackage(ValidFixturePath(), pkg).ok);
    ASSERT_TRUE(pkg.motion.has_jerk_limits);
    ASSERT_TRUE(IsPieperSphericalWristCompatible(pkg.kinematics));

    const std::array<double, 6> q_start{0.05, 0.40, 0.10, 0.05, 0.50, -0.10};
    const std::array<double, 6> q_target_ref{0.18, 0.48, 0.18, -0.08, 0.58, 0.12};
    FkTransform target_tcp{};
    ASSERT_TRUE(ComputeForwardKinematics(
        pkg.kinematics, q_target_ref, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, target_tcp));

    PieperIkSolutionSet ik_set{};
    ASSERT_EQ(SolvePieperIk6(pkg.kinematics, target_tcp, pkg.safety.tcp_xyz_mm,
                             pkg.safety.tcp_rpy_rad, ik_set, &q_start), PieperIkStatus::OK);
    PieperIkSolution chosen{};
    ASSERT_EQ(SelectNearestPieperSolution(ik_set, q_start, chosen), PieperIkStatus::OK);
    EXPECT_LE(chosen.pos_residual_mm, 1e-6);
    EXPECT_LE(chosen.ori_residual_rad, 1e-9);

    const JointMotionCap6 cap{{0.04, 0.04, 0.04, 0.06, 0.06, 0.08}, {0.2, 0.2, 0.2, 0.3, 0.3, 0.4}};
    JointMotionLimits6 lim{};
    ASSERT_EQ(BuildJointMotionLimits6(pkg.safety, pkg.motion.max_jerk_rad_s3, lim, &cap), LimitsStatus::OK);
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, {q_start, chosen.q, 0.99}, plan), Ptp6PlanStatus::OK);
    ASSERT_GT(plan.num_steps, 100u);

    std::array<double, 6> final_q{};
    ASSERT_NO_FATAL_FAILURE(RunClosedLoopAndExpectAllAccept(pkg, lim, plan, q_start, chosen.q, final_q));
    FkTransform reached_tcp{};
    ASSERT_TRUE(ComputeForwardKinematics(
        pkg.kinematics, final_q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, reached_tcp));
    const double dx = reached_tcp[3] - target_tcp[3];
    const double dy = reached_tcp[7] - target_tcp[7];
    const double dz = reached_tcp[11] - target_tcp[11];
    EXPECT_LE(std::sqrt(dx * dx + dy * dy + dz * dz), 1e-6);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) EXPECT_NEAR(reached_tcp[4 * r + c], target_tcp[4 * r + c], 1e-8);
}

TEST(PackagePtp6Integration, FailClosedOnLegacyMissingJerkAndSafetyGateViolations) {
    // 1. Legacy 0/6 jerk YAML loads for SDK 0.1.0, but BuildJointMotionLimits6 fails closed (no defaults).
    std::string legacy = ReadFile(ValidFixturePath());
    const char* jerks[] = {
        ", max_jerk_deg_s3: 1800", ", max_jerk_deg_s3: 1500", ", max_jerk_deg_s3: 1500",
        ", max_jerk_deg_s3: 2400", ", max_jerk_deg_s3: 2400", ", max_jerk_deg_s3: 3000"};
    for (const char* j : jerks) ASSERT_NO_FATAL_FAILURE(ReplaceOnce(legacy, j, ""));
    TempYaml legacy_file("legacy_sdk01.yaml");
    ASSERT_TRUE(legacy_file.Write(legacy));
    RobotPackage legacy_pkg;
    ASSERT_TRUE(LoadRobotPackage(legacy_file.path.string(), legacy_pkg).ok);
    EXPECT_FALSE(legacy_pkg.motion.has_jerk_limits);
    JointMotionLimits6 lim_out{};
    EXPECT_EQ(BuildJointMotionLimits6(legacy_pkg.safety, legacy_pkg.motion.max_jerk_rad_s3, lim_out),
              LimitsStatus::INVALID_JERK_LIMITS);
    EXPECT_FALSE(lim_out.valid);

    // 2. Non-vacuous SafetyShield rejections on loaded package: process speed, cartesian, singularity, E-stop, stale.
    RobotPackage pkg;
    ASSERT_TRUE(LoadRobotPackage(ValidFixturePath(), pkg).ok);
    JointMotionLimits6 full_lim{};
    ASSERT_EQ(BuildJointMotionLimits6(pkg.safety, pkg.motion.max_jerk_rad_s3, full_lim), LimitsStatus::OK);

    // Uncapped PTP6 exceeds travel_speed_max_mm_s (100 mm/s) -> Shield rejects RT_V_PROCESS.
    const std::array<double, 6> q0{0.05, 0.40, 0.10, 0.05, 0.50, -0.10};
    const std::array<double, 6> q_fast{0.60, 0.50, 0.20, 0.05, 0.50, -0.10};
    JointPtp6Plan fast_plan{};
    ASSERT_EQ(PlanJointPtp6(full_lim, {q0, q_fast, 0.95}, fast_plan), Ptp6PlanStatus::OK);
    {
        RtCycle cycle(pkg.safety);
        std::array<double, 6> cur_q = q0, cur_qd{};
        uint64_t now_ns = 2000000000ULL;
        bool saw_process_reject = false;
        for (uint64_t k = 0; k <= fast_plan.num_steps; ++k) {
            now_ns += pkg.safety.cycle_ns;
            const uint32_t seq = static_cast<uint32_t>(k + 1);
            JointPtp6Sample sp{};
            ASSERT_EQ(SampleJointPtp6Step(fast_plan, k, sp), SampleStatus::OK);
            const auto prep = cycle.Prepare(
                MakeSetpointCmd(sp.q, sp.qd, seq, now_ns),
                MakeRunningFeedback(cur_q, cur_qd, seq, now_ns), now_ns);
            ASSERT_TRUE(prep.publish);
            if (prep.safety.verdict == RT_VERDICT_REJECT) {
                EXPECT_EQ(prep.safety.violation_code, RT_V_PROCESS);
                EXPECT_EQ(prep.command.opcode, RT_OP_HOLD);
                saw_process_reject = true;
                break;
            }
            for (std::size_t i = 0; i < 6; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
        }
        EXPECT_TRUE(saw_process_reject);
    }

    // Cartesian AABB limit rejection.
    {
        SafetyConfig tight_ws = pkg.safety;
        tight_ws.workspace_x_min = 2999.0;
        RtCycle cycle(tight_ws);
        const uint64_t now_ns = 3000000000ULL;
        const auto prep = cycle.Prepare(
            MakeSetpointCmd(q0, {}, 1, now_ns), MakeRunningFeedback(q0, {}, 1, now_ns), now_ns);
        EXPECT_TRUE(prep.publish);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(prep.safety.violation_code, RT_V_CARTESIAN);
        EXPECT_EQ(prep.command.opcode, RT_OP_HOLD);
    }

    // Singularity rejection at wrist pole q5 = 0.
    {
        std::array<double, 6> q_sing = q0; q_sing[4] = 0.0;
        RtCycle cycle(pkg.safety);
        const uint64_t now_ns = 4000000000ULL;
        const auto prep = cycle.Prepare(
            MakeSetpointCmd(q_sing, {}, 1, now_ns), MakeRunningFeedback(q_sing, {}, 1, now_ns), now_ns);
        EXPECT_TRUE(prep.publish);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(prep.safety.violation_code, RT_V_SINGULARITY);
        EXPECT_EQ(prep.command.opcode, RT_OP_HOLD);
    }

    // E-stop, stale feedback, and stale command fail closed without bypass.
    {
        RtCycle cycle(pkg.safety);
        const uint64_t now_ns = 5000000000ULL;
        auto fb_estop = MakeRunningFeedback(q0, {}, 1, now_ns);
        fb_estop.status_flags = RT_STATUS_ESTOP;
        const auto r_estop = cycle.Prepare(MakeSetpointCmd(q0, {}, 1, now_ns), fb_estop, now_ns);
        EXPECT_TRUE(r_estop.publish);
        EXPECT_EQ(r_estop.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(r_estop.command.opcode, RT_OP_HOLD);
        EXPECT_EQ(r_estop.safety.violation_code, RT_V_ESTOP);

        RtCycle cycle_fb(pkg.safety);
        const auto r_stale_fb = cycle_fb.Prepare(
            MakeSetpointCmd(q0, {}, 1, now_ns),
            MakeRunningFeedback(q0, {}, 1, now_ns - pkg.safety.stale_feedback_ns - 1), now_ns);
        EXPECT_FALSE(r_stale_fb.publish);
        EXPECT_EQ(r_stale_fb.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(r_stale_fb.safety.violation_code, RT_V_STALE_FEEDBACK);

        RtCycle cycle_cmd(pkg.safety);
        const auto r_stale_cmd = cycle_cmd.Prepare(
            MakeSetpointCmd(q0, {}, 1, now_ns - pkg.safety.stale_command_ns - 1),
            MakeRunningFeedback(q0, {}, 1, now_ns), now_ns);
        EXPECT_FALSE(r_stale_cmd.publish);
        EXPECT_EQ(r_stale_cmd.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(r_stale_cmd.safety.violation_code, RT_V_STALE_COMMAND);
    }
}
