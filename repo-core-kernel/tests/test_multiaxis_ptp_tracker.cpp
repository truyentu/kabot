#include <gtest/gtest.h>
#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/rt/RtTrajectoryTrackerN.hpp"
#include "robotcore/trajectory/JointPtpN.hpp"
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
using namespace robotcore::trajectory;
using namespace robotcore::rt;
using robotcore::safety::MAX_JOINTS;
using robotcore::safety::SafetyConfig;

robotcore::config::RobotPackage LoadPkg8() {
    robotcore::config::RobotPackage pkg;
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(
        (std::filesystem::path(__FILE__).parent_path() / "fixtures" / "robot_package_8axis_valid.yaml").u8string(), pkg).ok);
    return pkg;
}
JointMotionLimitsN MakeLimitsN(const SafetyConfig& sc, const std::array<double, MAX_JOINTS>& j_max, double v_cap = 0.20) {
    JointMotionCapN cap{};
    for (int i = 0; i < sc.num_joints; ++i) { cap.qd_max_rad_s[i] = std::min(0.90 * sc.qd_max[i], v_cap); cap.qdd_max_rad_s2[i] = 0.85 * sc.qdd_max[i]; }
    JointMotionLimitsN lim{}; EXPECT_EQ(BuildJointMotionLimitsN(sc, j_max, lim, &cap), LimitsStatus::OK); return lim;
}
RtFeedbackV1 MakeFb(const std::array<double, MAX_JOINTS>& q, const std::array<double, MAX_JOINTS>& qd, uint32_t seq, uint64_t ts) {
    RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
    fb.seq = seq; fb.ts_ns = ts; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (int i = 0; i < MAX_JOINTS; ++i) { fb.q[i] = q[i]; fb.qd[i] = qd[i]; }
    return fb;
}
}  // namespace

TEST(MultiAxisPtpTrackerUnit, ParityWithPtp6FailClosedGuardsAnd8AxisFeedHoldThroughRtCycle) {
    const auto pkg8 = LoadPkg8();
    const auto lim8 = MakeLimitsN(pkg8.safety, pkg8.motion.all_max_jerk_rad_s3);

    SafetyConfig sc6 = pkg8.safety; sc6.num_joints = 6; sc6.num_external_axes = 0;
    for (int i = 6; i < MAX_JOINTS; ++i) sc6.q_min[i] = sc6.q_max[i] = sc6.qd_max[i] = sc6.qdd_max[i] = 0.0;
    std::array<double, MAX_JOINTS> j6{};
    for (int i = 0; i < 6; ++i) j6[i] = pkg8.motion.max_jerk_rad_s3[i];
    JointMotionLimitsN lim6n{}; JointMotionLimits6 lim6{};
    ASSERT_EQ(BuildJointMotionLimitsN(sc6, j6, lim6n), LimitsStatus::OK);
    ASSERT_EQ(BuildJointMotionLimits6(sc6, pkg8.motion.max_jerk_rad_s3, lim6), LimitsStatus::OK);
    JointPtpNPlan p6n{}; JointPtp6Plan p6{};
    ASSERT_EQ(PlanJointPtpN(lim6n, {{0, 0.3, -0.2, 0.1, 0.5, 0, 0, 0, 0, 0, 0}, {0.1, 0.4, -0.1, 0.2, 0.6, -0.1, 0, 0, 0, 0, 0}, 0.95, 6, {}}, p6n), PtpNPlanStatus::OK);
    ASSERT_EQ(PlanJointPtp6(lim6, {{0, 0.3, -0.2, 0.1, 0.5, 0}, {0.1, 0.4, -0.1, 0.2, 0.6, -0.1}, 0.95}, p6), Ptp6PlanStatus::OK);
    EXPECT_DOUBLE_EQ(p6n.total_duration, p6.total_duration);
    EXPECT_EQ(p6n.num_steps, p6.num_steps);

    SafetyConfig sc_bad = pkg8.safety; sc_bad.num_joints = 5;
    JointMotionLimitsN lim_bad = lim8;
    EXPECT_EQ(BuildJointMotionLimitsN(sc_bad, pkg8.motion.all_max_jerk_rad_s3, lim_bad), LimitsStatus::UNSUPPORTED_JOINT_COUNT);
    sc_bad = pkg8.safety; sc_bad.num_external_axes = 1;
    EXPECT_EQ(BuildJointMotionLimitsN(sc_bad, pkg8.motion.all_max_jerk_rad_s3, lim_bad), LimitsStatus::INVALID_SAFETY_CONFIG);
    auto j_bad = pkg8.motion.all_max_jerk_rad_s3; j_bad[8] = 1.0;
    EXPECT_EQ(BuildJointMotionLimitsN(pkg8.safety, j_bad, lim_bad), LimitsStatus::INVALID_JERK_LIMITS);
    JointMotionCapN cap_bad{}; for (int i = 0; i < 8; ++i) { cap_bad.qd_max_rad_s[i] = 0.1; cap_bad.qdd_max_rad_s2[i] = 0.5; } cap_bad.qd_max_rad_s[8] = 0.01;
    EXPECT_EQ(BuildJointMotionLimitsN(pkg8.safety, pkg8.motion.all_max_jerk_rad_s3, lim_bad, &cap_bad), LimitsStatus::INVALID_CAP);
    EXPECT_EQ(lim_bad.num_joints, 8);

    const std::array<double, MAX_JOINTS> q0{0.0, 0.35, -0.20, 0.0, 0.55, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const std::array<double, MAX_JOINTS> q1{0.08, 0.42, -0.14, 0.05, 0.62, -0.10, 0.12, -0.18, 0.0, 0.0, 0.0};
    JointPtpNPlan plan8{};
    ASSERT_EQ(PlanJointPtpN(lim8, {q0, q1, 0.98, 8, {}}, plan8), PtpNPlanStatus::OK);
    auto bad_q1 = q1; bad_q1[9] = 0.01;
    JointPtpNPlan plan_sent = plan8;
    EXPECT_EQ(PlanJointPtpN(lim8, {q0, bad_q1, 0.98, 8, {}}, plan_sent), PtpNPlanStatus::INVALID_INPUT);
    EXPECT_EQ(plan_sent.num_steps, plan8.num_steps);

    RtTrajectoryTrackerN trk_neg{};
    auto nan_plan = plan8; nan_plan.axes[0].peak_velocity = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(trk_neg.Init(pkg8.safety, nan_plan, q0, 1.0), TrackerStatus::INVALID_PLAN);
    auto bnd_plan = plan8; bnd_plan.axes[0].regime = DoubleSRegime::BOUNDARY_SPEED;
    EXPECT_EQ(trk_neg.Init(pkg8.safety, bnd_plan, q0, 1.0), TrackerStatus::INVALID_PLAN);
    SafetyConfig sc_tight = pkg8.safety; sc_tight.q_min[1] = 0.35;
    auto oob_start = q0; oob_start[1] = 0.35 - 5e-7;
    EXPECT_EQ(trk_neg.Init(sc_tight, plan8, oob_start, 1.0), TrackerStatus::INVALID_FEEDBACK);
    auto bad_start = q0; bad_start[8] = 1e-4;
    EXPECT_EQ(trk_neg.Init(pkg8.safety, plan8, bad_start, 1.0), TrackerStatus::INVALID_FEEDBACK);
    bad_start = q0; bad_start[7] = 0.01;
    EXPECT_EQ(trk_neg.Init(pkg8.safety, plan8, bad_start, 1.0), TrackerStatus::START_MISMATCH);
    ASSERT_EQ(trk_neg.Init(pkg8.safety, plan8, q0, -0.0), TrackerStatus::OK);
    EXPECT_FALSE(std::signbit(trk_neg.CurrentOverride()));
    TrackerStepOutputN bad_step{};
    auto bad_fbd = std::array<double, MAX_JOINTS>{}; bad_fbd[8] = 1e-4;
    EXPECT_EQ(trk_neg.Step(q0, bad_fbd, 1.0, bad_step), TrackerStatus::INVALID_FEEDBACK);
    EXPECT_TRUE(trk_neg.IsFaulted());

    RtTrajectoryTrackerN trk{};
    ASSERT_EQ(trk.Init(pkg8.safety, plan8, q0, 1.0), TrackerStatus::OK);
    RtCycle cycle(pkg8.safety);
    uint64_t now = 1000000000ULL;
    std::array<double, MAX_JOINTS> cur_q = q0, cur_qd{};
    bool held_zero = false;
    for (uint32_t k = 0, seq = 1u; k < 6000u && !trk.IsFinished(); ++k, ++seq) {
        now += pkg8.safety.cycle_ns;
        const double ovr = (k >= 120u && k < 460u) ? 0.0 : ((k >= 460u && k < 650u) ? 0.5 : 1.0);
        TrackerStepOutputN out{};
        ASSERT_EQ(trk.Step(cur_q, cur_qd, ovr, out), TrackerStatus::OK);
        if (k >= 400u && k < 460u && out.applied_override == 0.0) held_zero = true;
        RtCommandV1 cmd{};
        if (k == 0u) { auto forged = out; forged.target_q[8] = 1e-4; EXPECT_EQ(BuildTrackedCommandN(forged, seq, now, cmd), TrackerStatus::NUMERICAL_FAULT); }
        ASSERT_EQ(BuildTrackedCommandN(out, seq, now, cmd), TrackerStatus::OK);
        for (int i = 8; i < MAX_JOINTS; ++i) { EXPECT_DOUBLE_EQ(cmd.q[i], 0.0); EXPECT_DOUBLE_EQ(cmd.qd[i], 0.0); }
        const auto prep = cycle.Prepare(cmd, MakeFb(cur_q, cur_qd, seq, now), now);
        ASSERT_TRUE(prep.publish);
        ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT) << "k=" << k << " v=" << prep.safety.violation_code;
        for (int i = 0; i < MAX_JOINTS; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
    }
    EXPECT_TRUE(held_zero && trk.IsFinished());
    for (int i = 0; i < 8; ++i) { EXPECT_NEAR(cur_q[i], q1[i], 1e-9); EXPECT_NEAR(cur_qd[i], 0.0, 1e-12); }
}

TEST(MultiAxisPtpTrackerProperty, SixToElevenAxesRespectBoundsZeroBoundariesAndInactiveZero) {
    const auto pkg8 = LoadPkg8();
    uint32_t seed = 0xB1403u;
    auto rnd = [&]() { seed = 1664525u * seed + 1013904223u; return (static_cast<double>(seed) / UINT32_MAX) - 0.5; };
    for (int n = 6; n <= MAX_JOINTS; ++n) {
        SafetyConfig sc = pkg8.safety; sc.num_external_axes = n - 6; sc.num_joints = n;
        std::array<double, MAX_JOINTS> jmax{};
        for (int i = 0; i < n; ++i) {
            if (i >= 6) { sc.q_min[i] = -2.0; sc.q_max[i] = 2.0; sc.qd_max[i] = 1.4; sc.qdd_max[i] = 5.0; }
            jmax[i] = 25.0;
        }
        for (int i = n; i < MAX_JOINTS; ++i) sc.q_min[i] = sc.q_max[i] = sc.qd_max[i] = sc.qdd_max[i] = 0.0;
        const auto lim = MakeLimitsN(sc, jmax, 0.25);
        for (int tr = 0; tr < 30; ++tr) {
            JointPtpNRequest req{}; req.num_joints = n; req.plan_speed_scale = 0.95;
            for (int i = 0; i < n; ++i) { req.q0_rad[i] = 0.2 * rnd(); req.q1_rad[i] = req.q0_rad[i] + 0.15 * rnd(); }
            JointPtpNPlan plan{}; JointPtpNSample s0{}, s1{}, sm{};
            ASSERT_EQ(PlanJointPtpN(lim, req, plan), PtpNPlanStatus::OK);
            ASSERT_EQ(SampleJointPtpNStep(plan, 0, s0), SampleStatus::OK);
            ASSERT_EQ(SampleJointPtpNStep(plan, plan.num_steps, s1), SampleStatus::OK);
            ASSERT_EQ(SampleJointPtpN(plan, 0.5 * plan.total_duration, sm), SampleStatus::OK);
            for (int i = 0; i < n; ++i) {
                EXPECT_DOUBLE_EQ(s0.qd[i], 0.0); EXPECT_DOUBLE_EQ(s1.qd[i], 0.0);
                EXPECT_DOUBLE_EQ(s0.qdd[i], 0.0); EXPECT_DOUBLE_EQ(s1.qdd[i], 0.0);
                EXPECT_LE(std::abs(sm.qd[i]), lim.qd_max_rad_s[i] + 1e-9);
            }
            for (int i = n; i < MAX_JOINTS; ++i) { EXPECT_DOUBLE_EQ(sm.q[i], 0.0); EXPECT_DOUBLE_EQ(sm.qd[i], 0.0); }
        }
    }
}

TEST(MultiAxisPtpTrackerFuzz, TenThousandAdversarialRequestsAndTrackerInputsNeverCrash) {
    const auto pkg8 = LoadPkg8();
    const auto lim8 = MakeLimitsN(pkg8.safety, pkg8.motion.all_max_jerk_rad_s3);
    const std::array<double, MAX_JOINTS> q0{0, 0.35, -0.2, 0, 0.55, 0, 0.1, -0.1, 0, 0, 0};
    const std::array<double, MAX_JOINTS> q1{0.05, 0.4, -0.15, 0, 0.6, 0, 0.15, -0.05, 0, 0, 0};
    JointPtpNPlan base_plan{};
    ASSERT_EQ(PlanJointPtpN(lim8, {q0, q1, 0.95, 8, {}}, base_plan), PtpNPlanStatus::OK);
    uint64_t st = 0xB1403F00DCAFEULL;
    auto rng = [&]() { st ^= st >> 12; st ^= st << 25; st ^= st >> 27; return st * 2685821657736338717ULL; };
    for (int k = 0; k < 10000; ++k) {
        JointPtpNRequest req{q0, q1, 0.9, static_cast<int32_t>(rng() % 14ULL) - 1, {}};
        if ((rng() & 3ULL) == 0ULL) { const uint64_t b = rng(); std::memcpy(&req.q1_rad[k % MAX_JOINTS], &b, 8); }
        JointPtpNPlan p{};
        EXPECT_LE(static_cast<uint8_t>(PlanJointPtpN(lim8, req, p)), 7u);
        RtTrajectoryTrackerN trk{};
        ASSERT_EQ(trk.Init(pkg8.safety, base_plan, q0, 1.0), TrackerStatus::OK);
        auto fq = q0, fqd = std::array<double, MAX_JOINTS>{};
        double ovr = 0.5;
        if ((rng() & 3ULL) == 0ULL) { const uint64_t b = rng(); std::memcpy(&fq[k % MAX_JOINTS], &b, 8); }
        if ((rng() & 7ULL) == 0ULL) { const uint64_t b = rng(); std::memcpy(&ovr, &b, 8); }
        TrackerStepOutputN out{};
        const auto ts = trk.Step(fq, fqd, ovr, out);
        EXPECT_LE(static_cast<uint8_t>(ts), 9u);
        if (ts == TrackerStatus::OK) for (int i = 8; i < MAX_JOINTS; ++i) EXPECT_DOUBLE_EQ(out.target_q[i], 0.0);
    }
}

TEST(MultiAxisPtpTrackerTiming, SampleUnder5UsAndTrackerStepUnder15UsP99) {
    const auto pkg8 = LoadPkg8();
    const auto lim8 = MakeLimitsN(pkg8.safety, pkg8.motion.all_max_jerk_rad_s3);
    const std::array<double, MAX_JOINTS> q0{0, 0.35, -0.2, 0, 0.55, 0, 0.0, 0.0, 0, 0, 0};
    const std::array<double, MAX_JOINTS> q1{0.1, 0.45, -0.1, 0.05, 0.65, -0.1, 0.15, -0.2, 0, 0, 0};
    JointPtpNPlan plan{};
    ASSERT_EQ(PlanJointPtpN(lim8, {q0, q1, 0.98, 8, {}}, plan), PtpNPlanStatus::OK);
    RtTrajectoryTrackerN trk{};
    ASSERT_EQ(trk.Init(pkg8.safety, plan, q0, 1.0), TrackerStatus::OK);
    std::array<double, MAX_JOINTS> cur_q = q0, cur_qd{};
    std::vector<int64_t> s_ns, t_ns; s_ns.reserve(50000); t_ns.reserve(50000);
    for (int i = 0; i < 50000; ++i) {
        if (trk.IsFinished()) {
            ASSERT_EQ(trk.Init(pkg8.safety, plan, q0, 1.0), TrackerStatus::OK);
            cur_q = q0; cur_qd = {};
        }
        JointPtpNSample sp{};
        const double t_probe = ((i % 1000) / 1000.0) * plan.total_duration;
        const auto a0 = std::chrono::steady_clock::now();
        const auto ss = SampleJointPtpN(plan, t_probe, sp);
        const auto a1 = std::chrono::steady_clock::now();
        ASSERT_EQ(ss, SampleStatus::OK);
        s_ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(a1 - a0).count());
        TrackerStepOutputN out{}; RtCommandV1 cmd{};
        const double ovr = ((i & 511) < 256) ? 0.85 : 1.0;
        const auto b0 = std::chrono::steady_clock::now();
        const auto ts = trk.Step(cur_q, cur_qd, ovr, out);
        const auto bs = BuildTrackedCommandN(out, static_cast<uint32_t>(i + 1), 1000ULL, cmd);
        const auto b1 = std::chrono::steady_clock::now();
        ASSERT_EQ(ts, TrackerStatus::OK); ASSERT_EQ(bs, TrackerStatus::OK);
        cur_q = out.target_q; cur_qd = out.target_qd;
        t_ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(b1 - b0).count());
    }
    std::sort(s_ns.begin(), s_ns.end()); std::sort(t_ns.begin(), t_ns.end());
    std::cout << "PTPN_TIMING_NS sample_p50=" << s_ns[25000] << " sample_p99=" << s_ns[49500]
              << " step_p50=" << t_ns[25000] << " step_p99=" << t_ns[49500] << std::endl;
    EXPECT_LT(s_ns[49500], 5000);
    EXPECT_LT(t_ns[49500], 15000);
}
