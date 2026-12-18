#include "robotcore/rt/RtPlatformQualification.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/trajectory/JointSplinePlannerN.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcore;

trajectory::JointMotionLimitsN MakeLimits(int nj) {
    safety::SafetyConfig sc{};
    sc.num_joints = nj; sc.num_external_axes = nj - 6; sc.cycle_ns = 1000000ULL;
    std::array<double, trajectory::PTPN_MAX_JOINTS> jmax{};
    for (int i = 0; i < nj; ++i) { sc.q_min[i] = -3.0; sc.q_max[i] = 3.0; sc.qd_max[i] = 2.2; sc.qdd_max[i] = 8.0; jmax[i] = 40.0; }
    trajectory::JointMotionLimitsN lim{};
    EXPECT_EQ(trajectory::BuildJointMotionLimitsN(sc, jmax, lim), trajectory::LimitsStatus::OK);
    return lim;
}

TEST(JointSplineAndRtQualTest, UnitC2KnotContinuityExAxIgnoreAndTimeBlocks) {
    ASSERT_EQ(sizeof(safety::SafetyConfig), 792u);
    EXPECT_STREQ(trajectory::ToString(trajectory::JointSplineStatus::OK), "OK");
    const auto lim = MakeLimits(8);
    trajectory::JointSplineRequestN req{};
    req.num_joints = 8; req.knot_count = 4; req.external_axis_ignore_mask = 0x02u;
    req.q_knots_rad[0] = {0.0, -0.4, 0.3, 0.0, 0.2, 0.0, 0.10, -0.55, 0, 0, 0};
    req.q_knots_rad[1] = {0.3, -0.2, 0.5, 0.1, 0.4, -0.2, 0.35, 0.80, 0, 0, 0};
    req.q_knots_rad[2] = {0.7, 0.1, 0.4, -0.1, 0.5, -0.4, 0.60, 1.25, 0, 0, 0};
    req.q_knots_rad[3] = {1.0, 0.3, 0.2, -0.2, 0.3, -0.5, 0.85, -0.90, 0, 0, 0};
    req.use_time_blocks = true; req.segment_time_block_s = {0.6, 0.8, 0.7}; req.min_total_duration_s = 0.0;
    trajectory::JointSplinePlanN plan{};
    ASSERT_EQ(trajectory::PlanJointSplineN(lim, req, plan), trajectory::JointSplineStatus::OK);
    EXPECT_GE(plan.total_duration_s, 2.1 - 1.0e-9);
    for (uint8_t k = 1; k < plan.segment_count; ++k) {
        const double uk = plan.segments[k].u0;
        std::array<double, 11> ql{}, qr{}, d1l{}, d1r{}, d2l{}, d2r{};
        ASSERT_EQ(trajectory::EvaluateJointSplineAtParamN(plan, uk - 1.0e-9, ql, &d1l, &d2l), trajectory::SampleStatus::OK);
        ASSERT_EQ(trajectory::EvaluateJointSplineAtParamN(plan, uk + 1.0e-9, qr, &d1r, &d2r), trajectory::SampleStatus::OK);
        for (int j = 0; j < 8; ++j) {
            EXPECT_NEAR(ql[j], qr[j], 1.0e-6); EXPECT_NEAR(d1l[j], d1r[j], 1.0e-5); EXPECT_NEAR(d2l[j], d2r[j], 1.0e-4);
        }
    }
    trajectory::JointPtpNSample smid{}, send{};
    ASSERT_EQ(trajectory::SampleJointSplineN(plan, 0.37 * plan.total_duration_s, smid), trajectory::SampleStatus::OK);
    ASSERT_EQ(trajectory::SampleJointSplineN(plan, plan.total_duration_s, send), trajectory::SampleStatus::OK);
    EXPECT_EQ(smid.q[7], -0.55); EXPECT_EQ(send.q[7], -0.55); EXPECT_EQ(smid.qd[7], 0.0);
    EXPECT_NEAR(send.q[6], 0.85, 1.0e-9);
    for (int j = 8; j < 11; ++j) EXPECT_EQ(smid.q[j], 0.0);

    auto bad_lim = lim; bad_lim.valid = false;
    EXPECT_EQ(trajectory::PlanJointSplineN(bad_lim, req, plan), trajectory::JointSplineStatus::INVALID_LIMITS);
    auto bad = req; bad.q_knots_rad[1][8] = 0.01;
    EXPECT_EQ(trajectory::PlanJointSplineN(lim, bad, plan), trajectory::JointSplineStatus::INVALID_INPUT);
    bad = req; bad.external_axis_ignore_mask = 0x04u;
    EXPECT_EQ(trajectory::PlanJointSplineN(lim, bad, plan), trajectory::JointSplineStatus::INVALID_INPUT);
    bad = req; bad.q_knots_rad[1] = bad.q_knots_rad[0];
    EXPECT_EQ(trajectory::PlanJointSplineN(lim, bad, plan), trajectory::JointSplineStatus::DEGENERATE_KNOTS);
    auto corrupt_plan = plan; corrupt_plan.segments[1].m0[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(trajectory::SampleJointSplineN(corrupt_plan, 0.2, smid), trajectory::SampleStatus::INVALID_PLAN);
}

TEST(JointSplineAndRtQualTest, UnitStop2PathMaintainingBrakeAndAllRtQualFailureFlags) {
    const auto lim = MakeLimits(8);
    trajectory::JointSplineRequestN req{}; req.num_joints = 8; req.knot_count = 3;
    req.q_knots_rad[0] = {0, 0, 0, 0, 0, 0, 0, 0};
    req.q_knots_rad[1] = {0.5, -0.6, 0.4, 0.3, -0.3, 0.5, 0.4, -0.2};
    req.q_knots_rad[2] = {1.1, -0.2, 0.9, -0.2, 0.4, 0.8, 0.9, -0.5};
    trajectory::JointSplinePlanN plan{};
    ASSERT_EQ(trajectory::PlanJointSplineN(lim, req, plan), trajectory::JointSplineStatus::OK);
    const uint64_t trig_step = plan.num_steps / 3u;
    const double trig_t = static_cast<double>(trig_step) * plan.dt_s;
    trajectory::JointPtpNSample s_prev2{}, s_prev1{};
    ASSERT_EQ(trajectory::SampleJointSplineN(plan, static_cast<double>(trig_step - 1u) * plan.dt_s, s_prev2), trajectory::SampleStatus::OK);
    ASSERT_EQ(trajectory::SampleJointSplineN(plan, trig_t, s_prev1), trajectory::SampleStatus::OK);
    trajectory::PathMaintainingBrakeStateN brk{};
    ASSERT_EQ(trajectory::InitPathMaintainingBrakeN(plan, trig_t, brk), trajectory::SampleStatus::OK);
    double prev_u = brk.u; auto p2 = s_prev2.q, p1 = s_prev1.q;
    for (uint64_t steps = 0; !brk.standstill_reached && steps < 5000u; ++steps) {
        trajectory::JointPtpNSample sb{};
        ASSERT_EQ(trajectory::StepPathMaintainingBrakeN(plan, brk, sb), trajectory::SampleStatus::OK);
        EXPECT_GE(brk.u, prev_u - 1.0e-12); EXPECT_LE(brk.u, plan.total_param_u + 1.0e-12);
        std::array<double, 11> q_curve{};
        ASSERT_EQ(trajectory::EvaluateJointSplineAtParamN(plan, brk.u, q_curve), trajectory::SampleStatus::OK);
        for (int j = 0; j < 8; ++j) {
            EXPECT_NEAR(sb.q[j], q_curve[j], 1.0e-12);
            EXPECT_LE(std::fabs(sb.q[j] - p1[j]) / plan.dt_s, lim.qd_max_rad_s[j] * 1.001);
            EXPECT_LE(std::fabs(sb.q[j] - 2.0 * p1[j] + p2[j]) / (plan.dt_s * plan.dt_s), lim.qdd_max_rad_s2[j] * 1.002);
        }
        prev_u = brk.u; p2 = p1; p1 = sb.q;
    }
    ASSERT_TRUE(brk.standstill_reached);
    for (int j = 0; j < 8; ++j) EXPECT_LE(std::fabs(p1[j] - p2[j]) / plan.dt_s, lim.qdd_max_rad_s2[j] * plan.dt_s * 1.01 + 1.0e-7);

    const auto san = rt::SanitizeRtLoopConfig({2048, 99, 4096u, true, {}});
    EXPECT_EQ(san.sched_fifo_priority, 90); EXPECT_EQ(san.cpu_core, 1023); EXPECT_EQ(san.stack_prefault_kb, 1024u);
    int64_t sec = 0, nsec = 0;
    ASSERT_TRUE(rt::SplitAbsMonotonicNs(2500000123ULL, sec, nsec));
    EXPECT_EQ(sec, 2); EXPECT_EQ(nsec, 500000123);
    const auto plat = rt::ActivateCurrentThreadRt(san);
    safety::RtCycleTimingStatsPod stats{1000000ULL, 60000ULL, 0ULL, 995000ULL, 1000000ULL, 1005000ULL, 1012000ULL, 1030000ULL,
                                        1080000ULL, 12000ULL, 80000ULL, 40000ULL, 90000ULL, 512u, true, {}};
    const rt::RtQualificationGatePod strict_gate{};
    EXPECT_EQ(rt::EvaluateRtQualificationGate(plat, stats, {0ULL, 50000ULL, 250000ULL, 0.5, true, {}}).failure_mask, rt::RT_QUAL_FAIL_INVALID_GATE);
    auto inv_st = stats; inv_st.p99_work_ns = 200000ULL;
    EXPECT_EQ(rt::EvaluateRtQualificationGate(plat, inv_st, strict_gate).failure_mask, rt::RT_QUAL_FAIL_INVALID_STATS);
    auto sim_linux = plat;
    sim_linux.preempt_rt_detected = true; sim_linux.mlockall_active = true; sim_linux.rt_priority_active = true; sim_linux.active_rt_priority = 80;
    EXPECT_TRUE(rt::EvaluateRtQualificationGate(sim_linux, stats, strict_gate).hard_rt_qualified);
    auto sim_tier_gate = strict_gate; sim_tier_gate.require_preempt_rt_host = false;
    const auto v_nonrt_gate = rt::EvaluateRtQualificationGate(sim_linux, stats, sim_tier_gate);
    EXPECT_TRUE(v_nonrt_gate.timing_tier_passed); EXPECT_FALSE(v_nonrt_gate.hard_rt_qualified);

    auto bad_host = sim_linux; bad_host.preempt_rt_detected = false; bad_host.mlockall_active = false; bad_host.active_rt_priority = 99;
    auto bad_st = stats; bad_st.total_cycles = 1000ULL; bad_st.overrun_cycles = 2ULL; bad_st.p99_jitter_ns = 60000ULL; bad_st.max_jitter_ns = 300000ULL; bad_st.max_work_ns = 600000ULL;
    const auto v_all = rt::EvaluateRtQualificationGate(bad_host, bad_st, strict_gate);
    constexpr uint32_t kAll8 = rt::RT_QUAL_FAIL_NOT_PREEMPT_RT | rt::RT_QUAL_FAIL_MLOCKALL_INACTIVE | rt::RT_QUAL_FAIL_RT_PRIO_INACTIVE |
                               rt::RT_QUAL_FAIL_INSUFFICIENT_SAMPLES | rt::RT_QUAL_FAIL_OVERRUNS_NONZERO | rt::RT_QUAL_FAIL_JITTER_P99_EXCEEDED |
                               rt::RT_QUAL_FAIL_JITTER_MAX_EXCEEDED | rt::RT_QUAL_FAIL_WORK_BUDGET_EXCEEDED;
    EXPECT_EQ(v_all.failure_mask, kAll8); EXPECT_EQ(v_all.failure_count, 8u); EXPECT_FALSE(v_all.timing_tier_passed); EXPECT_FALSE(v_all.hard_rt_qualified);
}

TEST(JointSplineAndRtQualTest, PropertyKinodynamicBoundsAndCitardauqOvershootRejection) {
    const auto lim6 = MakeLimits(6), lim = MakeLimits(7);
    trajectory::JointSplineRequestN tb_over{};
    tb_over.num_joints = 6; tb_over.knot_count = 4; tb_over.use_time_blocks = true; tb_over.segment_time_block_s = {0.001, 0.001, 0.001};
    tb_over.q_knots_rad[0] = {-2.05, 0, 0, 0, 0, 0}; tb_over.q_knots_rad[1] = {2.95, 0.1, 0, 0, 0, 0};
    tb_over.q_knots_rad[2] = {2.95, 0.2, 0, 0, 0, 0}; tb_over.q_knots_rad[3] = {-2.05 + 1.5e-13, 0.3, 0, 0, 0, 0};
    trajectory::JointSplinePlanN plan{};
    EXPECT_EQ(trajectory::PlanJointSplineN(lim6, tb_over, plan), trajectory::JointSplineStatus::OUT_OF_JOINT_LIMITS);

    std::mt19937_64 rng(0xB1901ULL);
    std::uniform_real_distribution<double> step_d(-0.35, 0.35), scale_d(0.35, 1.0);
    for (int trial = 0; trial < 35; ++trial) {
        trajectory::JointSplineRequestN req{};
        req.num_joints = 7; req.knot_count = 5; req.plan_speed_scale = scale_d(rng); req.accel_jerk_scale = scale_d(rng);
        for (uint8_t k = 1; k < req.knot_count; ++k) {
            req.q_knots_rad[k] = req.q_knots_rad[k - 1u];
            for (int j = 0; j < 7; ++j) req.q_knots_rad[k][j] += step_d(rng);
            req.q_knots_rad[k][0] += 0.15;
        }
        ASSERT_EQ(trajectory::PlanJointSplineN(lim, req, plan), trajectory::JointSplineStatus::OK);
        for (int s = 0; s <= 64; ++s) {
            trajectory::JointPtpNSample smp{};
            ASSERT_EQ(trajectory::SampleJointSplineN(plan, (plan.total_duration_s * s) / 64.0, smp), trajectory::SampleStatus::OK);
            for (int j = 0; j < 7; ++j) {
                EXPECT_GE(smp.q[j], lim.q_min_rad[j]); EXPECT_LE(smp.q[j], lim.q_max_rad[j]);
                EXPECT_LE(std::fabs(smp.qd[j]), lim.qd_max_rad_s[j] * req.plan_speed_scale * 1.001);
                EXPECT_LE(std::fabs(smp.qdd[j]), lim.qdd_max_rad_s2[j] * req.accel_jerk_scale * 1.001);
                EXPECT_LE(std::fabs(smp.qddd[j]), 40.0 * req.accel_jerk_scale * 1.001);
            }
        }
    }
}

TEST(JointSplineAndRtQualTest, Fuzz10kNoCrashAndTimingP50Under10UsP99Under15Us) {
    const auto lim = MakeLimits(8);
    std::mt19937_64 rng(0xF022B19ULL);
    std::uniform_real_distribution<double> val_d(-5.0, 5.0);
    const double specials[] = {0.0, -0.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
    trajectory::JointSplinePlanN plan{};
    for (int i = 0; i < 10000; ++i) {
        trajectory::JointSplineRequestN req{};
        req.num_joints = 6 + (i % 6); req.knot_count = static_cast<uint8_t>(i % 35);
        req.plan_speed_scale = (i % 17 == 0) ? specials[i % 4] : std::fabs(val_d(rng)) * 0.25;
        req.accel_jerk_scale = (i % 19 == 0) ? specials[(i + 1) % 4] : std::fabs(val_d(rng)) * 0.25;
        req.external_axis_ignore_mask = static_cast<uint8_t>(i & 0x3Fu);
        for (uint8_t k = 0; k < std::min<uint8_t>(req.knot_count, 6u); ++k)
            for (int j = 0; j < 11; ++j) req.q_knots_rad[k][j] = (i % 23 == 0 && j == 0) ? specials[i % 4] : val_d(rng) * 0.4;
        if (trajectory::PlanJointSplineN(lim, req, plan) == trajectory::JointSplineStatus::OK) {
            trajectory::JointPtpNSample smp{}; trajectory::PathMaintainingBrakeStateN brk{};
            EXPECT_EQ(trajectory::SampleJointSplineN(plan, 0.5 * plan.total_duration_s, smp), trajectory::SampleStatus::OK);
            EXPECT_EQ(trajectory::InitPathMaintainingBrakeN(plan, 0.5 * plan.total_duration_s, brk), trajectory::SampleStatus::OK);
            EXPECT_EQ(trajectory::StepPathMaintainingBrakeN(plan, brk, smp), trajectory::SampleStatus::OK);
        }
        rt::RtQualificationGatePod g{static_cast<uint64_t>(i * 10), 50000ULL, 250000ULL, (i % 13 == 0) ? specials[i % 4] : 0.5, (i & 1) != 0, {}};
        safety::RtCycleTimingStatsPod st_pod{}; st_pod.valid = (i % 3 != 0); st_pod.target_period_ns = 1000000ULL; st_pod.total_cycles = 70000ULL; st_pod.sample_count = 1u;
        const auto vd = rt::EvaluateRtQualificationGate(rt::ProbeRtPlatform(), st_pod, g);
        if (!g.require_preempt_rt_host) EXPECT_FALSE(vd.hard_rt_qualified);
#ifdef _WIN32
        EXPECT_FALSE(vd.hard_rt_qualified);
#endif
    }

    trajectory::JointSplineRequestN vreq{}; vreq.num_joints = 8; vreq.knot_count = 5;
    for (uint8_t k = 0; k < 5; ++k) for (int j = 0; j < 8; ++j) vreq.q_knots_rad[k][j] = 0.18 * k * ((j & 1) ? -1.0 : 1.0);
    ASSERT_EQ(trajectory::PlanJointSplineN(lim, vreq, plan), trajectory::JointSplineStatus::OK);
    std::vector<double> smp_us(20000), brk_us(20000); trajectory::JointPtpNSample sink{}; trajectory::PathMaintainingBrakeStateN bstate{};
    ASSERT_EQ(trajectory::InitPathMaintainingBrakeN(plan, 0.4 * plan.total_duration_s, bstate), trajectory::SampleStatus::OK);
    const auto bstate0 = bstate;
    for (std::size_t i = 0; i < smp_us.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(trajectory::SampleJointSplineN(plan, (plan.total_duration_s * (i % 512u)) / 512.0, sink), trajectory::SampleStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        bstate = bstate0;
        ASSERT_EQ(trajectory::StepPathMaintainingBrakeN(plan, bstate, sink), trajectory::SampleStatus::OK);
        const auto t2 = std::chrono::steady_clock::now();
        smp_us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
        brk_us[i] = std::chrono::duration<double, std::micro>(t2 - t1).count();
    }
    std::sort(smp_us.begin(), smp_us.end()); std::sort(brk_us.begin(), brk_us.end());
    EXPECT_LT(smp_us[smp_us.size() / 2u], 10.0);
    EXPECT_LT(smp_us[static_cast<std::size_t>(0.99 * (smp_us.size() - 1u))], 15.0);
    EXPECT_LT(brk_us[static_cast<std::size_t>(0.99 * (brk_us.size() - 1u))], 15.0);
}
}  // namespace
