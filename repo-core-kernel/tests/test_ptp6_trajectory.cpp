#include "../src/trajectory/JointPtp6.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <utility>
#include <vector>

using namespace robotcore::trajectory;
using namespace robotcore::safety;
using namespace robotcore::rt;

namespace {
SafetyConfig MakeValidSafetyConfig(uint64_t cycle_ns = 1000000ULL, Strictness strict = Strictness::HARD_REJECT) {
    SafetyConfig cfg{}; cfg.num_joints = 6; cfg.cycle_ns = cycle_ns;
    cfg.stale_feedback_ns = 5 * cycle_ns; cfg.stale_command_ns = 2 * cycle_ns;
    cfg.strictness = strict; cfg.check_velocity = true; cfg.check_acceleration = true;
    const double q_lo[6] = {-3.14, -2.09, -2.61, -3.14, -2.09, -6.28};
    const double q_hi[6] = {3.14, 2.09, 2.61, 3.14, 2.09, 6.28};
    const double qd[6] = {3.0, 2.5, 2.5, 4.0, 4.0, 5.0}, qdd[6] = {6.0, 5.0, 5.0, 8.0, 8.0, 10.0};
    for (int i = 0; i < 6; ++i) { cfg.q_min[i] = q_lo[i]; cfg.q_max[i] = q_hi[i]; cfg.qd_max[i] = qd[i]; cfg.qdd_max[i] = qdd[i]; }
    return cfg;
}
std::array<double, 6> DefaultJerkLimits() { return {20.0, 15.0, 15.0, 25.0, 25.0, 30.0}; }
JointMotionLimits6 MakeValidLimits(uint64_t cycle_ns = 1000000ULL) {
    JointMotionLimits6 lim{};
    EXPECT_EQ(BuildJointMotionLimits6(MakeValidSafetyConfig(cycle_ns), DefaultJerkLimits(), lim), LimitsStatus::OK);
    return lim;
}
void ExpectSampleEq(const JointPtp6Sample& a, const JointPtp6Sample& b) {
    EXPECT_EQ(a.q, b.q); EXPECT_EQ(a.qd, b.qd); EXPECT_EQ(a.qdd, b.qdd); EXPECT_EQ(a.qddd, b.qddd);
}
void ExpectLimitsEq(const JointMotionLimits6& a, const JointMotionLimits6& b) {
    EXPECT_EQ(a.valid, b.valid); EXPECT_EQ(a.cycle_ns, b.cycle_ns); EXPECT_DOUBLE_EQ(a.dt_s, b.dt_s);
    EXPECT_EQ(a.q_min_rad, b.q_min_rad); EXPECT_EQ(a.q_max_rad, b.q_max_rad);
    EXPECT_EQ(a.qd_max_rad_s, b.qd_max_rad_s); EXPECT_EQ(a.qdd_max_rad_s2, b.qdd_max_rad_s2);
    EXPECT_EQ(a.qddd_max_rad_s3, b.qddd_max_rad_s3);
}
void CheckSampleBounds(const JointPtp6Sample& s, const JointMotionLimits6& lim) {
    for (int i = 0; i < 6; ++i) {
        ASSERT_TRUE(std::isfinite(s.q[i]) && std::isfinite(s.qd[i]) && std::isfinite(s.qdd[i]) && std::isfinite(s.qddd[i]));
        EXPECT_GE(s.q[i], lim.q_min_rad[i] - 1e-9); EXPECT_LE(s.q[i], lim.q_max_rad[i] + 1e-9);
        EXPECT_LE(std::abs(s.qd[i]), lim.qd_max_rad_s[i] * (1.0 + 1e-8) + 1e-9);
        EXPECT_LE(std::abs(s.qdd[i]), lim.qdd_max_rad_s2[i] * (1.0 + 1e-8) + 1e-9);
        EXPECT_LE(std::abs(s.qddd[i]), lim.qddd_max_rad_s3[i] * (1.0 + 1e-8) + 1e-9);
    }
}
JointPtp6Sample MakeSentinel() {
    JointPtp6Sample s{}; s.q.fill(11.1); s.qd.fill(-22.2); s.qdd.fill(33.3); s.qddd.fill(-44.4); return s;
}
}  // namespace

TEST(JointPtp6Unit, LimitsBuilderFailClosedAndStatusStrings) {
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(JointMotionLimits6{}.valid);

    JointMotionLimits6 lim = MakeValidLimits();
    const JointMotionLimits6 saved = lim;
    auto check_bad_cfg = [&](auto mutator, LimitsStatus expected) {
        auto cfg = MakeValidSafetyConfig(); mutator(cfg);
        EXPECT_EQ(BuildJointMotionLimits6(cfg, DefaultJerkLimits(), lim), expected);
        ExpectLimitsEq(lim, saved);
    };
    check_bad_cfg([](auto& c) { c.num_joints = 7; }, LimitsStatus::UNSUPPORTED_JOINT_COUNT);
    check_bad_cfg([](auto& c) { c.cycle_ns = 0; }, LimitsStatus::INVALID_CYCLE);
    check_bad_cfg([](auto& c) { c.cycle_ns = 1000000001ULL; }, LimitsStatus::INVALID_CYCLE);
    check_bad_cfg([](auto& c) { c.q_min[0] = c.q_max[0]; }, LimitsStatus::INVALID_SAFETY_CONFIG);
    check_bad_cfg([](auto& c) { c.qd_max[1] = 0.0; }, LimitsStatus::INVALID_SAFETY_CONFIG);
    check_bad_cfg([nan_v](auto& c) { c.qdd_max[2] = nan_v; }, LimitsStatus::INVALID_SAFETY_CONFIG);

    for (double bj : {0.0, -1.0, nan_v, inf_v}) {
        auto jrk = DefaultJerkLimits(); jrk[3] = bj;
        EXPECT_EQ(BuildJointMotionLimits6(MakeValidSafetyConfig(), jrk, lim), LimitsStatus::INVALID_JERK_LIMITS);
    }
    JointMotionCap6 cap{{1.5, 1.5, 1.5, 2.0, 2.0, 2.0}, {3.0, 3.0, 3.0, 4.0, 4.0, 4.0}};
    JointMotionLimits6 capped{};
    ASSERT_EQ(BuildJointMotionLimits6(MakeValidSafetyConfig(), DefaultJerkLimits(), capped, &cap), LimitsStatus::OK);
    EXPECT_DOUBLE_EQ(capped.qd_max_rad_s[0], 1.5); EXPECT_DOUBLE_EQ(capped.qdd_max_rad_s2[5], 4.0);
    auto check_bad_cap = [&](auto mutator, LimitsStatus expected) {
        auto c = cap; mutator(c);
        EXPECT_EQ(BuildJointMotionLimits6(MakeValidSafetyConfig(), DefaultJerkLimits(), lim, &c), expected);
        ExpectLimitsEq(lim, saved);
    };
    check_bad_cap([](auto& c) { c.qd_max_rad_s[0] = 3.01; }, LimitsStatus::CAP_EXCEEDS_SAFETY);
    check_bad_cap([](auto& c) { c.qdd_max_rad_s2[5] = 10.01; }, LimitsStatus::CAP_EXCEEDS_SAFETY);
    check_bad_cap([inf_v](auto& c) { c.qd_max_rad_s[0] = inf_v; }, LimitsStatus::INVALID_CAP);
    check_bad_cap([](auto& c) { c.qdd_max_rad_s2[5] = 0.0; }, LimitsStatus::INVALID_CAP);

    const std::pair<LimitsStatus, const char*> lmap[] = {
        {LimitsStatus::OK, "OK"}, {LimitsStatus::UNSUPPORTED_JOINT_COUNT, "UNSUPPORTED_JOINT_COUNT"},
        {LimitsStatus::INVALID_CYCLE, "INVALID_CYCLE"}, {LimitsStatus::INVALID_SAFETY_CONFIG, "INVALID_SAFETY_CONFIG"},
        {LimitsStatus::INVALID_JERK_LIMITS, "INVALID_JERK_LIMITS"}, {LimitsStatus::INVALID_CAP, "INVALID_CAP"},
        {LimitsStatus::CAP_EXCEEDS_SAFETY, "CAP_EXCEEDS_SAFETY"}, {static_cast<LimitsStatus>(255), "UNKNOWN"}};
    for (const auto& kv : lmap) EXPECT_STREQ(ToString(kv.first), kv.second);
    const std::pair<Ptp6PlanStatus, const char*> pmap[] = {
        {Ptp6PlanStatus::OK, "OK"}, {Ptp6PlanStatus::INVALID_LIMITS, "INVALID_LIMITS"},
        {Ptp6PlanStatus::INVALID_SPEED_SCALE, "INVALID_SPEED_SCALE"}, {Ptp6PlanStatus::INVALID_INPUT, "INVALID_INPUT"},
        {Ptp6PlanStatus::OUT_OF_JOINT_LIMITS, "OUT_OF_JOINT_LIMITS"}, {Ptp6PlanStatus::AXIS_PLAN_FAILED, "AXIS_PLAN_FAILED"},
        {Ptp6PlanStatus::STEP_COUNT_OVERFLOW, "STEP_COUNT_OVERFLOW"}, {Ptp6PlanStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"},
        {static_cast<Ptp6PlanStatus>(255), "UNKNOWN"}};
    for (const auto& kv : pmap) EXPECT_STREQ(ToString(kv.first), kv.second);
}

TEST(JointPtp6Unit, IndependentChainRuleOracleMixedDirectionsSlowAxisAndGrids) {
    JointMotionLimits6 lim = MakeValidLimits(4000000ULL);
    JointPtp6Request req{{0.5, -0.4, 1.0, -1.2, 0.25, 0.0}, {-1.0, 0.8, 1.0, 0.6, 0.25, -2.5}, 0.5};
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, req, plan), Ptp6PlanStatus::OK);
    ASSERT_TRUE(plan.valid);

    std::array<DoubleSScalarPlan, 6> ref_axes{};
    double max_cand = 0.0;
    for (int i = 0; i < 6; ++i) {
        ASSERT_EQ(PlanRestToRest({req.q0_rad[i], req.q1_rad[i], lim.qd_max_rad_s[i],
                                  lim.qdd_max_rad_s2[i], lim.qddd_max_rad_s3[i]}, ref_axes[i]), PlanStatus::OK);
        max_cand = std::max(max_cand, ref_axes[i].total_duration / req.plan_speed_scale);
    }
    const uint64_t expected_steps = static_cast<uint64_t>(std::ceil(max_cand / 0.004));
    EXPECT_EQ(plan.num_steps, expected_steps);
    EXPECT_DOUBLE_EQ(plan.total_duration, static_cast<double>(expected_steps) * 0.004);
    EXPECT_GE(plan.total_duration, max_cand);

    // Frozen snapshot check (CASE-17): mutating limits after plan must not affect Sample.
    lim.qd_max_rad_s.fill(0.01); lim.valid = false;

    std::vector<uint64_t> steps;
    const uint64_t stride = std::max<uint64_t>(1, plan.num_steps / 25);
    for (uint64_t k = 0; k < plan.num_steps; k += stride) steps.push_back(k);
    steps.push_back(plan.num_steps);  // Always verify exact terminal step k == num_steps.
    for (uint64_t k : steps) {
        JointPtp6Sample s{};
        ASSERT_EQ(SampleJointPtp6Step(plan, k, s), SampleStatus::OK);
        const double t = (k == plan.num_steps) ? plan.total_duration : static_cast<double>(k) * 0.004;
        for (int i = 0; i < 6; ++i) {
            if (req.q0_rad[i] == req.q1_rad[i]) {
                EXPECT_DOUBLE_EQ(s.q[i], req.q0_rad[i]); EXPECT_DOUBLE_EQ(s.qd[i], 0.0);
                EXPECT_DOUBLE_EQ(s.qdd[i], 0.0); EXPECT_DOUBLE_EQ(s.qddd[i], 0.0);
            } else {
                const double r = ref_axes[i].total_duration / plan.total_duration;
                DoubleSScalarSample nat{};
                ASSERT_EQ(Sample(ref_axes[i], std::min(r * t, ref_axes[i].total_duration), nat), SampleStatus::OK);
                EXPECT_NEAR(s.q[i], nat.q, 1e-11); EXPECT_NEAR(s.qd[i], r * nat.v, 1e-10);
                EXPECT_NEAR(s.qdd[i], r * r * nat.a, 1e-9); EXPECT_NEAR(s.qddd[i], r * r * r * nat.j, 1e-8);
            }
        }
    }

    const double t_mid = 0.37 * plan.total_duration, h = 1e-6;
    JointPtp6Sample sm{}, sp{}, sc{};
    ASSERT_EQ(SampleJointPtp6(plan, t_mid - h, sm), SampleStatus::OK);
    ASSERT_EQ(SampleJointPtp6(plan, t_mid + h, sp), SampleStatus::OK);
    ASSERT_EQ(SampleJointPtp6(plan, t_mid, sc), SampleStatus::OK);
    for (int i = 0; i < 6; ++i) {
        EXPECT_NEAR((sp.q[i] - sm.q[i]) / (2.0 * h), sc.qd[i], 1e-6);
        EXPECT_NEAR((sp.qd[i] - sm.qd[i]) / (2.0 * h), sc.qdd[i], 1e-5);
    }

    // CASE-15: tiny move on slow axis 5 stretches common T and reaches 1e-3 accurately.
    auto slow_cfg = MakeValidSafetyConfig(1000000ULL);
    slow_cfg.qd_max[5] = 1e-4; slow_cfg.qdd_max[5] = 1e-4;
    auto slow_jerk = DefaultJerkLimits(); slow_jerk[5] = 1e-4;
    JointMotionLimits6 slow_lim{};
    ASSERT_EQ(BuildJointMotionLimits6(slow_cfg, slow_jerk, slow_lim), LimitsStatus::OK);
    JointPtp6Plan slow_plan{};
    ASSERT_EQ(PlanJointPtp6(slow_lim, {{0,0,0,0,0,0}, {0.5,0,0,0,0,1e-3}, 1.0}, slow_plan), Ptp6PlanStatus::OK);
    EXPECT_GT(slow_plan.total_duration, 10.0); EXPECT_GT(slow_plan.time_scale[5], 0.99);
    JointPtp6Sample sl_mid{}, sl_end{};
    ASSERT_EQ(SampleJointPtp6(slow_plan, 0.5 * slow_plan.total_duration, sl_mid), SampleStatus::OK);
    ASSERT_EQ(SampleJointPtp6(slow_plan, slow_plan.total_duration, sl_end), SampleStatus::OK);
    EXPECT_NEAR(sl_mid.q[5], 0.5e-3, 1e-9); EXPECT_DOUBLE_EQ(sl_end.q[5], 1e-3);

    // CASE-16: 4 / 7.5 / 20 ms grids never shorten native T; all-stationary is valid T=0.
    for (uint64_t cyc : {4000000ULL, 7500000ULL, 20000000ULL}) {
        JointPtp6Plan gp{};
        ASSERT_EQ(PlanJointPtp6(MakeValidLimits(cyc), {{0,0,0,0,0,0}, {0.4,-0.3,0.2,0.1,0.5,-0.2}, 0.75}, gp), Ptp6PlanStatus::OK);
        EXPECT_DOUBLE_EQ(gp.total_duration, static_cast<double>(gp.num_steps) * (static_cast<double>(cyc) * 1e-9));
        for (int i = 0; i < 6; ++i) EXPECT_GE(gp.total_duration, gp.axes[i].total_duration);
    }
    JointPtp6Plan stat{};
    ASSERT_EQ(PlanJointPtp6(MakeValidLimits(), {{0.1,-0.2,0.3,-0.4,0.5,-0.6}, {0.1,-0.2,0.3,-0.4,0.5,-0.6}, 1.0}, stat), Ptp6PlanStatus::OK);
    EXPECT_EQ(stat.num_steps, 0ULL); EXPECT_DOUBLE_EQ(stat.total_duration, 0.0);
    JointPtp6Sample ss{};
    ASSERT_EQ(SampleJointPtp6Step(stat, 0, ss), SampleStatus::OK);
    EXPECT_DOUBLE_EQ(ss.q[0], 0.1); EXPECT_DOUBLE_EQ(ss.qd[0], 0.0);
}

TEST(JointPtp6Unit, FailClosedValidationOverflowCorruptionAndImmutability) {
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();
    const JointPtp6Sample sentinel = MakeSentinel();
    JointPtp6Sample out = sentinel;

    EXPECT_EQ(SampleJointPtp6(JointPtp6Plan{}, 0.0, out), SampleStatus::INVALID_PLAN); ExpectSampleEq(out, sentinel);
    EXPECT_EQ(SampleJointPtp6Step(JointPtp6Plan{}, 0, out), SampleStatus::INVALID_PLAN); ExpectSampleEq(out, sentinel);

    const auto lim = MakeValidLimits();
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, {{0,0,0,0,0,0}, {0.5,-0.5,0.0,0.1,-0.1,0.3}, 1.0}, plan), Ptp6PlanStatus::OK);
    const double saved_dur = plan.total_duration;
    const uint64_t saved_steps = plan.num_steps;

    EXPECT_EQ(PlanJointPtp6(JointMotionLimits6{}, {{0,0,0,0,0,0}, {0,0,0,0,0,0}, 1.0}, plan), Ptp6PlanStatus::INVALID_LIMITS);
    for (double bad_s : {0.0, -0.5, 1.0001, nan_v, inf_v}) {
        EXPECT_EQ(PlanJointPtp6(lim, {{0,0,0,0,0,0}, {0.1,0,0,0,0,0}, bad_s}, plan), Ptp6PlanStatus::INVALID_SPEED_SCALE);
    }
    EXPECT_EQ(PlanJointPtp6(lim, {{4.0,nan_v,0,0,0,0}, {0,0,0,0,0,0}, 1.0}, plan), Ptp6PlanStatus::INVALID_INPUT);
    EXPECT_EQ(PlanJointPtp6(lim, {{0,0,0,0,0,0}, {4.0,0,0,0,0,0}, 1.0}, plan), Ptp6PlanStatus::OUT_OF_JOINT_LIMITS);
    EXPECT_EQ(PlanJointPtp6(MakeValidLimits(1ULL), {{0,0,0,0,0,0}, {1.0,0,0,0,0,0}, 1e-10}, plan), Ptp6PlanStatus::STEP_COUNT_OVERFLOW);
    EXPECT_DOUBLE_EQ(plan.total_duration, saved_dur); EXPECT_EQ(plan.num_steps, saved_steps);

    for (double bad_t : {nan_v, inf_v, -inf_v}) {
        out = sentinel; EXPECT_EQ(SampleJointPtp6(plan, bad_t, out), SampleStatus::NONFINITE_TIME); ExpectSampleEq(out, sentinel);
    }
    for (double oor_t : {-1e-12, std::nextafter(plan.total_duration, inf_v), plan.total_duration + 1.0}) {
        out = sentinel; EXPECT_EQ(SampleJointPtp6(plan, oor_t, out), SampleStatus::OUT_OF_RANGE); ExpectSampleEq(out, sentinel);
    }
    out = sentinel; EXPECT_EQ(SampleJointPtp6Step(plan, plan.num_steps + 1, out), SampleStatus::OUT_OF_RANGE); ExpectSampleEq(out, sentinel);

    // Corrupted plan invariants (incl. in-range tampered time_scale & stationary q0!=q1) fail closed.
    auto check_corrupt = [&](auto mutator) {
        JointPtp6Plan c = plan; mutator(c); out = sentinel;
        EXPECT_EQ(SampleJointPtp6(c, 0.5 * plan.total_duration, out), SampleStatus::INVALID_PLAN);
        ExpectSampleEq(out, sentinel);
    };
    check_corrupt([](auto& c) { c.time_scale[0] = 1.05; });
    check_corrupt([](auto& c) { c.time_scale[0] *= 0.5; });
    check_corrupt([](auto& c) { c.dt_s *= 2.0; });
    check_corrupt([](auto& c) { c.num_steps += 1; });
    check_corrupt([](auto& c) { c.axes[0].valid = false; });
    check_corrupt([](auto& c) { c.axes[2].q1 = 0.25; });
}

TEST(JointPtp6Property, BoundsSynchronizedArrivalAndExactPerPhaseSimpsonIntegration) {
    const auto lim = MakeValidLimits(2000000ULL);
    const JointPtp6Request reqs[] = {
        {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, {1.2, -0.9, 1.5, -2.0, 0.8, 3.0}, 1.0},
        {{-1.5, 1.0, -0.8, 2.0, -1.0, -4.0}, {1.5, -1.0, 0.8, -2.0, 1.0, 4.0}, 0.25},
        {{0.2, 0.3, 0.4, 0.5, 0.6, 0.7}, {0.2 + 1e-4, 0.3, -0.4, 0.5, 0.6 - 1e-5, 0.7}, 0.8},
    };
    for (const auto& req : reqs) {
        JointPtp6Plan plan{};
        ASSERT_EQ(PlanJointPtp6(lim, req, plan), Ptp6PlanStatus::OK);

        // Synchronized arrival at t=0, T_minus, and T_common across all 6 axes (incl. stationary).
        JointPtp6Sample s0{}, s_minus{}, s_end{};
        ASSERT_EQ(SampleJointPtp6(plan, 0.0, s0), SampleStatus::OK);
        ASSERT_EQ(SampleJointPtp6(plan, std::nextafter(plan.total_duration, 0.0), s_minus), SampleStatus::OK);
        ASSERT_EQ(SampleJointPtp6(plan, plan.total_duration, s_end), SampleStatus::OK);
        CheckSampleBounds(s0, lim); CheckSampleBounds(s_minus, lim); CheckSampleBounds(s_end, lim);
        for (int i = 0; i < 6; ++i) {
            EXPECT_DOUBLE_EQ(s0.q[i], req.q0_rad[i]); EXPECT_DOUBLE_EQ(s0.qd[i], 0.0);
            EXPECT_DOUBLE_EQ(s0.qdd[i], 0.0); EXPECT_DOUBLE_EQ(s0.qddd[i], 0.0);
            EXPECT_DOUBLE_EQ(s_end.q[i], req.q1_rad[i]); EXPECT_DOUBLE_EQ(s_end.qd[i], 0.0);
            EXPECT_DOUBLE_EQ(s_end.qdd[i], 0.0); EXPECT_DOUBLE_EQ(s_end.qddd[i], 0.0);
            EXPECT_NEAR(s_minus.q[i], req.q1_rad[i], 1e-8); EXPECT_NEAR(s_minus.qd[i], 0.0, 1e-8);
            EXPECT_NEAR(s_minus.qdd[i], 0.0, 1e-7); EXPECT_GE(plan.total_duration, plan.axes[i].total_duration);
            if (plan.time_scale[i] == 0.0) continue;
            const double inv_r = 1.0 / plan.time_scale[i];
            double int_q = 0.0, int_v = 0.0, int_a = 0.0;
            for (int k = 0; k < DOUBLE_S_NUM_PHASES; ++k) {
                const double t0 = std::min(plan.axes[i].knot_t[k] * inv_r, plan.total_duration);
                const double t1 = std::min(plan.axes[i].knot_t[k + 1] * inv_r, plan.total_duration);
                const double h = t1 - t0; if (h <= 0.0) continue;
                JointPtp6Sample sa{}, sm{}, sb{};
                ASSERT_EQ(SampleJointPtp6(plan, t0, sa), SampleStatus::OK);
                ASSERT_EQ(SampleJointPtp6(plan, t0 + 0.5 * h, sm), SampleStatus::OK);
                ASSERT_EQ(SampleJointPtp6(plan, std::nextafter(t1, t0), sb), SampleStatus::OK);
                CheckSampleBounds(sa, lim); CheckSampleBounds(sm, lim); CheckSampleBounds(sb, lim);
                int_q += (h / 6.0) * (sa.qd[i] + 4.0 * sm.qd[i] + sb.qd[i]);
                int_v += (h / 6.0) * (sa.qdd[i] + 4.0 * sm.qdd[i] + sb.qdd[i]);
                int_a += h * sm.qddd[i];
            }
            EXPECT_NEAR(int_q, req.q1_rad[i] - req.q0_rad[i], 1e-8);
            EXPECT_NEAR(int_v, 0.0, 1e-8); EXPECT_NEAR(int_a, 0.0, 1e-7);
        }
    }
}

TEST(JointPtp6Fuzz, TenThousandSeededTrialsAcrossLimitsPlanAndSamplers) {
    std::mt19937_64 rng(0xE17A6706ULL);
    const auto lim = MakeValidLimits(1000000ULL);
    JointPtp6Plan baseline{};
    ASSERT_EQ(PlanJointPtp6(lim, {{0,0,0,0,0,0}, {0.3,-0.3,0.2,-0.2,0.1,-0.1}, 1.0}, baseline), Ptp6PlanStatus::OK);
    std::uniform_real_distribution<double> u_unit(-0.2, 1.2), u_scale(0.05, 1.0);
    std::uniform_int_distribution<int> u_spec(0, 5), u_ax(0, 5), u_ch(0, 12), u_step_mode(0, 4);
    const double specials[] = {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::max()};
    const JointPtp6Sample sentinel = MakeSentinel();
    uint32_t ok_plans = 0, lim_hits[6]{}, scale_hits[6]{}, q_hits[6]{}, t_hits[6]{}, step_hits[5]{};

    for (int i = 0; i < 10000; ++i) {
        if (i % 40 == 0) {
            const int lidx = (i / 40) % 6;
            ++lim_hits[lidx];
            auto jrk = DefaultJerkLimits(); jrk[u_ax(rng)] = specials[lidx];
            JointMotionLimits6 tmp = lim;
            const LimitsStatus lst = BuildJointMotionLimits6(MakeValidSafetyConfig(), jrk, tmp);
            if (lidx < 5) { ASSERT_EQ(lst, LimitsStatus::INVALID_JERK_LIMITS); ExpectLimitsEq(tmp, lim); }
            else { ASSERT_EQ(lst, LimitsStatus::OK); }
        }
        JointPtp6Request req{}; req.plan_speed_scale = u_scale(rng);
        for (int j = 0; j < 6; ++j) {
            std::uniform_real_distribution<double> u_q(lim.q_min_rad[j], lim.q_max_rad[j]);
            req.q0_rad[j] = u_q(rng); req.q1_rad[j] = u_q(rng);
        }
        bool expect_fail = false;
        if (i % 10 == 0) {
            const int m = i / 10, sidx = m % 6, ch = (m / 6) % 13;
            if (ch == 0) { ++scale_hits[sidx]; req.plan_speed_scale = specials[sidx]; expect_fail = true; }
            else if (ch <= 6) { ++q_hits[sidx]; req.q0_rad[ch - 1] = specials[sidx]; expect_fail = (sidx >= 2); }
            else { ++q_hits[sidx]; req.q1_rad[ch - 7] = specials[sidx]; expect_fail = (sidx >= 2); }
        }
        JointPtp6Plan plan = baseline;
        const Ptp6PlanStatus ps = PlanJointPtp6(lim, req, plan);
        if (expect_fail) ASSERT_NE(ps, Ptp6PlanStatus::OK);
        if (ps == Ptp6PlanStatus::OK) {
            ++ok_plans; ASSERT_TRUE(plan.valid);
            double t = u_unit(rng) * plan.total_duration;
            if ((ok_plans % 17u) == 0u) { const int tidx = u_spec(rng); ++t_hits[tidx]; t = specials[tidx]; }
            JointPtp6Sample s = sentinel;
            const SampleStatus ss = SampleJointPtp6(plan, t, s);
            if (!std::isfinite(t)) { ASSERT_EQ(ss, SampleStatus::NONFINITE_TIME); ExpectSampleEq(s, sentinel); }
            else if (t < 0.0 || t > plan.total_duration) { ASSERT_EQ(ss, SampleStatus::OUT_OF_RANGE); ExpectSampleEq(s, sentinel); }
            else { ASSERT_EQ(ss, SampleStatus::OK); CheckSampleBounds(s, lim); }
            if ((ok_plans % 19u) == 0u) {
                const int mode = u_step_mode(rng); ++step_hits[mode];
                const uint64_t grid[5] = {0ULL, plan.num_steps / 2, plan.num_steps, plan.num_steps + 1,
                                          std::numeric_limits<uint64_t>::max()};
                JointPtp6Sample gs = sentinel;
                const SampleStatus gst = SampleJointPtp6Step(plan, grid[mode], gs);
                if (grid[mode] > plan.num_steps) { ASSERT_EQ(gst, SampleStatus::OUT_OF_RANGE); ExpectSampleEq(gs, sentinel); }
                else { ASSERT_EQ(gst, SampleStatus::OK); CheckSampleBounds(gs, lim); }
            }
        } else {
            EXPECT_DOUBLE_EQ(plan.total_duration, baseline.total_duration);
            EXPECT_EQ(plan.num_steps, baseline.num_steps);
        }
    }
    EXPECT_GT(ok_plans, 8000u);
    for (int k = 0; k < 6; ++k) {
        EXPECT_GT(lim_hits[k], 30u); EXPECT_GT(scale_hits[k], 10u);
        EXPECT_GT(q_hits[k], 100u); EXPECT_GT(t_hits[k], 40u);
    }
    for (int m = 0; m < 5; ++m) EXPECT_GT(step_hits[m], 50u);
}

TEST(JointPtp6Timing, SampleHotPathUnderBudget) {
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(MakeValidLimits(), {{0,0,0,0,0,0}, {1.2,-0.8,1.0,-1.5,0.7,2.0}, 1.0}, plan), Ptp6PlanStatus::OK);
    JointPtp6Sample sink{}; volatile double checksum = 0.0;
    for (int i = 0; i < 5000; ++i) {
        ASSERT_EQ(SampleJointPtp6(plan, plan.total_duration * static_cast<double>(i % 1024) / 1024.0, sink), SampleStatus::OK);
        checksum += sink.q[0] + sink.qd[5];
    }
    constexpr int N = 100000; std::vector<int64_t> samples; samples.reserve(N); int64_t total_ns = 0;
    for (int i = 0; i < N; ++i) {
        const double t = plan.total_duration * static_cast<double>(i % 4096) / 4096.0;
        const auto t0 = std::chrono::steady_clock::now();
        const SampleStatus st = SampleJointPtp6(plan, t, sink);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, SampleStatus::OK); checksum += sink.q[0] + sink.qd[1] + sink.qdd[2] + sink.qddd[3];
        const int64_t dt_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
        total_ns += dt_ns; samples.push_back(dt_ns);
    }
    EXPECT_TRUE(std::isfinite(static_cast<double>(checksum))); std::sort(samples.begin(), samples.end());
    std::cout << "JOINT_PTP6_SAMPLE_NS avg=" << (static_cast<double>(total_ns) / N)
              << " p50=" << samples[N / 2] << " p99=" << samples[99 * N / 100]
              << " p999=" << samples[999 * N / 1000] << " max=" << samples.back() << std::endl;
    EXPECT_LT(samples[N / 2], 10000); EXPECT_LT(samples[99 * N / 100], 50000);
}

TEST(JointPtp6Integration, ClosedLoopThroughRtCycleAndSafetyShieldWithoutBypass) {
    // Multi-regime move: CRUISE_TRAP (J1,J5), ACC (J3), TRI (J0,J4), ZERO (J2).
    const JointPtp6Request base_req{{0.2, -1.5, 0.4, -0.5, 0.1, -4.5}, {-1.2, 1.5, 0.4, 1.7, -0.4, 4.5}, 0.99};

    auto run_loop = [&](double scale, Strictness strict, bool require_all_accept) {
        const SafetyConfig cfg = MakeValidSafetyConfig(1000000ULL, strict);
        JointMotionLimits6 lim{};
        ASSERT_EQ(BuildJointMotionLimits6(cfg, DefaultJerkLimits(), lim), LimitsStatus::OK);
        JointPtp6Request req = base_req; req.plan_speed_scale = scale;
        JointPtp6Plan plan{}; ASSERT_EQ(PlanJointPtp6(lim, req, plan), Ptp6PlanStatus::OK);
        ASSERT_EQ(plan.axes[5].regime, DoubleSRegime::CRUISE_TRAP_ACCEL);
        ASSERT_EQ(plan.axes[3].regime, DoubleSRegime::ACC);
        ASSERT_EQ(plan.axes[4].regime, DoubleSRegime::TRI);
        ASSERT_EQ(plan.axes[2].regime, DoubleSRegime::ZERO);
        RtCycle cycle(cfg); RtFeedbackV1 fb{};
        fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtFeedbackV1), 0};
        fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int i = 0; i < 6; ++i) fb.q[i] = req.q0_rad[i];
        uint64_t now_ns = 1000000000ULL, accepted = 0, rejected = 0;
        for (uint64_t k = 0; k <= plan.num_steps; ++k) {
            now_ns += cfg.cycle_ns; fb.seq = static_cast<uint32_t>(k + 1); fb.ts_ns = now_ns;
            JointPtp6Sample sp{}; ASSERT_EQ(SampleJointPtp6Step(plan, k, sp), SampleStatus::OK);
            RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
            cmd.seq = fb.seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = now_ns; cmd.override_pct = 1.0f;
            for (int i = 0; i < 6; ++i) { cmd.q[i] = sp.q[i]; cmd.qd[i] = sp.qd[i]; }
            const PreparedCycle res = cycle.Prepare(cmd, fb, now_ns); ASSERT_TRUE(res.publish);
            if (require_all_accept) {
                ASSERT_EQ(res.safety.verdict, RT_VERDICT_ACCEPT); ASSERT_EQ(res.command.opcode, RT_OP_SETPOINT);
            } else if (res.safety.verdict != RT_VERDICT_ACCEPT) {
                EXPECT_TRUE(res.safety.violation_code == RT_V_VELOCITY || res.safety.violation_code == RT_V_ACCELERATION)
                    << "unexpected violation=" << res.safety.violation_code;
                if (res.safety.verdict == RT_VERDICT_REJECT) ++rejected;
            }
            if (res.safety.verdict == RT_VERDICT_ACCEPT) ++accepted;
            for (int i = 0; i < 6; ++i) { fb.q[i] = res.command.q[i]; fb.qd[i] = res.command.qd[i]; }
        }
        if (require_all_accept) {
            EXPECT_EQ(accepted, plan.num_steps + 1);
            for (int i = 0; i < 6; ++i) {
                EXPECT_NEAR(fb.q[i], req.q1_rad[i], 1e-12);
                EXPECT_LE(std::abs(fb.qd[i]), (1.0 / 6.0) * lim.qddd_max_rad_s3[i] * lim.dt_s * lim.dt_s + 1e-12);
            }
            now_ns += cfg.cycle_ns; fb.seq += 1; fb.ts_ns = now_ns;
            RtCommandV1 hold{}; hold.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
            hold.seq = fb.seq; hold.opcode = RT_OP_SETPOINT; hold.ts_ns = now_ns; hold.override_pct = 1.0f;
            for (int i = 0; i < 6; ++i) hold.q[i] = req.q1_rad[i];
            const PreparedCycle settle = cycle.Prepare(hold, fb, now_ns);
            ASSERT_TRUE(settle.publish); ASSERT_EQ(settle.safety.verdict, RT_VERDICT_ACCEPT);
            for (int i = 0; i < 6; ++i) EXPECT_DOUBLE_EQ(settle.command.qd[i], 0.0);
        } else if (strict == Strictness::MIXED) {
            EXPECT_EQ(rejected, 0ULL);
            for (int i = 0; i < 6; ++i) EXPECT_NEAR(fb.q[i], req.q1_rad[i], 1e-9);
        } else {
            EXPECT_GE(accepted, (plan.num_steps * 95ULL) / 100ULL);
        }
        // E-stop & stale feedback injections fail closed through Shield (never bypassed).
        now_ns += cfg.cycle_ns; fb.seq += 1; fb.ts_ns = now_ns; fb.status_flags = RT_STATUS_ESTOP;
        RtCommandV1 c{}; c.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
        c.seq = fb.seq; c.opcode = RT_OP_SETPOINT; c.ts_ns = now_ns; c.override_pct = 1.0f;
        for (int i = 0; i < 6; ++i) c.q[i] = fb.q[i];
        const PreparedCycle er = cycle.Prepare(c, fb, now_ns);
        EXPECT_EQ(er.safety.verdict, RT_VERDICT_REJECT); EXPECT_EQ(er.safety.violation_code, RT_V_ESTOP);
        EXPECT_EQ(er.command.opcode, RT_OP_HOLD);
        now_ns += cfg.stale_feedback_ns + cfg.cycle_ns; c.seq += 1; c.ts_ns = now_ns; fb.status_flags = RT_STATUS_RUNNING;
        const PreparedCycle sr = cycle.Prepare(c, fb, now_ns);
        EXPECT_FALSE(sr.publish); EXPECT_EQ(sr.safety.verdict, RT_VERDICT_REJECT); EXPECT_EQ(sr.safety.violation_code, RT_V_STALE_FEEDBACK);
    };
    run_loop(0.99, Strictness::HARD_REJECT, true);
    run_loop(1.0, Strictness::HARD_REJECT, false);
    run_loop(1.0, Strictness::MIXED, false);
}
