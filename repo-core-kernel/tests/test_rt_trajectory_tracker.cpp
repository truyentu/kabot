#include "robotcore/rt/RtTrajectoryTracker.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/trajectory/JointPtp6.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>

namespace {
using robotcore::rt::BuildTrackedCommand;
using robotcore::rt::RtCycle;
using robotcore::rt::RtTrajectoryTracker;
using robotcore::rt::ToString;
using robotcore::rt::TrackerStatus;
using robotcore::rt::TrackerStepOutput;
using robotcore::safety::SafetyConfig;
using robotcore::safety::Strictness;
using robotcore::trajectory::BuildJointMotionLimits6;
using robotcore::trajectory::DoubleSRegime;
using robotcore::trajectory::JointMotionCap6;
using robotcore::trajectory::JointMotionLimits6;
using robotcore::trajectory::JointPtp6Plan;
using robotcore::trajectory::JointPtp6Sample;
using robotcore::trajectory::LimitsStatus;
using robotcore::trajectory::PlanJointPtp6;
using robotcore::trajectory::Ptp6PlanStatus;
using robotcore::trajectory::SampleJointPtp6Step;
using robotcore::trajectory::SampleStatus;

constexpr double kDeg = 3.14159265358979323846 / 180.0;

SafetyConfig MakeFullHardRejectSafetyConfig(double tcp_speed_mm_s = 500.0) {
    SafetyConfig c{};
    c.num_joints = 6; c.cycle_ns = 1000000ULL;
    c.stale_feedback_ns = 5000000ULL; c.stale_command_ns = 2000000ULL;
    c.strictness = Strictness::HARD_REJECT;
    c.check_velocity = c.check_acceleration = c.check_cartesian = c.check_singularity = c.check_process = true;
    c.kinematics_configured = true;
    c.dh = {{{150.0, -90.0 * kDeg, 505.0, 0.0, 1.0}, {760.0, 0.0, 0.0, -90.0 * kDeg, 1.0},
             {0.0, 90.0 * kDeg, 0.0, 0.0, 1.0}, {0.0, -90.0 * kDeg, 900.0, 0.0, 1.0},
             {0.0, 90.0 * kDeg, 0.0, 0.0, 1.0}, {0.0, 0.0, 100.0, 0.0, -1.0}}};
    c.tcp_xyz_mm = {0.0, 0.0, 100.0};
    c.q_min = {-3.14, -2.09, -2.61, -3.14, -2.09, -6.28, 0, 0, 0, 0, 0};
    c.q_max = {3.14, 2.09, 2.61, 3.14, 2.09, 6.28, 0, 0, 0, 0, 0};
    c.qd_max = {3.14, 2.61, 2.61, 4.18, 4.18, 5.23, 0, 0, 0, 0, 0};
    c.qdd_max = {6.28, 5.23, 5.23, 8.37, 8.37, 10.47, 0, 0, 0, 0, 0};
    c.workspace_x_min = c.workspace_y_min = c.workspace_z_min = -3000.0;
    c.workspace_x_max = c.workspace_y_max = c.workspace_z_max = 3000.0;
    c.sigma_min_threshold = 0.001; c.jacobian_linear_scale_mm = 1000.0;
    c.torch_angle_max_deg = 135.0; c.travel_speed_max_mm_s = tcp_speed_mm_s; c.wire_feed_max_mm_min = 12000.0;
    c.work_normal = {0.0, 0.0, 1.0};
    return c;
}

JointMotionLimits6 MakeDerivedLimits(const SafetyConfig& sc, double max_qd_cap = 0.14) {
    const std::array<double, 6> j_max{60.0, 50.0, 50.0, 80.0, 80.0, 100.0};
    JointMotionCap6 cap{};
    for (std::size_t i = 0; i < 6; ++i) {
        cap.qd_max_rad_s[i] = std::min(0.95 * sc.qd_max[i], max_qd_cap);
        cap.qdd_max_rad_s2[i] = 0.85 * sc.qdd_max[i];
    }
    JointMotionLimits6 lim{};
    EXPECT_EQ(BuildJointMotionLimits6(sc, j_max, lim, &cap), LimitsStatus::OK);
    return lim;
}

RtFeedbackV1 MakeFeedback(const std::array<double, 6>& q, const std::array<double, 6>& qd,
                          uint32_t seq, uint64_t ts_ns) {
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtFeedbackV1), 0};
    fb.seq = seq; fb.ts_ns = ts_ns; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (std::size_t i = 0; i < 6; ++i) { fb.q[i] = q[i]; fb.qd[i] = qd[i]; }
    return fb;
}
}  // namespace

TEST(RtTrajectoryTrackerTest, UnitInitGuardsZeroDistanceAndNominalIdentity) {
    const SafetyConfig sc = MakeFullHardRejectSafetyConfig();
    const JointMotionLimits6 lim = MakeDerivedLimits(sc);
    const std::array<double, 6> q0{0.0, 0.40, 0.10, 0.0, 0.50, 0.0};
    const std::array<double, 6> q1{0.08, 0.46, 0.15, -0.05, 0.58, 0.12};

    EXPECT_STREQ(ToString(TrackerStatus::OK), "OK");
    EXPECT_STREQ(ToString(TrackerStatus::FEEDBACK_DIVERGED), "FEEDBACK_DIVERGED");
    RtTrajectoryTracker trk{};
    TrackerStepOutput out_sent{}; out_sent.virtual_time_s = 7.7;
    EXPECT_EQ(trk.Step(q0, {}, 1.0, out_sent), TrackerStatus::NOT_INITIALIZED);
    EXPECT_EQ(out_sent.virtual_time_s, 7.7);
    RtCommandV1 uninit_cmd{};
    EXPECT_EQ(BuildTrackedCommand(out_sent, 1u, 1000ULL, uninit_cmd), TrackerStatus::NOT_INITIALIZED);

    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, {q0, q1, 0.99}, plan), Ptp6PlanStatus::OK);
    ASSERT_EQ(trk.Init(sc, plan, q0, 1.0), TrackerStatus::OK);
    EXPECT_TRUE(trk.IsInitialized());
    SafetyConfig bad_sc = sc; bad_sc.num_joints = 7;
    EXPECT_EQ(trk.Init(bad_sc, plan, q0, 1.0), TrackerStatus::INVALID_CONFIG);
    EXPECT_TRUE(trk.IsInitialized());
    auto wrong_start = q0; wrong_start[0] += 0.01;
    EXPECT_EQ(trk.Init(sc, plan, wrong_start, 1.0), TrackerStatus::START_MISMATCH);
    EXPECT_EQ(trk.Init(sc, plan, q0, -0.1), TrackerStatus::INVALID_OVERRIDE);
    EXPECT_EQ(trk.Init(sc, plan, q0, 1.1), TrackerStatus::INVALID_OVERRIDE);
    EXPECT_EQ(trk.Init(sc, plan, q0, std::numeric_limits<double>::quiet_NaN()), TrackerStatus::INVALID_OVERRIDE);

    // Un-margined 1.00 * qdd_max CRUISE_TRAP_ACCEL plan lacking HARD_REJECT headroom must reject at Init.
    JointMotionLimits6 unmargined_lim{};
    ASSERT_EQ(BuildJointMotionLimits6(sc, {80, 80, 80, 80, 80, 80}, unmargined_lim), LimitsStatus::OK);
    auto q_far = q0; q_far[0] += 2.0;
    JointPtp6Plan unmargined_plan{};
    ASSERT_EQ(PlanJointPtp6(unmargined_lim, {q0, q_far, 1.0}, unmargined_plan), Ptp6PlanStatus::OK);
    EXPECT_EQ(trk.Init(sc, unmargined_plan, q0, 1.0), TrackerStatus::INVALID_PLAN);

    JointPtp6Plan zero_plan{};
    ASSERT_EQ(PlanJointPtp6(lim, {q0, q0, 0.99}, zero_plan), Ptp6PlanStatus::OK);
    RtTrajectoryTracker zero_trk{};
    ASSERT_EQ(zero_trk.Init(sc, zero_plan, q0, 1.0), TrackerStatus::OK);
    TrackerStepOutput zout{};
    ASSERT_EQ(zero_trk.Step(q0, {}, 1.0, zout), TrackerStatus::OK);
    EXPECT_TRUE(zout.finished);
    for (std::size_t i = 0; i < 6; ++i) { EXPECT_NEAR(zout.target_q[i], q0[i], 1e-12); EXPECT_EQ(zout.target_qd[i], 0.0); }

    ASSERT_EQ(trk.Init(sc, plan, q0, 1.0), TrackerStatus::OK);
    RtCycle cycle(sc);
    std::array<double, 6> cur_q = q0, cur_qd{};
    uint64_t now_ns = 1000000000ULL; uint32_t seq = 0;
    for (uint64_t k = 1; k <= plan.num_steps; ++k) {
        now_ns += sc.cycle_ns;
        TrackerStepOutput step{};
        ASSERT_EQ(trk.Step(cur_q, cur_qd, 1.0, step), TrackerStatus::OK);
        JointPtp6Sample ref{};
        ASSERT_EQ(SampleJointPtp6Step(plan, k, ref), SampleStatus::OK);
        for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(step.target_q[i], ref.q[i], 1e-12);
        RtCommandV1 cmd{};
        ASSERT_EQ(BuildTrackedCommand(step, ++seq, now_ns, cmd), TrackerStatus::OK);
        const auto prep = cycle.Prepare(cmd, MakeFeedback(cur_q, cur_qd, seq, now_ns), now_ns);
        ASSERT_TRUE(prep.publish); ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        for (std::size_t i = 0; i < 6; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
    }
    now_ns += sc.cycle_ns;
    TrackerStepOutput settle{};
    ASSERT_EQ(trk.Step(cur_q, cur_qd, 1.0, settle), TrackerStatus::OK);
    EXPECT_TRUE(settle.finished);
    for (std::size_t i = 0; i < 6; ++i) { EXPECT_NEAR(settle.target_q[i], q1[i], 1e-12); EXPECT_EQ(settle.target_qd[i], 0.0); }
}

TEST(RtTrajectoryTrackerTest, UnitHighSpeedCruiseTrapAccelFeedHoldChainRuleAndNaNFaults) {
    // High-speed CRUISE_TRAP_ACCEL profile (~3.0 rad/s, ~5.5 rad/s^2) actively exercises chain-rule d_alpha limiter!
    const SafetyConfig sc = MakeFullHardRejectSafetyConfig(15000.0);
    const JointMotionLimits6 lim = MakeDerivedLimits(sc, 3.0);
    const std::array<double, 6> q0{-1.20, 0.35, 0.10, 0.0, 0.45, 0.0};
    const std::array<double, 6> q1{1.60, 0.42, 0.15, -0.10, 0.52, 0.25};
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, {q0, q1, 0.99}, plan), Ptp6PlanStatus::OK);
    EXPECT_EQ(plan.axes[0].regime, DoubleSRegime::CRUISE_TRAP_ACCEL);

    RtTrajectoryTracker trk{};
    ASSERT_EQ(trk.Init(sc, plan, q0, 1.0), TrackerStatus::OK);
    RtCycle cycle(sc);
    std::array<double, 6> cur_q = q0, cur_qd{};
    uint64_t now_ns = 2000000000ULL; uint32_t seq = 0;

    auto run_steps = [&](int count, double ovr, TrackerStepOutput& last_out) {
        for (int c = 0; c < count; ++c) {
            now_ns += sc.cycle_ns;
            ASSERT_EQ(trk.Step(cur_q, cur_qd, ovr, last_out), TrackerStatus::OK);
            RtCommandV1 cmd{};
            ASSERT_EQ(BuildTrackedCommand(last_out, ++seq, now_ns, cmd), TrackerStatus::OK);
            const auto prep = cycle.Prepare(cmd, MakeFeedback(cur_q, cur_qd, seq, now_ns), now_ns);
            ASSERT_TRUE(prep.publish);
            ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
            for (std::size_t i = 0; i < 6; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
            if (last_out.finished) break;
        }
    };

    TrackerStepOutput out{};
    // Reach high cruise plateau (~2.95 rad/s at tau=0.70s -> chain-rule d_alpha ~ 0.0021 < base 0.004!)
    run_steps(700, 1.0, out);
    EXPECT_GT(std::fabs(cur_qd[0]), 2.8);
    const double alpha_before = trk.CurrentOverride();
    run_steps(1, 0.0, out);
    EXPECT_GT(trk.CurrentOverride(), alpha_before - 0.003);  // proves chain-rule clamped d_alpha tighter than 0.004!

    // Decelerate to full 0.0 feed-hold mid-cruise and hold frozen for 40 cycles
    run_steps(700, 0.0, out);
    EXPECT_FALSE(out.finished);
    const double frozen_tau = out.virtual_time_s;
    for (double v : cur_qd) EXPECT_NEAR(v, 0.0, 1e-12);
    run_steps(40, 0.0, out);
    EXPECT_EQ(out.virtual_time_s, frozen_tau);

    // Ramp to 0.5, then 1.0, then dip to 0.2 during high deceleration phase, then 1.0 to exact q1!
    run_steps(300, 0.50, out);
    run_steps(250, 1.00, out);
    run_steps(150, 0.20, out);
    run_steps(10000, 1.00, out);
    ASSERT_TRUE(out.finished);
    for (std::size_t i = 0; i < 6; ++i) { EXPECT_NEAR(cur_q[i], q1[i], 1e-12); EXPECT_NEAR(cur_qd[i], 0.0, 1e-12); }

    // Explicit NaN, out-of-range, divergence, and Reset() unit assertions
    const double nan = std::numeric_limits<double>::quiet_NaN();
    out.virtual_time_s = 42.0;
    ASSERT_EQ(trk.Init(sc, plan, q0, 0.5), TrackerStatus::OK);
    EXPECT_EQ(trk.Step(q0, {}, nan, out), TrackerStatus::INVALID_OVERRIDE);
    EXPECT_EQ(out.virtual_time_s, 42.0);
    EXPECT_TRUE(trk.IsFaulted());
    EXPECT_EQ(trk.Step(q0, {}, 0.5, out), TrackerStatus::FAULTED);
    trk.Reset();
    EXPECT_FALSE(trk.IsInitialized());
    EXPECT_FALSE(trk.IsFaulted());

    ASSERT_EQ(trk.Init(sc, plan, q0, 0.5), TrackerStatus::OK);
    auto nan_q = q0; nan_q[1] = nan;
    EXPECT_EQ(trk.Step(nan_q, {}, 0.5, out), TrackerStatus::INVALID_FEEDBACK);
    ASSERT_EQ(trk.Init(sc, plan, q0, 0.5), TrackerStatus::OK);
    auto div_q = q0; div_q[2] += 0.01;
    EXPECT_EQ(trk.Step(div_q, {}, 0.5, out), TrackerStatus::FEEDBACK_DIVERGED);
}

TEST(RtTrajectoryTrackerTest, Property10kRandomDynamicOverrideIncludingZeroThroughHardRejectShield) {
    const SafetyConfig sc = MakeFullHardRejectSafetyConfig(500.0);
    const JointMotionLimits6 lim = MakeDerivedLimits(sc, 0.14);
    std::array<double, 6> cur_q{0.0, 0.40, 0.10, 0.0, 0.50, 0.0}, cur_qd{};
    RtCycle cycle(sc);
    RtTrajectoryTracker trk{};
    uint32_t rng = 0x5A17E303u, seq = 0;
    uint64_t now_ns = 3000000000ULL;
    int total_cycles = 0, completed_segments = 0, zero_ovr_windows = 0;

    while (total_cycles < 10000) {
        std::array<double, 6> goal_q = cur_q;
        for (std::size_t i = 0; i < 6; ++i) {
            rng = rng * 1664525u + 1013904223u;
            const double delta = ((static_cast<int>((rng >> 16) & 0xFFu) - 128) / 128.0) * 0.08;
            goal_q[i] = std::clamp(cur_q[i] + delta, sc.q_min[i] + 0.1, sc.q_max[i] - 0.1);
        }
        goal_q[4] = std::max(0.35, goal_q[4]);
        JointPtp6Plan plan{};
        ASSERT_EQ(PlanJointPtp6(lim, {cur_q, goal_q, 0.98}, plan), Ptp6PlanStatus::OK);
        ASSERT_EQ(trk.Init(sc, plan, cur_q, 0.8), TrackerStatus::OK);

        double target_ovr = 0.8, prev_tau = 0.0;
        while (total_cycles < 10000) {
            if ((total_cycles % 30) == 0) {
                rng = rng * 1664525u + 1013904223u;
                const unsigned pick = rng & 7u;
                if (pick == 0u && target_ovr > 0.0) { target_ovr = 0.0; ++zero_ovr_windows; }
                else if (pick == 7u) target_ovr = 1.0;
                else target_ovr = 0.20 + 0.80 * ((rng >> 8) & 0xFFu) / 255.0;
            }
            now_ns += sc.cycle_ns; ++total_cycles;
            TrackerStepOutput step{};
            ASSERT_EQ(trk.Step(cur_q, cur_qd, target_ovr, step), TrackerStatus::OK);
            EXPECT_GE(step.virtual_time_s, prev_tau);
            EXPECT_LE(step.virtual_time_s, plan.total_duration);
            prev_tau = step.virtual_time_s;

            RtCommandV1 cmd{};
            ASSERT_EQ(BuildTrackedCommand(step, ++seq, now_ns, cmd), TrackerStatus::OK);
            const auto prep = cycle.Prepare(cmd, MakeFeedback(cur_q, cur_qd, seq, now_ns), now_ns);
            ASSERT_TRUE(prep.publish);
            ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT) << "cycle=" << total_cycles;
            for (std::size_t i = 0; i < 6; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
            if (step.finished) {
                for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(cur_q[i], goal_q[i], 1e-11);
                ++completed_segments;
                break;
            }
        }
    }
    EXPECT_GE(zero_ovr_windows, 15);
    EXPECT_GE(completed_segments, 5);
}

TEST(RtTrajectoryTrackerTest, AdversarialFuzz10kAndStepTimingUnder50us) {
    const SafetyConfig sc = MakeFullHardRejectSafetyConfig();
    const JointMotionLimits6 lim = MakeDerivedLimits(sc);
    const std::array<double, 6> q0{0.0, 0.40, 0.10, 0.0, 0.50, 0.0};
    const std::array<double, 6> q1{0.10, 0.46, 0.16, -0.06, 0.58, 0.10};
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, {q0, q1, 0.99}, plan), Ptp6PlanStatus::OK);

    uint64_t s = 0xD1B54A32D192ED03ULL;
    for (int i = 0; i < 10000; ++i) {
        RtTrajectoryTracker ftrk{};
        ASSERT_EQ(ftrk.Init(sc, plan, q0, 0.5), TrackerStatus::OK);
        std::array<uint64_t, 13> bits{};
        for (auto& b : bits) { s ^= s << 13; s ^= s >> 7; s ^= s << 17; b = s; }
        std::array<double, 6> fq{}, fqd{};
        double fovr = 0.0;
        std::memcpy(fq.data(), &bits[0], sizeof(fq));
        std::memcpy(fqd.data(), &bits[6], sizeof(fqd));
        std::memcpy(&fovr, &bits[12], sizeof(fovr));
        if ((i & 3) == 0) fq = q0;
        if ((i & 7) == 0) fqd.fill(0.0);
        TrackerStepOutput out{};
        if (ftrk.Step(fq, fqd, fovr, out) == TrackerStatus::OK) {
            for (int j = 0; j < 6; ++j) {
                EXPECT_TRUE(std::isfinite(out.target_q[j]));
                EXPECT_TRUE(std::isfinite(out.target_qd[j]));
            }
        }
    }

    constexpr std::size_t kBenchIters = 100000;
    std::vector<uint64_t> ns_samples(kBenchIters);
    RtTrajectoryTracker btrk{};
    ASSERT_EQ(btrk.Init(sc, plan, q0, 1.0), TrackerStatus::OK);
    std::array<double, 6> bq = q0, bqd{};
    for (std::size_t i = 0; i < kBenchIters; ++i) {
        if (btrk.IsFinished()) {
            ASSERT_EQ(btrk.Init(sc, plan, q0, 1.0), TrackerStatus::OK);
            bq = q0; bqd.fill(0.0);
        }
        const double ovr = ((i & 128u) != 0u) ? 0.45 : 0.95;
        TrackerStepOutput step{};
        RtCommandV1 cmd{};
        const auto t0 = std::chrono::steady_clock::now();
        const TrackerStatus st = btrk.Step(bq, bqd, ovr, step);
        (void)BuildTrackedCommand(step, static_cast<uint32_t>(i + 1), 1000000ULL * (i + 1), cmd);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, TrackerStatus::OK);
        bq = step.target_q; bqd = step.target_qd;
        ns_samples[i] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    std::sort(ns_samples.begin(), ns_samples.end());
    const uint64_t p50 = ns_samples[kBenchIters / 2], p99 = ns_samples[(kBenchIters * 99) / 100];
    std::cout << "[RT_TRACKER_STEP_NS] p50=" << p50 << " p99=" << p99 << " max=" << ns_samples.back() << "\n";
    EXPECT_LT(p50, 10000ULL);
    EXPECT_LT(p99, 50000ULL);
}
