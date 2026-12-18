#include <gtest/gtest.h>
#include "robotcontroller/exec/BackwardTraceRingBuffer.hpp"
#include "robotcontroller/exec/BurstStepTrackerN.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::exec;

robotcore::safety::SafetyConfig MakeSafetyN(int nj) {
    robotcore::safety::SafetyConfig sc{};
    sc.cycle_ns = 1000000ULL;
    sc.num_joints = nj;
    sc.stale_feedback_ns = 5000000ULL;
    sc.stale_command_ns = 2000000ULL;
    for (int j = 0; j < 11; ++j) {
        sc.q_min[static_cast<std::size_t>(j)] = -3.14;
        sc.q_max[static_cast<std::size_t>(j)] = 3.14;
        sc.qd_max[static_cast<std::size_t>(j)] = 2.5;
        sc.qdd_max[static_cast<std::size_t>(j)] = 12.0;
    }
    return sc;
}

std::vector<BurstTrajectorySamplePod> MakeSmoothCurve(int nj, std::size_t n_steps, const std::array<double, 11>& q0) {
    std::vector<BurstTrajectorySamplePod> out(n_steps);
    const double dt = 0.001, dur = static_cast<double>(n_steps - 1u) * dt;
    for (std::size_t k = 0; k < n_steps; ++k) {
        const double u = static_cast<double>(k) / static_cast<double>(n_steps - 1u);
        const double s5 = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        const double ds5 = (30.0 * u * u * (1.0 - u) * (1.0 - u)) / dur;
        auto& smp = out[k];
        smp.path_s_mm = 60.0 * s5;
        smp.span.module_id = 0;
        smp.span.line_no = static_cast<uint32_t>(10u + (k * 3u) / n_steps);
        smp.span.dialect = SourceDialect::KRL_SRC;
        smp.span.flags = (k >= n_steps / 3u && k < (2u * n_steps) / 3u) ? kSpanFlagRelativeMotion : 0u;
        std::snprintf(smp.span.node_id, sizeof(smp.span.node_id), "L%u", smp.span.line_no);
        for (int j = 0; j < nj; ++j) {
            const double amp = 0.015 * (1.0 + 0.05 * static_cast<double>(j));
            smp.q_rad[j] = q0[static_cast<std::size_t>(j)] + (j == 0 ? amp : -0.5 * amp) * s5;
            smp.qd_rad_s[j] = (j == 0 ? amp : -0.5 * amp) * ds5;
            smp.qdd_rad_s2[j] = 0.0;
        }
        if (k == 50u && k < n_steps) smp.trigger_set_mask64 = (1ULL << 4);
        if (k == 150u && k < n_steps) smp.trigger_clr_mask64 = (1ULL << 4);
    }
    return out;
}

double PointToPolylineDistRad(const std::array<double, 11>& q, const std::vector<BurstTrajectorySamplePod>& curve, int nj) {
    double best = 1.0e9;
    for (std::size_t k = 0; k + 1u < curve.size(); ++k) {
        double ab2 = 0.0, ap_ab = 0.0;
        for (int j = 0; j < nj; ++j) {
            const double d = curve[k + 1u].q_rad[j] - curve[k].q_rad[j];
            ab2 += d * d;
            ap_ab += (q[static_cast<std::size_t>(j)] - curve[k].q_rad[j]) * d;
        }
        const double f = (ab2 > 1.0e-18) ? std::clamp(ap_ab / ab2, 0.0, 1.0) : 0.0;
        double err = 0.0;
        for (int j = 0; j < nj; ++j) {
            const double p = curve[k].q_rad[j] + f * (curve[k + 1u].q_rad[j] - curve[k].q_rad[j]);
            err = std::max(err, std::fabs(q[static_cast<std::size_t>(j)] - p));
        }
        best = std::min(best, err);
    }
    return best;
}

TEST(BurstTrackerAndBstepR3, UnitMultiDofSlidingWindowTriggersMotionSimRunnerAndFiveBstepInvariants) {
    // 1. Sliding window streaming (>256 steps across 3, 6, 8, 11 axes) + triggers
    for (int nj : {3, 6, 8, 11}) {
        const auto sc = MakeSafetyN(nj);
        std::array<double, 11> q0{};
        auto btrace_p = std::make_unique<BackwardTraceRingBuffer>();
        auto bst_p = std::make_unique<BurstStepTrackerN>();
        auto& btrace = *btrace_p;
        auto& bst = *bst_p;
        ASSERT_EQ(bst.Init(sc, q0, true, 1.0, &btrace), BurstTrackerStatus::OK);
        const auto curve = MakeSmoothCurve(nj, 520u, q0);
        EXPECT_EQ(bst.PushWindowSamples(curve.data(), 257u, false), BurstTrackerStatus::WINDOW_OVERFLOW);

        std::size_t pushed = 0u;
        const std::size_t b0 = 200u;
        ASSERT_EQ(bst.PushWindowSamples(curve.data(), b0, false), BurstTrackerStatus::OK);
        pushed += b0;

        std::array<double, 11> fb_q = q0, fb_qd{};
        bool saw_trig_on = false, saw_trig_off_after = false;
        for (int tick = 0; tick < 2000 && !bst.IsFinished(); ++tick) {
            if (pushed < curve.size() && bst.AvailableWindowSlots() >= 120u) {
                const std::size_t chunk = std::min<std::size_t>(120u, curve.size() - pushed);
                ASSERT_EQ(bst.PushWindowSamples(curve.data() + pushed, chunk, pushed + chunk == curve.size()), BurstTrackerStatus::OK);
                pushed += chunk;
            }
            robotcore::rt::TrackerStepOutputN out{};
            ASSERT_EQ(bst.Step(fb_q, fb_qd, 1.0, out), robotcore::rt::TrackerStatus::OK);
            fb_q = out.target_q;
            fb_qd = out.target_qd;
            if ((bst.DigitalOutStateMask64() & (1ULL << 4)) != 0ULL) saw_trig_on = true;
            else if (saw_trig_on) saw_trig_off_after = true;
        }
        EXPECT_TRUE(bst.IsFinished()) << "nj=" << nj;
        EXPECT_TRUE(saw_trig_on);
        EXPECT_TRUE(saw_trig_off_after);
        EXPECT_GT(btrace.Size(), 10u);
    }

    // 2. Closed-loop MotionSimRunner -> RtCycle -> SafetyShield integration + E-stop non-bypass
    {
        jobs::SimulatedFeedbackPort fb{};
        jobs::MotionSimRunner runner(fb);
        const std::string pkg_path = std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml";
        ASSERT_EQ(runner.LoadRobotPackageFromFile(pkg_path), jobs::MotionStatus::OK);
        const auto q_start = runner.CurrentAllJointPositions();
        auto bst_p = std::make_unique<BurstStepTrackerN>();
        auto& bst = *bst_p;
        ASSERT_EQ(bst.Init(runner.Package().safety, q_start, true, 1.0, nullptr), BurstTrackerStatus::OK);
        const auto curve = MakeSmoothCurve(6, 240u, q_start);
        ASSERT_EQ(bst.PushWindowSamples(curve.data(), curve.size(), true), BurstTrackerStatus::OK);
        ASSERT_EQ(runner.StartBurstStepTracking(bst, "u3-sim"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(5000ULL), jobs::MotionStatus::OK) << "violation=" << runner.LastViolationCode();
        EXPECT_EQ(runner.State(), jobs::RunnerState::IDLE);
        EXPECT_NEAR(runner.CurrentAllJointPositions()[0], curve.back().q_rad[0], 1e-4);

        // E-stop mid-motion must trip SafetyShield immediately (0 bypass)
        const auto q_s2 = runner.CurrentAllJointPositions();
        ASSERT_EQ(bst.Init(runner.Package().safety, q_s2, true, 1.0, nullptr), BurstTrackerStatus::OK);
        const auto curve2 = MakeSmoothCurve(6, 200u, q_s2);
        ASSERT_EQ(bst.PushWindowSamples(curve2.data(), curve2.size(), true), BurstTrackerStatus::OK);
        ASSERT_EQ(runner.StartBurstStepTracking(bst, "u3-estop"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), jobs::MotionStatus::OK);
        fb.SetHardwareEstop(true);
        EXPECT_EQ(runner.StepCycle(), jobs::MotionStatus::SAFETY_REJECTED);
        EXPECT_EQ(runner.State(), jobs::RunnerState::FAULT_LATCHED);
        EXPECT_EQ(runner.LastViolationCode(), RT_V_ESTOP);
    }

    // 3. #BSTEP 5 safety invariants, 4096 rollover, 4 arrow states, and 5 silent clears
    {
        const auto sc = MakeSafetyN(6);
        auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring = *ring_p;
        ring.ConfigureSpacing(0.05);
        EXPECT_EQ(ring.Snapshot().arrow_state, BstepArrowState::HIDDEN);
        std::array<double, 11> q{};
        for (std::size_t i = 0; i < 4500u; ++i) {
            q[0] = 0.0002 * static_cast<double>(i);
            SourceSpanPod sp{};
            sp.line_no = static_cast<uint32_t>(1u + i / 500u);
            sp.flags = (i >= 4200u && i < 4350u) ? kSpanFlagRelativeMotion : 0u;
            ASSERT_TRUE(ring.RecordForwardMilestone(q, 0.1, sp, false));
        }
        EXPECT_EQ(ring.Size(), kBackwardTraceCapacity);
        EXPECT_EQ(ring.Snapshot().arrow_state, BstepArrowState::READY_AT_LINE);

        BackwardStepOutput bout{};
        // Reject AUTO mode (triggers silent clear #4 MODE_TO_AUTO_OR_EXT!)
        auto auto_copy_p = std::make_unique<BackwardTraceRingBuffer>(ring);
        auto& auto_copy = *auto_copy_p;
        EXPECT_EQ(auto_copy.StepBackward1ms(sc, jobs::OperationMode::AUTO, true, 1000ULL, 50.0, false, q, bout),
                  BstepStatus::MODE_FORBIDDEN);
        EXPECT_EQ(auto_copy.Size(), 0u);
        EXPECT_EQ(auto_copy.Snapshot().last_clear_reason, SilentClearReason::MODE_TO_AUTO_OR_EXT);

        // Reject speed > 250 mm/s, arc active, unacknowledged warning, lease > 250 ms, expired lease
        EXPECT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, 1000ULL, 251.0, false, q, bout),
                  BstepStatus::SPEED_LIMIT_EXCEEDED);
        EXPECT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, false, 1000ULL, 50.0, false, q, bout),
                  BstepStatus::ARC_ACTIVE_FORBIDDEN);
        EXPECT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, 1000ULL, 50.0, false, q, bout),
                  BstepStatus::WARNING_ACK_REQUIRED);
        ring.AcknowledgeBackwardWarning(true);
        EXPECT_EQ(ring.RenewDeadmanLease(1000ULL, kMaxBstepDeadmanLeaseNs + 1ULL), BstepStatus::INVALID_ARGUMENT);
        ASSERT_EQ(ring.RenewDeadmanLease(1000ULL, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);

        // Step backward across relative motion (PTP_REL/LIN_REL) -> latches bco_required_for_forward!
        uint64_t now_ns = 1000ULL;
        for (int s = 0; s < 400; ++s) {
            now_ns += 1000000ULL;
            if (s % 150 == 0) ASSERT_EQ(ring.RenewDeadmanLease(now_ns, 200000000ULL), BstepStatus::OK);
            ASSERT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now_ns, 80.0, false, q, bout),
                      BstepStatus::OK);
            EXPECT_EQ(bout.mutated_io_mask64, 0ULL);
            q = bout.q_cmd;
        }
        EXPECT_FALSE(ring.CanStartForward());
        EXPECT_TRUE(ring.Snapshot(now_ns).bco_required_for_forward);
        EXPECT_EQ(ring.Snapshot(now_ns).arrow_state, BstepArrowState::BLOCKED_BCO_REQUIRED);

        // Lease expiry > 250 ms halts immediately with qd = 0
        now_ns += 300000000ULL;
        EXPECT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now_ns, 80.0, false, q, bout),
                  BstepStatus::DEADMAN_LEASE_EXPIRED);
        EXPECT_DOUBLE_EQ(bout.qd_cmd[0], 0.0);

        // Explicit BCO clears forward lock
        ring.AcknowledgeExplicitBco(bout.active_span);
        EXPECT_TRUE(ring.CanStartForward());

        // Exercise remaining silent clear reasons
        for (auto r : {SilentClearReason::PROGRAM_EDIT, SilentClearReason::TOOL_OR_BASE_CHANGE,
                       SilentClearReason::ROBOT_MODEL_CHANGE, SilentClearReason::PROGRAM_RESET}) {
            ring.SilentClear(r);
            EXPECT_EQ(ring.Size(), 0u);
            EXPECT_EQ(ring.Snapshot().last_clear_reason, r);
        }
    }
}

TEST(BurstTrackerAndBstepR3, PropertyMonotonicTauZeroOffPathExcursionUnderOverrideAndStop2Brake) {
    for (int nj : {3, 6, 9, 11}) {
        const auto sc = MakeSafetyN(nj);
        std::array<double, 11> q0{};
        const auto curve = MakeSmoothCurve(nj, 240u, q0);
        auto bst_p = std::make_unique<BurstStepTrackerN>();
        auto& bst = *bst_p;
        ASSERT_EQ(bst.Init(sc, q0, false, 1.0, nullptr), BurstTrackerStatus::OK);
        ASSERT_EQ(bst.PushWindowSamples(curve.data(), curve.size(), true), BurstTrackerStatus::OK);

        std::array<double, 11> q = q0, qd{};
        double prev_tau = 0.0, max_off_curve_err = 0.0;
        bool brake_sent = false, resumed = false;
        for (int k = 0; k < 2500 && !bst.IsFinished(); ++k) {
            const double ovr = (k < 60) ? 1.0 : ((k < 120) ? 0.35 : 0.85);
            if (k == 90 && !brake_sent) { bst.TriggerStop2Brake(); brake_sent = true; }
            robotcore::rt::TrackerStepOutputN out{};
            ASSERT_EQ(bst.Step(q, qd, ovr, out), robotcore::rt::TrackerStatus::OK);
            EXPECT_GE(bst.CurrentTau(), prev_tau - 1.0e-15);
            prev_tau = bst.CurrentTau();
            max_off_curve_err = std::max(max_off_curve_err, PointToPolylineDistRad(out.target_q, curve, nj));
            q = out.target_q;
            qd = out.target_qd;
            if (brake_sent && !resumed && bst.IsStop2Settled()) {
                EXPECT_TRUE(bst.PosRet().valid);
                EXPECT_LT(PointToPolylineDistRad(bst.PosRet().q_rad, curve, nj), 1.0e-12);
                ASSERT_TRUE(bst.ResumeFromStop2());
                resumed = true;
            }
        }
        EXPECT_TRUE(resumed);
        EXPECT_TRUE(bst.IsFinished());
        EXPECT_LT(max_off_curve_err, 1.0e-12) << "nj=" << nj;
    }
}

TEST(BurstTrackerAndBstepR3, FuzzTwelveThousandAdversarialTrackerAndBstepInputsFailClosed) {
    std::mt19937_64 rng(0xB2103FULL);
    const auto sc = MakeSafetyN(7);
    auto bst_p = std::make_unique<BurstStepTrackerN>();
    auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
    auto& bst = *bst_p;
    auto& ring = *ring_p;
    std::array<double, 11> zq{};
    ASSERT_EQ(bst.Init(sc, zq, true, 0.5, &ring), BurstTrackerStatus::OK);

    // Regression: M2-DEBT-02 inactive slots (nj..10), NaN SafetyConfig, invalid num_joints, and UINT64_MAX lease saturation
    {
        std::array<double, 11> dirty_tail{}; dirty_tail[8] = 0.01;
        EXPECT_EQ(bst.Init(sc, dirty_tail, true, 0.5, &ring), BurstTrackerStatus::INVALID_ARGUMENT);
        auto nan_sc = sc; nan_sc.q_max[0] = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(bst.Init(nan_sc, zq, true, 0.5, &ring), BurstTrackerStatus::INVALID_ARGUMENT);
        ASSERT_EQ(bst.Init(sc, zq, true, 0.5, &ring), BurstTrackerStatus::OK);
        BurstTrajectorySamplePod bad_tail{}; bad_tail.q_rad[9] = 0.05;
        EXPECT_EQ(bst.PushWindowSamples(&bad_tail, 1u, false), BurstTrackerStatus::NON_FINITE_SAMPLE);
        auto bad_nj = sc; bad_nj.num_joints = 2; BackwardStepOutput bout{};
        EXPECT_EQ(ring.StepBackward1ms(bad_nj, jobs::OperationMode::MANUAL_T1, true, 1000ULL, 40.0, false, zq, bout), BstepStatus::INVALID_ARGUMENT);
        EXPECT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, 1000ULL, 40.0, false, dirty_tail, bout), BstepStatus::INVALID_ARGUMENT);
        ASSERT_EQ(ring.RenewDeadmanLease(UINT64_MAX - 1000ULL, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);
        EXPECT_EQ(ring.Snapshot(UINT64_MAX - 10ULL).lease_expiry_ns, UINT64_MAX);
        EXPECT_TRUE(ring.Snapshot(UINT64_MAX - 10ULL).lease_active);
    }

    for (int i = 0; i < 12000; ++i) {
        const uint64_t r = rng();
        BurstTrajectorySamplePod smp{};
        smp.path_s_mm = (r & 1ULL) ? std::numeric_limits<double>::quiet_NaN() : static_cast<double>(i) * 0.1;
        smp.q_rad[0] = (r & 2ULL) ? 99.0 : ((r & 4ULL) ? std::numeric_limits<double>::infinity() : 0.01);
        if (r & 1024ULL) smp.q_rad[9] = 0.02;
        (void)bst.PushWindowSamples(&smp, 1u, false);

        std::array<double, 11> fq = zq, fqd{};
        if (r & 8ULL) fq[0] = std::numeric_limits<double>::quiet_NaN();
        if (r & 2048ULL) fq[10] = 0.05;
        const double ovr = (r & 16ULL) ? -0.5 : ((r & 32ULL) ? 2.5 : 0.5);
        robotcore::rt::TrackerStepOutputN out{};
        (void)bst.Step(fq, fqd, ovr, out);

        BackwardStepOutput bout{};
        const auto mode = static_cast<jobs::OperationMode>(r % 4ULL);
        const double spd = (r & 64ULL) ? 500.0 : ((r & 128ULL) ? -1.0 : 40.0);
        const uint64_t t_now = (r & 4096ULL) ? (UINT64_MAX - (r & 1023ULL)) : (static_cast<uint64_t>(i) * 1000000ULL);
        (void)ring.RenewDeadmanLease(t_now, (r % 400ULL) * 1000000ULL);
        (void)ring.StepBackward1ms(sc, mode, (r & 256ULL) != 0ULL, t_now, spd, (r & 512ULL) != 0ULL, fq, bout);
        EXPECT_EQ(bout.mutated_io_mask64, 0ULL);
    }
}

TEST(BurstTrackerAndBstepR3, TimingTrackerAndBstepStepUnder50UsP99) {
    const auto sc = MakeSafetyN(11);
    std::array<double, 11> q0{};
    const auto curve = MakeSmoothCurve(11, 250u, q0);
    auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
    auto bst_p = std::make_unique<BurstStepTrackerN>();
    auto& ring = *ring_p;
    auto& bst = *bst_p;
    ASSERT_EQ(bst.Init(sc, q0, true, 1.0, &ring), BurstTrackerStatus::OK);
    ASSERT_EQ(bst.PushWindowSamples(curve.data(), curve.size(), false), BurstTrackerStatus::OK);
    ring.AcknowledgeBackwardWarning(true);
    ASSERT_EQ(ring.RenewDeadmanLease(1000ULL, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);

    std::vector<double> us_samples;
    us_samples.reserve(10000u);
    std::array<double, 11> q = q0, qd{};
    for (int i = 0; i < 10000; ++i) {
        robotcore::rt::TrackerStepOutputN out{};
        BackwardStepOutput bout{};
        const auto t0 = std::chrono::steady_clock::now();
        (void)bst.Step(q, qd, 0.5, out);
        (void)ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, 2000ULL, 50.0, false, q, bout);
        const auto t1 = std::chrono::steady_clock::now();
        us_samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us_samples.begin(), us_samples.end());
    EXPECT_LT(us_samples[9900], 50.0) << "p50_us=" << us_samples[5000] << " p99_us=" << us_samples[9900];
}

}  // namespace
