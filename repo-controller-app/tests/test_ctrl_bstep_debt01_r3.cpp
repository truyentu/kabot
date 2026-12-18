#include <gtest/gtest.h>
#include "robotcontroller/exec/BackwardTraceRingBuffer.hpp"
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/exec/BurstStepTrackerN.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/trajectory/JointPtpN.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::exec;

std::string FixturePath(const char* file) { return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + file; }
std::string RealRobotPath(const char* file) { return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/../../config/robots/" + file; }

void HomeT1(jobs::MotionSimRunner& runner) {
    ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "bstep-home"), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
    ASSERT_TRUE(runner.IsHomed());
    ASSERT_EQ(runner.State(), jobs::RunnerState::IDLE);
}

void MoveRunnerToJoints(jobs::MotionSimRunner& runner, const std::array<double, 11>& q_tgt, const char* cid) {
    robotcore::trajectory::JointPtpNRequest req{};
    req.q0_rad = runner.CurrentAllJointPositions();
    req.q1_rad = q_tgt;
    req.plan_speed_scale = 0.25;
    req.num_joints = runner.Package().safety.num_joints;
    robotcore::trajectory::JointPtpNPlan plan{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtpN(runner.T1LimitsN(), req, plan),
              robotcore::trajectory::PtpNPlanStatus::OK) << cid;
    ASSERT_EQ(runner.StartPlannedMultiAxisTrajectory(plan, cid), jobs::MotionStatus::OK) << cid;
    ASSERT_EQ(runner.RunUntilSettled(15000ULL), jobs::MotionStatus::OK) << cid;
}

robotcore::safety::SafetyConfig MakeSafetyN(int nj, double qdd = 5.235987755982989, double qd = 2.5) {
    robotcore::safety::SafetyConfig sc{};
    sc.cycle_ns = 1000000ULL;
    sc.num_joints = nj;
    sc.stale_feedback_ns = 5000000ULL;
    sc.stale_command_ns = 2000000ULL;
    for (int j = 0; j < 11; ++j) {
        sc.q_min[static_cast<std::size_t>(j)] = -3.14;
        sc.q_max[static_cast<std::size_t>(j)] = 3.14;
        sc.qd_max[static_cast<std::size_t>(j)] = qd;
        sc.qdd_max[static_cast<std::size_t>(j)] = qdd;
    }
    return sc;
}

// Group 1 (Unit): Exact deterministic CI-U10 reproduction (START_JOB -> pause mid-milestone -> #BSTEP -> never FAULT_LATCHED)
TEST(CtrlBstepDebt01R3, Unit1_DeterministicCiU10PauseMidMilestone_NeverTripsJointAccLimit) {
    for (int pause_ticks : {12, 25, 45, 65, 80, 95, 115}) {
        jobs::SimulatedFeedbackPort fb{};
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HomeT1(runner);

        HybridBurstOrchestrator orch(runner);
        jobs::ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
        orch.SetToolSnapshot(tool);

        std::array<double, 3> tcp{}, rpy{};
        ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, runner.CurrentAllJointPositions(), tcp, rpy));

        const nlohmann::json sf = {
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_u10"}, {"module_name", "U10"},
            {"nodes", nlohmann::json::array({
                {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {tcp[0] + 5.0, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 90.0}},
                {{"type", "arc_start"}, {"node_id", "n2"}, {"recipe_id", "mig_u10"}},
                {{"type", "lin"}, {"node_id", "n3"}, {"target_xyz_rpy_mm_rad", {tcp[0] + 15.0, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 75.0}},
                {{"type", "arc_end"}, {"node_id", "n4"}}
            })}
        };
        BurstProgramIr ir{};
        CompileDiagnostic diag{};
        ASSERT_EQ(CompileSkillFlowToBurstIr(sf.dump(), ir, &diag), CompileStatus::OK) << diag.message;
        ASSERT_EQ(runner.SetSpeedOverride(0.25), jobs::MotionStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        orch.SetDryRun(true);
        const auto q_prog_start = runner.CurrentAllJointPositions();
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);

        for (int t = 0; t < pause_ticks; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << "forward tick=" << t << " pause_ticks=" << pause_ticks;
        }
        const auto pause_st = orch.IpcPauseJob();
        ASSERT_EQ(pause_st, OrchestratorStatus::OK);
        for (int t = 0; t < 200 && orch.Snapshot().state != OrchestratorState::PAUSED && orch.Snapshot().state != OrchestratorState::COMPLETED; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        }
        ASSERT_TRUE(orch.Snapshot().state == OrchestratorState::PAUSED || orch.Snapshot().state == OrchestratorState::COMPLETED);

        ASSERT_EQ(runner.SetSpeedOverride(1.0), jobs::MotionStatus::OK);
        orch.BstepRing().AcknowledgeBackwardWarning(true);
        const auto q_paused = runner.CurrentAllJointPositions();
        const uint64_t out_before = orch.DigitalOutMask64();
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 50.0), BstepStatus::OK) << "pause_ticks=" << pause_ticks;

        for (int t = 0; t < 260; ++t) {
            if (t == 120) {
                const auto r = orch.StepBackwardHoldLease(200000000ULL, 50.0);
                ASSERT_TRUE(r == BstepStatus::OK || r == BstepStatus::AT_TRACE_START) << "renew=" << ToString(r);
            }
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK)
                << "bstep failed at tick=" << t << " pause_ticks=" << pause_ticks
                << " fault=" << orch.Snapshot().fault_code << " viol=" << runner.LastViolationCode();
            ASSERT_NE(runner.State(), jobs::RunnerState::FAULT_LATCHED);
            ASSERT_EQ(runner.LastViolationCode(), 0u);
        }
        const auto q_after_bstep = runner.CurrentAllJointPositions();
        double moved_bstep = 0.0, dist_paused = 0.0, dist_after = 0.0;
        for (int j = 0; j < 6; ++j) {
            const auto u = static_cast<std::size_t>(j);
            moved_bstep = std::max(moved_bstep, std::fabs(q_after_bstep[u] - q_paused[u]));
            dist_paused = std::max(dist_paused, std::fabs(q_paused[u] - q_prog_start[u]));
            dist_after  = std::max(dist_after,  std::fabs(q_after_bstep[u] - q_prog_start[u]));
        }
        EXPECT_LT(dist_after, dist_paused) << "Robot must retract closer to start for pause_ticks=" << pause_ticks;
        EXPECT_GT(moved_bstep, 0.5 * std::min(dist_paused, 1e-4)) << "Robot must retrace meaningfully for pause_ticks=" << pause_ticks;
        orch.ReleaseBackwardHold();
        EXPECT_EQ(orch.DigitalOutMask64(), out_before);
        EXPECT_NE(runner.State(), jobs::RunnerState::FAULT_LATCHED);
        ASSERT_EQ(orch.StopAndResetJob(), OrchestratorStatus::OK);
        EXPECT_EQ(runner.State(), jobs::RunnerState::IDLE);
    }
}

// Group 1 (Unit): Short-to-long transition, pure wrist rotation, check_process clamp, single_statement_stop L2->L1,
// Hold#1->Release->Hold#2 re-projection, override=0 >300 renewals, E-stop non-bypass, M2-DEBT-02 exact-zero tail.
TEST(CtrlBstepDebt01R3, Unit2_ShortToLong_PureWrist_CheckProcess_MultiStmt_ReHold_Renewals_AndSafetyInvariants) {
    // (a) Short final segment (0.02 mm) -> standard 0.50 mm segments AND coarse 50 mm spacing under SafetyShield
    for (double spacing_mm : {0.5, 50.0}) {
        jobs::SimulatedFeedbackPort fb{};
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HomeT1(runner);

        const auto sc = runner.Package().safety;
        const auto q_home = runner.CurrentAllJointPositions();
        auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring = *ring_p;
        ring.ConfigureSpacing(spacing_mm);
        SourceSpanPod sp{}; sp.line_no = 10u; std::snprintf(sp.node_id, sizeof(sp.node_id), "s1");

        // Build 30 normal milestones (0.50 mm each) + 1 tiny final pause segment (0.02 mm)
        std::array<double, 11> q = q_home;
        ASSERT_TRUE(ring.RecordForwardMilestone(q, 0.0, sp, true));
        for (int i = 1; i <= 30; ++i) {
            q[0] = q_home[0] + 0.0012 * static_cast<double>(i);
            q[1] = q_home[1] - 0.0006 * static_cast<double>(i);
            ASSERT_TRUE(ring.RecordForwardMilestone(q, 0.50, sp, false));
        }
        // Final paused position: 0.02 mm past last milestone
        q[0] += 0.000048;
        q[1] -= 0.000024;
        ASSERT_TRUE(ring.RecordForwardMilestone(q, 0.02, sp, true));

        // Move runner cleanly to exact paused pose q via direct PTP
        MoveRunnerToJoints(runner, q, "move-q");

        ring.AcknowledgeBackwardWarning(true);
        ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);

        auto trk_p = std::make_unique<BurstStepTrackerN>();
        auto& trk = *trk_p;
        ASSERT_EQ(trk.Init(sc, runner.CurrentAllJointPositions(), true, 1.0, nullptr), BurstTrackerStatus::OK);
        std::array<double, 11> last_q = runner.CurrentAllJointPositions();
        double cum_s = 0.0;
        BurstTrajectorySamplePod s0{}; s0.span = sp;
        for (int j = 0; j < 11; ++j) s0.q_rad[j] = last_q[static_cast<std::size_t>(j)];
        BackwardStepOutput bout{};
        ASSERT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 120.0, false, last_q, bout), BstepStatus::OK);
        last_q = bout.q_cmd;
        BurstTrajectorySamplePod s1{}; s1.span = bout.active_span; s1.path_s_mm = (cum_s += 0.05);
        for (int j = 0; j < 11; ++j) { s1.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; s1.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
        BurstTrajectorySamplePod pair[2]{s0, s1};
        ASSERT_EQ(trk.PushWindowSamples(pair, 2u, bout.exact_stop_reached), BurstTrackerStatus::OK);
        ASSERT_EQ(runner.StartBurstStepTracking(trk, "short-to-long"), jobs::MotionStatus::OK);

        for (int tick = 0; tick < 800 && runner.State() != jobs::RunnerState::IDLE; ++tick) {
            if (tick % 120 == 0) ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);
            if (!trk.IsFinalBatchPushed() && !trk.IsFinished() && trk.WindowCount() < 6u) {
                const auto st = ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 120.0, false, last_q, bout);
                if (st == BstepStatus::OK) {
                    // M2-DEBT-02 exact-zero inactive tail check
                    for (int j = sc.num_joints; j < 11; ++j) {
                        EXPECT_DOUBLE_EQ(bout.q_cmd[static_cast<std::size_t>(j)], 0.0);
                        EXPECT_DOUBLE_EQ(bout.qd_cmd[static_cast<std::size_t>(j)], 0.0);
                    }
                    last_q = bout.q_cmd;
                    BurstTrajectorySamplePod smp{}; smp.span = bout.active_span; smp.path_s_mm = (cum_s += 0.05);
                    for (int j = 0; j < 11; ++j) { smp.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; smp.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
                    ASSERT_EQ(trk.PushWindowSamples(&smp, 1u, bout.exact_stop_reached), BurstTrackerStatus::OK);
                } else {
                    ASSERT_EQ(st, BstepStatus::AT_TRACE_START);
                    ASSERT_EQ(trk.PushWindowSamples(nullptr, 0u, true), BurstTrackerStatus::OK);
                }
            }
            ASSERT_EQ(runner.StepCycle(), jobs::MotionStatus::OK) << "spacing=" << spacing_mm << " tick=" << tick << " viol=" << runner.LastViolationCode();
            ASSERT_NE(runner.State(), jobs::RunnerState::FAULT_LATCHED);
        }
        EXPECT_EQ(runner.LastViolationCode(), 0u);
    }

    // (b) Pure wrist rotation PTP_REL {A6 0.6} (ds_mm == 0) -> records intermediate milestones & smoothly retraces back to q_init + BCO latched
    {
        jobs::SimulatedFeedbackPort fb{};
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HomeT1(runner);
        HybridBurstOrchestrator orch(runner);
        const auto q_init = runner.CurrentAllJointPositions();

        KrlCompileInput krl{};
        krl.src_source = "DEF W6()\nPTP_REL {A1 0.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.6}\nEND\n";
        BurstProgramIr ir{};
        ASSERT_EQ(CompileKrlToBurstIr(krl, ir), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(6000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_GE(orch.BstepRing().Size(), 10u) << "Pure wrist rotation must record intermediate milestones";
        EXPECT_GT(std::fabs(runner.CurrentAllJointPositions()[5] - q_init[5]), 0.009);

        orch.BstepRing().AcknowledgeBackwardWarning(true);
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 100.0), BstepStatus::OK);
        for (int t = 0; t < 4500; ++t) {
            if (t > 0 && t % 100 == 0) {
                const auto r = orch.StepBackwardHoldLease(200000000ULL, 100.0);
                if (r == BstepStatus::AT_TRACE_START) break;
                ASSERT_EQ(r, BstepStatus::OK);
            }
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << "wrist bstep tick=" << t << " viol=" << runner.LastViolationCode();
            if (runner.State() == jobs::RunnerState::IDLE && t > 20) break;
        }
        orch.ReleaseBackwardHold();
        EXPECT_EQ(runner.LastViolationCode(), 0u);
        EXPECT_LT(std::fabs(runner.CurrentAllJointPositions()[5] - q_init[5]), 1e-4);
        EXPECT_TRUE(orch.BstepRing().Snapshot().bco_required_for_forward);
    }

    // (c) check_process == true with travel_speed_max_mm_s = 30.0 clamps requested 250 mm/s
    {
        auto sc = MakeSafetyN(6, 12.0, 2.5);
        sc.check_process = 1;
        sc.travel_speed_max_mm_s = 30.0;
        auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring = *ring_p;
        SourceSpanPod sp{}; sp.line_no = 5u;
        std::array<double, 11> q{};
        for (int i = 0; i <= 40; ++i) {
            q[0] = 0.001 * static_cast<double>(i);  // 0.001 rad per 0.5 mm => 2 rad/m => 27 mm/s => 0.054 rad/s
            ASSERT_TRUE(ring.RecordForwardMilestone(q, i == 0 ? 0.0 : 0.5, sp, i == 0 || i == 40));
        }
        ring.AcknowledgeBackwardWarning(true);
        ASSERT_EQ(ring.RenewDeadmanLease(1000ULL, 250000000ULL), BstepStatus::OK);
        double max_qd = 0.0;
        uint64_t now = 1000ULL;
        for (int t = 0; t < 60; ++t) {
            now += 1000000ULL;
            BackwardStepOutput bout{};
            ASSERT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now, 250.0, false, q, bout), BstepStatus::OK);
            q = bout.q_cmd;
            max_qd = std::max(max_qd, std::fabs(bout.qd_cmd[0]));
        }
        // Expected cap: 0.90 * 30.0 mm/s * (0.001 rad / 0.5 mm) = 0.054 rad/s
        EXPECT_GT(max_qd, 0.02);
        EXPECT_LE(max_qd, 0.0545) << "check_process travel_speed_max_mm_s must cap #BSTEP speed";
    }

    // (d) Multi-statement single_statement_stop L2 -> L1 boundary crossing + (e) Hold#1 reaching u=0 before robot arrives -> Hold#2
    {
        jobs::SimulatedFeedbackPort fb{};
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HomeT1(runner);
        HybridBurstOrchestrator orch(runner);
        jobs::ToolFrameSnapshot tool{"torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
        orch.SetToolSnapshot(tool);
        std::array<double, 3> tcp{}, rpy{};
        ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, runner.CurrentAllJointPositions(), tcp, rpy));
        const auto q_start = runner.CurrentAllJointPositions();

        const nlohmann::json sf = {
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_2lin"}, {"module_name", "M2"},
            {"nodes", nlohmann::json::array({
                {{"type", "lin"}, {"node_id", "L1"}, {"target_xyz_rpy_mm_rad", {tcp[0] + 2.5, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 60.0}},
                {{"type", "lin"}, {"node_id", "L2"}, {"target_xyz_rpy_mm_rad", {tcp[0] + 5.0, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 60.0}}
            })}
        };
        BurstProgramIr ir{};
        ASSERT_EQ(CompileSkillFlowToBurstIr(sf.dump(), ir), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(8000ULL), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);

        orch.BstepRing().AcknowledgeBackwardWarning(true);
        // Hold #1: retract through L2 until exact stop at L2->L1 boundary
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 80.0), BstepStatus::OK);
        for (int t = 0; t < 4000 && runner.State() != jobs::RunnerState::IDLE; ++t) {
            if (t > 0 && t % 100 == 0) (void)orch.StepBackwardHoldLease(200000000ULL, 80.0);
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << "Hold#1 tick=" << t;
        }
        EXPECT_EQ(runner.State(), jobs::RunnerState::IDLE) << "Hold#1 must reach exact stop at L2->L1 boundary";
        const std::size_t cursor_at_boundary = orch.BstepRing().Snapshot(runner.CurrentTimeNs()).cursor_offset;
        orch.ReleaseBackwardHold();
        EXPECT_EQ(runner.LastViolationCode(), 0u);
        // Hold #2: must cross L2->L1 boundary into L1 (not stuck at lo + 1e-11)
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 80.0), BstepStatus::OK);
        // Release quickly after 4 ticks (mid-segment, while pre-buffer advanced ahead of robot)
        for (int t = 0; t < 4; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_LT(orch.BstepRing().Snapshot(runner.CurrentTimeNs()).cursor_offset, cursor_at_boundary);
        orch.ReleaseBackwardHold();
        // Hold #3: resume smoothly back to start of L1
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 80.0), BstepStatus::OK);
        for (int t = 0; t < 4000 && runner.State() != jobs::RunnerState::IDLE; ++t) {
            if (t > 0 && t % 100 == 0) {
                const auto r = orch.StepBackwardHoldLease(200000000ULL, 80.0);
                if (r == BstepStatus::AT_TRACE_START) break;
                ASSERT_EQ(r, BstepStatus::OK);
            }
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << "Hold#3 tick=" << t;
        }
        orch.ReleaseBackwardHold();
        EXPECT_EQ(runner.LastViolationCode(), 0u);
        EXPECT_STREQ(orch.BstepRing().Snapshot(runner.CurrentTimeNs()).active_span.node_id, "L1");
        double max_start_err = 0.0;
        for (int j = 0; j < 6; ++j) max_start_err = std::max(max_start_err, std::fabs(runner.CurrentAllJointPositions()[static_cast<std::size_t>(j)] - q_start[static_cast<std::size_t>(j)]));
        EXPECT_LT(max_start_err, 1e-3) << "Multi-hold #BSTEP should reach start of L1";
    }

    // (e) Hold #1 pre-buffer hits u=0 then released early -> Hold #2 must NOT falsely return AT_TRACE_START
    {
        auto sc = MakeSafetyN(6, 12.0, 2.5);
        auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring = *ring_p;
        SourceSpanPod sp{}; sp.line_no = 1u;
        std::array<double, 11> q0{}, q1{}, q2{};
        q1[0] = 0.002; q2[0] = 0.004;
        ASSERT_TRUE(ring.RecordForwardMilestone(q0, 0.0, sp, true));
        ASSERT_TRUE(ring.RecordForwardMilestone(q1, 0.5, sp, true));
        ASSERT_TRUE(ring.RecordForwardMilestone(q2, 0.5, sp, true));
        ring.AcknowledgeBackwardWarning(true);
        ASSERT_EQ(ring.RenewDeadmanLease(1000ULL, 250000000ULL), BstepStatus::OK);
        std::array<double, 11> q = q2;
        uint64_t now = 1000ULL;
        for (int t = 0; t < 200; ++t) {
            now += 1000000ULL;
            BackwardStepOutput bout{};
            const auto st = ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now, 120.0, false, q, bout);
            if (st == BstepStatus::AT_TRACE_START || bout.exact_stop_reached) break;
            ASSERT_EQ(st, BstepStatus::OK);
            q = bout.q_cmd;
        }
        ring.ReleaseDeadman();
        // Suppose physical robot actually stopped at q1 (mid-trace) while ring cursor already reached u=0!
        ASSERT_EQ(ring.RenewDeadmanLease(now + 1000000ULL, 250000000ULL), BstepStatus::OK);
        BackwardStepOutput bout2{};
        const auto st2 = ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now + 2000000ULL, 80.0, false, q1, bout2);
        EXPECT_EQ(st2, BstepStatus::OK) << "Hold#2 from physical pose q1 != q0 must project back instead of false AT_TRACE_START";
    }

    // (f) override in {0.0, 0.25, 0.5, 1.0} + >300 lease renewals -> 0 WINDOW_OVERFLOW; bad renewal must NOT extend lease; E-stop 0 bypass
    {
        jobs::SimulatedFeedbackPort fb{};
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HomeT1(runner);
        HybridBurstOrchestrator orch(runner);
        KrlCompileInput krl{};
        krl.src_source = "DEF R300()\nPTP_REL {A1 6.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n";
        BurstProgramIr ir{};
        ASSERT_EQ(CompileKrlToBurstIr(krl, ir), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(6000ULL), OrchestratorStatus::OK);

        orch.BstepRing().AcknowledgeBackwardWarning(true);
        ASSERT_EQ(runner.SetSpeedOverride(0.0), jobs::MotionStatus::OK);
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 60.0), BstepStatus::OK);
        // 320 renewals while override == 0.0 -> must NEVER overflow 256-slot window!
        for (int i = 0; i < 320; ++i) {
            ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 60.0), BstepStatus::OK) << "renew i=" << i;
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        }
        // Invalid speed during renewal must fail closed AND release hold (NOT extend lease)
        EXPECT_EQ(orch.StepBackwardHoldLease(200000000ULL, 251.0), BstepStatus::SPEED_LIMIT_EXCEEDED);
        EXPECT_FALSE(orch.BstepRing().Snapshot(runner.CurrentTimeNs()).lease_active);

        // Resume at override 0.25 -> 0.5 -> 1.0, then inject E-stop mid-stream -> must trip RT_V_ESTOP immediately
        ASSERT_EQ(runner.SetSpeedOverride(0.25), jobs::MotionStatus::OK);
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 60.0), BstepStatus::OK);
        for (int i = 0; i < 10; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(runner.SetSpeedOverride(0.5), jobs::MotionStatus::OK);
        for (int i = 0; i < 10; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(runner.SetSpeedOverride(1.0), jobs::MotionStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        fb.SetHardwareEstop(true);
        // First tick: orchestrator fail-closed intercepts HW E-stop before streaming any #BSTEP step
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_FALSE(orch.BstepRing().Snapshot(runner.CurrentTimeNs()).lease_active);
        // Next runner cycle: SafetyShield itself also latches FAULT_LATCHED with RT_V_ESTOP (0 bypass)
        EXPECT_EQ(runner.StepCycle(), jobs::MotionStatus::SAFETY_REJECTED);
        EXPECT_EQ(runner.State(), jobs::RunnerState::FAULT_LATCHED);
        EXPECT_EQ(runner.LastViolationCode(), RT_V_ESTOP);
    }

    // (g) Round-2 R3 corner-crossing & PickFeasibleSpeed fail-closed regressions:
    //     (1) Short segment L = 1.94 * a_s * dt^2 into 78.5 / 87 / 89.99 / 90.0 deg corners (Spec BLOCKER-1)
    //     (2) Asymmetric qdd_max corners: e2_valid (j2=300 vs j6=600 at 20/32/40/60 deg + arrival phases)
    //         and 9-DOF workcell (pos_tilt=200 vs j6=600 at 20/40 deg) under SafetyShield (Code BLOCKER-1)
    //     (3) Off-path entry bridge respects check_process travel_speed_max_mm_s (MAJOR-3)
    {
        // (g1) Short-seg into 78.5 / 87 / 89.99 / 90.0 deg corners: both rest-start and at-speed runway arrival
        const auto sc = MakeSafetyN(6, 10.0, 2.5);
        const double a_s = 0.35 * 10.0, dt = 0.001, L_short = 1.94 * a_s * dt * dt;
        for (bool with_runway : {false, true}) {
            for (double t0_x : {0.20, 0.05, 2.0e-6, 0.0}) {
                const double t0_y = -std::sqrt(std::max(0.0, 1.0 - t0_x * t0_x));
                auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
                auto& ring = *ring_p;
                SourceSpanPod sp{}; sp.line_no = 1u;
                std::array<double, 11> q_runway{}, q_end{}, q_vtx{}, q_start{};
                q_runway[0] = -0.025; q_runway[1] = 0.0;
                q_end[0] = 0.0; q_end[1] = 0.0;
                q_vtx[0] = L_short; q_vtx[1] = 0.0;
                q_start[0] = q_vtx[0] + 0.05 * t0_x;
                q_start[1] = q_vtx[1] + 0.05 * t0_y;
                ASSERT_TRUE(ring.RecordForwardMilestone(q_start, 0.0, sp, true));
                ASSERT_TRUE(ring.RecordForwardMilestone(q_vtx, 50.0, sp, true));
                ASSERT_TRUE(ring.RecordForwardMilestone(q_end, 0.01, sp, true));
                if (with_runway) ASSERT_TRUE(ring.RecordForwardMilestone(q_runway, 25.0, sp, true));
                ring.AcknowledgeBackwardWarning(true);
                uint64_t now = 1000000ULL;
                ASSERT_EQ(ring.RenewDeadmanLease(now, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);
                std::array<double, 11> q = with_runway ? q_runway : q_end, prev_qd{};
                bool reached = false;
                double max_approach_qd = 0.0, v_cross_q_end = 0.0;
                for (int t = 0; t < 1000; ++t) {
                    now += 1000000ULL;
                    if (t % 150 == 0) ASSERT_EQ(ring.RenewDeadmanLease(now, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);
                    BackwardStepOutput bout{};
                    const auto st = ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now, 200.0, false, q, bout);
                    if (st == BstepStatus::AT_TRACE_START) { reached = true; break; }
                    ASSERT_EQ(st, BstepStatus::OK) << "runway=" << with_runway << " t0_x=" << t0_x << " tick=" << t;
                    if (q[0] < 0.0) max_approach_qd = std::max(max_approach_qd, std::fabs(bout.qd_cmd[0]));
                    if (q[0] < 0.0 && bout.q_cmd[0] >= 0.0) v_cross_q_end = std::fabs(bout.qd_cmd[0]);
                    for (int j = 0; j < 6; ++j) {
                        const auto u = static_cast<std::size_t>(j);
                        EXPECT_LE(std::fabs(bout.qd_cmd[u]), 0.25 * sc.qd_max[u] + 1e-6) << "runway=" << with_runway << " t0_x=" << t0_x << " j=" << j;
                        EXPECT_LE(std::fabs(bout.qd_cmd[u] - prev_qd[u]), sc.qdd_max[u] * dt + 1e-6) << "runway=" << with_runway << " t0_x=" << t0_x << " tick=" << t << " j=" << j;
                    }
                    q = bout.q_cmd; prev_qd = bout.qd_cmd;
                    if (bout.exact_stop_reached) { reached = true; break; }
                }
                if (with_runway) {
                    EXPECT_GT(max_approach_qd, 0.05) << "Runway must accelerate into L_short before corner t0_x=" << t0_x;
                    EXPECT_GT(v_cross_q_end, 1e-4) << "Runway must enter L_short at non-zero speed t0_x=" << t0_x;
                }
                EXPECT_TRUE(reached) << "Corner runway=" << with_runway << " t0_x=" << t0_x << " must complete without stall or acc spike";
                EXPECT_LT(std::hypot(q[0] - q_start[0], q[1] - q_start[1]), 1e-4) << "runway=" << with_runway << " t0_x=" << t0_x;
            }
        }

        // (g2) Asymmetric qdd_max corners under live MotionSimRunner + BurstStepTrackerN + SafetyShield
        struct AsymCase { std::string pkg; int j_slow; int j_fast; double deg; double phase_d; };
        const std::vector<AsymCase> cases = {
            {FixturePath("robot_package_e2_valid.yaml"), 1, 5, 20.0, 7.54e-6},
            {FixturePath("robot_package_e2_valid.yaml"), 1, 5, 32.2, 1.0e-5},
            {FixturePath("robot_package_e2_valid.yaml"), 1, 5, 40.0, 7.54e-6},
            {FixturePath("robot_package_e2_valid.yaml"), 1, 5, 60.0, 1.0e-5},
            {FixturePath("ndof_workcell_6r_track_pos_9dof.yaml"), 7, 5, 20.0, 7.54e-6},
            {FixturePath("ndof_workcell_6r_track_pos_9dof.yaml"), 7, 5, 40.0, 1.0e-5}
        };
        for (const auto& c : cases) {
            jobs::SimulatedFeedbackPort fb{};
            jobs::MotionSimRunner runner(fb);
            ASSERT_EQ(runner.LoadRobotPackageFromFile(c.pkg), jobs::MotionStatus::OK);
            HomeT1(runner);
            const auto sc_raw = runner.Package().safety;
            const auto q0 = runner.CurrentAllJointPositions();
            const double rad = c.deg * 3.14159265358979323846 / 180.0;
            // Trace in forward order: q_start -> q_vtx -> q_mid -> q_end so backward moves q_end -> q_vtx (along j_slow) -> q_start (angled into j_fast)
            std::array<double, 11> q_end = q0, q_vtx = q0, q_start = q0;
            q_end[static_cast<std::size_t>(c.j_slow)] += 0.012 + c.phase_d;
            q_vtx[static_cast<std::size_t>(c.j_slow)] += 0.006;
            q_start[static_cast<std::size_t>(c.j_slow)] = q_vtx[static_cast<std::size_t>(c.j_slow)] - 0.006 * std::cos(rad);
            q_start[static_cast<std::size_t>(c.j_fast)] = q_vtx[static_cast<std::size_t>(c.j_fast)] - 0.006 * std::sin(rad);

            auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
            auto& ring = *ring_p;
            SourceSpanPod sp{}; sp.line_no = 1u;
            ASSERT_TRUE(ring.RecordForwardMilestone(q_start, 0.0, sp, true));
            ASSERT_TRUE(ring.RecordForwardMilestone(q_vtx, 10.0, sp, true));
            ASSERT_TRUE(ring.RecordForwardMilestone(q_end, 10.0, sp, true));
            MoveRunnerToJoints(runner, q_end, "asym-q");

            ring.AcknowledgeBackwardWarning(true);
            ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);
            auto trk_p = std::make_unique<BurstStepTrackerN>();
            auto& trk = *trk_p;
            std::array<double, 11> last_q = runner.CurrentAllJointPositions();
            ASSERT_EQ(trk.Init(sc_raw, last_q, true, 1.0, nullptr), BurstTrackerStatus::OK);
            double cum_s = 0.0;
            BurstTrajectorySamplePod s0{}; s0.span = sp;
            for (int j = 0; j < 11; ++j) s0.q_rad[j] = last_q[static_cast<std::size_t>(j)];
            BackwardStepOutput bout{};
            ASSERT_EQ(ring.StepBackward1ms(sc_raw, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 200.0, false, last_q, bout), BstepStatus::OK);
            last_q = bout.q_cmd;
            BurstTrajectorySamplePod s1{}; s1.span = bout.active_span; s1.path_s_mm = (cum_s += 0.05);
            for (int j = 0; j < 11; ++j) { s1.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; s1.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
            BurstTrajectorySamplePod pair[2]{s0, s1};
            ASSERT_EQ(trk.PushWindowSamples(pair, 2u, bout.exact_stop_reached), BurstTrackerStatus::OK);
            ASSERT_EQ(runner.StartBurstStepTracking(trk, "asym-bstep"), jobs::MotionStatus::OK);
            for (int tick = 0; tick < 800 && runner.State() != jobs::RunnerState::IDLE; ++tick) {
                if (tick % 100 == 0) ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);
                if (!trk.IsFinalBatchPushed() && !trk.IsFinished() && trk.WindowCount() < 6u) {
                    const auto st = ring.StepBackward1ms(sc_raw, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 200.0, false, last_q, bout);
                    if (st == BstepStatus::OK) {
                        last_q = bout.q_cmd;
                        BurstTrajectorySamplePod smp{}; smp.span = bout.active_span; smp.path_s_mm = (cum_s += 0.05);
                        for (int j = 0; j < 11; ++j) { smp.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; smp.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
                        ASSERT_EQ(trk.PushWindowSamples(&smp, 1u, bout.exact_stop_reached), BurstTrackerStatus::OK);
                    } else {
                        ASSERT_EQ(st, BstepStatus::AT_TRACE_START);
                        ASSERT_EQ(trk.PushWindowSamples(nullptr, 0u, true), BurstTrackerStatus::OK);
                    }
                }
                ASSERT_EQ(runner.StepCycle(), jobs::MotionStatus::OK) << "asym deg=" << c.deg << " tick=" << tick << " viol=" << runner.LastViolationCode();
                ASSERT_NE(runner.State(), jobs::RunnerState::FAULT_LATCHED);
            }
            EXPECT_EQ(runner.LastViolationCode(), 0u);
        }

        // (g3) Entry bridge respects check_process travel_speed_max_mm_s
        auto sc_br = MakeSafetyN(6, 12.0, 2.5);
        sc_br.check_process = 1; sc_br.travel_speed_max_mm_s = 25.0;
        auto ring_br_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring_br = *ring_br_p;
        SourceSpanPod sp_br{}; sp_br.line_no = 1u;
        std::array<double, 11> qb0{}, qb1{}, qb_off{};
        qb1[0] = 0.01; qb_off[0] = 0.01; qb_off[1] = 0.005;  // 5 mrad off-path
        ASSERT_TRUE(ring_br.RecordForwardMilestone(qb0, 0.0, sp_br, true));
        ASSERT_TRUE(ring_br.RecordForwardMilestone(qb1, 5.0, sp_br, true));
        ring_br.AcknowledgeBackwardWarning(true);
        ASSERT_EQ(ring_br.RenewDeadmanLease(1000ULL, 250000000ULL), BstepStatus::OK);
        double max_br_qd = 0.0; uint64_t now_br = 1000ULL;
        for (int t = 0; t < 40; ++t) {
            now_br += 1000000ULL; BackwardStepOutput bout{};
            ASSERT_EQ(ring_br.StepBackward1ms(sc_br, jobs::OperationMode::MANUAL_T1, true, now_br, 200.0, false, qb_off, bout), BstepStatus::OK);
            qb_off = bout.q_cmd;
            max_br_qd = std::max(max_br_qd, std::fabs(bout.qd_cmd[1]));
        }
        // Conservative cap: 0.90 * 25.0 / 2500.0 = 0.009 rad/s (must move meaningfully and stay <= 0.0095)
        EXPECT_GT(max_br_qd, 0.001) << "Entry bridge must make non-zero progress under check_process";
        EXPECT_LE(max_br_qd, 0.0095);
    }

    // (h) CTRL-BSTEP-DEBT-02 #1: >= 300 consecutive degenerate milestones (> kMaxDegenerateScan=256) with single_statement_stop=false
    //     MUST NOT teleport to vertex 0 or stop prematurely before real segments 0..10, and must pass live SafetyShield!
    {
        jobs::SimulatedFeedbackPort fb{};
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HomeT1(runner);
        const auto sc_d = runner.Package().safety;
        const auto q_home = runner.CurrentAllJointPositions();
        auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring = *ring_p;
        ring.ConfigureSpacing(0.05);

        std::array<double, 11> q = q_home;
        SourceSpanPod sp0{}; sp0.line_no = 1u; std::snprintf(sp0.node_id, sizeof(sp0.node_id), "seg_real");
        ASSERT_TRUE(ring.RecordForwardMilestone(q, 0.0, sp0, true));
        for (int i = 1; i <= 10; ++i) {
            q[0] = q_home[0] + 0.002 * static_cast<double>(i);
            ASSERT_TRUE(ring.RecordForwardMilestone(q, 1.0, sp0, true));
        }
        const auto q_deg = q;
        // Append 310 (> kMaxDegenerateScan=256) identical-pose degenerate milestones with distinct spans + 1 relative-motion flag
        for (int i = 0; i < 310; ++i) {
            SourceSpanPod spd{}; spd.line_no = static_cast<uint32_t>(100 + i);
            spd.flags = (i == 150) ? kSpanFlagRelativeMotion : 0u;
            std::snprintf(spd.node_id, sizeof(spd.node_id), "deg_%d", i);
            ASSERT_TRUE(ring.RecordForwardMilestone(q_deg, 0.0, spd, true));
        }
        ASSERT_EQ(ring.Size(), 321u);

        MoveRunnerToJoints(runner, q_deg, "move-deg");
        ring.AcknowledgeBackwardWarning(true);
        ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);

        auto trk_p = std::make_unique<BurstStepTrackerN>();
        auto& trk = *trk_p;
        std::array<double, 11> last_q = runner.CurrentAllJointPositions();
        ASSERT_EQ(trk.Init(sc_d, last_q, true, 1.0, nullptr), BurstTrackerStatus::OK);
        double cum_s = 0.0;
        BurstTrajectorySamplePod s0{}; s0.span = sp0;
        for (int j = 0; j < 11; ++j) s0.q_rad[j] = last_q[static_cast<std::size_t>(j)];

        // Tick 1 hits kMaxDegenerateScan=256: MUST NOT teleport to q_home (0) and MUST NOT assert exact_stop_reached!
        BackwardStepOutput bout{};
        ASSERT_EQ(ring.StepBackward1ms(sc_d, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 150.0, false, last_q, bout), BstepStatus::OK);
        EXPECT_FALSE(bout.exact_stop_reached) << "Hitting kMaxDegenerateScan=256 at sv>0 must not prematurely end motion";
        EXPECT_LT(std::fabs(bout.q_cmd[0] - q_deg[0]), 1e-6) << "Must not teleport past real segments to vertex 0";
        EXPECT_DOUBLE_EQ(bout.qd_cmd[0], 0.0);
        EXPECT_GT(ring.Snapshot(runner.CurrentTimeNs()).cursor_offset, 0u);
        for (int j = sc_d.num_joints; j < 11; ++j) {
            EXPECT_DOUBLE_EQ(bout.q_cmd[static_cast<std::size_t>(j)], 0.0);
            EXPECT_DOUBLE_EQ(bout.qd_cmd[static_cast<std::size_t>(j)], 0.0);
        }

        last_q = bout.q_cmd;
        BurstTrajectorySamplePod s1{}; s1.span = bout.active_span; s1.path_s_mm = (cum_s += 0.05);
        for (int j = 0; j < 11; ++j) { s1.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; s1.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
        BurstTrajectorySamplePod pair[2]{s0, s1};
        ASSERT_EQ(trk.PushWindowSamples(pair, 2u, bout.exact_stop_reached), BurstTrackerStatus::OK);
        ASSERT_EQ(runner.StartBurstStepTracking(trk, "deg-310-bstep"), jobs::MotionStatus::OK);

        for (int tick = 0; tick < 800 && runner.State() != jobs::RunnerState::IDLE; ++tick) {
            if (tick % 100 == 0) ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);
            if (!trk.IsFinalBatchPushed() && !trk.IsFinished() && trk.WindowCount() < 6u) {
                const auto st = ring.StepBackward1ms(sc_d, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 150.0, false, last_q, bout);
                if (st == BstepStatus::OK) {
                    last_q = bout.q_cmd;
                    BurstTrajectorySamplePod smp{}; smp.span = bout.active_span; smp.path_s_mm = (cum_s += 0.05);
                    for (int j = 0; j < 11; ++j) { smp.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; smp.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
                    ASSERT_EQ(trk.PushWindowSamples(&smp, 1u, bout.exact_stop_reached), BurstTrackerStatus::OK);
                } else {
                    ASSERT_EQ(st, BstepStatus::AT_TRACE_START);
                    ASSERT_EQ(trk.PushWindowSamples(nullptr, 0u, true), BurstTrackerStatus::OK);
                }
            }
            ASSERT_EQ(runner.StepCycle(), jobs::MotionStatus::OK) << "deg-310 tick=" << tick << " viol=" << runner.LastViolationCode();
            ASSERT_NE(runner.State(), jobs::RunnerState::FAULT_LATCHED);
        }
        EXPECT_EQ(runner.State(), jobs::RunnerState::IDLE);
        EXPECT_EQ(runner.LastViolationCode(), 0u);
        EXPECT_LT(std::fabs(runner.CurrentAllJointPositions()[0] - q_home[0]), 1e-4) << "Must retract smoothly all the way back to q_home";
        EXPECT_TRUE(ring.Snapshot(runner.CurrentTimeNs()).bco_required_for_forward) << "BCO flag inside skipped degenerate cluster must persist";

        // All-degenerate 300-milestone trace (no real segments) must terminate deterministically in ceil(300/256)=2 ticks
        auto ring_all_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring_all = *ring_all_p;
        for (int i = 0; i < 300; ++i) {
            SourceSpanPod spd{}; spd.line_no = static_cast<uint32_t>(1 + i);
            ASSERT_TRUE(ring_all.RecordForwardMilestone(q_home, 0.0, spd, true));
        }
        ring_all.AcknowledgeBackwardWarning(true);
        uint64_t now_a = 1000000ULL;
        ASSERT_EQ(ring_all.RenewDeadmanLease(now_a, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);
        BackwardStepOutput ba{};
        EXPECT_EQ(ring_all.StepBackward1ms(sc_d, jobs::OperationMode::MANUAL_T1, true, now_a + 1000000ULL, 100.0, false, q_home, ba), BstepStatus::OK);
        EXPECT_FALSE(ba.exact_stop_reached);
        EXPECT_EQ(ring_all.StepBackward1ms(sc_d, jobs::OperationMode::MANUAL_T1, true, now_a + 2000000ULL, 100.0, false, q_home, ba), BstepStatus::AT_TRACE_START);
        EXPECT_TRUE(ba.exact_stop_reached);

        // Mid-trace 310-milestone degenerate cluster sandwiched between real segments (real 0..10 -> 310 degenerate -> real 321..335):
        // verifies non-zero moving velocity decelerates cleanly into the cluster, crosses >256 degenerate scans, and reaches q_home under live SafetyShield!
        jobs::SimulatedFeedbackPort fb_m{};
        jobs::MotionSimRunner runner_m(fb_m);
        ASSERT_EQ(runner_m.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HomeT1(runner_m);
        const auto sc_m = runner_m.Package().safety;
        const auto q_m0 = runner_m.CurrentAllJointPositions();
        auto ring_m_p = std::make_unique<BackwardTraceRingBuffer>();
        auto& ring_m = *ring_m_p;
        ring_m.ConfigureSpacing(0.05);
        std::array<double, 11> qm = q_m0;
        ASSERT_TRUE(ring_m.RecordForwardMilestone(qm, 0.0, sp0, true));
        for (int i = 1; i <= 8; ++i) { qm[0] = q_m0[0] + 0.0015 * static_cast<double>(i); ASSERT_TRUE(ring_m.RecordForwardMilestone(qm, 0.5, sp0, true)); }
        for (int i = 0; i < 310; ++i) {
            SourceSpanPod spd{}; spd.line_no = static_cast<uint32_t>(500 + i);
            spd.flags = (i == 120) ? kSpanFlagRelativeMotion : 0u;
            std::snprintf(spd.node_id, sizeof(spd.node_id), "mdeg_%d", i);
            ASSERT_TRUE(ring_m.RecordForwardMilestone(qm, 0.0, spd, true));
        }
        for (int i = 1; i <= 8; ++i) { qm[0] = q_m0[0] + 0.012 + 0.0015 * static_cast<double>(i); ASSERT_TRUE(ring_m.RecordForwardMilestone(qm, 0.5, sp0, true)); }
        MoveRunnerToJoints(runner_m, qm, "move-mid-deg");
        ring_m.AcknowledgeBackwardWarning(true);
        ASSERT_EQ(ring_m.RenewDeadmanLease(runner_m.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);
        auto trk_m_p = std::make_unique<BurstStepTrackerN>();
        auto& trk_m = *trk_m_p;
        std::array<double, 11> lm_q = runner_m.CurrentAllJointPositions();
        ASSERT_EQ(trk_m.Init(sc_m, lm_q, true, 1.0, nullptr), BurstTrackerStatus::OK);
        double lm_s = 0.0;
        BurstTrajectorySamplePod ms0{}; ms0.span = sp0;
        for (int j = 0; j < 11; ++j) ms0.q_rad[j] = lm_q[static_cast<std::size_t>(j)];
        BackwardStepOutput mbout{};
        ASSERT_EQ(ring_m.StepBackward1ms(sc_m, jobs::OperationMode::MANUAL_T1, true, runner_m.CurrentTimeNs(), 150.0, false, lm_q, mbout), BstepStatus::OK);
        lm_q = mbout.q_cmd;
        BurstTrajectorySamplePod ms1{}; ms1.span = mbout.active_span; ms1.path_s_mm = (lm_s += 0.05);
        for (int j = 0; j < 11; ++j) { ms1.q_rad[j] = mbout.q_cmd[static_cast<std::size_t>(j)]; ms1.qd_rad_s[j] = mbout.qd_cmd[static_cast<std::size_t>(j)]; }
        BurstTrajectorySamplePod mpair[2]{ms0, ms1};
        ASSERT_EQ(trk_m.PushWindowSamples(mpair, 2u, mbout.exact_stop_reached), BurstTrackerStatus::OK);
        ASSERT_EQ(runner_m.StartBurstStepTracking(trk_m, "mid-deg-310"), jobs::MotionStatus::OK);
        double max_pre_cluster_qd = 0.0;
        for (int tick = 0; tick < 1200 && runner_m.State() != jobs::RunnerState::IDLE; ++tick) {
            if (tick % 100 == 0) ASSERT_EQ(ring_m.RenewDeadmanLease(runner_m.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);
            if (!trk_m.IsFinalBatchPushed() && !trk_m.IsFinished() && trk_m.WindowCount() < 6u) {
                const auto st = ring_m.StepBackward1ms(sc_m, jobs::OperationMode::MANUAL_T1, true, runner_m.CurrentTimeNs(), 150.0, false, lm_q, mbout);
                if (st == BstepStatus::OK) {
                    if (lm_q[0] > q_m0[0] + 0.013) max_pre_cluster_qd = std::max(max_pre_cluster_qd, std::fabs(mbout.qd_cmd[0]));
                    lm_q = mbout.q_cmd;
                    BurstTrajectorySamplePod smp{}; smp.span = mbout.active_span; smp.path_s_mm = (lm_s += 0.05);
                    for (int j = 0; j < 11; ++j) { smp.q_rad[j] = mbout.q_cmd[static_cast<std::size_t>(j)]; smp.qd_rad_s[j] = mbout.qd_cmd[static_cast<std::size_t>(j)]; }
                    ASSERT_EQ(trk_m.PushWindowSamples(&smp, 1u, mbout.exact_stop_reached), BurstTrackerStatus::OK);
                } else {
                    ASSERT_EQ(st, BstepStatus::AT_TRACE_START);
                    ASSERT_EQ(trk_m.PushWindowSamples(nullptr, 0u, true), BurstTrackerStatus::OK);
                }
            }
            ASSERT_EQ(runner_m.StepCycle(), jobs::MotionStatus::OK) << "mid-deg tick=" << tick << " viol=" << runner_m.LastViolationCode();
            ASSERT_NE(runner_m.State(), jobs::RunnerState::FAULT_LATCHED);
        }
        EXPECT_GT(max_pre_cluster_qd, 0.05) << "Must approach mid-trace degenerate cluster at non-zero speed";
        EXPECT_EQ(runner_m.State(), jobs::RunnerState::IDLE);
        EXPECT_EQ(runner_m.LastViolationCode(), 0u);
        EXPECT_LT(std::fabs(runner_m.CurrentAllJointPositions()[0] - q_m0[0]), 1e-4);
        EXPECT_TRUE(ring_m.Snapshot(runner_m.CurrentTimeNs()).bco_required_for_forward);
    }
}

// Group 2 (Property): Across 6 robots (real 6R + 9-DOF track/pos + 5-DOF PPPRR gantry), 4 spacings, 90-180 deg corners -> 0 Shield rejects
TEST(CtrlBstepDebt01R3, Property_AllRobots_AllSpacings_SharpCorners_ZeroSafetyShieldRejects_AndBcoInvariant) {
    const std::vector<std::string> pkgs = {
        FixturePath("robot_package_e2_valid.yaml"),
        RealRobotPath("yaskawa_ma2010.yaml"),
        RealRobotPath("kuka_kr10r1420.yaml"),
        RealRobotPath("yaskawa_gp110.yaml"),
        FixturePath("ndof_workcell_6r_track_pos_9dof.yaml"),
        FixturePath("ndof_gantry_ppprr_5dof.yaml")
    };
    for (const auto& pkg_path : pkgs) {
        for (double spacing_mm : {0.05, 0.5, 5.0, 50.0}) {
            jobs::SimulatedFeedbackPort fb{};
            jobs::MotionSimRunner runner(fb);
            ASSERT_EQ(runner.LoadRobotPackageFromFile(pkg_path), jobs::MotionStatus::OK) << pkg_path;
            HomeT1(runner);

            auto sc = runner.Package().safety;
            const int nj = sc.num_joints;
            for (int j = 0; j < nj && j < 11; ++j) {
                sc.qd_max[static_cast<std::size_t>(j)] = runner.T1LimitsN().qd_max_rad_s[static_cast<std::size_t>(j)];
            }
            const jobs::ToolFrameSnapshot tool{"torch", "base", sc.tcp_xyz_mm, sc.tcp_rpy_rad};
            const auto q_home = runner.CurrentAllJointPositions();
            auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
            auto& ring = *ring_p;
            ring.ConfigureSpacing(spacing_mm);

            // Build sharp 90-180 deg zig-zag corner path inside joint limits (with true TCP arc length & relative-motion flag)
            auto clamp_j = [&](int j, double val) {
                const auto u = static_cast<std::size_t>(j);
                return std::clamp(val, sc.q_min[u] + 0.02, sc.q_max[u] - 0.02);
            };
            std::array<double, 11> q = q_home;
            std::array<double, 3> prev_tcp{}, cur_tcp{}, rpy{};
            ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q, prev_tcp, rpy));
            SourceSpanPod sp0{}; sp0.line_no = 1u;
            ASSERT_TRUE(ring.RecordForwardMilestone(q, 0.0, sp0, true));
            for (int step = 1; step <= 40; ++step) {
                // Multi-angle path: 0..10 straight j0, 11..20 ~35-deg turn into j1+last, 21..30 ~60-deg corner, 31..40 180-deg reversal
                const double dir0 = (step <= 10) ? 1.0 : ((step <= 20) ? 0.82 : ((step <= 30) ? 0.40 : -1.0));
                const double dir1 = (step <= 10) ? 0.0 : ((step <= 20) ? 0.57 : ((step <= 30) ? 0.92 : -0.35));
                const double step_mag0 = 0.002 * std::min(1.0, sc.qd_max[0]);
                const double step_mag1 = 0.002 * std::min(1.0, sc.qd_max[1]);
                q[0] = clamp_j(0, q[0] + dir0 * step_mag0);
                q[1] = clamp_j(1, q[1] + dir1 * step_mag1);
                if (nj > 5) q[static_cast<std::size_t>(nj - 1)] = clamp_j(nj - 1, q[static_cast<std::size_t>(nj - 1)] + 0.001 * dir1 * std::min(1.0, sc.qd_max[static_cast<std::size_t>(nj - 1)]));
                ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q, cur_tcp, rpy));
                const double dx = cur_tcp[0] - prev_tcp[0], dy = cur_tcp[1] - prev_tcp[1], dz = cur_tcp[2] - prev_tcp[2];
                const double true_arc_mm = std::sqrt(dx * dx + dy * dy + dz * dz);
                prev_tcp = cur_tcp;
                SourceSpanPod sp = sp0;
                sp.flags = (step == 15) ? kSpanFlagRelativeMotion : 0u;
                ASSERT_TRUE(ring.RecordForwardMilestone(q, true_arc_mm, sp, false));
            }
            // Add asymmetric short pause gap at end
            q[0] = clamp_j(0, q[0] - 0.00008);
            ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q, cur_tcp, rpy));
            const double end_arc_mm = std::sqrt(
                (cur_tcp[0] - prev_tcp[0]) * (cur_tcp[0] - prev_tcp[0]) +
                (cur_tcp[1] - prev_tcp[1]) * (cur_tcp[1] - prev_tcp[1]) +
                (cur_tcp[2] - prev_tcp[2]) * (cur_tcp[2] - prev_tcp[2]));
            ASSERT_TRUE(ring.RecordForwardMilestone(q, end_arc_mm, sp0, true));

            MoveRunnerToJoints(runner, q, "prop-q");

            ring.AcknowledgeBackwardWarning(true);
            ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);

            auto trk_p = std::make_unique<BurstStepTrackerN>();
            auto& trk = *trk_p;
            std::array<double, 11> last_q = runner.CurrentAllJointPositions();
            ASSERT_EQ(trk.Init(sc, last_q, true, 1.0, nullptr), BurstTrackerStatus::OK);
            double cum_s = 0.0;
            BurstTrajectorySamplePod s0{}; s0.span = sp0;
            for (int j = 0; j < 11; ++j) s0.q_rad[j] = last_q[static_cast<std::size_t>(j)];
            BackwardStepOutput bout{};
            ASSERT_EQ(ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 200.0, false, last_q, bout), BstepStatus::OK);
            EXPECT_EQ(bout.mutated_io_mask64, 0ULL);
            last_q = bout.q_cmd;
            BurstTrajectorySamplePod s1{}; s1.span = bout.active_span; s1.path_s_mm = (cum_s += 0.05);
            for (int j = 0; j < 11; ++j) { s1.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; s1.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
            BurstTrajectorySamplePod pair[2]{s0, s1};
            ASSERT_EQ(trk.PushWindowSamples(pair, 2u, bout.exact_stop_reached), BurstTrackerStatus::OK);
            ASSERT_EQ(runner.StartBurstStepTracking(trk, "prop-bstep"), jobs::MotionStatus::OK);

            for (int tick = 0; tick < 2500 && runner.State() != jobs::RunnerState::IDLE; ++tick) {
                if (tick % 100 == 0) ASSERT_EQ(ring.RenewDeadmanLease(runner.CurrentTimeNs(), 250000000ULL), BstepStatus::OK);
                if (!trk.IsFinalBatchPushed() && !trk.IsFinished() && trk.WindowCount() < 6u) {
                    const auto st = ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, runner.CurrentTimeNs(), 200.0, false, last_q, bout);
                    if (st == BstepStatus::OK) {
                        EXPECT_EQ(bout.mutated_io_mask64, 0ULL);
                        for (int j = nj; j < 11; ++j) {
                            EXPECT_DOUBLE_EQ(bout.q_cmd[static_cast<std::size_t>(j)], 0.0);
                            EXPECT_DOUBLE_EQ(bout.qd_cmd[static_cast<std::size_t>(j)], 0.0);
                        }
                        last_q = bout.q_cmd;
                        BurstTrajectorySamplePod smp{}; smp.span = bout.active_span; smp.path_s_mm = (cum_s += 0.05);
                        for (int j = 0; j < 11; ++j) { smp.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; smp.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
                        ASSERT_EQ(trk.PushWindowSamples(&smp, 1u, bout.exact_stop_reached), BurstTrackerStatus::OK);
                    } else {
                        ASSERT_EQ(st, BstepStatus::AT_TRACE_START);
                        ASSERT_EQ(trk.PushWindowSamples(nullptr, 0u, true), BurstTrackerStatus::OK);
                    }
                }
                ASSERT_EQ(runner.StepCycle(), jobs::MotionStatus::OK)
                    << "pkg=" << pkg_path << " spacing=" << spacing_mm << " tick=" << tick << " viol=" << runner.LastViolationCode();
                ASSERT_NE(runner.State(), jobs::RunnerState::FAULT_LATCHED);
            }
            EXPECT_EQ(runner.State(), jobs::RunnerState::IDLE) << pkg_path << " spacing=" << spacing_mm;
            EXPECT_EQ(runner.LastViolationCode(), 0u) << pkg_path;
            double home_err = 0.0;
            for (int j = 0; j < nj; ++j) home_err = std::max(home_err, std::fabs(runner.CurrentAllJointPositions()[static_cast<std::size_t>(j)] - q_home[static_cast<std::size_t>(j)]));
            EXPECT_LT(home_err, 1e-3) << pkg_path << " spacing=" << spacing_mm;
            EXPECT_TRUE(ring.Snapshot().bco_required_for_forward) << "BCO must latch across kSpanFlagRelativeMotion on " << pkg_path << " spacing=" << spacing_mm;
        }
    }
}

// Group 3 (Fuzz): >= 10,000 adversarial & randomized sequences fail-closed, 0 crash, 0 throw, exact-zero tail, 0 IO mutation
TEST(CtrlBstepDebt01R3, Fuzz_TwelveThousandAdversarialBstepAndTrackerSequencesFailClosed) {
    std::mt19937_64 rng(0xC7B57E01ULL);
    const auto sc = MakeSafetyN(6, 5.236, 2.5);
    auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
    auto bst_p = std::make_unique<BurstStepTrackerN>();
    auto& ring = *ring_p;
    auto& bst = *bst_p;

    std::array<double, 11> base_q{};
    ASSERT_EQ(bst.Init(sc, base_q, true, 1.0, &ring), BurstTrackerStatus::OK);
    // Final batch guard check: pushing >0 samples after is_final_batch=true must return INVALID_ARGUMENT
    BurstTrajectorySamplePod s_fin{};
    ASSERT_EQ(bst.PushWindowSamples(&s_fin, 1u, true), BurstTrackerStatus::OK);
    EXPECT_EQ(bst.PushWindowSamples(&s_fin, 1u, false), BurstTrackerStatus::INVALID_ARGUMENT);
    EXPECT_EQ(bst.PushWindowSamples(nullptr, 0u, true), BurstTrackerStatus::OK);

    // Seed ring with valid multi-axis trace
    ASSERT_EQ(bst.Init(sc, base_q, true, 1.0, &ring), BurstTrackerStatus::OK);
    SourceSpanPod sp{}; sp.line_no = 1u;
    std::array<double, 11> cur_q{}, prev_qd{};
    bool continuous_ok = false;
    double bst_s = 0.0;
    for (int k = 0; k < 40; ++k) {
        cur_q[0] = 0.002 * static_cast<double>(k);
        cur_q[1] = 0.001 * std::sin(0.25 * static_cast<double>(k));
        ASSERT_TRUE(ring.RecordForwardMilestone(cur_q, 0.5, sp, k == 0 || k == 39));
    }

    uint64_t now_ns = 1000000ULL;
    for (int iter = 0; iter < 12000; ++iter) {
        const uint64_t r = rng();
        now_ns += 1000000ULL;

        if ((r & 31ULL) == 0ULL) {
            std::array<double, 11> mq = cur_q;
            const std::size_t ax = static_cast<std::size_t>((r >> 22) % 6ULL);
            if (r & 64ULL) mq[ax] = std::numeric_limits<double>::quiet_NaN();
            else mq[ax] = std::clamp(mq[ax] + ((r & 128ULL) ? 0.001 : -0.001), -2.5, 2.5);
            const double arc = (r & 256ULL) ? -1.0 : ((r & 512ULL) ? std::numeric_limits<double>::infinity() : 0.25);
            if (ring.RecordForwardMilestone(mq, arc, sp, (r & 1024ULL) != 0ULL)) { continuous_ok = false; prev_qd.fill(0.0); }
        }
        if ((r & 15ULL) == 1ULL) ring.AcknowledgeBackwardWarning((r & 2048ULL) != 0ULL);
        if ((r & 15ULL) == 2ULL) (void)ring.RenewDeadmanLease(now_ns, ((r % 300ULL) + 1ULL) * 1000000ULL);
        if ((r & 63ULL) == 3ULL) { ring.ReleaseDeadman(); continuous_ok = false; prev_qd.fill(0.0); }

        std::array<double, 11> fq = cur_q;
        if (r & 4096ULL) fq[2] = std::numeric_limits<double>::quiet_NaN();
        if (r & 8192ULL) fq[8] = 1.0e-10;  // tiny non-zero inactive tail (within 1e-9): output MUST still be exact 0.0!
        if (r & 16384ULL) fq[9] = 0.25;    // large corrupt inactive tail: MUST reject INVALID_ARGUMENT!
        const double spd = (r & 32768ULL) ? 300.0 : ((r & 65536ULL) ? -5.0 : ((r & 131072ULL) ? std::numeric_limits<double>::quiet_NaN() : 120.0));
        const auto mode = (r & 262144ULL) ? jobs::OperationMode::MANUAL_T2 : jobs::OperationMode::MANUAL_T1;

        BackwardStepOutput bout{};
        const auto st = ring.StepBackward1ms(sc, mode, (r & 524288ULL) != 0ULL, now_ns, spd, (r & 1048576ULL) != 0ULL, fq, bout);
        EXPECT_EQ(bout.mutated_io_mask64, 0ULL);
        if ((r & 16384ULL) != 0ULL) {
            EXPECT_EQ(st, BstepStatus::INVALID_ARGUMENT);
        }
        if (st == BstepStatus::OK) {
            for (int j = 0; j < sc.num_joints; ++j) {
                const auto u = static_cast<std::size_t>(j);
                ASSERT_TRUE(std::isfinite(bout.q_cmd[u]));
                ASSERT_TRUE(std::isfinite(bout.qd_cmd[u]));
                EXPECT_LE(std::fabs(bout.qd_cmd[u]), sc.qd_max[u] + 1e-6);
                if (continuous_ok) EXPECT_LE(std::fabs(bout.qd_cmd[u] - prev_qd[u]), sc.qdd_max[u] * 0.001 + 1e-6);
            }
            for (int j = sc.num_joints; j < 11; ++j) {
                EXPECT_DOUBLE_EQ(bout.q_cmd[static_cast<std::size_t>(j)], 0.0);
                EXPECT_DOUBLE_EQ(bout.qd_cmd[static_cast<std::size_t>(j)], 0.0);
            }
            cur_q = bout.q_cmd;
            prev_qd = bout.qd_cmd;
            continuous_ok = !bout.exact_stop_reached;
            if ((r & 7ULL) == 0ULL && !bst.IsFinalBatchPushed() && bst.AvailableWindowSlots() > 0u) {
                BurstTrajectorySamplePod fpod{}; fpod.path_s_mm = (bst_s += 0.05); fpod.span = bout.active_span;
                for (int j = 0; j < 11; ++j) { fpod.q_rad[j] = bout.q_cmd[static_cast<std::size_t>(j)]; fpod.qd_rad_s[j] = bout.qd_cmd[static_cast<std::size_t>(j)]; }
                (void)bst.PushWindowSamples(&fpod, 1u, false);
                robotcore::rt::TrackerStepOutputN tout{};
                (void)bst.Step(cur_q, prev_qd, (r & 2097152ULL) ? 0.5 : 1.0, tout);
            }
        } else {
            continuous_ok = false;
            prev_qd.fill(0.0);
        }
    }
}

// Group 4 (Timing): 10,000 samples on 11-DOF dense zig-zag corner trace (full K=64 lookahead) -> p50 < 10 us, p99 < 50 us
TEST(CtrlBstepDebt01R3, Timing_11DofWorstCaseCornerBstep_Under10UsP50And50UsP99) {
    const auto sc = MakeSafetyN(11, 8.0, 2.5);
    auto ring_p = std::make_unique<BackwardTraceRingBuffer>();
    auto& ring = *ring_p;
    ring.ConfigureSpacing(0.05);

    std::array<double, 11> q{};
    SourceSpanPod sp{}; sp.line_no = 1u;
    for (std::size_t i = 0; i < kBackwardTraceCapacity; ++i) {
        const double sign = ((i / 16u) % 2u == 0u) ? 1.0 : -1.0;
        for (int j = 0; j < 11; ++j) {
            q[static_cast<std::size_t>(j)] += (j % 2 == 0 ? 0.0005 : 0.0003 * sign);
        }
        ASSERT_TRUE(ring.RecordForwardMilestone(q, 0.2, sp, i == 0u));
    }
    ring.AcknowledgeBackwardWarning(true);
    uint64_t now_ns = 1000000ULL;
    ASSERT_EQ(ring.RenewDeadmanLease(now_ns, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);

    // Warm up caches
    for (int w = 0; w < 100; ++w) {
        now_ns += 1000000ULL;
        BackwardStepOutput bout{};
        if (ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now_ns, 150.0, false, q, bout) == BstepStatus::OK) {
            q = bout.q_cmd;
        }
    }

    std::vector<double> us_samples;
    us_samples.reserve(10000u);
    for (int i = 0; i < 10000; ++i) {
        now_ns += 1000000ULL;
        if (i % 150 == 0) ASSERT_EQ(ring.RenewDeadmanLease(now_ns, kMaxBstepDeadmanLeaseNs), BstepStatus::OK);
        BackwardStepOutput bout{};
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = ring.StepBackward1ms(sc, jobs::OperationMode::MANUAL_T1, true, now_ns, 150.0, false, q, bout);
        const auto t1 = std::chrono::steady_clock::now();
        us_samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        if (st == BstepStatus::OK) {
            q = bout.q_cmd;
        } else if (st == BstepStatus::AT_TRACE_START) {
            // Re-seed cursor at end without reallocation
            std::array<double, 11> q_end = q;
            q_end[0] += 0.0005;
            (void)ring.RecordForwardMilestone(q_end, 0.2, sp, true);
            q = q_end;
        }
    }
    std::sort(us_samples.begin(), us_samples.end());
    const double p50 = us_samples[5000];
    const double p99 = us_samples[9900];
    std::printf("[CTRL_BSTEP_TIMING] n=10000 11-DOF p50_us=%.3f p99_us=%.3f max_us=%.3f\n", p50, p99, us_samples.back());
    EXPECT_LT(p50, 10.0) << "p50_us=" << p50;
    EXPECT_LT(p99, 50.0) << "p99_us=" << p99;
}

}  // namespace
