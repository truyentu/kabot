#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace {
using robotcontroller::adapters::MailboxFeedbackPort;
using robotcontroller::dataplane::SessionEventLogger;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_e3u4_seq{1ULL};
std::string ValidFixturePath() {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").string();
}
std::filesystem::path MakeLogDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("e3u4_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_e3u4_seq.fetch_add(1ULL)));
}

TEST(MailboxHomingOverrideTest, SyncAndTwoThreadSpscMailboxWatchdogHighSpeedDropAndConcurrency) {
    // 1) Verify single-threaded synchronous mode (!IsWorkerRunning) + package reload clears IsHomed().
    {
        MailboxFeedbackPort sync_mb;
        EXPECT_FALSE(sync_mb.IsWorkerRunning());
        sync_mb.SetInitialJointPose({0.10, 0.45, 0.15, -0.05, 0.55, 0.10});
        MotionSimRunner sync_runner(sync_mb, nullptr, 500000000ULL);
        ASSERT_EQ(sync_runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
        EXPECT_FALSE(sync_runner.IsHomed());
        ASSERT_EQ(sync_runner.StartHoming(0.25, "sync-home"), MotionStatus::OK);
        ASSERT_EQ(sync_runner.RunUntilSettled(50000ULL), MotionStatus::OK);
        EXPECT_TRUE(sync_runner.IsHomed());
        EXPECT_GT(sync_mb.MailboxRoundTripCount(), 100ULL);
        ASSERT_EQ(sync_runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
        EXPECT_FALSE(sync_runner.IsHomed());
    }

    // 2) Verify 2-thread SPSC worker mode, 3-cycle missed-command fault latch, high-speed command drop, and concurrent access.
    MailboxFeedbackPort mb;
    ASSERT_TRUE(mb.StartWorker());
    EXPECT_TRUE(mb.IsWorkerRunning());
    SessionEventLogger logger(MakeLogDir("mb_watchdog"));
    ASSERT_EQ(logger.OpenSession({"e3u4_s1", "generic_6axis_e2", "welding_torch", "op1", "", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);

    MotionSimRunner runner(mb, &logger, 500000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    EXPECT_FALSE(runner.ReadIoState().drive_running);

    ASSERT_EQ(runner.StartJogJoint(0, 0.08, 0.25, "mb-jog-1"), MotionStatus::OK);
    std::atomic<bool> stop_poller{false};
    std::thread poller([&] {
        while (!stop_poller.load(std::memory_order_relaxed)) {
            const auto snap = runner.ReadIoState();
            EXPECT_LE(snap.safety_verdict, RT_VERDICT_UNKNOWN);
        }
    });
    for (int i = 0; i < 30; ++i) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    }
    stop_poller.store(true, std::memory_order_relaxed);
    poller.join();
    EXPECT_GE(mb.MailboxRoundTripCount(), 30ULL);
    EXPECT_TRUE(runner.ReadIoState().drive_running);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), 0.010);

    // High-speed dropped command -> tracker FEEDBACK_DIVERGED routes through RtCycle::Prepare(HOLD) & zeroes qd!
    mb.SetDropCommands(true);
    MotionStatus drop_st = MotionStatus::OK;
    for (int i = 0; i < 5 && drop_st == MotionStatus::OK; ++i) {
        (void)runner.RefreshJogKeepalive();
        drop_st = runner.StepCycle();
    }
    EXPECT_EQ(drop_st, MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    for (double v : runner.CurrentJointVelocities()) EXPECT_DOUBLE_EQ(v, 0.0);
    EXPECT_FALSE(runner.ReadIoState().drive_running);
    mb.SetDropCommands(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);

    // Autonomous 5-cycle controller hang -> 3 consecutive stale drive ticks latch RT_STATUS_FAULT in SimulatedDrive.
    ASSERT_EQ(runner.StartJogJoint(0, 0.04, 0.25, "mb-hang"), MotionStatus::OK);
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    mb.SimulateControllerHangCycles(5);
    EXPECT_TRUE(runner.ReadIoState().drive_fault_active);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.LastViolationCode(), RT_V_SERVO_FAULT);

    mb.SetHardwareServoFault(true);
    EXPECT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::FAULT_LATCHED);
    mb.SetHardwareServoFault(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_FALSE(runner.ReadIoState().drive_fault_active);
    mb.StopWorker();
}

TEST(MailboxHomingOverrideTest, HomingLifecycleCancelEstopResetAndModeEnforcement) {
    MailboxFeedbackPort mb;
    ASSERT_TRUE(mb.StartWorker());
    const std::array<double, 6> poweron_q{0.18, 0.52, 0.22, -0.15, 0.62, 0.25};
    mb.SetInitialJointPose(poweron_q);

    SessionEventLogger logger(MakeLogDir("homing"));
    ASSERT_EQ(logger.OpenSession({"e3u4_s2", "generic_6axis_e2", "welding_torch", "op1", "", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);

    MotionSimRunner runner(mb, &logger, 500000000ULL);
    EXPECT_EQ(runner.StartHoming(), MotionStatus::UNCONFIGURED);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    EXPECT_FALSE(runner.IsHomed());
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(runner.CurrentJointPositions()[i], poweron_q[i], 1e-9);

    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    EXPECT_EQ(runner.StartHoming(0.25, "hm-auto"), MotionStatus::MODE_FORBIDDEN);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    EXPECT_EQ(runner.StartHoming(0.50, "hm-fast"), MotionStatus::MODE_FORBIDDEN);
    EXPECT_EQ(runner.StartHoming(0.0, "hm-zero"), MotionStatus::INVALID_ARGUMENT);

    ASSERT_EQ(runner.StartHoming(0.25, "hm-cancel"), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::HOMING);
    for (int i = 0; i < 40; ++i) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    EXPECT_FALSE(runner.IsHomed());
    ASSERT_EQ(runner.RequestHoldStop("cancel_homing"), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    ASSERT_EQ(runner.RunUntilSettled(10000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_FALSE(runner.IsHomed());

    ASSERT_EQ(runner.StartHoming(0.25, "hm-complete"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(50000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_TRUE(runner.IsHomed());
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(runner.CurrentJointPositions()[i], runner.Package().kinematics.home_position[i], 1e-9);
    }

    mb.SetHardwareEstop(true);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    EXPECT_FALSE(runner.IsHomed());
    EXPECT_TRUE(runner.ReadIoState().estop_active);
    mb.SetHardwareEstop(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    EXPECT_FALSE(runner.IsHomed());
    mb.StopWorker();
}

TEST(MailboxHomingOverrideTest, LiveSpeedOverrideZeroFeedHoldResumePropertyFuzzAndTiming) {
    MailboxFeedbackPort mb;
    ASSERT_TRUE(mb.StartWorker());
    SessionEventLogger logger(MakeLogDir("override"));
    ASSERT_EQ(logger.OpenSession({"e3u4_s3", "generic_6axis_e2", "welding_torch", "op1", "job_ovr", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);

    MotionSimRunner runner(mb, &logger, 500000000ULL);
    EXPECT_EQ(runner.SetSpeedOverride(0.5), MotionStatus::UNCONFIGURED);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "hm-init"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(50000ULL), MotionStatus::OK);
    ASSERT_TRUE(runner.IsHomed());

    // 2,500-iteration deterministic PRNG bit-cast + boundary fuzz on SetSpeedOverride and StartHoming!
    uint64_t fz = 0x9E3779B97F4A7C15ULL;
    for (int i = 0; i < 2500; ++i) {
        fz ^= fz << 13; fz ^= fz >> 7; fz ^= fz << 17;
        double val = 0.0;
        std::memcpy(&val, &fz, sizeof(val));
        if ((i & 7) == 0) val = -0.001 * (i + 1);
        else if ((i & 7) == 1) val = 1.0 + 1e-6 * (i + 1);
        const auto st = runner.SetSpeedOverride(val);
        if (std::isfinite(val) && val >= 0.0 && val <= 1.0) EXPECT_EQ(st, MotionStatus::OK);
        else EXPECT_EQ(st, MotionStatus::INVALID_ARGUMENT);
        EXPECT_TRUE(std::isfinite(runner.SpeedOverride()));
        EXPECT_GE(runner.SpeedOverride(), 0.0);
        EXPECT_LE(runner.SpeedOverride(), 1.0);
        if (!std::isfinite(val) || val <= 0.0 || val > 0.25) EXPECT_NE(runner.StartHoming(val), MotionStatus::OK);
    }
    ASSERT_EQ(runner.SetSpeedOverride(1.0), MotionStatus::OK);

    JobManager jobs(runner);
    ASSERT_EQ(jobs.SetActiveToolSnapshot({"welding_torch", "base", runner.Package().safety.tcp_xyz_mm,
                                          runner.Package().safety.tcp_rpy_rad}),
              JobStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    auto q1 = runner.CurrentJointPositions(), q2 = q1;
    q1[0] += 0.14; q1[1] += 0.06; q2[0] -= 0.05; q2[2] += 0.08;
    WaypointJob job{"job_ovr", "generic_6axis_e2", "welding_torch", "base",
                    {{WaypointKind::JOINT, q1, {}, {1, 0, 0, 0}, 0.90},
                     {WaypointKind::JOINT, q2, {}, {1, 0, 0, 0}, 0.90}}};
    ASSERT_EQ(jobs.LoadAndPreflightJob(job, "pf-ovr"), JobStatus::OK);
    ASSERT_EQ(jobs.StartJob(false, "run-ovr"), JobStatus::OK);

    for (int i = 0; i < 80; ++i) ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), 0.015);
    ASSERT_EQ(runner.SetSpeedOverride(0.0, "ovr-zero"), MotionStatus::OK);
    for (int i = 0; i < 300; ++i) ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::RUNNING);
    const auto frozen_q = runner.CurrentJointPositions();
    for (double v : runner.CurrentJointVelocities()) EXPECT_NEAR(v, 0.0, 1e-12);
    for (int i = 0; i < 30; ++i) ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(runner.CurrentJointPositions()[i], frozen_q[i], 1e-12);

    ASSERT_EQ(runner.SetSpeedOverride(0.35, "ovr-35"), MotionStatus::OK);
    for (int i = 0; i < 200; ++i) ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), 0.005);

    uint32_t rng = 0xE304BEEFu;
    std::vector<uint64_t> step_ns;
    step_ns.reserve(20000);
    int guard = 0;
    while (jobs.State() == JobState::RUNNING && guard++ < 150000) {
        if ((guard % 250) == 0) {
            rng = rng * 1664525u + 1013904223u;
            const double ovr = (guard > 12000) ? 1.0 : (0.20 + 0.80 * ((rng >> 16) & 0xFFu) / 255.0);
            ASSERT_EQ(runner.SetSpeedOverride(ovr), MotionStatus::OK);
        }
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        if (step_ns.size() < 20000u) {
            step_ns.push_back(static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()));
        }
    }
    ASSERT_EQ(jobs.State(), JobState::COMPLETED);
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(runner.CurrentJointPositions()[i], q2[i], 1e-9);

    ASSERT_FALSE(step_ns.empty());
    std::sort(step_ns.begin(), step_ns.end());
    const uint64_t p50 = step_ns[step_ns.size() / 2], p99 = step_ns[(step_ns.size() * 99) / 100];
    std::cout << "[APP_MAILBOX_STEP_NS] samples=" << step_ns.size() << " p50=" << p50 << " p99=" << p99 << "\n";
    EXPECT_LT(p50, 500000ULL);
    mb.StopWorker();
}
}  // namespace
