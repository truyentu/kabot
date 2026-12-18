#include "robotcontroller/jobs/JobManager.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::jobs;
using robotcontroller::dataplane::OperatorEvent;
using robotcontroller::dataplane::SafetyEventRecord;
using robotcontroller::dataplane::SessionEventLogger;

std::atomic<uint64_t> g_u3_seq{1ULL};
std::string ValidFixturePath() {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").string();
}
std::filesystem::path MakeScratchDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("u3_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_u3_seq.fetch_add(1ULL)));
}
bool HasAction(const std::vector<OperatorEvent>& ops, const std::string& action) {
    for (const auto& ev : ops) if (ev.action == action) return true;
    return false;
}
void JogDone(MotionSimRunner& runner) {
    while (runner.State() != RunnerState::IDLE) {
        ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    }
}

TEST(JobManagerTest, TeachProvenanceFull3dOrientationRoundTripAndAutoExecution) {
    SimulatedFeedbackPort fb;
    const auto dir = MakeScratchDir("teach_auto");
    SessionEventLogger logger(dir / "logs");
    ASSERT_EQ(logger.OpenSession({"u3_s1", "generic_6axis_e2", "welding_torch", "op1", "job_01", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);
    MotionSimRunner runner(fb, &logger, 500000000ULL);
    JobManager mgr(runner);
    EXPECT_EQ(mgr.LoadAndPreflightJobFromFile(dir / "none.json"), JobStatus::NOT_READY);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    ASSERT_EQ(mgr.SetActiveToolSnapshot(tool), JobStatus::OK);

    ASSERT_EQ(runner.StartJogJoint(0, 0.05, 0.25, "jog1"), MotionStatus::OK);
    JogDone(runner);
    ASSERT_EQ(mgr.RecordCurrentWaypoint(WaypointKind::JOINT, 0.60, "rec1"), JobStatus::OK);
    ToolFrameSnapshot tool_b = tool; tool_b.tcp_id = "torch_b";
    EXPECT_EQ(mgr.SetActiveToolSnapshot(tool_b), JobStatus::BUSY);

    ASSERT_EQ(runner.StartJogJoint(5, 2.20, 0.25, "jog_j6"), MotionStatus::OK);
    JogDone(runner);
    ASSERT_EQ(runner.StartJogCartesian(12.0, -8.0, 10.0, 0.25, "jog2"), MotionStatus::OK);
    JogDone(runner);
    const auto wp2_q = runner.CurrentJointPositions();
    ASSERT_EQ(mgr.RecordCurrentWaypoint(WaypointKind::CARTESIAN, 0.80, "rec2"), JobStatus::OK);

    const auto job_file = dir / "teach_job_01.json";
    ASSERT_EQ(mgr.SaveRecordedTeachJob("job_01", job_file), JobStatus::OK);
    EXPECT_EQ(mgr.SaveRecordedTeachJob("job_01", job_file), JobStatus::IO_ERROR);
    mgr.ClearRecordedWaypoints();
    ASSERT_EQ(mgr.SetActiveToolSnapshot(tool_b), JobStatus::OK);
    ASSERT_EQ(mgr.SetActiveToolSnapshot(tool), JobStatus::OK);

    ASSERT_EQ(runner.StartJogJoint(5, -2.20, 0.25, "jog_back6"), MotionStatus::OK);
    JogDone(runner);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    EXPECT_EQ(mgr.RecordCurrentWaypoint(WaypointKind::JOINT, 0.25), JobStatus::MODE_FORBIDDEN);

    ASSERT_EQ(mgr.LoadAndPreflightJobFromFile(job_file, "corr-job-01"), JobStatus::OK);
    ASSERT_EQ(mgr.StartJob(false, "corr-job-01"), JobStatus::OK);
    ASSERT_EQ(mgr.RunJobUntilHalted(150000ULL), JobStatus::OK);
    EXPECT_EQ(mgr.State(), JobState::COMPLETED);
    EXPECT_EQ(mgr.Progress().current_segment, 2u);

    robotcore::kinematics::FkTransform expected_fk{}, actual_fk{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(runner.Package().kinematics, wp2_q, tool.tcp_xyz_mm, tool.tcp_rpy_rad, expected_fk));
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(runner.Package().kinematics, runner.CurrentJointPositions(), tool.tcp_xyz_mm, tool.tcp_rpy_rad, actual_fk));
    for (int idx = 0; idx < 12; ++idx) EXPECT_NEAR(actual_fk[idx], expected_fk[idx], (idx % 4 == 3) ? 1e-4 : 1e-6);

    std::vector<OperatorEvent> ops;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(logger.SessionDir() / "operator_events.jsonl", ops), robotcontroller::dataplane::LogStatus::OK);
    EXPECT_TRUE(HasAction(ops, "record_wp"));
    EXPECT_TRUE(HasAction(ops, "preflight_ok"));
    EXPECT_TRUE(HasAction(ops, "start_job"));
    EXPECT_EQ(ops.back().action, "job_completed");
    EXPECT_EQ(ops.back().correlation_id, "corr-job-01");
}

TEST(JobManagerTest, RejectsCorruptSchemasShieldPreflightViolationsAndStaleModes) {
    SimulatedFeedbackPort fb;
    const auto dir = MakeScratchDir("neg_preflight");
    std::filesystem::create_directories(dir);
    MotionSimRunner runner(fb, nullptr, 500000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    JobManager mgr(runner);
    ASSERT_EQ(mgr.SetActiveToolSnapshot({"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}), JobStatus::OK);

    { std::ofstream f(dir / "corrupt.json"); f << "{not valid json"; }
    EXPECT_EQ(mgr.LoadAndPreflightJobFromFile(dir / "corrupt.json"), JobStatus::PARSE_ERROR);
    { std::ofstream f(dir / "bad_quat.json"); f << R"({"schema_version":"waypoint-job/0.1","job_id":"j1","robot_name":"generic_6axis_e2","tcp_id":"welding_torch","frame_id":"base","units":{"length":"mm","angle":"rad"},"waypoints":[{"kind":"CARTESIAN","pos_mm":[500,0,500],"quat_wxyz":[2.0,0,0,0],"speed_scale":0.2}]})"; }
    EXPECT_EQ(mgr.LoadAndPreflightJobFromFile(dir / "bad_quat.json"), JobStatus::PARSE_ERROR);
    { std::ofstream f(dir / "bad_ver.json"); f << R"({"schema_version":"krl/1.0","job_id":"j1","robot_name":"generic_6axis_e2","tcp_id":"welding_torch","frame_id":"base","units":{"length":"mm","angle":"rad"},"waypoints":[]})"; }
    EXPECT_EQ(mgr.LoadAndPreflightJobFromFile(dir / "bad_ver.json"), JobStatus::UNSUPPORTED_VERSION);
    { std::ofstream f(dir / "bad_units.json"); f << R"({"schema_version":"waypoint-job/0.1","job_id":"j1","robot_name":"generic_6axis_e2","tcp_id":"welding_torch","frame_id":"base","units":{"length":"mm","angle":"deg"},"waypoints":[{"kind":"JOINT","q_rad":[0,0,0,0,0,0],"speed_scale":0.2}]})"; }
    EXPECT_EQ(mgr.LoadAndPreflightJobFromFile(dir / "bad_units.json"), JobStatus::PARSE_ERROR);

    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    auto q_over = runner.CurrentJointPositions(); q_over[0] = 4.0;
    EXPECT_EQ(mgr.LoadAndPreflightJob({"j_over", "generic_6axis_e2", "welding_torch", "base", {{WaypointKind::JOINT, q_over, {}, {1,0,0,0}, 0.2}}}), JobStatus::PREFLIGHT_FAILED);
    auto q_sing = runner.CurrentJointPositions(); q_sing[4] = 0.0;
    EXPECT_EQ(mgr.LoadAndPreflightJob({"j_sing", "generic_6axis_e2", "welding_torch", "base", {{WaypointKind::JOINT, q_sing, {}, {1,0,0,0}, 0.2}}}), JobStatus::PREFLIGHT_FAILED);
    EXPECT_EQ(mgr.LoadAndPreflightJob({"j_unr", "generic_6axis_e2", "welding_torch", "base", {{WaypointKind::CARTESIAN, {}, {50000.0, 0, 0}, {1,0,0,0}, 0.2}}}), JobStatus::PREFLIGHT_FAILED);
    EXPECT_EQ(mgr.LoadAndPreflightJob({"j_rb", "other_robot", "welding_torch", "base", {{WaypointKind::JOINT, runner.CurrentJointPositions(), {}, {1,0,0,0}, 0.2}}}), JobStatus::ROBOT_MISMATCH);
    EXPECT_EQ(mgr.LoadAndPreflightJob({"j_tl", "generic_6axis_e2", "other_torch", "base", {{WaypointKind::JOINT, runner.CurrentJointPositions(), {}, {1,0,0,0}, 0.2}}}), JobStatus::TOOL_MISMATCH);

    auto q_wp = runner.CurrentJointPositions(); q_wp[0] += 0.04;
    WaypointJob valid_job{"j_ok", "generic_6axis_e2", "welding_torch", "base", {{WaypointKind::JOINT, q_wp, {}, {1, 0, 0, 0}, 0.25}}};
    ASSERT_EQ(mgr.LoadAndPreflightJob(valid_job), JobStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    EXPECT_EQ(mgr.StartJob(true), JobStatus::PREFLIGHT_STALE);
    EXPECT_EQ(mgr.Progress().total_segments, 0u);
    EXPECT_EQ(mgr.LoadAndPreflightJob({"j_fast", "generic_6axis_e2", "welding_torch", "base", {{WaypointKind::JOINT, q_wp, {}, {1,0,0,0}, 0.50}}}), JobStatus::MODE_FORBIDDEN);
    ASSERT_EQ(mgr.LoadAndPreflightJob(valid_job), JobStatus::OK);
    EXPECT_EQ(mgr.StartJob(false), JobStatus::MODE_FORBIDDEN);
    ASSERT_EQ(mgr.StartJob(true, "t1-dry"), JobStatus::OK);
    ASSERT_EQ(mgr.RunJobUntilHalted(50000ULL), JobStatus::OK);
    EXPECT_EQ(mgr.State(), JobState::COMPLETED);
}

TEST(JobManagerTest, PauseResumeStopExternalHoldAbortAndEstopNoAutoResume) {
    SimulatedFeedbackPort fb;
    SessionEventLogger logger(MakeScratchDir("lifecycle_logs"));
    ASSERT_EQ(logger.OpenSession({"u3_s3", "generic_6axis_e2", "welding_torch", "op1", "j_life", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    MotionSimRunner runner(fb, &logger, 500000000ULL);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(ValidFixturePath()), MotionStatus::OK);
    JobManager mgr(runner);
    ASSERT_EQ(mgr.SetActiveToolSnapshot({"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}), JobStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    auto q1 = runner.CurrentJointPositions(), q2 = q1;
    q1[0] += 0.12; q2[0] += 0.12; q2[1] += 0.08;
    WaypointJob job{"j_life", "generic_6axis_e2", "welding_torch", "base",
                    {{WaypointKind::JOINT, q1, {}, {1, 0, 0, 0}, 0.90}, {WaypointKind::JOINT, q2, {}, {1, 0, 0, 0}, 0.90}}};
    ASSERT_EQ(mgr.LoadAndPreflightJob(job, "pf-1"), JobStatus::OK);
    ASSERT_EQ(mgr.StartJob(false, "st-1"), JobStatus::OK);
    for (int i = 0; i < 70; ++i) ASSERT_EQ(mgr.StepJob(), JobStatus::OK);
    ASSERT_EQ(mgr.PauseJob("pause-1"), JobStatus::OK);
    ASSERT_EQ(mgr.RunJobUntilHalted(10000ULL), JobStatus::OK);
    EXPECT_EQ(mgr.State(), JobState::PAUSED);
    ASSERT_EQ(mgr.ResumeJob("resume-1"), JobStatus::OK);
    ASSERT_EQ(mgr.RunJobUntilHalted(100000ULL), JobStatus::OK);
    EXPECT_EQ(mgr.State(), JobState::COMPLETED);
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(runner.CurrentJointPositions()[i], q2[i], 1e-9);

    WaypointJob job_back{"j_back", "generic_6axis_e2", "welding_torch", "base", {{WaypointKind::JOINT, q1, {}, {1, 0, 0, 0}, 0.80}}};
    ASSERT_EQ(mgr.LoadAndPreflightJob(job_back), JobStatus::OK);
    ASSERT_EQ(mgr.StartJob(), JobStatus::OK);
    for (int i = 0; i < 25; ++i) ASSERT_EQ(mgr.StepJob(), JobStatus::OK);
    ASSERT_EQ(mgr.StopJob("stop-1"), JobStatus::OK);
    ASSERT_EQ(mgr.RunJobUntilHalted(10000ULL), JobStatus::OK);
    EXPECT_EQ(mgr.State(), JobState::ABORTED);

    ASSERT_EQ(mgr.LoadAndPreflightJob(job_back), JobStatus::OK);
    ASSERT_EQ(mgr.StartJob(), JobStatus::OK);
    for (int i = 0; i < 25; ++i) ASSERT_EQ(mgr.StepJob(), JobStatus::OK);
    ASSERT_EQ(runner.RequestHoldStop("external_hold"), MotionStatus::OK);
    ASSERT_EQ(mgr.RunJobUntilHalted(10000ULL), JobStatus::OK);
    EXPECT_EQ(mgr.State(), JobState::ABORTED);

    WaypointJob job_fwd{"j_fwd", "generic_6axis_e2", "welding_torch", "base", {{WaypointKind::JOINT, q2, {}, {1, 0, 0, 0}, 0.80}}};
    ASSERT_EQ(mgr.LoadAndPreflightJob(job_fwd), JobStatus::OK);
    ASSERT_EQ(mgr.StartJob(), JobStatus::OK);
    for (int i = 0; i < 20; ++i) ASSERT_EQ(mgr.StepJob(), JobStatus::OK);
    fb.SetHardwareEstop(true);
    EXPECT_EQ(mgr.StepJob(), JobStatus::FAULT_LATCHED);
    EXPECT_EQ(mgr.State(), JobState::FAULTED);
    fb.SetHardwareEstop(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    EXPECT_EQ(mgr.ResumeJob(), JobStatus::FAULT_LATCHED);

    std::vector<OperatorEvent> ops;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(logger.SessionDir() / "operator_events.jsonl", ops), robotcontroller::dataplane::LogStatus::OK);
    EXPECT_TRUE(HasAction(ops, "pause_job"));
    EXPECT_TRUE(HasAction(ops, "resume_job"));
    EXPECT_TRUE(HasAction(ops, "stop_job"));
    std::vector<SafetyEventRecord> safe_recs;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(logger.CriticalSafetyLogPath(), safe_recs), robotcontroller::dataplane::LogStatus::OK);
    ASSERT_EQ(safe_recs.size(), 1u);
    EXPECT_EQ(safe_recs[0].violation_code, RT_V_ESTOP);
}
}  // namespace
