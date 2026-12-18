// Non-RT waypoint-job persistence (waypoint-job/0.1; F034 KRL/G-code deferred),
// mandatory IK + JointPtp6 + SafetyShield preflight, and job execution lifecycle.
#pragma once
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::jobs {
enum class WaypointKind : uint8_t { JOINT = 0, CARTESIAN = 1 };
enum class JobState : uint8_t {
    EMPTY = 0, PREFLIGHT_OK = 1, RUNNING = 2, PAUSING = 3,
    PAUSED = 4, STOPPING = 5, COMPLETED = 6, ABORTED = 7, FAULTED = 8
};
enum class JobStatus : uint8_t {
    OK = 0, NOT_READY = 1, BUSY = 2, INVALID_ARGUMENT = 3, IO_ERROR = 4, PARSE_ERROR = 5,
    UNSUPPORTED_VERSION = 6, UNSUPPORTED_FRAME = 7, ROBOT_MISMATCH = 8, TOOL_MISMATCH = 9,
    MODE_FORBIDDEN = 10, PREFLIGHT_FAILED = 11, PREFLIGHT_STALE = 12, FAULT_LATCHED = 13, LOG_ERROR = 14
};
const char* ToString(JobState state) noexcept;
const char* ToString(JobStatus status) noexcept;

struct ToolFrameSnapshot { std::string tcp_id = "welding_torch", frame_id = "base"; std::array<double, 3> tcp_xyz_mm{}, tcp_rpy_rad{}; };
struct WaypointSpec {
    WaypointKind kind = WaypointKind::JOINT; std::array<double, 6> joint_q_rad{}; std::array<double, 3> pos_mm{};
    std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0}; double speed_scale = 0.25;
};
struct WaypointJob { std::string job_id, robot_name, tcp_id = "welding_torch", frame_id = "base"; std::vector<WaypointSpec> waypoints; };
struct JobProgress { std::string job_id; JobState state = JobState::EMPTY; std::size_t current_segment = 0, total_segments = 0; };
struct PreflightSnapshot {
    const robotcore::config::RobotPackage* package = nullptr; ToolFrameSnapshot active_tool{}; std::string synced_robot_name;
    OperationMode mode = OperationMode::AUTO; robotcore::trajectory::JointMotionLimits6 t1_limits{}, auto_limits{}; std::array<double, 6> start_q_rad{};
};
struct PreparedJobArtifact {
    WaypointJob job{}; std::vector<std::array<double, 6>> resolved_targets; std::vector<robotcore::trajectory::JointPtp6Plan> segment_plans;
    ToolFrameSnapshot tool{}; OperationMode preflight_mode = OperationMode::AUTO; std::array<double, 6> start_q_rad{};
    std::string resolved_joint_path_digest, motion_plan_digest, start_pose_digest, segment_map_digest;
};

class JobManager {
public:
    static constexpr std::size_t kMaxWaypoints = 256;
    explicit JobManager(MotionSimRunner& runner);
    JobStatus SetActiveToolSnapshot(const ToolFrameSnapshot& tool);
    const ToolFrameSnapshot& ActiveToolSnapshot() const noexcept { return active_tool_; }
    JobStatus RecordCurrentWaypoint(WaypointKind kind, double speed_scale = 0.25, const std::string& correlation_id = "");
    void ClearRecordedWaypoints() noexcept; void ClearLoadedJob() noexcept { ResetLoadedJob(); }
    std::size_t RecordedWaypointCount() const noexcept { return teach_waypoints_.size(); }
    JobStatus SaveRecordedTeachJob(const std::string& job_id, const std::filesystem::path& path) const;
    static JobStatus SaveJobToFile(const WaypointJob& job, const std::filesystem::path& path);
    static JobStatus ReadJobFromFile(const std::filesystem::path& path, WaypointJob& out);
    JobStatus CapturePreflightSnapshot(PreflightSnapshot& out) const noexcept;
    static JobStatus PrepareJob(const WaypointJob& candidate, const PreflightSnapshot& snap, const std::vector<bool>* opt_weld_mask, PreparedJobArtifact& out);
    JobStatus CommitPreparedJob(PreparedJobArtifact&& prepared, bool dry_run_only = false, const std::string& correlation_id = "");
    bool IsCommittedDryRunOnly() const noexcept { return committed_dry_run_only_; }
    JobStatus LoadAndPreflightJob(const WaypointJob& job, const std::string& correlation_id = "");
    JobStatus LoadAndPreflightJobFromFile(const std::filesystem::path& path, const std::string& correlation_id = "");
    JobStatus LoadContinuousSegmentsJob(const std::string& job_id, const std::string& robot_name, const std::string& tcp_id,
                                        const std::vector<DiscreteStepTrajectory>& segments, const std::string& correlation_id = "");
    JobStatus StartJob(bool allow_t1_dry_run = false, const std::string& correlation_id = "");
    JobStatus StepJob(); JobStatus RunJobUntilHalted(uint64_t max_cycles = 200000ULL);
    JobStatus PauseJob(const std::string& correlation_id = ""); JobStatus ResumeJob(const std::string& correlation_id = ""); JobStatus StopJob(const std::string& correlation_id = "");
    JobState State() const noexcept { return state_; } JobProgress Progress() const;
private:
    void ResetLoadedJob() noexcept; JobStatus CheckIdleReady(bool need_tool) const noexcept; bool LatchIfFaulted() noexcept; bool MatchesLoadedProvenance() const noexcept;
    MotionSimRunner& runner_; ToolFrameSnapshot active_tool_{}, teach_tool_{};
    std::string synced_robot_name_, teach_robot_name_, active_corr_id_; std::vector<WaypointSpec> teach_waypoints_;
    WaypointJob loaded_job_{}; std::vector<std::array<double, 6>> resolved_targets_;
    std::vector<robotcore::trajectory::JointPtp6Plan> segment_plans_; std::vector<DiscreteStepTrajectory> cont_segments_;
    std::array<double, 6> preflight_start_q_{}, paused_q_{}; OperationMode preflight_mode_ = OperationMode::AUTO;
    std::size_t seg_idx_ = 0, paused_cont_step_ = 0; JobState state_ = JobState::EMPTY;
    bool tool_synced_ = false, using_cont_segments_ = false, committed_dry_run_only_ = false;
};
}  // namespace robotcontroller::jobs
