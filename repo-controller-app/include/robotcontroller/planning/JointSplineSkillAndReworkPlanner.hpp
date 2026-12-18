// Clean-room Non-RT C2 Multi-Axis Joint Spline & KUKA STOP 2 Path-Maintaining Brake Planner,
// Milestone E7 Non-Welding Machine-Tending Skill & ADR-004 Approved Cap Rework Runner (B19-U5).
#pragma once
#include "robotcontroller/planning/CellLogbookSubmitAndDrive.hpp"
#include "robotcontroller/planning/SplineMultiPassAndRestartPlanner.hpp"
#include <robotcore/trajectory/JointSplinePlannerN.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
namespace robotcontroller::planning {
enum class TypedSkillKind : uint8_t { MACHINE_TEND_PICK_PLACE = 0, POSTWELD_LASER_INSPECT_SWEEP = 1, APPROVED_CAP_REWORK_PASS = 2 };
enum class SkillLifecycleState : uint8_t { IDLE = 0, PREFLIGHTED = 1, RUNNING = 2, PAUSED_PATH_BRAKE = 3, COMPLETED = 4, CANCELLED = 5, FAULT_RECOVERY = 6 };
const char* ToString(TypedSkillKind kind) noexcept; const char* ToString(SkillLifecycleState state) noexcept;
struct JointSplineJobRequest {
    std::vector<std::array<double, 11>> q_knots_rad; std::vector<double> segment_time_block_s;
    double speed_scale = 0.50, payload_velocity_scale = 1.0, payload_accel_jerk_scale = 1.0, min_total_duration_s = 0.0;
    uint8_t external_axis_ignore_mask = 0; bool use_time_blocks = false;
};
struct JointSplineJobOutput {
    MultiAxisStepTrajectory trajectory; robotcore::trajectory::JointSplinePlanN core_plan{};
    double total_duration_s = 0.0, max_tcp_speed_mm_s = 0.0;
    CollisionReport collision{CollisionVerdict::CLEAR, "", 0, -1, 0.0};
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};
struct PathBrakeTrajectoryOutput {
    MultiAxisStepTrajectory brake_trajectory;
    double trigger_u = 0.0, stopped_u = 0.0, max_on_curve_err_rad = 0.0, max_tcp_speed_mm_s = 0.0;
    std::size_t brake_steps = 0;
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};
jobs::MotionStatus PlanJointSplineMotionJob(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg, const JointSplineJobRequest& req, bool is_t1_mode,
    JointSplineJobOutput& out, const ValidatedSceneView* optional_scene = nullptr, uint64_t now_ns = 0ULL,
    const CollisionCheckConfig& col_cfg = {}, const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr);
jobs::MotionStatus PlanStop2PathBrakeTrajectory(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const robotcore::trajectory::JointSplinePlanN& core_plan, double trigger_t_s, bool is_t1_mode, PathBrakeTrajectoryOutput& out,
    double payload_velocity_scale = 1.0, double payload_accel_jerk_scale = 1.0,
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr,
    const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg = nullptr);
struct ApprovedBeadReworkInput {
    std::string proposal_id, review_status = "none", quality_class = "PASS_QUALITY"; bool rework_permitted = false;
    double rework_travel_trim_ratio = 0.0, rework_wire_trim_ratio = 0.0, base_travel_speed_mm_s = 35.0, cap_weave_amplitude_mm = 1.2;
    std::vector<std::array<double, 3>> rework_knots_mm; std::array<double, 3> seam_normal{0.0, 0.0, 1.0};
};
struct TypedSkillRequest {
    std::string skill_id = "skill_01"; TypedSkillKind kind = TypedSkillKind::MACHINE_TEND_PICK_PLACE;
    uint64_t digital_out_mask64 = 0ULL; JointSplineJobRequest joint_spline{};
    std::vector<std::array<double, 3>> inspect_knots_mm; std::array<double, 3> inspect_normal{0.0, 0.0, 1.0};
    double inspect_speed_mm_s = 45.0, inspect_standoff_mm = 40.0;
    ApprovedBeadReworkInput rework{}; CurvedSplinePlannerConfig spline_cfg{};
};
struct TypedSkillSnapshot {
    std::string skill_id, fault_reason; TypedSkillKind kind = TypedSkillKind::MACHINE_TEND_PICK_PLACE;
    SkillLifecycleState state = SkillLifecycleState::IDLE; bool arc_enabled = false, trim_clamped = false;
    uint64_t conflict_out_mask64 = 0ULL;
    double applied_travel_trim_ratio = 0.0, applied_wire_trim_ratio = 0.0, max_tcp_speed_mm_s = 0.0, paused_u = 0.0;
    std::size_t total_steps = 0, weld_window_count = 0;
};
class TypedSkillLifecycleRunner {
public:
    jobs::MotionStatus PreflightSkill(
        const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
        const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg, const std::array<double, 11>& start_q11,
        bool is_t1_mode, const TypedSkillRequest& req, const std::vector<SubmitIoRule>& active_submit_rules = {},
        const ValidatedSceneView* optional_scene = nullptr, uint64_t now_ns = 0ULL, const CollisionCheckConfig& col_cfg = {},
        const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr);
    jobs::MotionStatus StartSkill() noexcept;
    jobs::MotionStatus TriggerPausePathBrake(double elapsed_t_s, PathBrakeTrajectoryOutput* out_brake = nullptr);
    jobs::MotionStatus ResumeFromPause() noexcept;
    jobs::MotionStatus MarkCompleted() noexcept;
    jobs::MotionStatus CancelSkill() noexcept;
    void LatchFault(const std::string& reason);
    jobs::MotionStatus RecoverFault(bool operator_confirmed) noexcept;
    const TypedSkillSnapshot& Snapshot() const noexcept { return snap_; }
    const MultiAxisStepTrajectory& ActiveTrajectory() const noexcept { return active_traj_; }
    const std::vector<SeamStepWindow>& ActiveSeamWindows() const noexcept { return seam_windows_; }
private:
    TypedSkillSnapshot snap_{}; MultiAxisStepTrajectory active_traj_{}; std::vector<SeamStepWindow> seam_windows_;
    robotcore::config::RobotPackage last_pkg_{}; jobs::ToolFrameSnapshot last_tool_{};
    robotcore::trajectory::JointSplinePlanN core_plan_{}; robotcore::safety::WorkspaceZoneSetPod last_zones_{};
    robotcore::kinematics::PositionerConfigPod last_pos_{};
    double v_sc_ = 1.0, aj_sc_ = 1.0; bool is_t1_ = true, has_zones_ = false, has_pos_ = false;
};
}  // namespace robotcontroller::planning
