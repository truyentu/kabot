// Non-RT Curved 3D C2 Spline CONST_VEL Planner, Multi-Pass Groove Layer Sequencer
// & KSS §6.16 Mid-Seam Backward Retrace / Overlap Restart Planner (F017, F041, F042, F044, F067; B18-U5).
#pragma once
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/MultiSeamWeldPlanner.hpp"
#include <robotcore/trajectory/CartesianSplineInterpolator.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcontroller::planning {
enum class GrooveLayerRole : uint8_t { ROOT = 0, FILL = 1, CAP = 2 };
const char* ToString(GrooveLayerRole role) noexcept;

struct GroovePassSpec {
    uint8_t pass_index = 1; GrooveLayerRole role = GrooveLayerRole::ROOT;
    double delta_y_mm = 0.0, delta_z_mm = 0.0, travel_speed_trim_ratio = 0.0, wire_feed_trim_ratio = 0.0, weave_amplitude_mm = 0.0;
    bool reverse_direction = false;
};
struct CurvedSplinePlannerConfig {
    double standoff_mm = 28.0, bridge_clearance_mm = 75.0, payload_velocity_scale = 1.0, payload_accel_jerk_scale = 1.0;
    double a_max_mm_s2 = 250.0, j_max_mm_s3 = 1800.0, max_centripetal_acc_mm_s2 = 1500.0;
    std::size_t min_interpass_bridge_steps = 240;
};
struct CurvedSplinePlanOutput {
    MultiAxisStepTrajectory trajectory; std::size_t seam_start_step = 0, seam_end_step = 0;
    double spline_arc_length_mm = 0.0, effective_const_vel_mm_s = 0.0, max_curvature_1_per_mm = 0.0;
    double max_gravity_residual_deg = 0.0, max_tcp_speed_mm_s = 0.0;
    CollisionReport collision{CollisionVerdict::CLEAR, "", 0, -1, 0.0};
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};
struct MultiPassPassWindow {
    uint8_t pass_index = 1; GrooveLayerRole role = GrooveLayerRole::ROOT;
    std::size_t start_step = 0, end_step = 0;
    double effective_travel_speed_mm_s = 0.0, wire_feed_scale = 1.0; bool reversed = false;
};
struct MultiPassGroovePlanOutput {
    MultiAxisStepTrajectory trajectory; std::vector<SeamStepWindow> seam_windows; std::vector<MultiPassPassWindow> pass_windows;
    double spline_arc_length_mm = 0.0, max_gravity_residual_deg = 0.0, max_tcp_speed_mm_s = 0.0;
    CollisionReport collision{CollisionVerdict::CLEAR, "", 0, -1, 0.0};
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};
struct BackwardRetraceRequest {
    std::size_t halted_step = 0; double retrace_distance_mm = 15.0, t1_retrace_speed_mm_s = 40.0;
    bool warning_acknowledged = false, arc_is_off = true;
};
struct BackwardRetraceOutput {
    MultiAxisStepTrajectory retrace_trajectory; std::size_t halted_step = 0, overlap_step = 0;
    double actual_retrace_mm = 0.0, max_tcp_speed_mm_s = 0.0;
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};
struct SeamOverlapRestartOutput {
    MultiAxisStepTrajectory restart_trajectory; std::vector<SeamStepWindow> shifted_windows;
    std::size_t overlap_step = 0; double overlap_distance_mm = 0.0, max_tcp_speed_mm_s = 0.0;
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};

jobs::MotionStatus PlanCurvedSplineWeldJob(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg,
    const std::vector<std::array<double, 3>>& seam_knots_mm, const std::array<double, 3>& seam_normal,
    const welding::WeaveConfig& weave, const std::array<double, 11>& start_q11,
    double travel_speed_mm_s, bool is_t1_mode, const CurvedSplinePlannerConfig& cfg, CurvedSplinePlanOutput& out,
    const ValidatedSceneView* optional_scene = nullptr, uint64_t now_ns = 0ULL, const CollisionCheckConfig& col_cfg = {},
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr,
    const std::vector<std::array<double, 3>>* optional_knot_normals = nullptr);

jobs::MotionStatus PlanMultiPassGrooveWeldJob(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg,
    const std::vector<std::array<double, 3>>& groove_knots_mm, const std::array<double, 3>& seam_normal,
    const std::vector<GroovePassSpec>& passes, const welding::WeaveConfig& base_weave,
    const std::array<double, 11>& start_q11, double base_travel_speed_mm_s, bool is_t1_mode,
    const CurvedSplinePlannerConfig& cfg, MultiPassGroovePlanOutput& out,
    const ValidatedSceneView* optional_scene = nullptr, uint64_t now_ns = 0ULL, const CollisionCheckConfig& col_cfg = {},
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr,
    const std::vector<std::array<double, 3>>* optional_knot_normals = nullptr);

jobs::MotionStatus PlanBackwardOnSeamPath(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const MultiAxisStepTrajectory& source_traj, const std::array<double, 11>& current_q11,
    bool is_t1_mode, const BackwardRetraceRequest& req, BackwardRetraceOutput& out,
    const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg = nullptr,
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr);

jobs::MotionStatus BuildSeamOverlapRestartPlan(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const MultiAxisStepTrajectory& source_traj, const std::vector<SeamStepWindow>& source_windows,
    std::size_t halted_step, std::size_t overlap_step, const std::array<double, 11>& current_q11,
    SeamOverlapRestartOutput& out, const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg = nullptr,
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr);
}  // namespace robotcontroller::planning
