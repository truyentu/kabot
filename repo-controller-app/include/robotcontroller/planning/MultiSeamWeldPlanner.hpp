// Non-RT Held-Karp Exact Multi-Seam Sequencer, Elevated Air-Bridge Trajectory Planner
// & 8-Axis QP Coordinated / Locked-TCP RTCP Jog Planner (F044, F061, F062, F076; B17-U5).
#pragma once
#include "robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp"
#include "robotcontroller/planning/OfflineRtcpDpOptimizer.hpp"
#include <robotcore/kinematics/RedundantWorkcellQp8.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcontroller::planning {

enum class MultiSeamSequenceMode : uint8_t { OPTIMAL_TSP = 0, SYMMETRIC_ALTERNATING = 1 };
enum class CoordinatedRtcpJogMode : uint8_t { WORKPIECE_TWIST = 0, LOCKED_TCP_POSITIONER = 1 };

struct MultiSeamSpec {
    std::string seam_id;
    std::vector<std::array<double, 3>> points_wp_mm;
    std::array<double, 3> surface_normal_wp{0.0, 0.0, 1.0};
    bool reversible = true;
};
struct SeamStepWindow {
    std::string seam_id;
    std::size_t original_index = 0, start_step = 0, end_step = 0;
    bool reversed = false;
};
struct MultiSeamPlannerConfig {
    MultiSeamSequenceMode sequence_mode = MultiSeamSequenceMode::OPTIMAL_TSP;
    double bridge_clearance_mm = 75.0, standoff_mm = 28.0, tilt_weight_mm_per_rad = 60.0;
    std::size_t min_bridge_steps = 220;
    bool use_dp_per_seam = false;
};
struct MultiSeamPlanOutput {
    MultiAxisStepTrajectory trajectory;
    std::vector<SeamStepWindow> seam_windows;
    std::vector<std::size_t> ordered_indices;
    std::vector<bool> reversed_flags;
    double total_air_travel_mm = 0.0, max_gravity_residual_deg = 0.0, max_tcp_speed_mm_s = 0.0;
    CollisionReport collision{CollisionVerdict::CLEAR, "", 0, -1, 0.0};
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};
struct CoordinatedRtcpJogRequest {
    CoordinatedRtcpJogMode mode = CoordinatedRtcpJogMode::LOCKED_TCP_POSITIONER;
    std::array<double, 6> twist_wp_mm_rad_s{0, 0, 0, 0, 0, 0};
    std::array<double, 3> seam_normal_wp{0.0, 0.0, 1.0};
    double delta_e1_rad = 0.0, delta_e2_rad = 0.0, duration_s = 0.25, speed_scale = 0.20;
};
struct CoordinatedRtcpJogOutput {
    MultiAxisStepTrajectory trajectory;
    std::array<double, 11> target_q11{};
    double max_base_tcp_speed_mm_s = 0.0, max_wp_tcp_speed_mm_s = 0.0;
    double max_locked_tcp_pos_err_mm = 0.0, max_locked_tcp_ori_err_rad = 0.0;
    TrajectoryZoneReport zone_report{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
};

jobs::MotionStatus SequenceMultiSeams(
    const std::vector<MultiSeamSpec>& seams, const std::array<double, 3>& initial_tcp_wp_mm,
    const MultiSeamPlannerConfig& cfg, std::vector<std::size_t>& out_order,
    std::vector<bool>& out_reversed, double& out_air_travel_mm);

jobs::MotionStatus PlanMultiSeamWeldJob(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const robotcore::kinematics::PositionerConfigPod& pos_cfg,
    const std::vector<MultiSeamSpec>& seams, const welding::WeaveConfig& weave,
    const std::array<double, 11>& start_q11, double travel_speed_mm_s, bool is_t1_mode,
    const MultiSeamPlannerConfig& cfg, MultiSeamPlanOutput& out,
    const ValidatedSceneView* optional_scene = nullptr, uint64_t now_ns = 0ULL,
    const CollisionCheckConfig& col_cfg = {},
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr);

jobs::MotionStatus PlanQpCoordinatedRtcpJogStep(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
    const robotcore::kinematics::PositionerConfigPod& pos_cfg,
    const std::array<double, 11>& current_q11, bool is_t1_mode,
    const CoordinatedRtcpJogRequest& req, CoordinatedRtcpJogOutput& out,
    const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr);

}  // namespace robotcontroller::planning
