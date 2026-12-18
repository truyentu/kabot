// Non-RT Globally Optimal 8-Axis Bellman DP PA/1G RTCP Weld Path Optimizer (Gao 2018; F061, B16-U5).
#pragma once
#include "robotcontroller/planning/RtcpWeldPlanner.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robotcontroller::planning {

struct DpRtcpOptimizerConfig {
    int local_e1_steps = 3, local_e2_steps = 3;
    int coarse_e1_steps = 5, coarse_e2_steps = 5;
    double local_e1_half_span_rad = 0.20, local_e2_half_span_rad = 0.35;
    double w_joint_motion = 2.0, w_ext_motion = 1.2, w_gravity = 0.35;
    double w_singularity = 0.08, w_joint_limits = 0.40, w_start_bias = 0.15, wrist_flip_penalty = 8.0;
    double max_gravity_deviation_deg = 60.0, standoff_mm = 28.0;
    std::size_t max_dp_knots = 10, crater_dwell_steps = 10;
};

struct DpKnotSolution {
    double s_mm = 0.0, e1_rad = 0.0, e2_rad = 0.0, psi_rad = 0.0;
    double gravity_deg = 0.0, sigma_min = 0.0, node_cost = 0.0;
    std::array<double, 6> q_arm_rad{};
};

struct DpRtcpPlanDiagnostics {
    std::vector<DpKnotSolution> knots;
    double total_dp_cost = 0.0, max_knot_gravity_deg = 0.0, min_sigma_min = 0.0;
    std::size_t plunge_start_step = 0, crater_start_step = 0, retract_end_step = 0;
    bool used_numerical_ik = false;
};

jobs::MotionStatus OptimizeRtcpWeldPathDp(
    const robotcore::config::RobotPackage& pkg,
    const jobs::ToolFrameSnapshot& tool,
    const robotcore::kinematics::PositionerConfigPod& pos_cfg,
    const std::vector<std::array<double, 3>>& seam_points_wp_mm,
    const std::array<double, 3>& seam_normal_wp,
    const welding::WeaveConfig& weave,
    const std::array<double, 11>& start_q11,
    double travel_speed_mm_s,
    bool is_t1_mode,
    RtcpWeldPlanOutput& out_plan,
    const DpRtcpOptimizerConfig& dp_cfg = {},
    DpRtcpPlanDiagnostics* out_diag = nullptr,
    const ValidatedSceneView* optional_scene = nullptr,
    uint64_t now_ns = 0ULL,
    const CollisionCheckConfig& col_cfg = {},
    const std::vector<std::array<double, 3>>* optional_point_normals_wp = nullptr);

}  // namespace robotcontroller::planning
