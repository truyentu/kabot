/**
 * Non-RT Welding Path Configuration Analyzer & Continuous Cartesian Weld Planner (B12-U5).
 * Inspired by legacy PathConfigAnalyzer (13-spin x 8-branch seed-rolling, decoupled from G-code),
 * orchestrated over robotcore_kernel 0.3.0 (VelocityLookAhead, MoveL/MoveC/CornerBlend,
 * AnalyticalPieperIK, WristSingularityHandler) with mandatory RtCycle/SafetyShield preflight.
 */
#pragma once

#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/KinematicsTypes.hpp>
#include <robotcore/trajectory/CartesianInterpolator.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robotcontroller::planning {

enum class WeldPathPlanStatus : uint8_t {
    OK = 0,
    INVALID_CONFIG = 1,
    INVALID_PATH = 2,
    UNREACHABLE = 3,
    LOOKAHEAD_FAILED = 4,
    INTERP_FAILED = 5,
    SAFETY_REJECTED = 6
};

const char* ToString(WeldPathPlanStatus s) noexcept;

struct PathConfigAnalysis {
    bool valid = false;
    bool switch_recommended = false;
    std::array<double, 6> optimal_start_q{};
    robotcore::kinematics::ConfigFlags config{};
    double best_psi_rad = 0.0;
    double optimal_cost = 0.0;
    double current_cost = 0.0;
    std::size_t sample_count = 0;
};

enum class WeldSegKind : uint8_t {
    MOVE_L = 0,
    MOVE_C = 1
};

struct WeldPathSegmentSpec {
    WeldSegKind kind = WeldSegKind::MOVE_L;
    robotcore::trajectory::CartesianPose target{};
    robotcore::trajectory::CartesianPose via{};
    double v_max_mm_s = 50.0;
    double a_max_mm_s2 = 250.0;
    double j_max_mm_s3 = 1500.0;
    double blend_radius_mm = 0.0;
};

struct ContinuousWeldTrajectory {
    std::vector<std::array<double, 6>> q_steps;
    std::vector<std::array<double, 6>> qd_steps;
    double total_duration_s = 0.0;
    double psi_applied_rad = 0.0;
    std::size_t wrist_override_steps = 0;
    bool valid = false;
};

WeldPathPlanStatus AnalyzeWeldPathConfig(
    const robotcore::config::RobotPackage& pkg,
    const std::vector<robotcore::trajectory::CartesianPose>& seam_poses,
    const std::array<double, 6>& current_q,
    PathConfigAnalysis& out,
    double hysteresis_ratio = 1.1) noexcept;

WeldPathPlanStatus PlanContinuousWeldPath(
    const robotcore::config::RobotPackage& pkg,
    const robotcore::trajectory::CartesianPose& start_pose,
    const std::vector<WeldPathSegmentSpec>& segments,
    const std::array<double, 6>& start_q,
    bool is_t1_mode,
    double psi_rad,
    ContinuousWeldTrajectory& out);

}  // namespace robotcontroller::planning
