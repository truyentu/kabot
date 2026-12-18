/**
 * @file KinematicsTypes.hpp
 * @brief Core kinematics types — unified (type consolidation ADR-005)
 *
 * This file replaces the type duplication found in the old project
 * (MathTypes.hpp vs AnalyticalKinematics.hpp namespace analytical).
 * Non-RT value types; algorithms are compiled in src/kinematics.
 *
 * @status CURRENT (2026-11-20) — API skeleton, implementation in M1 Phase 2
 */

#pragma once

#include <array>
#include <cmath>
#include <string>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace robotcore::kinematics {

// ============================================================================
// Constants
// ============================================================================

constexpr double PI = 3.14159265358979323846;
constexpr double DEG_TO_RAD = PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / PI;
constexpr double EPSILON = 1e-10;

/// Max joints supported (6 robot + up to 5 external axes)
constexpr int MAX_JOINTS = 11;
constexpr int MAX_ROBOT_JOINTS = 6;

// ============================================================================
// DH Parameters (config-driven, ADR-005)
// ============================================================================

enum class DHConvention : uint8_t {
    STANDARD_DH = 0,   ///< T_i = Rz(θ)·Tz(d)·Tx(a)·Rx(α)
    MODIFIED_DH = 1    ///< T_i = Tx(a_{i-1})·Rx(α_{i-1})·Rz(θ)·Tz(d)
};

struct DHParam {
    double a = 0.0;             ///< Link length (mm)
    double alpha = 0.0;         ///< Link twist (rad)
    double d = 0.0;             ///< Link offset (mm)
    double theta_offset = 0.0;  ///< Joint angle offset (rad)
    double sign = 1.0;          ///< Joint angle sign (+1 or -1)
    double q_min = -PI;         ///< Joint limit min (rad)
    double q_max = PI;          ///< Joint limit max (rad)
};

/// DH table loaded from RobotPackage (NOT hard-coded — ADR-005)
struct DHTable {
    DHConvention convention = DHConvention::STANDARD_DH;
    std::array<DHParam, MAX_ROBOT_JOINTS> params{};
    int num_joints = MAX_ROBOT_JOINTS;
};

// ============================================================================
// Joint configuration flags (for multi-branch IK)
// ============================================================================

enum class ShoulderConfig : uint8_t { LEFT = 0, RIGHT = 1 };
enum class ElbowConfig    : uint8_t { UP = 0, DOWN = 1 };
enum class WristConfig    : uint8_t { NO_FLIP = 0, FLIP = 1 };

struct ConfigFlags {
    ShoulderConfig shoulder = ShoulderConfig::LEFT;
    ElbowConfig elbow = ElbowConfig::UP;
    WristConfig wrist = WristConfig::NO_FLIP;

    /// Encode to int (for config_hint in RT contract)
    int encode() const noexcept;

    static ConfigFlags decode(int v) noexcept;
};

// ============================================================================
// Joint vector (N-DOF, dynamic size)
// ============================================================================

/// Joint angles (radians). Size = num_joints (6 for robot, up to 11 with ext axes)
using JointVector = std::vector<double>;

/// Fixed-size joint vector for hot path (RT, no dynamic alloc)
template <int N = MAX_JOINTS>
using JointArray = std::array<double, N>;

// ============================================================================
// Pose (6-DoF TCP pose)
// ============================================================================

struct Pose {
    double x = 0, y = 0, z = 0;             ///< Position (mm)
    double qw = 1, qx = 0, qy = 0, qz = 0;  ///< Orientation quaternion (w,x,y,z)
    double roll = 0, pitch = 0, yaw = 0;    ///< RPY (rad, ZYX convention)

    bool IsValid() const noexcept;

    /// Quaternion norm ≈ 1 (within tolerance)
    bool IsOrientationValid(double tol = 1e-6) const noexcept;
};

// ============================================================================
// IK types
// ============================================================================

/// Single IK solution
struct IKSolution {
    JointVector joints;           ///< Joint angles (rad), size = num_joints
    ConfigFlags config;           ///< Shoulder/elbow/wrist configuration
    double residual_error = 0.0;  ///< Pose residual (mm for position)
    bool valid = false;
    int solver_id = 0;            ///< 0=analytical, 1=numerical
};

/// All IK solutions (up to 8 for 6-DoF spherical wrist)
struct IKSolutionSet {
    std::vector<IKSolution> solutions;

    bool HasAnySolution() const noexcept;

    size_t ValidCount() const noexcept;

    /// Get valid solution closest to reference (sum of squared joint differences)
    std::optional<IKSolution> ClosestTo(const JointVector& reference) const;
};

// ============================================================================
// IK mode (per ADR-005: 2 modes for weld vs manipulation)
// ============================================================================

enum class IKMode : uint8_t {
    CONTINUOUS_PROCESS = 0,  ///< Welding: allow tool-Z rotation, DLS singularity
    RIGID_6DOF = 1,          ///< Manipulation: lock 6-DoF, multi-branch
    AUTO = 2                 ///< Select based on config
};

struct IKRequest {
    Pose target;
    JointVector seed;              ///< For local solve (CONTINUOUS_PROCESS)
    IKMode mode = IKMode::AUTO;
    bool allow_multi_branch = false;  ///< Collect up to 8 solutions (RIGID_6DOF)
    double tool_z_rotation = 0.0;     ///< Weld spin angle ψ (rad)
    double timeout_ms = 10.0;
};

struct IKResult {
    bool success = false;
    IKSolutionSet solutions;         ///< 1 (local) or up to 8 (multi-branch)
    IKMode mode_used = IKMode::AUTO;
    int solver_used = -1;            ///< 0=analytical, 1=numerical
    double psi_used = 0.0;           ///< Tool-Z rotation actually used (weld)
    const char* error = nullptr;     ///< Static string (no alloc in hot path)
};

// ============================================================================
// Robot config (from RobotPackage YAML — config-driven, ADR-005)
// ============================================================================

struct JointConfig {
    std::string name;
    bool is_revolute = true;
    DHParam dh;                      ///< DH parameters (per joint)

    double min_limit = -PI;          ///< rad (revolute) or m (prismatic, SI)
    double max_limit = PI;           ///< rad (revolute) or m (prismatic, SI)
    double max_velocity = PI;        ///< rad/s (revolute) or m/s (prismatic, SI)
    double max_acceleration = 2*PI;  ///< rad/s^2 (revolute) or m/s^2 (prismatic, SI)

    // URDF origin (for visualization / FK verification)
    double origin_xyz[3] = {0, 0, 0};
    double origin_rpy[3] = {0, 0, 0};
    double axis[3] = {0, 0, 1};
};

enum class IKSolverType : uint8_t {
    AUTO = 0,         ///< Select: analytical if compatible, else numerical
    ANALYTICAL = 1,   ///< Closed-form (fast, requires spherical wrist + alpha compat)
    NUMERICAL = 2     ///< KDL LMA (generic, slower)
};

enum class WristType : uint8_t {
    SPHERICAL = 0,    ///< Wrist center intersection (analytical OK)
    OFFSET = 1,       ///< Wrist offset (analytical may work with different derivation)
    NON_SPHERICAL = 2 ///< Cannot use analytical
};

struct RobotKinConfig {
    std::string name;
    std::string model_type;  ///< "6-axis-industrial", "gantry", etc.

    int num_joints = 0;
    DHTable dh_table;
    std::vector<JointConfig> joints;

    // IK solver selection (ADR-005)
    IKSolverType ik_solver = IKSolverType::AUTO;
    WristType wrist_type = WristType::SPHERICAL;

    // Home position, TCP offset, etc.
    JointVector home_position;
    double tcp_offset[3] = {0, 0, 0};  ///< TCP offset from flange (mm)

    // Validation: can analytical solver be used?
    bool AnalyticalCompatible() const noexcept;
};

// ============================================================================
// Utility functions
// ============================================================================

double DegToRad(double deg) noexcept;
double RadToDeg(double rad) noexcept;

double NormalizeAngle(double angle) noexcept;

bool IsNearZero(double v, double tol = EPSILON) noexcept;

}  // namespace robotcore::kinematics
