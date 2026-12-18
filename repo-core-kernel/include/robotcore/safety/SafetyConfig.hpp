/**
 * Public safety configuration types. Config is loaded outside RT and
 * validated fail-closed by SafetyShield. No bypass flags or methods.
 */
#pragma once
#include <array>
#include <cstdint>
#include <robotcontracts/abi_rt_v1.h>

namespace robotcore::safety {
constexpr int MAX_JOINTS = RT_MAX_JOINTS;
constexpr int MAX_ROBOT_JOINTS = 6;
constexpr int MAX_EXTERNAL_AXES = MAX_JOINTS - MAX_ROBOT_JOINTS;
enum class Strictness : uint8_t { SOFT_CLAMP = 0, HARD_REJECT = 1, MIXED = 2 };

struct DhLink {
    double a_mm = 0, alpha_rad = 0, d_mm = 0, theta_offset_rad = 0, sign = 1;
};

struct SafetyConfig {
    std::array<double, MAX_JOINTS> q_min{}, q_max{}, qd_max{}, qdd_max{};
    int num_joints = 0;
    int num_external_axes = 0;  // Uses 4-byte padding at offset 356; preserves sizeof==792.
    uint64_t cycle_ns = 1000000, stale_feedback_ns = 5000000, stale_command_ns = 2000000;
    Strictness strictness = Strictness::MIXED;
    bool check_velocity = true, check_acceleration = true;
    bool check_cartesian = false, check_singularity = false, check_process = false;
    bool kinematics_configured = false;
    bool allow_seam_offset = false;  // Uses 1-byte padding at offset 391; preserves sizeof==792.
    // Standard DH for the 6 revolute arm axes (0..5); active external axes occupy 6..(6+num_external_axes-1).
    std::array<DhLink, 6> dh{};
    std::array<double, 3> tcp_xyz_mm{}, tcp_rpy_rad{};
    double workspace_x_min = 0, workspace_x_max = 0, workspace_y_min = 0, workspace_y_max = 0;
    double workspace_z_min = 0, workspace_z_max = 0;
    double sigma_min_threshold = 0, jacobian_linear_scale_mm = 0;
    double torch_angle_max_deg = 0, travel_speed_max_mm_s = 0, wire_feed_max_mm_min = 0;
    std::array<double, 3> work_normal{0, 0, 1};
};
}  // namespace robotcore::safety
