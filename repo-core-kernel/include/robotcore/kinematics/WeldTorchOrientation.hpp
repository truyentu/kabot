/**
 * POD zero-heap weld seam Darboux frame & 6-DOF torch orientation solver (B13-U1).
 * Inspired by SeamFrameBuilder (Ghariblu 2019) & TorchOrientationComputer (Tran et al. 2023).
 * Safety invariant: +Z_TCP points INTO weld joint; stickout_mm >= 0 retreats OUTWARD (-Z_TCP).
 */
#pragma once

#include "robotcore/kinematics/ForwardKinematics.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::kinematics {

enum class TorchOrientStatus : uint8_t {
    OK = 0,
    INVALID_INPUT = 1,
    DEGENERATE_GEOMETRY = 2,
    BUFFER_TOO_SMALL = 3
};

struct SeamFramePod {
    std::array<double, 3> origin_mm{};
    std::array<double, 3> tangent{};   // X_seam (unit travel direction)
    std::array<double, 3> binormal{};  // Y_seam = Z_seam x X_seam
    std::array<double, 3> normal{};    // Z_seam (unit outward from weld root)
    std::array<double, 9> rotation{};  // Row-major 3x3 with columns [X | Y | Z]
    bool valid = false;
    uint8_t reserved[7]{};
};

// ApplySeamFrameTorchAngles: Ghariblu Darboux Euler Rx(work)*Ry(travel)*Rz(spin) with Z_torch=-Z_seam.
// ComputeWeldTorchPose/Path: Tran bisector Rodrigues (travel about tangent, work about tangent x dir_out, local Rz(-spin)).
struct TorchAngleSpec {
    double work_angle_rad = 0.0;
    double travel_angle_rad = 0.0;
    double spin_angle_rad = 0.0;
    double stickout_mm = 0.0;  // >= 0: outward offset along -Z_TCP (never into workpiece)
};

struct WeldSeamPointSpec {
    std::array<double, 3> position_mm{};
    std::array<double, 3> normal_a{};
    std::array<double, 3> normal_b{};
    std::array<double, 3> tangent{};
};

struct WeldTorchPosePod {
    std::array<double, 3> tcp_xyz_mm{};
    std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> rpy_zyx_rad{};
    std::array<double, 3> approach_dir{};  // +Z_TCP unit vector (into weld root)
    FkTransform pose_matrix{};             // Row-major 4x4 SE(3)
    bool valid = false;
    uint8_t reserved[7]{};
};

const char* ToString(TorchOrientStatus status) noexcept;
TorchOrientStatus BuildSeamFramesFromPath(const std::array<double, 3>* points_mm,
    const std::array<double, 3>* normals, std::size_t count, SeamFramePod* out_frames, std::size_t out_capacity) noexcept;
TorchOrientStatus BuildSeamFrame(const std::array<double, 3>& prev_mm, const std::array<double, 3>& curr_mm,
    const std::array<double, 3>& next_mm, const std::array<double, 3>& surface_normal, SeamFramePod& out_frame) noexcept;
TorchOrientStatus ApplySeamFrameTorchAngles(const SeamFramePod& seam_frame, const TorchAngleSpec& angles,
    WeldTorchPosePod& out_pose) noexcept;
TorchOrientStatus ComputeSeamBisector(const std::array<double, 3>& normal_a, const std::array<double, 3>& normal_b,
    std::array<double, 3>& out_bisector, const std::array<double, 3>& tangent_hint = {0.0, 0.0, 0.0}) noexcept;
TorchOrientStatus ComputeWeldTorchPose(const WeldSeamPointSpec& seam_pt, const TorchAngleSpec& angles,
    WeldTorchPosePod& out_pose) noexcept;
TorchOrientStatus ComputeWeldTorchPathWithOverride(
    const WeldSeamPointSpec* seam_pts, std::size_t count, const TorchAngleSpec& angles,
    const std::array<double, 3>& start_outward_override, const std::array<double, 3>& end_outward_override,
    WeldTorchPosePod* out_poses, std::size_t out_capacity) noexcept;

static_assert(std::is_trivially_copyable_v<TorchOrientStatus> && std::is_standard_layout_v<TorchOrientStatus>);
static_assert(std::is_trivially_copyable_v<SeamFramePod> && std::is_standard_layout_v<SeamFramePod>);
static_assert(std::is_trivially_copyable_v<TorchAngleSpec> && std::is_standard_layout_v<TorchAngleSpec>);
static_assert(std::is_trivially_copyable_v<WeldSeamPointSpec> && std::is_standard_layout_v<WeldSeamPointSpec>);
static_assert(std::is_trivially_copyable_v<WeldTorchPosePod> && std::is_standard_layout_v<WeldTorchPosePod>);
static_assert(noexcept(ToString(TorchOrientStatus::OK)) && noexcept(BuildSeamFramesFromPath(nullptr, nullptr, 0, nullptr, 0)) &&
              noexcept(BuildSeamFrame({}, {}, {}, {}, std::declval<SeamFramePod&>())) &&
              noexcept(ApplySeamFrameTorchAngles({}, {}, std::declval<WeldTorchPosePod&>())) &&
              noexcept(ComputeSeamBisector({}, {}, std::declval<std::array<double, 3>&>())) &&
              noexcept(ComputeWeldTorchPose({}, {}, std::declval<WeldTorchPosePod&>())) &&
              noexcept(ComputeWeldTorchPathWithOverride(nullptr, 0, {}, {}, {}, nullptr, 0)));

}  // namespace robotcore::kinematics
