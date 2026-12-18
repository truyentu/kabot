// Hard-RT 0-heap Backward-Euler FDCC/Admittance + Energy Tank + optional Series-PC (ADR-009/ADR-011).
// 4 KiB alignas(64) opaque storage + memcpy POD; 0 <new>/<string>/<vector>/<chrono>/SafetyShield/RtCycle.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <robotcontracts/abi_vla_v1.h>
#include "robotcore/safety/SafetyConfig.hpp"
namespace robotcore::kinematics { enum class JointKind : uint8_t; enum class TaskSpaceMask : uint8_t; }
namespace robotcore::rt {
constexpr std::size_t kFdccStorageBytes = 4096u;
enum class FdccStatus : uint8_t { OK = 0, NOT_CONFIGURED = 1, INVALID_CONFIG = 2, INVALID_INPUT = 3, FRAME_MISMATCH = 4, FT_STALE = 5, FT_FAULT = 6, FT_OVERLOAD = 7 };
const char* ToString(FdccStatus status) noexcept;
struct FdccStabilityQueryPod {
    double k_env_n_per_m = 100000.0, b_env_ns_per_m = 50.0, k_virt_n_per_m = 0.0, dt_s = 0.001, lpf_cutoff_hz = 30.0;
    double c_d_factor = 2.0, min_damping_ratio = 1.2, f_limit_n = 150.0, impact_damping_scale = 1.5, j_tn_norm_sq = 1.0;
    uint32_t delay_ticks = 3u, reserved = 0u;
};
struct FdccStableParamsPod {
    double d_v_min_ns_per_m = 0.0, m_v_max_kg = 0.0, d_q_min_si = 0.0, h_q_max_si = 0.0, max_safe_approach_vel_mps = 0.0, effective_delay_s = 0.0;
};
bool ComputeStableFdccParams(const FdccStabilityQueryPod& query, FdccStableParamsPod& out) noexcept;
bool ComputeNormalJacobianGainSq(const std::array<double, 66>& jac_raw_6x11, int32_t num_joints, const std::array<double, 3>& wall_normal, double& out_gain_sq) noexcept;
struct FdccConfigPod {
    std::array<double, 6> m_virt_kg_kgm2{0.5, 0.5, 0.5, 0.05, 0.05, 0.05};
    std::array<double, 6> d_virt_nsm_nmsrad{2500.0, 2500.0, 2500.0, 40.0, 40.0, 40.0};
    std::array<double, 6> k_virt_nm_nmrad{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<double, 6> k_i_force_inv_s{0.5, 0.5, 0.5, 0.2, 0.2, 0.2};
    std::array<double, 6> i_max_n_nm{30.0, 30.0, 30.0, 5.0, 5.0, 5.0};
    std::array<double, 6> deadband_n_nm{2.0, 2.0, 2.0, 0.2, 0.2, 0.2};
    std::array<double, 6> max_delta_x_m_rad{0.05, 0.05, 0.05, 0.25, 0.25, 0.25};
    std::array<double, 6> max_delta_xd_mps_rads{0.25, 0.25, 0.25, 0.5, 0.5, 0.5};
    std::array<double, safety::MAX_JOINTS> h_joint_si{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    std::array<double, safety::MAX_JOINTS> d_joint_si{2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500};
    std::array<double, safety::MAX_JOINTS> k_joint_si{};
    std::array<double, safety::MAX_JOINTS> max_delta_q{0.35, 0.35, 0.35, 0.35, 0.35, 0.35, 0.35, 0.35, 0.35, 0.35, 0.35};
    std::array<double, safety::MAX_JOINTS> max_delta_qd{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    double lpf_cutoff_hz = 30.0, impact_contact_force_n = 5.0, impact_damping_scale = 1.5, impact_boost_duration_s = 0.04;
    double tank_e_init_j = 1.0, tank_e_min_j = 0.05, tank_e_max_j = 5.0, tank_damping_harvest_ratio = 0.8;
    uint64_t max_ft_age_ns = 10000000ULL;
    std::array<kinematics::JointKind, safety::MAX_JOINTS> joint_kinds{};
    kinematics::TaskSpaceMask task_mask = static_cast<kinematics::TaskSpaceMask>(6u);
    uint8_t working_frame = VLA_FRAME_BASE, ft_wrench_frame = VLA_FRAME_BASE, rollback_resets_deviation = 1u, enable_series_pc = 0u;
};
struct FdccCartesianInputPod {
    std::array<double, 6> xd_nom_mps_rads{}, f_desired_n_nm{};
    std::array<double, 16> work_to_tcp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    uint8_t force_axis_mask = 0u, desired_wrench_frame = VLA_FRAME_BASE, reserved[6]{};
};
struct FdccCartesianOutputPod {
    std::array<double, 6> delta_x_m_rad{}, delta_xd_mps_rads{}, xd_cmd_mps_rads{}, xd_cmd_qp_mmps_rads{}, f_ext_filtered_n_nm{}, force_integral_n_nm{};
    double tank_energy_j = 0.0, e_obs_j = 0.0;
    uint8_t tank_pass2_active = 0u, series_pc_active = 0u, ft_saturated = 0u, impact_boost_active = 0u, reserved[4]{};
};
struct FdccJointInputPod {
    std::array<double, safety::MAX_JOINTS> q_nom{}, qd_nom{}; std::array<double, 66> jac_raw_6x11{};
    std::array<double, 16> work_to_tcp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; std::array<double, 6> f_desired_n_nm{};
    uint8_t force_axis_mask = 0u, desired_wrench_frame = VLA_FRAME_BASE, reserved[6]{};
};
struct FdccJointOutputPod {
    std::array<double, safety::MAX_JOINTS> delta_q{}, delta_qd{}, q_virt{}, qd_virt{}; std::array<double, 6> f_ext_filtered_n_nm{}, force_integral_n_nm{};
    double tank_energy_j = 0.0; uint8_t tank_pass2_active = 0u, ft_saturated = 0u, impact_boost_active = 0u, reserved[5]{};
};
struct FdccStateSnapshotPod {
    std::array<double, 6> delta_x_m_rad{}, delta_xd_mps_rads{}, force_integral_n_nm{};
    std::array<double, safety::MAX_JOINTS> delta_q{}, delta_qd{}, q_virt{}, qd_virt{};
    double tank_energy_j = 0.0, e_obs_j = 0.0; uint32_t rollback_count = 0u; uint8_t configured = 0u, reserved[3]{};
};
class FdccAdmittance {
public:
    FdccAdmittance() noexcept; ~FdccAdmittance() noexcept;
    FdccAdmittance(const FdccAdmittance&) = delete; FdccAdmittance& operator=(const FdccAdmittance&) = delete;
    FdccAdmittance(FdccAdmittance&&) = delete; FdccAdmittance& operator=(FdccAdmittance&&) = delete;
    FdccStatus Configure(const safety::SafetyConfig& safety_cfg, const FdccConfigPod& cfg, const std::array<double, safety::MAX_JOINTS>& init_q = {}) noexcept;
    FdccStatus StepCartesian(const FdccCartesianInputPod& in, const FtWrenchFeedbackV1& ft, uint64_t now_ns, FdccCartesianOutputPod& out) noexcept;
    FdccStatus StepJoint(const FdccJointInputPod& in, const FtWrenchFeedbackV1& ft, uint64_t now_ns, FdccJointOutputPod& out) noexcept;
    void Rollback(const std::array<double, safety::MAX_JOINTS>& ref_q, const std::array<double, safety::MAX_JOINTS>& ref_qd, uint8_t fb_valid, uint8_t hard_halt = 1u) noexcept;
    FdccStateSnapshotPod StateSnapshot() const noexcept; bool IsConfigured() const noexcept; double TankEnergyJ() const noexcept;
private:
    alignas(64) uint8_t storage_[kFdccStorageBytes]{};
};
static_assert(std::is_trivially_copyable_v<FdccStabilityQueryPod> && std::is_standard_layout_v<FdccStabilityQueryPod> &&
              std::is_trivially_copyable_v<FdccStableParamsPod> && std::is_standard_layout_v<FdccStableParamsPod> &&
              std::is_trivially_copyable_v<FdccConfigPod> && std::is_standard_layout_v<FdccConfigPod> &&
              std::is_trivially_copyable_v<FdccCartesianInputPod> && std::is_standard_layout_v<FdccCartesianInputPod> &&
              std::is_trivially_copyable_v<FdccCartesianOutputPod> && std::is_standard_layout_v<FdccCartesianOutputPod> &&
              std::is_trivially_copyable_v<FdccJointInputPod> && std::is_standard_layout_v<FdccJointInputPod> &&
              std::is_trivially_copyable_v<FdccJointOutputPod> && std::is_standard_layout_v<FdccJointOutputPod> &&
              std::is_trivially_copyable_v<FdccStateSnapshotPod> && std::is_standard_layout_v<FdccStateSnapshotPod> &&
              !std::is_copy_constructible_v<FdccAdmittance> && !std::is_copy_assignable_v<FdccAdmittance> &&
              !std::is_move_constructible_v<FdccAdmittance> && !std::is_move_assignable_v<FdccAdmittance> &&
              alignof(FdccAdmittance) == 64u && sizeof(FdccAdmittance) == kFdccStorageBytes);
}  // namespace robotcore::rt
