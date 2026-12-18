/**
 * Clean-room Hard-RT N-DOF Kinematic-OSCBF QP Safety Filter (3..11 axes, ADR-009/ADR-011).
 * Fixed-size POD, noexcept, 0-heap, 0-Eigen/VLA/SafetyShield header coupling; fail-closed
 * with 0-slack jerk-limited backup braking. SafetyShield retains final RT authority (ADR-004).
 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>
namespace robotcore::safety { struct SafetyDynamicLimitsPod; struct WorkspaceZoneSetPod; }
namespace robotcore::kinematics {
struct UrdfChain11Pod;
struct NdofQpLimitsPod;
constexpr std::size_t kCbfMaxJoints = 11u, kMaxCbfConstraints = 128u, kMaxCbfCollisionPairs = 16u;
enum class NdofCbfObjectiveMode : uint8_t { NOMINAL_JOINT_VEL_OSCBF = 0, DESIRED_TWIST_WORKCELL = 1 };
enum class NdofCbfStatus : uint8_t {
    OK = 0, BACKUP_BRAKING = 1, INVALID_MODEL = 2, INVALID_CONFIG = 3,
    INVALID_INPUT = 4, OUT_OF_LIMITS = 5, NUMERICAL_FAULT = 6
};
enum class CbfBackupReason : uint8_t {
    NONE = 0, EMPTY_BOX_OR_OMEGA = 1, QP_INFEASIBLE = 2, QP_MAX_ITERS = 3,
    QP_NUMERICAL_FAIL = 4, DEGENERATE_BARRIER = 5, POSTCHECK_FAILED = 6, CONSTRAINT_OVERFLOW = 7
};
enum class CbfAnchorKind : uint8_t { WORLD_STATIC = 0, ARM_LINK = 1, WRIST_CENTER = 2, FLANGE = 3, TCP = 4 };
struct CbfCollisionSpherePairPod {
    std::array<double, 3> offset_a_mm{}, offset_b_mm{};
    double radius_a_mm = 0.0, radius_b_mm = 0.0;
    CbfAnchorKind anchor_a = CbfAnchorKind::WORLD_STATIC, anchor_b = CbfAnchorKind::WORLD_STATIC;
    uint8_t link_index_a = 0u, link_index_b = 0u, enabled = 0u, reserved[3]{};
};
struct NdofCbfConfigPod {
    std::array<double, kCbfMaxJoints> joint_vel_weights{1, 1, 1, 1, 1, 1, 1.5, 2, 2, 2, 2};
    std::array<double, 6> task_vel_weights{1, 1, 1, 1, 1, 1};
    double dt_s = 0.001, linear_scale_mm = 1000.0, task_weight = 100.0, nullspace_limit_gain = 0.25;
    double dls_lambda = 1.0e-2, tikhonov_eps = 1.0e-6;
    double gamma_zone = 10.0, gamma_collision = 10.0, gamma_singularity = 5.0, gamma_joint = 10.0;
    double cbf_margin_eps = 0.0, eps_teb_mm = 2.0, eps_max_mm = 25.0;
    double joint_teb_rad = 0.005, joint_teb_m = 0.002, mu_min = 1.0e-3;
    uint16_t max_qp_iters = 64u;
    uint8_t enforce_singularity = 1u, enforce_braking_omega = 1u, enforce_jerk = 1u, reserved[3]{};
};
struct NdofCbfInputPod {
    std::array<double, kCbfMaxJoints> current_q{}, current_qd{}, current_qdd{}, nominal_qd{};
    std::array<double, 6> desired_twist_wp{};
    std::array<double, 3> tcp_xyz_mm{}, tcp_rpy_rad{};
    double adaptive_margin_mm = 0.0;
    std::array<CbfCollisionSpherePairPod, kMaxCbfCollisionPairs> collision_pairs{};
    NdofCbfObjectiveMode mode = NdofCbfObjectiveMode::NOMINAL_JOINT_VEL_OSCBF;
    uint8_t collision_pair_count = 0u, has_current_qdd = 0u, reserved[5]{};
};
struct NdofCbfSolutionPod {
    std::array<double, kCbfMaxJoints> dq_dt{}, next_q{}, next_qdd{};
    double objective_cost = 0.0, kkt_residual = 0.0, min_barrier_h = 0.0, manipulability_mu = 0.0, effective_margin_mm = 0.0;
    uint16_t qp_iterations = 0u;
    uint8_t total_cbf_constraints = 0u, active_cbf_constraints = 0u, active_box_constraints = 0u, backup_active = 0u;
    CbfBackupReason backup_reason = CbfBackupReason::NONE;
    uint8_t cbf_intervened = 0u;
};
const char* ToString(NdofCbfStatus status) noexcept;
const char* ToString(CbfBackupReason reason) noexcept;
bool IsValidNdofCbfConfig(const UrdfChain11Pod& chain, const NdofQpLimitsPod& limits,
                          const safety::SafetyDynamicLimitsPod& dyn_limits, const NdofCbfConfigPod& cfg) noexcept;
// Atomic commit to `out` ONLY on OK or BACKUP_BRAKING; leaves `out` unchanged on all error statuses.
NdofCbfStatus SolveNdofCbfQp11(const UrdfChain11Pod& chain, const NdofQpLimitsPod& limits,
                               const safety::SafetyDynamicLimitsPod& dyn_limits, const NdofCbfConfigPod& cfg,
                               const NdofCbfInputPod& in, NdofCbfSolutionPod& out,
                               const safety::WorkspaceZoneSetPod* zones = nullptr) noexcept;
static_assert(std::is_trivially_copyable_v<CbfCollisionSpherePairPod> && std::is_standard_layout_v<CbfCollisionSpherePairPod> &&
              sizeof(CbfCollisionSpherePairPod) == 72u && alignof(CbfCollisionSpherePairPod) == 8u &&
              std::is_trivially_copyable_v<NdofCbfConfigPod> && std::is_standard_layout_v<NdofCbfConfigPod> &&
              sizeof(NdofCbfConfigPod) == 272u && alignof(NdofCbfConfigPod) == 8u &&
              std::is_trivially_copyable_v<NdofCbfInputPod> && std::is_standard_layout_v<NdofCbfInputPod> &&
              sizeof(NdofCbfInputPod) == 1616u && alignof(NdofCbfInputPod) == 8u &&
              std::is_trivially_copyable_v<NdofCbfSolutionPod> && std::is_standard_layout_v<NdofCbfSolutionPod> &&
              sizeof(NdofCbfSolutionPod) == 312u && alignof(NdofCbfSolutionPod) == 8u);
static_assert(noexcept(ToString(NdofCbfStatus::OK)) && noexcept(ToString(CbfBackupReason::NONE)) &&
              noexcept(IsValidNdofCbfConfig(std::declval<const UrdfChain11Pod&>(), std::declval<const NdofQpLimitsPod&>(),
                       std::declval<const safety::SafetyDynamicLimitsPod&>(), std::declval<const NdofCbfConfigPod&>())) &&
              noexcept(SolveNdofCbfQp11(std::declval<const UrdfChain11Pod&>(), std::declval<const NdofQpLimitsPod&>(),
                       std::declval<const safety::SafetyDynamicLimitsPod&>(), std::declval<const NdofCbfConfigPod&>(),
                       std::declval<const NdofCbfInputPod&>(), std::declval<NdofCbfSolutionPod&>(), nullptr)));
}  // namespace robotcore::kinematics
