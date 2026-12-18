/**
 * Private internal helpers for SafetyShield v2 (not installed in public SDK).
 * Zero heap, zero throw, zero <chrono>/<new>/<vector>/<string>, no Eigen dependency.
 */
#pragma once
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "robotcore/safety/SafetyDynamicLimits.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"

namespace robotcore::safety::detail {

struct SafetyShieldV2Header {
    SafetyV2PolicyPod policy{};
    uint8_t has_dynamic_limits = 0u;
    uint8_t has_workspace_zones = 0u;
    uint8_t reserved[6]{};
};

constexpr std::size_t kV2HeaderOffset = 0u;
constexpr std::size_t kV2DynLimitsOffset = sizeof(SafetyShieldV2Header);
constexpr std::size_t kV2ZonesOffset = kV2DynLimitsOffset + sizeof(SafetyDynamicLimitsPod);

static_assert(sizeof(SafetyShieldV2Header) == 16u);
static_assert(sizeof(SafetyDynamicLimitsPod) == 104u);
static_assert(sizeof(WorkspaceZoneSetPod) == 2312u);
static_assert(kV2DynLimitsOffset == 16u && kV2ZonesOffset == 120u);
static_assert(kV2ZonesOffset + sizeof(WorkspaceZoneSetPod) == kSafetyShieldV2StorageBytes);
static_assert(std::is_trivially_copyable_v<SafetyShieldV2Header> &&
              std::is_standard_layout_v<SafetyShieldV2Header>);

enum class V2JointStatus : uint8_t {
    OK = 0,
    REJECT_JERK = 1,
    REJECT_OMEGA = 2,
    REJECT_OVERFLOW = 3,
    REJECT_ACC = 4
};

SafetyShieldV2Header LoadV2Header(const uint8_t* storage) noexcept;
bool IsValidV2Policy(const SafetyV2PolicyPod& policy) noexcept;
bool IsValidV2Header(const SafetyShieldV2Header& hdr) noexcept;
bool HasAnyV2Enforced(const SafetyV2PolicyPod& policy) noexcept;

bool StoreDynamicLimits(const SafetyConfig& cfg, const SafetyDynamicLimitsPod& limits, uint8_t* storage) noexcept;
bool StoreWorkspaceZones(const SafetyConfig& cfg, const SafetyKinematicsModelPod& model,
                         const WorkspaceZoneSetPod& zones, uint8_t* storage) noexcept;
bool StoreV2Policy(const SafetyV2PolicyPod& policy, uint8_t* storage) noexcept;

bool ValidateV2ConfigAndLoadDyn(const SafetyConfig& cfg, const SafetyKinematicsModelPod& model,
                                const uint8_t* storage, const SafetyShieldV2Header& hdr,
                                SafetyDynamicLimitsPod& out_dyn, SafetyV2Reason& out_reason) noexcept;

bool ValidateV2InputFields(const SafetyConfig& cfg, const SafetyInputV2& in,
                           SafetyV2Reason& out_reason) noexcept;

V2JointStatus FinalizeV2JointStep(
    int joint_idx, const SafetyConfig& cfg, const SafetyDynamicLimitsPod& dyn, const SafetyV2PolicyPod& policy,
    double dt, double q0, double v0, double a0, double wanted, double& low, double& high,
    Verdict& verdict, ViolationCode& primary_violation, SafetyV2DiagnosticsPod& diag,
    double& out_q, double& out_qd, double& out_qdd, bool& out_has_omega_margin, double& out_omega_margin) noexcept;

bool EvaluateV2WorkspaceZones(
    const SafetyConfig& cfg, const SafetyKinematicsModelPod& model, const uint8_t* storage,
    const std::array<double, MAX_JOINTS>& clamped_q,
    ViolationCode& out_violation, SafetyV2DiagnosticsPod& diag) noexcept;

}  // namespace robotcore::safety::detail
