/**
 * Public POD types for SafetyShield v2 (j_max, braking envelope Omega, workspace zones).
 * Standard-layout, trivially copyable, zero heap / zero throw / zero Eigen / zero VLA headers.
 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "robotcore/safety/SafetyConfig.hpp"

namespace robotcore::safety {

constexpr std::size_t kSafetyShieldV2StorageBytes = 2432u;  // 16 B header + 104 B dyn + 2312 B zones
constexpr uint8_t kV2CheckJerkBit = 0x01u;
constexpr uint8_t kV2CheckOmegaBit = 0x02u;
constexpr uint8_t kV2CheckZonesBit = 0x04u;

enum class SafetyV2Reason : uint16_t {
    NONE = 0,
    INVALID_V2_POLICY = 1,
    MISSING_DYNAMIC_LIMITS = 2,
    INVALID_DYNAMIC_LIMITS = 3,
    MISSING_WORKSPACE_ZONES = 4,
    INVALID_WORKSPACE_ZONES = 5,
    MISSING_CURRENT_QDD = 6,
    INVALID_CURRENT_QDD = 7,
    JERK_LIMIT = 8,
    BRAKING_ENVELOPE = 9,
    CARTESIAN_ZONE = 10,
    AXIS_ZONE = 11,
    ZONE_EVAL_ERROR = 12,
    NUMERICAL_OVERFLOW = 13
};

const char* ToString(SafetyV2Reason reason) noexcept;

struct SafetyV2PolicyPod {
    uint8_t enforce_jerk = 0u;              // 0 or 1; requires valid SafetyDynamicLimitsPod + has_current_qdd
    uint8_t enforce_braking_envelope = 0u;  // 0 or 1; requires valid SafetyDynamicLimitsPod
    uint8_t enforce_workspace_zones = 0u;   // 0 or 1; requires valid WorkspaceZoneSetPod + kinematics
    uint8_t reserved[5]{};                  // MUST be 0
};

struct SafetyV2DiagnosticsPod {
    std::array<double, MAX_JOINTS> clamped_qdd{};  // Secant (clamped_qd - current_qd)/dt; zeroed on REJECT
    double worst_stopping_margin = 0.0;            // Min signed Omega margin across active joints
    double zone_signed_margin = 0.0;               // WorkspaceZoneReportPod::signed_margin_mm_or_rad
    SafetyV2Reason reason = SafetyV2Reason::NONE;
    uint16_t jerk_violated_mask = 0u;              // Bit j set if joint j violated j_max
    uint16_t omega_violated_mask = 0u;             // Bit j set if joint j violated braking envelope Omega
    int8_t worst_joint_index = -1;                 // Violating joint or axis index (-1 if N/A)
    uint8_t violated_zone_id = 0u;
    uint8_t zone_point_kind = 0u;                  // MonitoredPointKind value (0..3)
    uint8_t active_zones_checked = 0u;
    uint8_t omega_root_iterations = 0u;            // Max Illinois/bisection iterations used
    uint8_t v2_checks_executed = 0u;               // Bitmask of kV2Check*Bit
    uint8_t reserved[4]{};                         // MUST be 0
};

static_assert(std::is_trivially_copyable_v<SafetyV2PolicyPod> &&
              std::is_standard_layout_v<SafetyV2PolicyPod> &&
              sizeof(SafetyV2PolicyPod) == 8u && alignof(SafetyV2PolicyPod) == 1u);
static_assert(std::is_trivially_copyable_v<SafetyV2DiagnosticsPod> &&
              std::is_standard_layout_v<SafetyV2DiagnosticsPod> &&
              sizeof(SafetyV2DiagnosticsPod) == 120u && alignof(SafetyV2DiagnosticsPod) == 8u);
static_assert(noexcept(ToString(SafetyV2Reason::NONE)));

}  // namespace robotcore::safety
