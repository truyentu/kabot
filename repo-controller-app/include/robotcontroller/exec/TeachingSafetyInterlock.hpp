// Non-RT Runtime Safety, Mode, Authority & Session Disconnect Interlock (AI-TEACH-01-SH11, R3).
// D1-A: Compile-time hardware-isolated value-snapshot contract (<100L, 0 hardware/runner/weld/IPC, 0 OS/JSON headers).
// D2-A: 3-tier separation — Global Cell Safety vs HMI Authority/Role (G5-07/G5-08) vs Teaching Session Loss (G5-01).
// D3-A: Continuous level-blocking while fault/non-T1 persists, permanent terminal invalidation, 0 auto-resume, 0 deadlock.
#pragma once
#include "robotcontroller/planning/TeachingApprovalTransaction.hpp"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

namespace robotcontroller::exec {
class TeachingOperationManager;

enum TeachingSafetyBlockBit : uint32_t {
    kTeachingBlockNone             = 0u,
    kTeachingBlockEstop            = 1u << 0,
    kTeachingBlockDaemonShutdown   = 1u << 1,
    kTeachingBlockSafetyFault      = 1u << 2,
    kTeachingBlockLiveArc          = 1u << 3,
    kTeachingBlockAuditUnavailable = 1u << 4,
    kTeachingBlockActiveCellMotion = 1u << 5,
    kTeachingBlockNonT1Mode        = 1u << 6
};
inline constexpr uint32_t kTeachingDefaultFailClosedBlockMask =
    kTeachingBlockEstop | kTeachingBlockSafetyFault | kTeachingBlockLiveArc |
    kTeachingBlockAuditUnavailable | kTeachingBlockActiveCellMotion | kTeachingBlockNonT1Mode;

enum class TeachingAuthorityTransitionHint : uint8_t {
    NONE = 0, ACQUIRED = 1, RENEWED = 2, RELEASED = 3, EXPIRED = 4,
    FORCE_TAKEOVER = 5, HMI_DISCONNECTED = 6, AUDIT_REVOKED = 7
};
const char* ToString(TeachingAuthorityTransitionHint hint) noexcept;
TeachingAuthorityTransitionHint ParseTeachingAuthorityTransitionHint(std::string_view raw_reason) noexcept;

struct TeachingSafetySignalSnapshot {
    uint64_t now_monotonic_ns = 0ULL;
    bool estop_active = true, safety_fault_active = true, live_arc_active = true, active_motion = true;
    bool audit_available = false, operation_mode_is_t1 = false, daemon_shutting_down = false;
    bool strict_mastership_enforced = false, mastership_active = false;
    uint64_t mastership_epoch = 0ULL, expiry_count = 0ULL, takeover_count = 0ULL;
    std::string mastership_owner_client_id, hmi_session_id;
    bool hmi_session_connected = false, role_is_expert = false, configured_auth_active = false;
    TeachingAuthorityTransitionHint transition_hint = TeachingAuthorityTransitionHint::NONE;
    bool teaching_endpoint_online = false, teaching_endpoint_faulted = false;
    uint64_t teaching_disconnect_seq = 0ULL;
    std::string active_teaching_session_id;
};

struct TeachingInterlockGateSnapshot {
    uint32_t active_global_block_mask = kTeachingDefaultFailClosedBlockMask;
    bool is_global_safety_blocked = true, is_hmi_execution_ready = false, auto_resume_permitted = false;
    planning::TeachingInvalidationReason active_global_reason = planning::TeachingInvalidationReason::ESTOP_ASSERTED;
    planning::TeachingInvalidationReason last_trip_reason = planning::TeachingInvalidationReason::NONE;
    uint64_t global_safety_trips = 0ULL, authority_trips = 0ULL, teaching_disconnect_trips = 0ULL;
    uint64_t last_invalidated_hmi_epoch = 0ULL;
};

struct TeachingInterlockStepReport {
    bool global_safety_tripped = false, authority_tripped = false, teaching_session_disconnected = false;
    bool is_global_safety_blocked = true, is_hmi_execution_ready = false, auto_resume_permitted = false;
    uint32_t active_global_block_mask = kTeachingDefaultFailClosedBlockMask, newly_asserted_global_mask = 0u;
    planning::TeachingInvalidationReason global_reason = planning::TeachingInvalidationReason::NONE;
    planning::TeachingInvalidationReason authority_reason = planning::TeachingInvalidationReason::NONE;
    std::size_t operations_invalidated = 0u, operations_cancelled = 0u;
    std::string fault_code;
};

class TeachingSafetyInterlock final {
public:
    explicit TeachingSafetyInterlock(TeachingOperationManager* operation_manager) noexcept;
    ~TeachingSafetyInterlock() noexcept;
    TeachingSafetyInterlock(const TeachingSafetyInterlock&) = delete;
    TeachingSafetyInterlock& operator=(const TeachingSafetyInterlock&) = delete;
    TeachingSafetyInterlock(TeachingSafetyInterlock&&) = delete;
    TeachingSafetyInterlock& operator=(TeachingSafetyInterlock&&) = delete;

    TeachingInterlockStepReport EvaluateCycle(const TeachingSafetySignalSnapshot& snap) noexcept;
    TeachingInterlockStepReport OnDaemonShutdown(uint64_t now_monotonic_ns) noexcept;
    std::size_t NotifyTeachingSessionDisconnected(std::string_view teaching_session_id, uint64_t now_monotonic_ns,
                                                  std::string_view reason_code = {},
                                                  bool cancel_unreviewed_preview_ready = false) noexcept;
    TeachingInterlockGateSnapshot CurrentGateSnapshot() const noexcept;
    void OverlayLiveApprovalGates(planning::TeachingApprovalLiveSnapshot& io_live) const noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace robotcontroller::exec
