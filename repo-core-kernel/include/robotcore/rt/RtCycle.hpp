#pragma once
#include "robotcore/rt/RtSeamCorrection.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
namespace robotcore::rt {
constexpr std::size_t kMaxRollbackHooks = 4u;
struct PreparedCycle {
 RtCommandV1 command{};
 RtSafetyStateV1 safety{};
 bool publish=false;
};
// Fixed-size POD rollback event (376 B, 0 VLA headers, 0 heap, noexcept).
struct RtRollbackEventPod {
 std::array<double, safety::MAX_JOINTS> ref_q{};
 std::array<double, safety::MAX_JOINTS> ref_qd{};
 std::array<double, safety::MAX_JOINTS> clamped_q{};
 std::array<double, safety::MAX_JOINTS> clamped_qd{};
 uint64_t timestamp_ns=0;
 uint32_t input_opcode=RT_OP_NONE;
 uint32_t output_opcode=RT_OP_NONE;
 uint16_t violation_code=RT_V_NONE;
 uint8_t verdict=RT_VERDICT_REJECT;
 uint8_t publish=0u;
 uint8_t fb_valid=0u;
 uint8_t hard_halt=0u;
 uint8_t num_joints=0u;
 uint8_t reserved=0u;
};
using RtRollbackHookFn = void (*)(void* ctx, const RtRollbackEventPod& ev) noexcept;
struct RtRollbackHookSlot {
 RtRollbackHookFn fn=nullptr;
 void* ctx=nullptr;
};
// No hardware write API is exposed. Simulator publication uses only this result.
class RtCycle {
public:
 explicit RtCycle(const safety::SafetyConfig&) noexcept;
 RtCycle(const safety::SafetyConfig&,const safety::SafetyKinematicsModelPod&) noexcept;
 PreparedCycle Prepare(const RtCommandV1&,const RtFeedbackV1&,uint64_t now_ns) noexcept;
 const RtSeamStatePod& GetSeamState() const noexcept { return seam_.State(); }
 const safety::SafetyKinematicsModelPod& GetKinematicsModel() const noexcept { return shield_.GetKinematicsModel(); }
 void ResetSeamState() noexcept { seam_.Reset(); }
 bool RegisterRollbackHook(RtRollbackHookFn fn, void* ctx) noexcept;
 bool UnregisterRollbackHook(RtRollbackHookFn fn, void* ctx) noexcept;
 void ClearRollbackHooks() noexcept;
 std::size_t RollbackHookCount() const noexcept { return rollback_hook_count_; }
 bool UpdateDynamicLimits(const safety::SafetyDynamicLimitsPod& limits) noexcept;
 bool UpdateWorkspaceZones(const safety::WorkspaceZoneSetPod& zones) noexcept;
 bool UpdateV2Policy(const safety::SafetyV2PolicyPod& policy) noexcept;
 safety::SafetyV2PolicyPod GetV2Policy() const noexcept { return shield_.GetV2Policy(); }
 const safety::SafetyV2DiagnosticsPod& GetLastV2Diagnostics() const noexcept { return last_v2_diag_; }
 bool SetInitialAcceleration(const std::array<double, safety::MAX_JOINTS>& qdd) noexcept;
 void ResetAccelerationTracking() noexcept;
 bool HasAppliedAcceleration() const noexcept { return have_applied_qdd_; }
 const std::array<double, safety::MAX_JOINTS>& GetLastAppliedAcceleration() const noexcept { return last_applied_qdd_; }
private:
 void DispatchRollback(const RtRollbackEventPod& ev) noexcept;
 safety::SafetyShield shield_;
 RtSeamCorrector seam_{};
 RtFeedbackV1 last_feedback_{};
 bool have_feedback_=false;
 uint32_t last_command_seq_=0;
 bool have_command_=false;
 std::array<RtRollbackHookSlot, kMaxRollbackHooks> rollback_hooks_{};
 std::size_t rollback_hook_count_=0u;
 std::array<double, safety::MAX_JOINTS> last_applied_qdd_{};
 bool have_applied_qdd_=false;
 safety::SafetyV2DiagnosticsPod last_v2_diag_{};
};
static_assert(sizeof(RtRollbackEventPod) == 376u && alignof(RtRollbackEventPod) == 8u);
static_assert(std::is_trivially_copyable_v<RtRollbackEventPod> && std::is_standard_layout_v<RtRollbackEventPod>);
static_assert(offsetof(RtRollbackEventPod, timestamp_ns) == 352u && offsetof(RtRollbackEventPod, reserved) == 375u);
}
