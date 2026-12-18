// Non-RT Runtime Safety, Mode, Authority & Session Disconnect Interlock (AI-TEACH-01-SH11, R3).
// D1-A: Compile-time hardware-isolated evaluator (0 hardware/runner/weld/IPC, 0 OS/JSON headers, 25 !IsComplete static_asserts).
// D2-A: Strict 3-tier separation — Global Cell Safety vs HMI Authority/Role (G5-07/G5-08) vs Teaching Session Loss (G5-01).
// D3-A: Continuous level-blocking, unlocked 1-way calls (0 AB-BA deadlock), permanent terminal invalidation, 0 auto-resume.
#include "robotcontroller/exec/TeachingSafetyInterlock.hpp"
#include "robotcontroller/exec/TeachingOperationManager.hpp"
#include <algorithm>
#include <array>
#include <mutex>
#include <type_traits>

#if defined(NLOHMANN_JSON_VERSION_MAJOR)
#error "TeachingSafetyInterlock.cpp must remain isolated from JSON libraries"
#endif
#if defined(_WINDOWS_) || defined(WIN32_LEAN_AND_MEAN)
#error "TeachingSafetyInterlock.cpp must remain isolated from OS headers"
#endif

namespace robotcontroller::jobs { class MotionSimRunner; class JobManager; class IMotionFeedbackPort; }
namespace robotcontroller::exec { class HybridBurstOrchestrator; class BoundedAutonomyGateEngine; class VlaServoStreamEngine; class BurstStepTrackerN; }
namespace robotcontroller::ipc { struct CellSharedContext; class ControllerDaemonHost; class IpcDispatcher; class ZmqIpcServer; class ControlAuthorityManager; class AutonomyTemplateIpcModule; class ScanToWeldCoordinator; }
namespace robotcontroller::welding { class IWeldProcessPort; class WeldProcessController; }
namespace robotcontroller::planning { class ApprovedSkillTemplateRegistry; class FrameCatalogRegistry; class WorkspaceZoneRegistry; class ToolCatalogRegistry; class TeachingTransactionJournal; class ITeachingJournalStorageOps; }
namespace robotcontroller::adapters { class MailboxFeedbackPort; }
namespace robotcontroller::dataplane { class SessionEventLogger; class WeldProcessLogger; }

namespace robotcontroller::exec {
namespace {
template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};
static_assert(!IsComplete<jobs::MotionSimRunner>::value && !IsComplete<jobs::JobManager>::value && !IsComplete<jobs::IMotionFeedbackPort>::value);
static_assert(!IsComplete<HybridBurstOrchestrator>::value && !IsComplete<BoundedAutonomyGateEngine>::value && !IsComplete<VlaServoStreamEngine>::value && !IsComplete<BurstStepTrackerN>::value);
static_assert(!IsComplete<ipc::CellSharedContext>::value && !IsComplete<ipc::ControllerDaemonHost>::value && !IsComplete<ipc::IpcDispatcher>::value && !IsComplete<ipc::ZmqIpcServer>::value);
static_assert(!IsComplete<ipc::ControlAuthorityManager>::value && !IsComplete<ipc::AutonomyTemplateIpcModule>::value && !IsComplete<ipc::ScanToWeldCoordinator>::value);
static_assert(!IsComplete<welding::IWeldProcessPort>::value && !IsComplete<welding::WeldProcessController>::value);
static_assert(!IsComplete<planning::ApprovedSkillTemplateRegistry>::value && !IsComplete<planning::FrameCatalogRegistry>::value && !IsComplete<planning::WorkspaceZoneRegistry>::value);
static_assert(!IsComplete<planning::ToolCatalogRegistry>::value && !IsComplete<planning::TeachingTransactionJournal>::value && !IsComplete<planning::ITeachingJournalStorageOps>::value);
static_assert(!IsComplete<adapters::MailboxFeedbackPort>::value && !IsComplete<dataplane::SessionEventLogger>::value && !IsComplete<dataplane::WeldProcessLogger>::value);

using InvR = planning::TeachingInvalidationReason;
using Hint = TeachingAuthorityTransitionHint;
constexpr std::array<const char*, 8u> kHintNames{
    "NONE", "ACQUIRED", "RENEWED", "RELEASED", "EXPIRED", "FORCE_TAKEOVER", "HMI_DISCONNECTED", "AUDIT_REVOKED"
};

uint32_t ComputeGlobalBlockMask(const TeachingSafetySignalSnapshot& s) noexcept {
    uint32_t m = kTeachingBlockNone;
    if (s.estop_active) { m |= kTeachingBlockEstop; }
    if (s.daemon_shutting_down) { m |= kTeachingBlockDaemonShutdown; }
    if (s.safety_fault_active) { m |= kTeachingBlockSafetyFault; }
    if (s.live_arc_active) { m |= kTeachingBlockLiveArc; }
    if (!s.audit_available || s.transition_hint == Hint::AUDIT_REVOKED) { m |= kTeachingBlockAuditUnavailable; }
    if (s.active_motion) { m |= kTeachingBlockActiveCellMotion; }
    if (!s.operation_mode_is_t1) { m |= kTeachingBlockNonT1Mode; }
    return m;
}

void ResolveHighestGlobalReason(uint32_t mask, InvR& out_reason, const char*& out_code) noexcept {
    if ((mask & kTeachingBlockEstop) != 0u) { out_reason = InvR::ESTOP_ASSERTED; out_code = "ESTOP_ASSERTED"; return; }
    if ((mask & kTeachingBlockDaemonShutdown) != 0u) { out_reason = InvR::DAEMON_RESTART; out_code = "DAEMON_SHUTDOWN"; return; }
    if ((mask & kTeachingBlockSafetyFault) != 0u) { out_reason = InvR::SAFETY_FAULT; out_code = "SAFETY_FAULT"; return; }
    if ((mask & kTeachingBlockLiveArc) != 0u) { out_reason = InvR::SAFETY_FAULT; out_code = "LIVE_ARC_ACTIVE"; return; }
    if ((mask & kTeachingBlockAuditUnavailable) != 0u) { out_reason = InvR::SAFETY_FAULT; out_code = "AUDIT_UNAVAILABLE"; return; }
    if ((mask & kTeachingBlockActiveCellMotion) != 0u) { out_reason = InvR::SAFETY_FAULT; out_code = "ACTIVE_CELL_MOTION"; return; }
    if ((mask & kTeachingBlockNonT1Mode) != 0u) { out_reason = InvR::MODE_CHANGED; out_code = "MODE_NOT_MANUAL_T1"; return; }
    out_reason = InvR::NONE; out_code = "";
}

bool ComputeHmiExecutionReady(uint32_t global_mask, const TeachingSafetySignalSnapshot& s) noexcept {
    return global_mask == 0u && s.strict_mastership_enforced && s.mastership_active &&
           s.role_is_expert && s.configured_auth_active && s.hmi_session_connected && !s.mastership_owner_client_id.empty();
}

uint64_t ComputeSupersededEpoch(const TeachingSafetySignalSnapshot& prev, const TeachingSafetySignalSnapshot& cur,
                                bool cur_epoch_itself_invalid = false) noexcept {
    if (cur_epoch_itself_invalid && cur.mastership_epoch >= prev.mastership_epoch) { return cur.mastership_epoch; }
    if (cur.mastership_epoch > prev.mastership_epoch && cur.mastership_epoch > 0ULL) {
        return cur.mastership_epoch - 1ULL;
    }
    return prev.mastership_epoch;
}

struct AuthorityEdgeDecision {
    bool fire = false, count_as_runtime_trip = false;
    InvR reason = InvR::NONE;
    uint64_t invalidated_epoch = 0ULL;
    const char* fault_code = "";
};

AuthorityEdgeDecision EvaluateAuthorityEdge(bool has_prev, const TeachingSafetySignalSnapshot& prev,
                                            const TeachingSafetySignalSnapshot& cur, bool hmi_ready) noexcept {
    if (!has_prev) {
        const uint64_t init_sup = (cur.mastership_epoch > 0ULL) ? (cur.mastership_epoch - 1ULL) : 0ULL;
        const uint64_t disc_sup = (cur.mastership_active && !cur.hmi_session_connected) ? cur.mastership_epoch : init_sup;
        if (cur.transition_hint == Hint::FORCE_TAKEOVER) { return {true, true, InvR::LEASE_TAKEOVER, init_sup, "LEASE_TAKEOVER"}; }
        if (cur.transition_hint == Hint::EXPIRED || cur.expiry_count > 0ULL) { return {true, true, InvR::LEASE_EXPIRED, init_sup, "LEASE_EXPIRED"}; }
        if (cur.transition_hint == Hint::RELEASED) { return {true, true, InvR::LEASE_RELEASED, init_sup, "LEASE_RELEASED"}; }
        if (cur.transition_hint == Hint::HMI_DISCONNECTED) { return {true, true, InvR::HMI_DISCONNECTED, disc_sup, "HMI_DISCONNECTED"}; }
        if (!hmi_ready) {
            const InvR r = (!cur.mastership_active || !cur.strict_mastership_enforced) ? InvR::LEASE_EXPIRED
                         : (!cur.hmi_session_connected ? InvR::HMI_DISCONNECTED : InvR::ROLE_CHANGED);
            const uint64_t sup = (r == InvR::ROLE_CHANGED) ? 0ULL : ((r == InvR::HMI_DISCONNECTED) ? disc_sup : init_sup);
            return {true, false, r, sup, planning::ToString(r)};
        }
        return {};
    }
    const uint64_t sup_epoch = ComputeSupersededEpoch(prev, cur, false);
    const uint64_t disc_epoch = ComputeSupersededEpoch(prev, cur, cur.mastership_active && !cur.hmi_session_connected);
    const bool hint_edge = (cur.transition_hint != prev.transition_hint) || (cur.mastership_epoch != prev.mastership_epoch);
    const bool owner_changed = prev.mastership_active && cur.mastership_active &&
                               !prev.mastership_owner_client_id.empty() &&
                               cur.mastership_owner_client_id != prev.mastership_owner_client_id;
    if (cur.takeover_count > prev.takeover_count || (cur.transition_hint == Hint::FORCE_TAKEOVER && hint_edge) || owner_changed) {
        return {true, true, InvR::LEASE_TAKEOVER, sup_epoch, "LEASE_TAKEOVER"};
    }
    if (cur.expiry_count > prev.expiry_count ||
        (cur.transition_hint == Hint::EXPIRED && (prev.mastership_active || cur.mastership_epoch != prev.mastership_epoch))) {
        return {true, true, InvR::LEASE_EXPIRED, sup_epoch, "LEASE_EXPIRED"};
    }
    if (cur.transition_hint == Hint::RELEASED && (prev.mastership_active || cur.mastership_epoch != prev.mastership_epoch)) {
        return {true, true, InvR::LEASE_RELEASED, sup_epoch, "LEASE_RELEASED"};
    }
    const bool hmi_sess_rotated = prev.mastership_active && !prev.hmi_session_id.empty() &&
                                  !cur.hmi_session_id.empty() && cur.hmi_session_id != prev.hmi_session_id;
    if ((cur.transition_hint == Hint::HMI_DISCONNECTED && (hint_edge || prev.hmi_session_connected)) ||
        (prev.hmi_session_connected && !cur.hmi_session_connected) || hmi_sess_rotated) {
        return {true, true, InvR::HMI_DISCONNECTED, disc_epoch, "HMI_DISCONNECTED"};
    }
    if ((prev.mastership_active && !cur.mastership_active) ||
        (prev.mastership_active && cur.mastership_active && cur.mastership_epoch != prev.mastership_epoch) ||
        (prev.strict_mastership_enforced && !cur.strict_mastership_enforced)) {
        return {true, true, InvR::LEASE_RELEASED, sup_epoch, "LEASE_RELEASED"};
    }
    if ((prev.role_is_expert && !cur.role_is_expert) || (prev.configured_auth_active && !cur.configured_auth_active)) {
        return {true, true, InvR::ROLE_CHANGED, 0ULL, "ROLE_CHANGED"};
    }
    return {};
}

struct TeachDisconnectAction {
    bool fire = false, cancel_preview_ready = false;
    std::string session_id;
    const char* reason_code = "";
};

TeachDisconnectAction EvaluateTeachingDisconnect(bool has_prev, const TeachingSafetySignalSnapshot& prev,
                                                 const TeachingSafetySignalSnapshot& cur) {
    const bool ep_fault_edge = cur.teaching_endpoint_faulted && (!has_prev || !prev.teaching_endpoint_faulted);
    const bool ep_off_edge = !ep_fault_edge && has_prev && prev.teaching_endpoint_online && !cur.teaching_endpoint_online;
    if (ep_fault_edge || ep_off_edge) {
        return {true, ep_fault_edge, {}, ep_fault_edge ? "TEACHING_ENDPOINT_FAULT" : "TEACHING_ENDPOINT_STOPPED"};
    }
    if (!has_prev) { return {}; }
    if (!prev.active_teaching_session_id.empty() && prev.active_teaching_session_id != cur.active_teaching_session_id) {
        return {true, false, prev.active_teaching_session_id,
                cur.active_teaching_session_id.empty() ? "TEACHING_SESSION_DISCONNECTED" : "TEACHING_SESSION_SUPERSEDED"};
    }
    if (cur.teaching_disconnect_seq > prev.teaching_disconnect_seq) {
        return {true, false, {}, "TEACHING_SESSION_DISCONNECTED"};
    }
    return {};
}
}  // namespace

const char* ToString(TeachingAuthorityTransitionHint hint) noexcept {
    const auto idx = static_cast<std::size_t>(hint);
    return idx < kHintNames.size() ? kHintNames[idx] : "NONE";
}

TeachingAuthorityTransitionHint ParseTeachingAuthorityTransitionHint(std::string_view raw_reason) noexcept {
    if (raw_reason == "acquired") { return Hint::ACQUIRED; }
    if (raw_reason == "renewed") { return Hint::RENEWED; }
    if (raw_reason == "released") { return Hint::RELEASED; }
    if (raw_reason == "expired") { return Hint::EXPIRED; }
    if (raw_reason == "force_takeover") { return Hint::FORCE_TAKEOVER; }
    if (raw_reason == "disconnected" || raw_reason == "hmi_disconnected") { return Hint::HMI_DISCONNECTED; }
    if (raw_reason == "audit_failed_revoked") { return Hint::AUDIT_REVOKED; }
    return Hint::NONE;
}

struct TeachingSafetyInterlock::Impl {
    TeachingOperationManager* op_mgr = nullptr;
    mutable std::mutex mtx;
    bool has_prev = false, is_global_blocked = true, is_hmi_ready = false;
    TeachingSafetySignalSnapshot prev{};
    uint32_t prev_global_mask = kTeachingDefaultFailClosedBlockMask;
    InvR active_global_reason = InvR::ESTOP_ASSERTED, last_trip_reason = InvR::NONE;
    uint64_t global_trips = 0ULL, authority_trips = 0ULL, teach_disc_trips = 0ULL, last_inv_hmi_epoch = 0ULL;
};

TeachingSafetyInterlock::TeachingSafetyInterlock(TeachingOperationManager* operation_manager) noexcept
    : impl_(new (std::nothrow) Impl{}) {
    if (impl_ != nullptr) { impl_->op_mgr = operation_manager; }
    if (operation_manager != nullptr) { operation_manager->SetSafetyGateBlocked(true, InvR::ESTOP_ASSERTED, true); }
}
TeachingSafetyInterlock::~TeachingSafetyInterlock() noexcept = default;

TeachingInterlockStepReport TeachingSafetyInterlock::EvaluateCycle(const TeachingSafetySignalSnapshot& snap) noexcept {
    TeachingInterlockStepReport rep{};
    if (impl_ == nullptr) { return rep; }
    try {
        TeachingOperationManager* mgr = nullptr;
        uint32_t active_mask = kTeachingDefaultFailClosedBlockMask, new_mask = 0u;
        InvR active_reason = InvR::ESTOP_ASSERTED; const char* active_code = "ESTOP_ASSERTED";
        bool fire_global = false, hmi_ready = false, full_hmi_wipe = false;
        AuthorityEdgeDecision auth_dec{}; TeachDisconnectAction disc_act{};
        const uint64_t now_ns = snap.now_monotonic_ns;
        {
            std::lock_guard<std::mutex> lk(impl_->mtx);
            mgr = impl_->op_mgr;
            active_mask = ComputeGlobalBlockMask(snap);
            ResolveHighestGlobalReason(active_mask, active_reason, active_code);
            new_mask = impl_->has_prev ? (active_mask & ~impl_->prev_global_mask) : active_mask;
            fire_global = (new_mask != 0u);
            hmi_ready = ComputeHmiExecutionReady(active_mask, snap);
            auth_dec = EvaluateAuthorityEdge(impl_->has_prev, impl_->prev, snap, hmi_ready);
            disc_act = EvaluateTeachingDisconnect(impl_->has_prev, impl_->prev, snap);
            full_hmi_wipe = !snap.mastership_active;

            impl_->is_global_blocked = (active_mask != 0u);
            impl_->is_hmi_ready = hmi_ready;
            impl_->active_global_reason = active_reason;
            if (auth_dec.fire && auth_dec.reason != InvR::ROLE_CHANGED && auth_dec.invalidated_epoch > impl_->last_inv_hmi_epoch) {
                impl_->last_inv_hmi_epoch = auth_dec.invalidated_epoch;
            }
            if (fire_global) { ++impl_->global_trips; impl_->last_trip_reason = active_reason; }
            else if (auth_dec.fire && auth_dec.count_as_runtime_trip) { ++impl_->authority_trips; impl_->last_trip_reason = auth_dec.reason; }
            if (disc_act.fire) { ++impl_->teach_disc_trips; }
            impl_->prev = snap; impl_->prev_global_mask = active_mask; impl_->has_prev = true;
        }

        rep.active_global_block_mask = active_mask; rep.newly_asserted_global_mask = new_mask;
        rep.is_global_safety_blocked = (active_mask != 0u); rep.is_hmi_execution_ready = hmi_ready;
        rep.auto_resume_permitted = false;

        if (mgr != nullptr) {
            mgr->SetSafetyGateBlocked(active_mask != 0u, active_reason, !hmi_ready);
            if (disc_act.fire) {
                rep.operations_cancelled += mgr->OnTeachingSessionDisconnected(
                    disc_act.session_id, now_ns, disc_act.reason_code, disc_act.cancel_preview_ready);
                rep.teaching_session_disconnected = true;
            }
            if (fire_global) {
                rep.operations_invalidated += mgr->OnSafetyInterlock(active_reason, now_ns, active_code);
                if (auth_dec.fire && auth_dec.reason != InvR::ROLE_CHANGED && auth_dec.invalidated_epoch > 0ULL) {
                    rep.operations_invalidated += mgr->OnAuthorityInterlock(
                        active_reason, now_ns, auth_dec.invalidated_epoch, active_code);
                }
                rep.global_safety_tripped = true; rep.global_reason = active_reason; rep.fault_code = active_code;
            } else if (auth_dec.fire) {
                std::size_t inv = mgr->OnAuthorityInterlock(
                    auth_dec.reason, now_ns, auth_dec.invalidated_epoch, auth_dec.fault_code);
                if (full_hmi_wipe && auth_dec.invalidated_epoch > 0ULL) {
                    inv += mgr->OnAuthorityInterlock(auth_dec.reason, now_ns, 0ULL, auth_dec.fault_code);
                }
                rep.operations_invalidated += inv;
                if (auth_dec.count_as_runtime_trip || inv > 0u) {
                    rep.authority_tripped = true; rep.authority_reason = auth_dec.reason; rep.fault_code = auth_dec.fault_code;
                    if (!auth_dec.count_as_runtime_trip) {
                        std::lock_guard<std::mutex> lk(impl_->mtx);
                        ++impl_->authority_trips; impl_->last_trip_reason = auth_dec.reason;
                    }
                }
            }
        } else {
            rep.teaching_session_disconnected = disc_act.fire;
            if (fire_global) { rep.global_safety_tripped = true; rep.global_reason = active_reason; rep.fault_code = active_code; }
            else if (auth_dec.fire && auth_dec.count_as_runtime_trip) { rep.authority_tripped = true; rep.authority_reason = auth_dec.reason; rep.fault_code = auth_dec.fault_code; }
        }
    } catch (...) {}
    return rep;
}

TeachingInterlockStepReport TeachingSafetyInterlock::OnDaemonShutdown(uint64_t now_monotonic_ns) noexcept {
    TeachingSafetySignalSnapshot s{}; bool had_prev = false;
    if (impl_ != nullptr) {
        try { std::lock_guard<std::mutex> lk(impl_->mtx); had_prev = impl_->has_prev; if (had_prev) { s = impl_->prev; } } catch (...) {}
    }
    if (!had_prev) {
        s.estop_active = false; s.safety_fault_active = false; s.live_arc_active = false;
        s.active_motion = false; s.audit_available = true; s.operation_mode_is_t1 = true;
    }
    s.now_monotonic_ns = now_monotonic_ns; s.daemon_shutting_down = true;
    s.mastership_active = false; s.hmi_session_connected = false;
    s.teaching_endpoint_online = false; s.active_teaching_session_id.clear();
    return EvaluateCycle(s);
}

std::size_t TeachingSafetyInterlock::NotifyTeachingSessionDisconnected(
    std::string_view teaching_session_id, uint64_t now_monotonic_ns, std::string_view reason_code,
    bool cancel_unreviewed_preview_ready) noexcept {
    if (impl_ == nullptr) { return 0u; }
    TeachingOperationManager* mgr = nullptr;
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx); mgr = impl_->op_mgr; ++impl_->teach_disc_trips;
        if (impl_->has_prev && (teaching_session_id.empty() || impl_->prev.active_teaching_session_id == teaching_session_id)) {
            impl_->prev.active_teaching_session_id.clear();
        }
    } catch (...) { return 0u; }
    if (mgr == nullptr) { return 0u; }
    return mgr->OnTeachingSessionDisconnected(
        teaching_session_id, now_monotonic_ns,
        reason_code.empty() ? std::string_view("TEACHING_SESSION_DISCONNECTED") : reason_code, cancel_unreviewed_preview_ready);
}

TeachingInterlockGateSnapshot TeachingSafetyInterlock::CurrentGateSnapshot() const noexcept {
    TeachingInterlockGateSnapshot g{};
    if (impl_ == nullptr) { return g; }
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx);
        g.active_global_block_mask = impl_->prev_global_mask; g.is_global_safety_blocked = impl_->is_global_blocked;
        g.is_hmi_execution_ready = impl_->is_hmi_ready; g.auto_resume_permitted = false;
        g.active_global_reason = impl_->active_global_reason; g.last_trip_reason = impl_->last_trip_reason;
        g.global_safety_trips = impl_->global_trips; g.authority_trips = impl_->authority_trips;
        g.teaching_disconnect_trips = impl_->teach_disc_trips; g.last_invalidated_hmi_epoch = impl_->last_inv_hmi_epoch;
    } catch (...) {}
    return g;
}

void TeachingSafetyInterlock::OverlayLiveApprovalGates(planning::TeachingApprovalLiveSnapshot& io_live) const noexcept {
    auto block_all = [&]() noexcept {
        io_live.estop_active = true; io_live.safety_fault_active = true; io_live.audit_available = false;
        io_live.mastership_active = false; io_live.has_verified_role = false; io_live.hmi_session_authenticated = false;
    };
    if (impl_ == nullptr) { block_all(); return; }
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx);
        const uint32_t m = impl_->prev_global_mask;
        if ((m & kTeachingBlockEstop) != 0u) { io_live.estop_active = true; }
        if ((m & (kTeachingBlockSafetyFault | kTeachingBlockDaemonShutdown)) != 0u) { io_live.safety_fault_active = true; }
        if ((m & kTeachingBlockLiveArc) != 0u) { io_live.live_arc_active = true; }
        if ((m & kTeachingBlockAuditUnavailable) != 0u) { io_live.audit_available = false; }
        if ((m & kTeachingBlockActiveCellMotion) != 0u) { io_live.active_motion = true; }
        if ((m & kTeachingBlockNonT1Mode) != 0u && io_live.operation_mode == jobs::OperationMode::MANUAL_T1) {
            io_live.operation_mode = jobs::OperationMode::AUTO;
        }
        if (!impl_->has_prev || !impl_->prev.role_is_expert || !impl_->prev.configured_auth_active) { io_live.has_verified_role = false; }
        if (!impl_->has_prev || !impl_->prev.hmi_session_connected ||
            (!impl_->prev.hmi_session_id.empty() && io_live.operator_session_id != impl_->prev.hmi_session_id)) {
            io_live.hmi_session_authenticated = false;
        }
        if (!impl_->has_prev || !impl_->prev.strict_mastership_enforced) { io_live.strict_mastership_policy = false; }
        if (!impl_->is_hmi_ready || !impl_->has_prev ||
            io_live.mastership_epoch != impl_->prev.mastership_epoch ||
            io_live.mastership_owner_client_id != impl_->prev.mastership_owner_client_id ||
            (io_live.mastership_epoch > 0ULL && io_live.mastership_epoch <= impl_->last_inv_hmi_epoch)) {
            io_live.mastership_active = false;
        }
    } catch (...) { block_all(); }
}
}  // namespace robotcontroller::exec
