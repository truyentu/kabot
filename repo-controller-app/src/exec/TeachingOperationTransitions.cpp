// Non-RT deterministic 16-state teaching operation FSM, guards & unlocked verifiers (AI-TEACH-01-CF08, R3).
#include "robotcontroller/exec/TeachingOperationManager.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <array>
#include <random>

namespace robotcontroller::exec {
namespace {
constexpr std::array<const char*, 16u> kStateNames{
    "CREATED", "VALIDATED", "PREVIEWING", "VERIFICATION_FAILED", "PREVIEW_READY", "REVIEW_OPEN", "REJECTED",
    "APPROVED_SIM", "REPLAYING", "COMPLETED", "CANCELLING", "CANCELLED", "INVALIDATED", "EXPIRED", "RECOVERY_REQUIRED", "FAULTED"
};
constexpr std::array<const char*, 9u> kActionNames{
    "CREATE", "VALIDATE", "PREVIEW", "BEGIN_APPROVAL", "COMMIT_APPROVAL", "REJECT_APPROVAL", "START_SIMULATION", "GET_STATE", "CANCEL"
};
constexpr std::array<const char*, 18u> kStatusNames{
    "OK", "ACCEPTED", "INVALID_ARGUMENT", "UNAUTHENTICATED_PRINCIPAL", "AUTHORITY_DENIED", "OPERATION_NOT_ACCESSIBLE",
    "NOT_FOUND", "INVALID_OPERATION_STATE", "VALIDATION_FAILED", "WORLD_OR_CATALOG_DRIFT", "PREVIEW_BUSY",
    "APPROVAL_FAILED", "SAFETY_INTERLOCK_BLOCKED", "RECOVERY_REQUIRED", "REPLAY_REJECTED", "CAPACITY_EXCEEDED", "INTERNAL_ERROR", "IDEMPOTENCY_CONFLICT"
};
constexpr std::array<const char*, 4u> kResultNames{"NONE", "PASS", "REJECTED", "ERROR"};
constexpr uint32_t SBit(TeachingOperationState s) noexcept { return 1u << static_cast<unsigned>(s); }
constexpr uint32_t kTerminalMask = SBit(TeachingOperationState::VERIFICATION_FAILED) | SBit(TeachingOperationState::REJECTED) | SBit(TeachingOperationState::COMPLETED) | SBit(TeachingOperationState::CANCELLED) | SBit(TeachingOperationState::INVALIDATED) | SBit(TeachingOperationState::EXPIRED) | SBit(TeachingOperationState::FAULTED);
constexpr uint32_t kActiveMask = SBit(TeachingOperationState::CREATED) | SBit(TeachingOperationState::VALIDATED) | SBit(TeachingOperationState::PREVIEWING) | SBit(TeachingOperationState::PREVIEW_READY) | SBit(TeachingOperationState::REVIEW_OPEN) | SBit(TeachingOperationState::APPROVED_SIM) | SBit(TeachingOperationState::REPLAYING) | SBit(TeachingOperationState::CANCELLING);
constexpr uint32_t kCancellableMask = kActiveMask & ~SBit(TeachingOperationState::CANCELLING);
constexpr uint32_t kCommonFaultMask = SBit(TeachingOperationState::INVALIDATED) | SBit(TeachingOperationState::RECOVERY_REQUIRED) | SBit(TeachingOperationState::FAULTED);
bool HasStudioPrefixCi(std::string_view id) noexcept {
    static constexpr char kPfx[] = "studio-";
    if (id.size() < 7u) { return false; }
    for (std::size_t i = 0u; i < 7u; ++i) { const char c = (id[i] >= 'A' && id[i] <= 'Z') ? static_cast<char>(id[i] - 'A' + 'a') : id[i]; if (c != kPfx[i]) { return false; } }
    return true;
}
}  // namespace

const char* ToString(TeachingOperationState s) noexcept { return static_cast<std::size_t>(s) < kStateNames.size() ? kStateNames[static_cast<std::size_t>(s)] : "FAULTED"; }
const char* ToString(TeachingOperationAction a) noexcept { return static_cast<std::size_t>(a) < kActionNames.size() ? kActionNames[static_cast<std::size_t>(a)] : "UNKNOWN_ACTION"; }
const char* ToString(TeachingOperationStatus s) noexcept { return static_cast<std::size_t>(s) < kStatusNames.size() ? kStatusNames[static_cast<std::size_t>(s)] : "INTERNAL_ERROR"; }
const char* ToString(TeachingOperationResultKind r) noexcept { return static_cast<std::size_t>(r) < kResultNames.size() ? kResultNames[static_cast<std::size_t>(r)] : "ERROR"; }
bool IsTerminalTeachingOperationState(TeachingOperationState s) noexcept { return static_cast<std::size_t>(s) < kStateNames.size() && ((kTerminalMask & SBit(s)) != 0u); }
bool IsActiveTeachingOperationState(TeachingOperationState s) noexcept { return static_cast<std::size_t>(s) < kStateNames.size() && ((kActiveMask & SBit(s)) != 0u); }
bool IsMachineHmiPrincipal(planning::TeachingHmiPrincipalKind p) noexcept {
    return p == planning::TeachingHmiPrincipalKind::HMI_PENDANT || p == planning::TeachingHmiPrincipalKind::HMI_KUKA || p == planning::TeachingHmiPrincipalKind::HMI_COBOT;
}

bool IsValidTeachingOperationTransition(TeachingOperationState from, TeachingOperationState to) noexcept {
    if (!IsActiveTeachingOperationState(from) || static_cast<std::size_t>(to) >= kStateNames.size()) { return false; }
    const uint32_t tb = SBit(to);
    if ((tb & kCommonFaultMask) != 0u) { return true; }
    switch (from) {
        case TeachingOperationState::CREATED: return (tb & (SBit(TeachingOperationState::VALIDATED) | SBit(TeachingOperationState::CANCELLED) | SBit(TeachingOperationState::EXPIRED))) != 0u;
        case TeachingOperationState::VALIDATED: return (tb & (SBit(TeachingOperationState::PREVIEWING) | SBit(TeachingOperationState::CANCELLED) | SBit(TeachingOperationState::EXPIRED))) != 0u;
        case TeachingOperationState::PREVIEWING: return (tb & (SBit(TeachingOperationState::PREVIEW_READY) | SBit(TeachingOperationState::VERIFICATION_FAILED) | SBit(TeachingOperationState::CANCELLING) | SBit(TeachingOperationState::CANCELLED) | SBit(TeachingOperationState::EXPIRED))) != 0u;
        case TeachingOperationState::PREVIEW_READY: return (tb & (SBit(TeachingOperationState::REVIEW_OPEN) | SBit(TeachingOperationState::CANCELLED) | SBit(TeachingOperationState::EXPIRED))) != 0u;
        case TeachingOperationState::REVIEW_OPEN: return (tb & (SBit(TeachingOperationState::APPROVED_SIM) | SBit(TeachingOperationState::REJECTED) | SBit(TeachingOperationState::CANCELLED) | SBit(TeachingOperationState::EXPIRED))) != 0u;
        case TeachingOperationState::APPROVED_SIM: return (tb & (SBit(TeachingOperationState::REPLAYING) | SBit(TeachingOperationState::CANCELLED) | SBit(TeachingOperationState::EXPIRED))) != 0u;
        case TeachingOperationState::REPLAYING: return (tb & (SBit(TeachingOperationState::COMPLETED) | SBit(TeachingOperationState::CANCELLING))) != 0u;
        case TeachingOperationState::CANCELLING: return to == TeachingOperationState::CANCELLED;
        default: return false;
    }
}

bool CanPrincipalPerformTeachingAction(planning::TeachingHmiPrincipalKind principal, TeachingOperationAction action,
                                       TeachingOperationState state, bool is_session_owner) noexcept {
    if (static_cast<std::size_t>(state) >= kStateNames.size()) { return false; }
    if (principal == planning::TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) {
        if (action == TeachingOperationAction::CREATE) { return true; }
        if (action == TeachingOperationAction::GET_STATE) { return is_session_owner; }
        if (action == TeachingOperationAction::VALIDATE) { return is_session_owner && state == TeachingOperationState::CREATED; }
        if (action == TeachingOperationAction::PREVIEW) { return is_session_owner && state == TeachingOperationState::VALIDATED; }
        return false;
    }
    if (!IsMachineHmiPrincipal(principal)) { return false; }
    switch (action) {
        case TeachingOperationAction::CREATE: return true;
        case TeachingOperationAction::VALIDATE: return state == TeachingOperationState::CREATED;
        case TeachingOperationAction::PREVIEW: return state == TeachingOperationState::VALIDATED;
        case TeachingOperationAction::GET_STATE: return true;
        case TeachingOperationAction::BEGIN_APPROVAL: return state == TeachingOperationState::PREVIEW_READY;
        case TeachingOperationAction::COMMIT_APPROVAL:
        case TeachingOperationAction::REJECT_APPROVAL: return state == TeachingOperationState::REVIEW_OPEN;
        case TeachingOperationAction::START_SIMULATION: return state == TeachingOperationState::APPROVED_SIM;
        case TeachingOperationAction::CANCEL: return (kCancellableMask & SBit(state)) != 0u;
        default: return false;
    }
}

namespace detail {
void SetOutDetail(std::string* out_detail, std::string_view msg) noexcept {
    if (out_detail != nullptr) { try { out_detail->assign(msg.data(), msg.size()); } catch (...) {} }
}
bool IsSafeTeachingNoDotId(std::string_view s) noexcept { return planning::IsSafeTeachingApprovalId(s) && s.find('.') == std::string_view::npos; }
planning::TeachingInvalidationReason SanitizeInterlockReason(planning::TeachingInvalidationReason r) noexcept {
    const auto v = static_cast<uint8_t>(r);
    return (v >= 1u && v <= static_cast<uint8_t>(planning::TeachingInvalidationReason::PERSISTENCE_ERROR)) ? r : planning::TeachingInvalidationReason::SAFETY_FAULT;
}
bool IsValidUtf8NoBomNoNul(std::string_view s) noexcept {
    if (s.empty() || s.size() > kMaxTeachingOperationSemanticBytes) { return false; }
    if (s.size() >= 3u && static_cast<unsigned char>(s[0]) == 0xEFu && static_cast<unsigned char>(s[1]) == 0xBBu && static_cast<unsigned char>(s[2]) == 0xBFu) { return false; }
    for (std::size_t i = 0u; i < s.size();) {
        const unsigned char c0 = static_cast<unsigned char>(s[i]);
        if (c0 == 0x00u) { return false; }
        if (c0 <= 0x7Fu) { ++i; continue; }
        const std::size_t n = (c0 >= 0xC2u && c0 <= 0xDFu) ? 2u : ((c0 >= 0xE0u && c0 <= 0xEFu) ? 3u : ((c0 >= 0xF0u && c0 <= 0xF4u) ? 4u : 0u));
        if (n == 0u || i + n > s.size()) { return false; }
        const unsigned char c1 = static_cast<unsigned char>(s[i + 1u]);
        if ((c1 & 0xC0u) != 0x80u || (n >= 3u && (static_cast<unsigned char>(s[i + 2u]) & 0xC0u) != 0x80u) || (n == 4u && (static_cast<unsigned char>(s[i + 3u]) & 0xC0u) != 0x80u)) { return false; }
        if ((c0 == 0xE0u && c1 < 0xA0u) || (c0 == 0xEDu && c1 >= 0xA0u) || (c0 == 0xF0u && c1 < 0x90u) || (c0 == 0xF4u && c1 > 0x8Fu)) { return false; }
        i += n;
    }
    return true;
}
TeachingOperationStatus CheckCallerBasicAndActionCapability(const TeachingOperationCaller& caller, TeachingOperationAction action, std::string& det) noexcept {
    if (!caller.authenticated || caller.principal == planning::TeachingHmiPrincipalKind::UNSPECIFIED_OR_UNAUTHENTICATED ||
        !planning::IsSafeTeachingApprovalId(caller.client_id) || !planning::IsSafeTeachingApprovalId(caller.session_id)) {
        SetOutDetail(&det, "caller_unauthenticated_or_invalid_identity"); return TeachingOperationStatus::UNAUTHENTICATED_PRINCIPAL;
    }
    if (caller.principal == planning::TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) {
        if (action == TeachingOperationAction::BEGIN_APPROVAL || action == TeachingOperationAction::COMMIT_APPROVAL ||
            action == TeachingOperationAction::REJECT_APPROVAL || action == TeachingOperationAction::START_SIMULATION || action == TeachingOperationAction::CANCEL) {
            SetOutDetail(&det, "teaching_principal_forbidden_action"); return TeachingOperationStatus::AUTHORITY_DENIED;
        }
        return TeachingOperationStatus::OK;
    }
    if (!IsMachineHmiPrincipal(caller.principal) || HasStudioPrefixCi(caller.client_id)) {
        SetOutDetail(&det, "principal_not_authorized_for_teaching_operations"); return TeachingOperationStatus::AUTHORITY_DENIED;
    }
    return TeachingOperationStatus::OK;
}
TeachingOperationStatus CheckOperationSessionAndState(const TeachingOperationCaller& caller, TeachingOperationAction action,
                                                      TeachingOperationState state, std::string_view owner_session, std::string& det) noexcept {
    const bool is_owner = (!owner_session.empty() && caller.session_id == owner_session);
    if (caller.principal == planning::TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY && !is_owner) { SetOutDetail(&det, "operation_belongs_to_different_session"); return TeachingOperationStatus::OPERATION_NOT_ACCESSIBLE; }
    if (action == TeachingOperationAction::GET_STATE) { return TeachingOperationStatus::OK; }
    if (state == TeachingOperationState::RECOVERY_REQUIRED) { SetOutDetail(&det, "operation_locked_recovery_required"); return TeachingOperationStatus::RECOVERY_REQUIRED; }
    if (!CanPrincipalPerformTeachingAction(caller.principal, action, state, is_owner)) { SetOutDetail(&det, "illegal_operation_state_for_action"); return TeachingOperationStatus::INVALID_OPERATION_STATE; }
    return TeachingOperationStatus::OK;
}
TeachingOperationStatus CheckCallerMatchesLive(const TeachingOperationCaller& caller, const planning::TeachingApprovalLiveSnapshot& live, std::string& det) noexcept {
    if (!caller.authenticated || !live.hmi_session_authenticated || !IsMachineHmiPrincipal(caller.principal) || HasStudioPrefixCi(caller.client_id)) {
        SetOutDetail(&det, "machine_hmi_authentication_required"); return TeachingOperationStatus::UNAUTHENTICATED_PRINCIPAL;
    }
    if (caller.principal != live.principal_kind || caller.client_id != live.authenticated_client_id || caller.session_id != live.operator_session_id) {
        SetOutDetail(&det, "caller_identity_mismatch_with_live_snapshot"); return TeachingOperationStatus::AUTHORITY_DENIED;
    }
    return TeachingOperationStatus::OK;
}
TeachingOperationStatus ValidateCreateRequestInputs(const TeachingOperationCreateRequest& req, std::string& det) noexcept {
    if (!req.client_supplied_operation_id.empty()) { SetOutDetail(&det, "client_supplied_operation_id_forbidden"); return TeachingOperationStatus::INVALID_ARGUMENT; }
    if (!planning::IsSafeTeachingApprovalId(req.request_id) || !planning::IsSafeTeachingApprovalId(req.idempotency_key) || !IsValidUtf8NoBomNoNul(req.raw_semantic_flow_json)) {
        SetOutDetail(&det, "invalid_create_request_fields"); return TeachingOperationStatus::INVALID_ARGUMENT;
    }
    planning::TeachingWorldRuntimeCheck wchk{}; wchk.require_sim_phase1 = true;
    if (!req.world || planning::VerifyTeachingWorldHandle(req.world, wchk) != planning::TeachingWorldStatus::OK ||
        req.world->canonical_world_json.size() > planning::kMaxTeachingWorldJsonBytes || req.world->canonical_snapshot_json.size() > planning::kMaxTeachingWorldJsonBytes ||
        !planning::IsSafeTeachingApprovalId(req.world->world_id) || !planning::VerifyTeachingWorldDigestIntegrity(*req.world)) {
        SetOutDetail(&det, "invalid_or_unverified_sim_world"); return TeachingOperationStatus::INVALID_ARGUMENT;
    }
    if (!req.catalog || req.catalog->revision == 0ULL || !planning::IsSafeTeachingApprovalId(req.catalog->catalog_id) || !planning::VerifyTeachingSkillCatalogIntegrity(*req.catalog)) {
        SetOutDetail(&det, "invalid_or_unverified_skill_catalog"); return TeachingOperationStatus::INVALID_ARGUMENT;
    }
    return TeachingOperationStatus::OK;
}
TeachingOperationStatus MapApprovalStatus(planning::TeachingApprovalStatus st) noexcept {
    using S = planning::TeachingApprovalStatus;
    switch (st) {
        case S::OK: return TeachingOperationStatus::OK;
        case S::INVALID_ARGUMENT: return TeachingOperationStatus::INVALID_ARGUMENT;
        case S::UNAUTHENTICATED_PRINCIPAL: case S::UNCONFIGURED_AUTH_FORBIDDEN: return TeachingOperationStatus::UNAUTHENTICATED_PRINCIPAL;
        case S::MODE_FORBIDDEN: case S::ROLE_FORBIDDEN: case S::MASTERSHIP_REQUIRED: case S::BOOT_EPOCH_MISMATCH: return TeachingOperationStatus::AUTHORITY_DENIED;
        case S::SAFETY_INTERLOCK_BLOCKED: return TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED;
        case S::PREVIEW_INVALID_OR_DRIFT: return TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT;
        case S::ILLEGAL_STATE_TRANSITION: return TeachingOperationStatus::INVALID_OPERATION_STATE;
        case S::NOT_FOUND: return TeachingOperationStatus::NOT_FOUND;
        case S::PERSISTENCE_FAILED: return TeachingOperationStatus::RECOVERY_REQUIRED;
        default: return TeachingOperationStatus::APPROVAL_FAILED;
    }
}
void MapRecoveredJournalState(const planning::TeachingRecoveredApprovalRecord& r, TeachingOperationState& out_st,
                              TeachingOperationResultKind& out_rk, std::string& out_fc, bool& out_rec) noexcept {
    out_rec = false; using RS = planning::TeachingRecoveredRecordState;
    if (r.state == RS::QUARANTINED_INCOMPLETE || r.state == RS::QUARANTINED_CORRUPT) {
        out_st = TeachingOperationState::RECOVERY_REQUIRED; out_rk = TeachingOperationResultKind::ERROR; out_rec = true;
        SetOutDetail(&out_fc, r.quarantine_reason.empty() ? "QUARANTINED_INCOMPLETE" : r.quarantine_reason);
    } else if (r.state == RS::REJECTED) {
        out_st = TeachingOperationState::REJECTED; out_rk = TeachingOperationResultKind::REJECTED; SetOutDetail(&out_fc, r.reject_reason_code);
    } else if (r.state == RS::INVALIDATED) {
        out_st = TeachingOperationState::INVALIDATED; out_rk = TeachingOperationResultKind::REJECTED; SetOutDetail(&out_fc, planning::ToString(r.invalidation_reason));
    } else if (r.state == RS::COMMITTED) {
        out_st = TeachingOperationState::INVALIDATED; out_rk = TeachingOperationResultKind::PASS; SetOutDetail(&out_fc, "DAEMON_RESTART_NO_AUTO_REPLAY");
    } else {
        out_st = TeachingOperationState::RECOVERY_REQUIRED; out_rk = TeachingOperationResultKind::ERROR; out_rec = true; SetOutDetail(&out_fc, "UNKNOWN_JOURNAL_RECORD_STATE");
    }
}
std::array<uint32_t, 2u> SampleOpIdWords() noexcept {
    try { std::random_device rd; return {rd(), rd()}; } catch (...) { return {0x9e3779b9u, 0x85ebca6bu}; }
}
std::string FormatSafeTeachingOpId(uint64_t seq, const std::array<uint32_t, 2u>& w) noexcept {
    try {
        static constexpr char kHex[] = "0123456789abcdef";
        std::string id = "op_" + std::to_string(seq) + "_";
        for (uint32_t v : w) { for (int sh = 28; sh >= 0; sh -= 4) { id.push_back(kHex[(v >> sh) & 0xFu]); } }
        return id;
    } catch (...) { return {}; }
}
bool WorldAndCatalogMatch(const planning::TeachingWorldSnapshot& w, const planning::TeachingSkillCatalog& c,
                          std::string_view wid, uint64_t wrev, std::string_view wsha, std::string_view cid, uint64_t crev, std::string_view csha) noexcept {
    return w.world_id == wid && w.revision == wrev && w.world_sha256 == wsha && c.catalog_id == cid && c.revision == crev && c.catalog_sha256 == csha;
}
bool RunSemanticAndRestrictedIrValidation(std::string_view raw_json, const TeachingPreviewContext& ctx, std::string_view program_id, std::string_view module_name,
                                          LoweredTeachingProgram& out_lowered, std::string& out_draft_sha, std::string& out_fail_code, std::string& out_det) noexcept {
    try {
        SemanticLoweringOptions lopt{}; lopt.program_id.assign(program_id); lopt.module_name.assign(module_name); lopt.require_sim_phase1 = true;
        if (const auto rst = ResolveAndLowerSemanticSkillFlow(raw_json, *ctx.world, *ctx.catalog, *ctx.assets, lopt, out_lowered, &out_det); rst != SemanticResolveStatus::OK) {
            SetOutDetail(&out_fail_code, ToString(rst)); return false;
        }
        RestrictedIrReport ir{};
        if (const auto irst = ValidateTeachingRestrictedIr(out_lowered.burst_ir, ctx, &out_lowered.source_map, ir); irst != RestrictedIrStatus::OK) {
            SetOutDetail(&out_fail_code, ir.diagnostic_code.empty() ? std::string_view(ToString(irst)) : std::string_view(ir.diagnostic_code));
            SetOutDetail(&out_det, ir.detail); return false;
        }
        if (planning::ComputeTeachingDraftSha256(out_lowered, *ctx.world, *ctx.catalog, *ctx.assets, out_draft_sha, nullptr, &out_det) != planning::TeachingHashStatus::OK ||
            !planning::IsValidTeachingSha256Hex64(out_draft_sha) || out_draft_sha != out_lowered.draft_sha256) {
            SetOutDetail(&out_fail_code, "DRAFT_HASH_MISMATCH"); return false;
        }
        return true;
    } catch (...) { SetOutDetail(&out_fail_code, "VALIDATION_EXCEPTION"); return false; }
}
planning::TeachingApprovalStatus VerifyStartSimulationPermissions(const TeachingPreviewArtifact& art, std::string_view approval_id, std::string_view expected_preview_hash,
    const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransactionManager& approval_mgr, planning::TeachingTransactionJournal* journal,
    planning::TeachingApprovalTransaction& out_live_tx, planning::TeachingInvalidationReason& out_inv_reason, bool& out_should_invalidate, std::string& out_det) noexcept {
    using S = planning::TeachingApprovalStatus; using R = planning::TeachingInvalidationReason;
    out_inv_reason = R::NONE; out_should_invalidate = false;
    if (!VerifyTeachingPreviewArtifactIntegrity(art, &out_det) || art.outcome != TeachingPreviewOutcome::PASS || art.preview_hash != expected_preview_hash) {
        if (out_det.empty()) { SetOutDetail(&out_det, "preview_artifact_invalid_or_hash_mismatch"); }
        out_inv_reason = R::WORLD_OR_PIN_DRIFT; out_should_invalidate = true; return S::PREVIEW_INVALID_OR_DRIFT;
    }
    if (approval_mgr.GetTransaction(approval_id, out_live_tx) != S::OK || out_live_tx.state != planning::TeachingApprovalState::APPROVED) {
        out_inv_reason = (out_live_tx.invalidation_reason != R::NONE) ? out_live_tx.invalidation_reason : R::WORLD_OR_PIN_DRIFT;
        out_should_invalidate = true; SetOutDetail(&out_det, "approval_transaction_no_longer_approved"); return S::ILLEGAL_STATE_TRANSITION;
    }
    if (out_live_tx.operation_id != art.operation_id || out_live_tx.preview_hash != art.preview_hash || out_live_tx.draft_sha256 != art.draft_sha256 ||
        out_live_tx.trajectory_digest_sha256 != art.trajectory_digest_sha256 || out_live_tx.world_id != art.world_id || out_live_tx.world_revision != art.world_revision ||
        planning::VerifyTeachingExecutionPinsMatch(out_live_tx.pins, art.pins) != planning::TeachingHashStatus::OK) {
        out_inv_reason = R::WORLD_OR_PIN_DRIFT; out_should_invalidate = true; SetOutDetail(&out_det, "approved_tx_artifact_binding_mismatch"); return S::PREVIEW_INVALID_OR_DRIFT;
    }
    const auto pst = planning::VerifyApprovedTeachingExecutionPermission(out_live_tx, live, &out_det);
    if (pst != S::OK) {
        const bool same_owner = (live.authenticated_client_id == out_live_tx.owner_client_id && live.operator_session_id == out_live_tx.operator_session_id);
        if (live.estop_active) { out_inv_reason = R::ESTOP_ASSERTED; out_should_invalidate = true; }
        else if (live.safety_fault_active || live.live_arc_active) { out_inv_reason = R::SAFETY_FAULT; out_should_invalidate = true; }
        else if (pst == S::MODE_FORBIDDEN) { out_inv_reason = R::MODE_CHANGED; out_should_invalidate = true; }
        else if (pst == S::ROLE_FORBIDDEN && same_owner) { out_inv_reason = R::ROLE_CHANGED; out_should_invalidate = true; }
        else if (pst == S::MASTERSHIP_REQUIRED) {
            if (!live.strict_mastership_policy || !live.mastership_active || live.mastership_remaining_ttl_ms == 0ULL || live.mastership_remaining_ttl_ms > planning::kMaxMastershipLeaseTtlMs) { out_inv_reason = R::LEASE_EXPIRED; out_should_invalidate = true; }
            else if (live.mastership_epoch == 0ULL || live.mastership_epoch != out_live_tx.mastership_epoch || live.mastership_owner_client_id != out_live_tx.owner_client_id) { out_inv_reason = R::LEASE_TAKEOVER; out_should_invalidate = true; }
        } else if (pst == S::BOOT_EPOCH_MISMATCH) { out_inv_reason = R::DAEMON_RESTART; out_should_invalidate = true; }
        else if (pst == S::PREVIEW_INVALID_OR_DRIFT) { out_inv_reason = R::WORLD_OR_PIN_DRIFT; out_should_invalidate = true; }
        return pst;
    }
    if (journal != nullptr) {
        if (journal->IsRecoveryRequired()) { SetOutDetail(&out_det, "journal_recovery_required"); return S::PERSISTENCE_FAILED; }
        planning::TeachingRecoveredApprovalRecord jr{};
        const auto jst = journal->FindCommittedReceiptByApprovalId(approval_id, jr);
        if (jst == planning::TeachingJournalStatus::NOT_FOUND) { out_inv_reason = R::WORLD_OR_PIN_DRIFT; out_should_invalidate = true; SetOutDetail(&out_det, "journal_receipt_no_longer_committed"); return S::ILLEGAL_STATE_TRANSITION; }
        if (jst != planning::TeachingJournalStatus::OK || journal->IsRecoveryRequired()) { SetOutDetail(&out_det, "journal_committed_receipt_unavailable"); return S::PERSISTENCE_FAILED; }
        if (jr.state != planning::TeachingRecoveredRecordState::COMMITTED || jr.approval_id != approval_id || jr.operation_id != out_live_tx.operation_id ||
            jr.preview_hash != out_live_tx.preview_hash || jr.draft_sha256 != out_live_tx.draft_sha256 || jr.audit_receipt_id != out_live_tx.audit_receipt_id || jr.daemon_boot_epoch != live.daemon_boot_epoch) {
            out_inv_reason = (jr.daemon_boot_epoch != live.daemon_boot_epoch) ? R::DAEMON_RESTART : R::WORLD_OR_PIN_DRIFT; out_should_invalidate = true; SetOutDetail(&out_det, "journal_receipt_binding_mismatch"); return S::ILLEGAL_STATE_TRANSITION;
        }
    }
    return S::OK;
}
}  // namespace detail
}  // namespace robotcontroller::exec
