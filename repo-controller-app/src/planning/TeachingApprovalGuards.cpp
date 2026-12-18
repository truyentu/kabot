// Non-RT Teaching Approval §4.9.1 Guard Engine & Constant-Time Challenge Verifier (AI-TEACH-01-SH09, R3).
#include "robotcontroller/planning/TeachingApprovalTransaction.hpp"
#include "robotcontroller/exec/TeachingPreviewWorker.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

namespace robotcontroller::planning {
namespace detail {
void SetApprovalDetailNoexcept(std::string* out, std::string_view msg) noexcept {
    if (out == nullptr) return;
    try { if (msg.empty()) out->clear(); else out->assign(msg.data(), msg.size()); } catch (...) { out->clear(); }
}
bool ValidatePinsStrictSimOnly(const TeachingExecutionPins& p, const char*& out_reason) noexcept {
    if (p.execution_backend != kTeachingArtifactBackendSimOnly) { out_reason = "non_sim_execution_backend_forbidden"; return false; }
    if (!IsValidTeachingSha256Hex64(p.scene_geometry_hash) || !IsValidTeachingSha256Hex64(p.recipe_content_hash) ||
        !IsValidTeachingSha256Hex64(p.robot_package_hash) || !IsValidTeachingSha256Hex64(p.skill_catalog_hash) ||
        !IsValidTeachingSha256Hex64(p.verification_policy_hash) || !IsValidTeachingSha256Hex64(p.calibration_content_hash)) {
        out_reason = "invalid_teaching_execution_pin_sha256"; return false;
    }
    return true;
}
bool IsCallerPrincipalValidBasic(const TeachingApprovalLiveSnapshot& live, std::string* out_detail) noexcept;
bool ComputeApprovalChallengeDigest(std::string_view approval_id, std::string_view operation_id, std::string_view operator_session_id,
                                    std::string_view challenge, std::string& out_hex) noexcept;
bool VerifyApprovalChallengeConstantTime(std::string_view expected_digest_hex, std::string_view approval_id, std::string_view operation_id,
                                         std::string_view operator_session_id, std::string_view candidate_challenge) noexcept;
TeachingApprovalStatus EvaluateRejectAuthorityGuards(const TeachingApprovalTransaction& tx, const TeachingApprovalRejectRequest& req,
                                                     const TeachingApprovalLiveSnapshot& live, TeachingInvalidationReason* out_invalidation,
                                                     std::string* out_detail) noexcept;
}  // namespace detail

namespace {
struct SecretStrWiper { std::string& s; ~SecretStrWiper() noexcept { ipc::RoleAuthStore::WipeString(s); } };
struct Bytes32Wiper {
    std::array<uint8_t, 32>& b;
    ~Bytes32Wiper() noexcept { volatile uint8_t* p = b.data(); for (std::size_t i = 0u; i < b.size(); ++i) p[i] = 0u; }
};
bool IsMachineHmiPrincipal(TeachingHmiPrincipalKind k) noexcept {
    return k == TeachingHmiPrincipalKind::HMI_PENDANT || k == TeachingHmiPrincipalKind::HMI_KUKA || k == TeachingHmiPrincipalKind::HMI_COBOT;
}
bool StartsWithStudioCI(std::string_view s) noexcept {
    if (s.size() < 7u) return false;
    static constexpr const char kRef[] = "studio-";
    for (std::size_t i = 0u; i < 7u; ++i) { char c = s[i]; if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + 32); if (c != kRef[i]) return false; }
    return true;
}
bool IsWindowsReservedStem(std::string_view id) noexcept {
    const std::size_t dot = id.find('.'); const std::string_view stem = (dot == std::string_view::npos) ? id : id.substr(0u, dot);
    if (stem.size() < 3u || stem.size() > 4u) return false;
    char up[4]{};
    for (std::size_t i = 0u; i < stem.size(); ++i) { char c = stem[i]; up[i] = (c >= 'a' && c <= 'z') ? static_cast<char>(c - 32) : c; }
    const std::string_view u(up, stem.size());
    if (u == "CON" || u == "PRN" || u == "AUX" || u == "NUL") return true;
    return stem.size() == 4u && (u.substr(0u, 3u) == "COM" || u.substr(0u, 3u) == "LPT") && u[3] >= '1' && u[3] <= '9';
}
void AppendLenField(std::string& dst, std::string_view f) { dst += std::to_string(f.size()); dst.push_back(':'); dst.append(f.data(), f.size()); dst.push_back('|'); }
TeachingApprovalStatus Fail(TeachingApprovalStatus st, const char* det, std::string* out_detail,
                            TeachingInvalidationReason inv = TeachingInvalidationReason::NONE, TeachingInvalidationReason* out_inv = nullptr) noexcept {
    if (out_inv != nullptr) *out_inv = inv;
    detail::SetApprovalDetailNoexcept(out_detail, det); return st;
}
bool ValidateTxStructure(const TeachingApprovalTransaction& tx, const char*& out_reason) noexcept {
    if (!IsSafeTeachingApprovalId(tx.approval_id) || !IsSafeTeachingApprovalId(tx.operation_id) || !IsSafeTeachingApprovalId(tx.template_id) ||
        !IsSafeTeachingApprovalId(tx.world_id) || !IsSafeTeachingApprovalId(tx.owner_client_id) || !IsSafeTeachingApprovalId(tx.operator_session_id)) {
        out_reason = "corrupt_transaction_ids"; return false;
    }
    if (tx.world_revision == 0ULL || tx.draft_revision == 0ULL || tx.mastership_epoch == 0ULL || tx.daemon_boot_epoch == 0ULL ||
        tx.created_at_monotonic_ns == 0ULL || tx.expires_at_monotonic_ns <= tx.created_at_monotonic_ns) {
        out_reason = "corrupt_transaction_epochs_or_ttl"; return false;
    }
    const uint64_t span = tx.expires_at_monotonic_ns - tx.created_at_monotonic_ns;
    if (span < kMinTeachingApprovalTtlNs || span > kDefaultTeachingApprovalTtlNs) { out_reason = "corrupt_transaction_ttl_out_of_bounds"; return false; }
    if (!IsValidTeachingSha256Hex64(tx.draft_sha256) || !IsValidTeachingSha256Hex64(tx.preview_hash) ||
        !IsValidTeachingSha256Hex64(tx.trajectory_digest_sha256) || !IsValidTeachingSha256Hex64(tx.challenge_digest)) {
        out_reason = "corrupt_transaction_digests"; return false;
    }
    if (!detail::ValidatePinsStrictSimOnly(tx.pins, out_reason)) return false;
    if (tx.scene_geometry_hash != tx.pins.scene_geometry_hash || tx.recipe_content_hash != tx.pins.recipe_content_hash) {
        out_reason = "corrupt_transaction_pin_mirror_mismatch"; return false;
    }
    return true;
}
TeachingApprovalStatus CheckCallerPrincipalBasic(const TeachingApprovalLiveSnapshot& live, std::string* out_detail) noexcept {
    if (!live.hmi_session_authenticated || !IsMachineHmiPrincipal(live.principal_kind)) return Fail(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, "authenticated_machine_hmi_required", out_detail);
    if (!IsSafeTeachingApprovalId(live.authenticated_client_id) || StartsWithStudioCI(live.authenticated_client_id)) return Fail(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, "invalid_authenticated_client_id", out_detail);
    if (!IsSafeTeachingApprovalId(live.operator_session_id)) return Fail(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, "invalid_operator_session_id", out_detail);
    return TeachingApprovalStatus::OK;
}
TeachingApprovalStatus CheckCallerMatchesTx(const TeachingApprovalTransaction& tx, const TeachingApprovalLiveSnapshot& live, std::string* out_detail) noexcept {
    if (const auto st = CheckCallerPrincipalBasic(live, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (live.authenticated_client_id != tx.owner_client_id) return Fail(TeachingApprovalStatus::MASTERSHIP_REQUIRED, "owner_client_id_mismatch", out_detail);
    if (live.operator_session_id != tx.operator_session_id) return Fail(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, "operator_session_id_mismatch", out_detail);
    return TeachingApprovalStatus::OK;
}
TeachingApprovalStatus CheckConfiguredExpertRole(const TeachingApprovalLiveSnapshot& live, TeachingInvalidationReason inv_on_fail,
                                                 TeachingInvalidationReason* out_inv, std::string* out_detail) noexcept {
    if (live.role_auth_source != ipc::RoleAuthSource::CONFIGURED) return Fail(TeachingApprovalStatus::UNCONFIGURED_AUTH_FORBIDDEN, "configured_authentication_required", out_detail, inv_on_fail, out_inv);
    if (!live.has_verified_role || live.user_role != ipc::AuthRole::EXPERT) return Fail(TeachingApprovalStatus::ROLE_FORBIDDEN, "expert_role_required_no_admin_substitution", out_detail, inv_on_fail, out_inv);
    return TeachingApprovalStatus::OK;
}
TeachingApprovalStatus CheckPinnedAuthorityEpoch(const TeachingApprovalTransaction& tx, const TeachingApprovalLiveSnapshot& live,
                                                 bool inv_on_breach, TeachingInvalidationReason* out_inv, std::string* out_detail) noexcept {
    if (live.daemon_boot_epoch == 0ULL || live.daemon_boot_epoch != tx.daemon_boot_epoch)
        return Fail(TeachingApprovalStatus::BOOT_EPOCH_MISMATCH, "daemon_boot_epoch_mismatch", out_detail, inv_on_breach ? TeachingInvalidationReason::DAEMON_RESTART : TeachingInvalidationReason::NONE, out_inv);
    if (live.operation_mode != jobs::OperationMode::MANUAL_T1)
        return Fail(TeachingApprovalStatus::MODE_FORBIDDEN, "manual_t1_required", out_detail, inv_on_breach ? TeachingInvalidationReason::MODE_CHANGED : TeachingInvalidationReason::NONE, out_inv);
    if (!live.strict_mastership_policy || !live.mastership_active || live.mastership_remaining_ttl_ms == 0ULL || live.mastership_remaining_ttl_ms > kMaxMastershipLeaseTtlMs)
        return Fail(TeachingApprovalStatus::MASTERSHIP_REQUIRED, "strict_mastership_not_active_or_expired", out_detail, inv_on_breach ? TeachingInvalidationReason::LEASE_EXPIRED : TeachingInvalidationReason::NONE, out_inv);
    if (live.mastership_epoch == 0ULL || live.mastership_epoch != tx.mastership_epoch || live.mastership_owner_client_id != tx.owner_client_id)
        return Fail(TeachingApprovalStatus::MASTERSHIP_REQUIRED, "mastership_epoch_or_owner_changed", out_detail, inv_on_breach ? TeachingInvalidationReason::LEASE_TAKEOVER : TeachingInvalidationReason::NONE, out_inv);
    return TeachingApprovalStatus::OK;
}
TeachingApprovalStatus CheckLiveSafetyInterlocks(const TeachingApprovalLiveSnapshot& live, bool check_motion_and_payload,
                                                 bool inv_on_breach, TeachingInvalidationReason* out_inv, std::string* out_detail) noexcept {
    if (live.estop_active) return Fail(TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED, "estop_active", out_detail, inv_on_breach ? TeachingInvalidationReason::ESTOP_ASSERTED : TeachingInvalidationReason::NONE, out_inv);
    if (live.safety_fault_active) return Fail(TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED, "safety_fault_active", out_detail, inv_on_breach ? TeachingInvalidationReason::SAFETY_FAULT : TeachingInvalidationReason::NONE, out_inv);
    if (live.live_arc_active) return Fail(TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED, "live_arc_forbidden", out_detail, inv_on_breach ? TeachingInvalidationReason::SAFETY_FAULT : TeachingInvalidationReason::NONE, out_inv);
    if (check_motion_and_payload && live.active_motion) return Fail(TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED, "active_motion_forbidden", out_detail);
    if (check_motion_and_payload && !live.payload_verified) return Fail(TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED, "payload_not_verified", out_detail);
    return TeachingApprovalStatus::OK;
}
TeachingApprovalStatus CheckPinsAndWorldMatch(const TeachingExecutionPins& expected, std::string_view expected_world_id, uint64_t expected_world_rev,
                                              const TeachingApprovalLiveSnapshot& live, TeachingInvalidationReason inv_on_fail,
                                              TeachingInvalidationReason* out_inv, std::string* out_detail) noexcept {
    const char* pin_err = nullptr;
    if (!detail::ValidatePinsStrictSimOnly(live.current_pins, pin_err))
        return Fail(live.current_pins.execution_backend != kTeachingArtifactBackendSimOnly ? TeachingApprovalStatus::MODE_FORBIDDEN : TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT,
                    pin_err, out_detail, inv_on_fail, out_inv);
    if (live.current_world_id != expected_world_id || live.current_world_revision != expected_world_rev)
        return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "world_id_or_revision_drift", out_detail, inv_on_fail, out_inv);
    if (VerifyTeachingExecutionPinsMatch(expected, live.current_pins, nullptr) != TeachingHashStatus::OK)
        return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "structural_pins_drift", out_detail, inv_on_fail, out_inv);
    return TeachingApprovalStatus::OK;
}
TeachingApprovalStatus CheckOptionalArtifactAndTemplate(const exec::TeachingPreviewArtifact* art, const SkillTemplateRecord* rec,
                                                        std::string_view op_id, std::string_view tpl_id, std::string_view world_id,
                                                        uint64_t world_rev, std::string_view preview_hash, std::string_view draft_sha,
                                                        std::string_view traj_sha, const TeachingExecutionPins& live_pins, std::string* out_detail) noexcept {
    try {
        if (art != nullptr) {
            if (!exec::VerifyTeachingPreviewArtifactIntegrity(*art, nullptr)) return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "preview_artifact_integrity_failed", out_detail);
            if (art->outcome != exec::TeachingPreviewOutcome::PASS) return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "preview_artifact_not_pass", out_detail);
            if (art->execution_backend != kTeachingArtifactBackendSimOnly) return Fail(TeachingApprovalStatus::MODE_FORBIDDEN, "preview_artifact_non_sim_backend", out_detail);
            if (!art->hardware_isolated || !art->is_t1_mode || art->sample_count == 0u) return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "preview_artifact_isolation_or_samples_invalid", out_detail);
            if (art->operation_id != op_id || art->world_id != world_id || art->world_revision != world_rev ||
                art->preview_hash != preview_hash || art->draft_sha256 != draft_sha || art->trajectory_digest_sha256 != traj_sha)
                return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "preview_artifact_binding_mismatch", out_detail);
            if (VerifyTeachingExecutionPinsMatch(art->pins, live_pins, nullptr) != TeachingHashStatus::OK)
                return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "preview_artifact_pins_drift", out_detail);
        }
        if (rec != nullptr) {
            if (rec->manifest.schema_version != kSkillTemplateSchemaV11 || !rec->manifest.teaching_pins.has_value() ||
                rec->manifest.teaching_pins->execution_backend != kTeachingArtifactBackendSimOnly)
                return Fail(TeachingApprovalStatus::MODE_FORBIDDEN, "non_v11_or_non_sim_template_forbidden_in_teaching_approval", out_detail);
            if (rec->status != SkillTemplateStatus::DRAFT_PROPOSAL && rec->status != SkillTemplateStatus::VERIFIED_OFFLINE)
                return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "template_record_not_in_approvable_state", out_detail);
            if (rec->saved_revision == 0ULL || rec->approved_ts_ms != 0 || !rec->manifest.template_sha256.empty())
                return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "template_record_unapproved_invariants_failed", out_detail);
            std::string canon_sf, sf_sha, canonical_v11;
            if (ComputeTeachingNativeSkillFlowHash(rec->manifest.skill_flow_json, canon_sf, sf_sha, nullptr) != TeachingHashStatus::OK ||
                canon_sf != rec->manifest.skill_flow_json || sf_sha != rec->manifest.skill_flow_canonical_sha256)
                return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "template_record_skill_flow_hash_mismatch", out_detail);
            if (rec->manifest.template_id != tpl_id || !BuildCanonicalSkillTemplateJson(rec->manifest, canonical_v11))
                return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "template_record_manifest_v11_invalid", out_detail);
            if (VerifyTeachingExecutionPinsMatch(*rec->manifest.teaching_pins, live_pins, nullptr) != TeachingHashStatus::OK)
                return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "template_record_pins_drift", out_detail);
            if (art != nullptr && sf_sha != art->native_skill_flow_sha256)
                return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "template_record_skill_flow_mismatch_artifact", out_detail);
        }
        return TeachingApprovalStatus::OK;
    } catch (...) { return Fail(TeachingApprovalStatus::INTERNAL_ERROR, "artifact_or_template_check_exception", out_detail); }
}
TeachingApprovalStatus CheckReviewOpenPreconditions(const TeachingApprovalTransaction& tx, uint64_t now_ns, bool check_challenge_budget, std::string* out_detail) noexcept {
    if (now_ns == 0ULL) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "monotonic_clock_zero", out_detail);
    const char* tx_err = nullptr;
    if (!ValidateTxStructure(tx, tx_err)) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, tx_err, out_detail);
    if (tx.state == TeachingApprovalState::EXPIRED) return Fail(TeachingApprovalStatus::EXPIRED, "transaction_already_expired", out_detail);
    if (check_challenge_budget && tx.challenge_consumed) return Fail(TeachingApprovalStatus::CHALLENGE_INVALID, "challenge_already_consumed", out_detail);
    if (tx.state != TeachingApprovalState::REVIEW_OPEN) return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "transaction_not_review_open", out_detail);
    if (tx.invalidation_reason != TeachingInvalidationReason::NONE || !tx.reject_reason_code.empty() ||
        tx.committed_at_monotonic_ns != 0ULL || !tx.audit_receipt_id.empty())
        return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "inconsistent_review_open_metadata", out_detail);
    if (check_challenge_budget && tx.failed_challenge_attempts >= kMaxFailedApprovalChallengeAttempts)
        return Fail(TeachingApprovalStatus::CHALLENGE_INVALID, "challenge_attempts_already_exceeded", out_detail);
    if (now_ns < tx.created_at_monotonic_ns) return Fail(TeachingApprovalStatus::INTERNAL_ERROR, "monotonic_clock_before_tx_creation", out_detail);
    if (now_ns >= tx.expires_at_monotonic_ns) return Fail(TeachingApprovalStatus::EXPIRED, "approval_ttl_expired", out_detail);
    return TeachingApprovalStatus::OK;
}
}  // namespace

const char* ToString(TeachingApprovalState s) noexcept {
    static constexpr const char* kN[] = {"PREVIEW_READY", "REVIEW_OPEN", "COMMITTING", "APPROVED", "REJECTED", "EXPIRED", "INVALIDATED"};
    const auto i = static_cast<std::size_t>(s); return (i < 7u) ? kN[i] : "UNKNOWN";
}
const char* ToString(TeachingHmiPrincipalKind k) noexcept {
    static constexpr const char* kN[] = {"UNSPECIFIED_OR_UNAUTHENTICATED", "HMI_PENDANT", "HMI_KUKA", "HMI_COBOT", "TEACHING_PROPOSAL_ONLY", "STUDIO_READONLY", "DIAGNOSTIC_READONLY"};
    const auto i = static_cast<std::size_t>(k); return (i < 7u) ? kN[i] : "UNKNOWN";
}
const char* ToString(TeachingApprovalStatus s) noexcept {
    static constexpr const char* kN[] = {"OK", "INVALID_ARGUMENT", "UNAUTHENTICATED_PRINCIPAL", "UNCONFIGURED_AUTH_FORBIDDEN", "MODE_FORBIDDEN",
        "ROLE_FORBIDDEN", "MASTERSHIP_REQUIRED", "BOOT_EPOCH_MISMATCH", "SAFETY_INTERLOCK_BLOCKED", "AUDIT_UNAVAILABLE", "PREVIEW_INVALID_OR_DRIFT",
        "REVISION_CAS_CONFLICT", "CHALLENGE_INVALID", "EXPIRED", "ILLEGAL_STATE_TRANSITION", "NOT_FOUND", "PERSISTENCE_FAILED", "INTERNAL_ERROR"};
    const auto i = static_cast<std::size_t>(s); return (i < 18u) ? kN[i] : "UNKNOWN";
}
const char* ToString(TeachingInvalidationReason r) noexcept {
    static constexpr const char* kN[] = {"NONE", "LEASE_EXPIRED", "LEASE_RELEASED", "LEASE_TAKEOVER", "HMI_DISCONNECTED", "ESTOP_ASSERTED",
        "SAFETY_FAULT", "MODE_CHANGED", "ROLE_CHANGED", "WORLD_OR_PIN_DRIFT", "DAEMON_RESTART", "OPERATION_CANCELLED", "CHALLENGE_ATTEMPTS_EXCEEDED", "PERSISTENCE_ERROR"};
    const auto i = static_cast<std::size_t>(r); return (i < 14u) ? kN[i] : "UNKNOWN";
}
bool IsSafeTeachingApprovalId(std::string_view id) noexcept {
    if (id.empty() || id.size() > 128u || id.front() == '.' || id.back() == '.' || IsWindowsReservedStem(id)) return false;
    for (std::size_t i = 0u; i < id.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(id[i]);
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
        if (!ok || (c == '.' && i + 1u < id.size() && id[i + 1u] == '.')) return false;
    }
    return true;
}
void WipeTeachingApprovalSecret(std::string& secret) noexcept { ipc::RoleAuthStore::WipeString(secret); }

namespace detail {
bool IsCallerPrincipalValidBasic(const TeachingApprovalLiveSnapshot& live, std::string* out_detail) noexcept {
    return CheckCallerPrincipalBasic(live, out_detail) == TeachingApprovalStatus::OK;
}
bool ComputeApprovalChallengeDigest(std::string_view approval_id, std::string_view operation_id, std::string_view operator_session_id,
                                    std::string_view challenge, std::string& out_hex) noexcept {
    try {
        if (!IsSafeTeachingApprovalId(approval_id) || !IsSafeTeachingApprovalId(operation_id) ||
            !IsSafeTeachingApprovalId(operator_session_id) || !IsValidTeachingSha256Hex64(challenge)) { out_hex.clear(); return false; }
        std::string preimage; SecretStrWiper wipe{preimage};
        preimage.reserve(128u + approval_id.size() + operation_id.size() + operator_session_id.size() + challenge.size());
        static constexpr const char kDomain[] = "teaching-approval-challenge/1.0";
        preimage.append(kDomain, sizeof(kDomain));
        AppendLenField(preimage, approval_id); AppendLenField(preimage, operation_id);
        AppendLenField(preimage, operator_session_id); AppendLenField(preimage, challenge);
        std::string digest = ComputeSha256Hex(preimage.data(), preimage.size());
        if (!IsValidTeachingSha256Hex64(digest)) { out_hex.clear(); return false; }
        out_hex = std::move(digest); return true;
    } catch (...) { out_hex.clear(); return false; }
}
bool VerifyApprovalChallengeConstantTime(std::string_view expected_digest_hex, std::string_view approval_id, std::string_view operation_id,
                                         std::string_view operator_session_id, std::string_view candidate_challenge) noexcept {
    try {
        if (!IsValidTeachingSha256Hex64(expected_digest_hex) || !IsValidTeachingSha256Hex64(candidate_challenge)) return false;
        std::string actual_hex; SecretStrWiper wipe_hex{actual_hex};
        if (!ComputeApprovalChallengeDigest(approval_id, operation_id, operator_session_id, candidate_challenge, actual_hex)) return false;
        std::array<uint8_t, 32> exp_b{}, act_b{}; Bytes32Wiper w1{exp_b}, w2{act_b};
        std::size_t exp_len = 0u, act_len = 0u;
        const std::string exp_copy(expected_digest_hex.data(), expected_digest_hex.size());
        return ipc::RoleAuthStore::HexDecode(exp_copy, exp_b.data(), exp_b.size(), exp_len) && exp_len == 32u &&
               ipc::RoleAuthStore::HexDecode(actual_hex, act_b.data(), act_b.size(), act_len) && act_len == 32u &&
               ipc::RoleAuthStore::ConstantTimeEquals32(exp_b, act_b);
    } catch (...) { return false; }
}
TeachingApprovalStatus EvaluateRejectAuthorityGuards(const TeachingApprovalTransaction& tx, const TeachingApprovalRejectRequest& req,
                                                     const TeachingApprovalLiveSnapshot& live, TeachingInvalidationReason* out_invalidation,
                                                     std::string* out_detail) noexcept {
    if (out_invalidation != nullptr) *out_invalidation = TeachingInvalidationReason::NONE;
    if (!IsSafeTeachingApprovalId(req.approval_id) || !IsSafeTeachingApprovalId(req.operation_id) || !IsSafeTeachingApprovalId(req.reason_code))
        return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "invalid_reject_request_ids_or_reason", out_detail);
    if (const auto st = CheckReviewOpenPreconditions(tx, live.now_monotonic_ns, false, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckPinnedAuthorityEpoch(tx, live, true, out_invalidation, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckCallerMatchesTx(tx, live, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckConfiguredExpertRole(live, TeachingInvalidationReason::ROLE_CHANGED, out_invalidation, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (!live.audit_available) return Fail(TeachingApprovalStatus::AUDIT_UNAVAILABLE, "audit_storage_unavailable", out_detail);
    if (req.approval_id != tx.approval_id || req.operation_id != tx.operation_id) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "reject_request_binding_mismatch", out_detail);
    detail::SetApprovalDetailNoexcept(out_detail, "OK"); return TeachingApprovalStatus::OK;
}
}  // namespace detail

TeachingApprovalStatus EvaluateTeachingApprovalBeginGuards(const TeachingApprovalBeginRequest& req, const TeachingApprovalLiveSnapshot& live, std::string* out_detail) noexcept {
    if (req.has_client_supplied_approval_identity) return Fail(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, "client_supplied_approval_identity_forbidden", out_detail);
    if (req.legacy_two_bool_freeze_attempted) return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "legacy_two_boolean_freeze_forbidden", out_detail);
    if (live.now_monotonic_ns == 0ULL) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "monotonic_clock_zero", out_detail);
    if (req.requested_ttl_ns < kMinTeachingApprovalTtlNs || req.requested_ttl_ns > kDefaultTeachingApprovalTtlNs) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "approval_ttl_out_of_bounds", out_detail);
    if (req.requested_ttl_ns > (std::numeric_limits<uint64_t>::max)() - live.now_monotonic_ns) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "approval_ttl_timestamp_overflow", out_detail);
    if (const auto st = CheckLiveSafetyInterlocks(live, true, false, nullptr, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckCallerPrincipalBasic(live, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckConfiguredExpertRole(live, TeachingInvalidationReason::NONE, nullptr, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (live.operation_mode != jobs::OperationMode::MANUAL_T1) return Fail(TeachingApprovalStatus::MODE_FORBIDDEN, "manual_t1_required", out_detail);
    if (!live.strict_mastership_policy || !live.mastership_active || live.mastership_remaining_ttl_ms == 0ULL ||
        live.mastership_remaining_ttl_ms > kMaxMastershipLeaseTtlMs || live.mastership_epoch == 0ULL ||
        !IsSafeTeachingApprovalId(live.mastership_owner_client_id) || live.mastership_owner_client_id != live.authenticated_client_id)
        return Fail(TeachingApprovalStatus::MASTERSHIP_REQUIRED, "strict_mastership_active_owner_and_bounded_ttl_required", out_detail);
    if (live.daemon_boot_epoch == 0ULL) return Fail(TeachingApprovalStatus::BOOT_EPOCH_MISMATCH, "daemon_boot_epoch_zero", out_detail);
    if (!live.audit_available) return Fail(TeachingApprovalStatus::AUDIT_UNAVAILABLE, "audit_storage_unavailable", out_detail);
    if (req.operation_state != TeachingApprovalState::PREVIEW_READY) return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "operation_must_be_preview_ready", out_detail);
    if (!req.preview_verified_pass) return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "preview_verification_not_pass", out_detail);
    if (!IsSafeTeachingApprovalId(req.operation_id) || !IsSafeTeachingApprovalId(req.template_id) || !IsSafeTeachingApprovalId(req.world_id) || req.world_revision == 0ULL || req.draft_revision == 0ULL)
        return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "invalid_begin_request_ids_or_revisions", out_detail);
    if (!IsValidTeachingSha256Hex64(req.draft_sha256) || !IsValidTeachingSha256Hex64(req.preview_hash) || !IsValidTeachingSha256Hex64(req.trajectory_digest_sha256))
        return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "invalid_preview_or_draft_or_trajectory_sha256", out_detail);
    const char* pin_err = nullptr;
    if (!detail::ValidatePinsStrictSimOnly(req.expected_pins, pin_err))
        return Fail(req.expected_pins.execution_backend != kTeachingArtifactBackendSimOnly ? TeachingApprovalStatus::MODE_FORBIDDEN : TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, pin_err, out_detail);
    if (const auto st = CheckPinsAndWorldMatch(req.expected_pins, req.world_id, req.world_revision, live, TeachingInvalidationReason::NONE, nullptr, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckOptionalArtifactAndTemplate(req.preview_artifact, req.template_record, req.operation_id, req.template_id, req.world_id, req.world_revision, req.preview_hash, req.draft_sha256, req.trajectory_digest_sha256, live.current_pins, out_detail); st != TeachingApprovalStatus::OK) return st;
    detail::SetApprovalDetailNoexcept(out_detail, "OK"); return TeachingApprovalStatus::OK;
}

TeachingApprovalStatus EvaluateTeachingApprovalCommitGuards(const TeachingApprovalTransaction& tx, const TeachingApprovalCommitRequest& req,
                                                            const TeachingApprovalLiveSnapshot& live, TeachingInvalidationReason* out_invalidation, std::string* out_detail) noexcept {
    if (out_invalidation != nullptr) *out_invalidation = TeachingInvalidationReason::NONE;
    if (const auto st = CheckReviewOpenPreconditions(tx, live.now_monotonic_ns, true, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckLiveSafetyInterlocks(live, false, true, out_invalidation, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckPinnedAuthorityEpoch(tx, live, true, out_invalidation, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckPinsAndWorldMatch(tx.pins, tx.world_id, tx.world_revision, live, TeachingInvalidationReason::WORLD_OR_PIN_DRIFT, out_invalidation, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (req.has_client_supplied_approval_identity) return Fail(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, "client_supplied_approval_identity_forbidden", out_detail);
    if (req.legacy_two_bool_freeze_attempted) return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "legacy_two_boolean_freeze_forbidden", out_detail);
    if (const auto st = CheckCallerMatchesTx(tx, live, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckConfiguredExpertRole(live, TeachingInvalidationReason::ROLE_CHANGED, out_invalidation, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (!live.payload_verified) return Fail(TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED, "payload_not_verified", out_detail);
    if (live.active_motion) return Fail(TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED, "active_motion_forbidden", out_detail);
    if (!live.audit_available) return Fail(TeachingApprovalStatus::AUDIT_UNAVAILABLE, "audit_storage_unavailable", out_detail);
    if (req.approval_id != tx.approval_id || req.operation_id != tx.operation_id) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "commit_request_transaction_binding_mismatch", out_detail);
    if (req.expected_draft_revision == 0ULL || req.expected_draft_revision != tx.draft_revision) return Fail(TeachingApprovalStatus::REVISION_CAS_CONFLICT, "draft_revision_cas_mismatch", out_detail);
    if (!IsValidTeachingSha256Hex64(req.preview_hash) || req.preview_hash != tx.preview_hash) return Fail(TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT, "preview_hash_mismatch", out_detail);
    if (const auto st = CheckOptionalArtifactAndTemplate(req.preview_artifact, req.template_record, tx.operation_id, tx.template_id, tx.world_id, tx.world_revision, tx.preview_hash, tx.draft_sha256, tx.trajectory_digest_sha256, live.current_pins, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (!detail::VerifyApprovalChallengeConstantTime(tx.challenge_digest, tx.approval_id, tx.operation_id, tx.operator_session_id, req.one_time_challenge))
        return Fail(TeachingApprovalStatus::CHALLENGE_INVALID, "one_time_challenge_invalid", out_detail);
    detail::SetApprovalDetailNoexcept(out_detail, "OK"); return TeachingApprovalStatus::OK;
}

TeachingApprovalStatus VerifyApprovedTeachingExecutionPermission(const TeachingApprovalTransaction& tx, const TeachingApprovalLiveSnapshot& live, std::string* out_detail) noexcept {
    if (live.now_monotonic_ns == 0ULL) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, "monotonic_clock_zero", out_detail);
    const char* tx_err = nullptr;
    if (!ValidateTxStructure(tx, tx_err)) return Fail(TeachingApprovalStatus::INVALID_ARGUMENT, tx_err, out_detail);
    if (tx.state != TeachingApprovalState::APPROVED || !tx.challenge_consumed || tx.committed_at_monotonic_ns == 0ULL || !IsSafeTeachingApprovalId(tx.audit_receipt_id))
        return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "transaction_not_valid_committed_approval", out_detail);
    if (tx.committed_at_monotonic_ns < tx.created_at_monotonic_ns || tx.committed_at_monotonic_ns >= tx.expires_at_monotonic_ns)
        return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "committed_timestamp_outside_approval_ttl", out_detail);
    if (tx.invalidation_reason != TeachingInvalidationReason::NONE || !tx.reject_reason_code.empty() || tx.failed_challenge_attempts >= kMaxFailedApprovalChallengeAttempts)
        return Fail(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "inconsistent_approved_transaction_metadata", out_detail);
    if (live.now_monotonic_ns < tx.committed_at_monotonic_ns) return Fail(TeachingApprovalStatus::INTERNAL_ERROR, "monotonic_clock_before_commit_timestamp", out_detail);
    if (const auto st = CheckLiveSafetyInterlocks(live, true, false, nullptr, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckPinnedAuthorityEpoch(tx, live, false, nullptr, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckCallerMatchesTx(tx, live, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (const auto st = CheckConfiguredExpertRole(live, TeachingInvalidationReason::NONE, nullptr, out_detail); st != TeachingApprovalStatus::OK) return st;
    if (!live.audit_available) return Fail(TeachingApprovalStatus::AUDIT_UNAVAILABLE, "audit_storage_unavailable", out_detail);
    if (const auto st = CheckPinsAndWorldMatch(tx.pins, tx.world_id, tx.world_revision, live, TeachingInvalidationReason::NONE, nullptr, out_detail); st != TeachingApprovalStatus::OK) return st;
    detail::SetApprovalDetailNoexcept(out_detail, "OK"); return TeachingApprovalStatus::OK;
}
}  // namespace robotcontroller::planning
