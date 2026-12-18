// Non-RT Server-Side Teaching Approval Transaction & §4.9.1 Guards (AI-TEACH-01-SH09, R3).
// D1-A: Compile-time hardware-isolated (<100L, 0 runner/weld/IPC/JSON/Windows/friend).
// D2-A: 256-bit CSPRNG one-time challenge (domain-separated SHA-256, constant-time verify, TTL<=120s).
// D3-A: Mutex-protected CAS + ITeachingApprovalCommitSink hook for SH10 atomic journal.
#pragma once
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include "robotcontroller/jobs/OperationModePolicy.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::exec { struct TeachingPreviewArtifact; }
namespace robotcontroller::planning {
struct SkillTemplateRecord;
inline constexpr const char* kTeachingApprovalSchemaV10 = "teaching-approval-transaction/1.0";
inline constexpr uint64_t kMinTeachingApprovalTtlNs = 1000000000ULL, kDefaultTeachingApprovalTtlNs = 120000000000ULL, kMaxMastershipLeaseTtlMs = 10000ULL;
inline constexpr uint32_t kMaxFailedApprovalChallengeAttempts = 3u;
inline constexpr std::size_t kMaxActiveTeachingApprovals = 64u, kMaxRetainedTeachingApprovals = 256u;
enum class TeachingApprovalState : uint8_t { PREVIEW_READY = 0, REVIEW_OPEN = 1, COMMITTING = 2, APPROVED = 3, REJECTED = 4, EXPIRED = 5, INVALIDATED = 6 };
enum class TeachingHmiPrincipalKind : uint8_t {
    UNSPECIFIED_OR_UNAUTHENTICATED = 0, HMI_PENDANT = 1, HMI_KUKA = 2, HMI_COBOT = 3, TEACHING_PROPOSAL_ONLY = 4, STUDIO_READONLY = 5, DIAGNOSTIC_READONLY = 6
};
enum class TeachingApprovalStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, UNAUTHENTICATED_PRINCIPAL = 2, UNCONFIGURED_AUTH_FORBIDDEN = 3, MODE_FORBIDDEN = 4, ROLE_FORBIDDEN = 5,
    MASTERSHIP_REQUIRED = 6, BOOT_EPOCH_MISMATCH = 7, SAFETY_INTERLOCK_BLOCKED = 8, AUDIT_UNAVAILABLE = 9, PREVIEW_INVALID_OR_DRIFT = 10,
    REVISION_CAS_CONFLICT = 11, CHALLENGE_INVALID = 12, EXPIRED = 13, ILLEGAL_STATE_TRANSITION = 14, NOT_FOUND = 15, PERSISTENCE_FAILED = 16, INTERNAL_ERROR = 17
};
enum class TeachingInvalidationReason : uint8_t {
    NONE = 0, LEASE_EXPIRED = 1, LEASE_RELEASED = 2, LEASE_TAKEOVER = 3, HMI_DISCONNECTED = 4, ESTOP_ASSERTED = 5, SAFETY_FAULT = 6,
    MODE_CHANGED = 7, ROLE_CHANGED = 8, WORLD_OR_PIN_DRIFT = 9, DAEMON_RESTART = 10, OPERATION_CANCELLED = 11, CHALLENGE_ATTEMPTS_EXCEEDED = 12, PERSISTENCE_ERROR = 13
};
const char* ToString(TeachingApprovalState s) noexcept; const char* ToString(TeachingHmiPrincipalKind k) noexcept;
const char* ToString(TeachingApprovalStatus s) noexcept; const char* ToString(TeachingInvalidationReason r) noexcept;
struct TeachingApprovalTransaction {
    std::string approval_id, operation_id, template_id, draft_sha256, preview_hash, scene_geometry_hash, recipe_content_hash, trajectory_digest_sha256, world_id;
    uint64_t world_revision = 0ULL, draft_revision = 0ULL, mastership_epoch = 0ULL, daemon_boot_epoch = 0ULL;
    uint64_t created_at_monotonic_ns = 0ULL, expires_at_monotonic_ns = 0ULL, committed_at_monotonic_ns = 0ULL;
    std::string operator_session_id, owner_client_id, challenge_digest; TeachingExecutionPins pins{};
    TeachingApprovalState state = TeachingApprovalState::INVALIDATED; bool challenge_consumed = false; uint32_t failed_challenge_attempts = 0u;
    TeachingInvalidationReason invalidation_reason = TeachingInvalidationReason::NONE; std::string reject_reason_code, audit_receipt_id;
};
struct TeachingApprovalLiveSnapshot {
    bool hmi_session_authenticated = false; TeachingHmiPrincipalKind principal_kind = TeachingHmiPrincipalKind::UNSPECIFIED_OR_UNAUTHENTICATED;
    std::string authenticated_client_id, operator_session_id;
    bool has_verified_role = false; ipc::AuthRole user_role = ipc::AuthRole::ADMIN; ipc::RoleAuthSource role_auth_source = ipc::RoleAuthSource::NONE;
    jobs::OperationMode operation_mode = jobs::OperationMode::AUTO;
    bool strict_mastership_policy = false, mastership_active = false; std::string mastership_owner_client_id;
    uint64_t mastership_epoch = 0ULL, mastership_remaining_ttl_ms = 0ULL, daemon_boot_epoch = 0ULL;
    std::string current_world_id; uint64_t current_world_revision = 0ULL; TeachingExecutionPins current_pins{};
    bool payload_verified = false, safety_fault_active = true, estop_active = true, active_motion = true, live_arc_active = true, audit_available = false;
    uint64_t now_monotonic_ns = 0ULL;
};
struct TeachingApprovalBeginRequest {
    std::string operation_id, template_id, draft_sha256, preview_hash, trajectory_digest_sha256, world_id;
    uint64_t world_revision = 0ULL, draft_revision = 0ULL, requested_ttl_ns = kDefaultTeachingApprovalTtlNs;
    TeachingExecutionPins expected_pins{}; TeachingApprovalState operation_state = TeachingApprovalState::INVALIDATED;
    bool preview_verified_pass = false, has_client_supplied_approval_identity = false, legacy_two_bool_freeze_attempted = false;
    const exec::TeachingPreviewArtifact* preview_artifact = nullptr; const SkillTemplateRecord* template_record = nullptr;
};
struct TeachingApprovalBeginResult { TeachingApprovalTransaction transaction{}; std::string one_time_challenge; };
struct TeachingApprovalCommitRequest {
    std::string approval_id, operation_id, preview_hash, one_time_challenge; uint64_t expected_draft_revision = 0ULL;
    bool has_client_supplied_approval_identity = false, legacy_two_bool_freeze_attempted = false;
    const exec::TeachingPreviewArtifact* preview_artifact = nullptr; const SkillTemplateRecord* template_record = nullptr;
};
struct TeachingApprovalRejectRequest { std::string approval_id, operation_id, reason_code; };
class ITeachingApprovalCommitSink {
public:
    virtual ~ITeachingApprovalCommitSink() noexcept = default;
    virtual TeachingApprovalStatus PersistCommittedApproval(const TeachingApprovalTransaction& committing_tx, std::string& out_audit_receipt_id, std::string* out_detail) noexcept = 0;
};
bool IsSafeTeachingApprovalId(std::string_view id) noexcept; void WipeTeachingApprovalSecret(std::string& secret) noexcept;
TeachingApprovalStatus EvaluateTeachingApprovalBeginGuards(const TeachingApprovalBeginRequest& req, const TeachingApprovalLiveSnapshot& live, std::string* out_detail = nullptr) noexcept;
TeachingApprovalStatus EvaluateTeachingApprovalCommitGuards(const TeachingApprovalTransaction& tx, const TeachingApprovalCommitRequest& req, const TeachingApprovalLiveSnapshot& live, TeachingInvalidationReason* out_invalidation = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingApprovalStatus VerifyApprovedTeachingExecutionPermission(const TeachingApprovalTransaction& tx, const TeachingApprovalLiveSnapshot& live, std::string* out_detail = nullptr) noexcept;
class TeachingApprovalTransactionManager {
public:
    explicit TeachingApprovalTransactionManager(ITeachingApprovalCommitSink* commit_sink = nullptr); ~TeachingApprovalTransactionManager() noexcept;
    TeachingApprovalTransactionManager(const TeachingApprovalTransactionManager&) = delete; TeachingApprovalTransactionManager& operator=(const TeachingApprovalTransactionManager&) = delete;
    TeachingApprovalTransactionManager(TeachingApprovalTransactionManager&&) = delete; TeachingApprovalTransactionManager& operator=(TeachingApprovalTransactionManager&&) = delete;
    TeachingApprovalStatus BeginApproval(const TeachingApprovalBeginRequest& req, const TeachingApprovalLiveSnapshot& live, TeachingApprovalBeginResult& out_result, std::string* out_detail = nullptr) noexcept;
    TeachingApprovalStatus CommitApproval(const TeachingApprovalCommitRequest& req, const TeachingApprovalLiveSnapshot& live, TeachingApprovalTransaction& out_approved, std::string* out_detail = nullptr) noexcept;
    TeachingApprovalStatus RejectApproval(const TeachingApprovalRejectRequest& req, const TeachingApprovalLiveSnapshot& live, TeachingApprovalTransaction& out_rejected, std::string* out_detail = nullptr) noexcept;
    std::size_t ExpireStale(uint64_t now_monotonic_ns) noexcept;
    std::size_t InvalidateActiveForOperation(std::string_view operation_id, TeachingInvalidationReason reason, uint64_t now_monotonic_ns, bool include_approved = true) noexcept;
    std::size_t InvalidateAllActive(TeachingInvalidationReason reason, uint64_t now_monotonic_ns, bool include_approved = true) noexcept;
    TeachingApprovalStatus GetTransaction(std::string_view approval_id, TeachingApprovalTransaction& out_tx) const noexcept;
    TeachingApprovalStatus FindLatestForOperation(std::string_view operation_id, TeachingApprovalTransaction& out_tx) const noexcept;
    std::vector<TeachingApprovalTransaction> ListTransactions() const;
private:
    struct Impl; std::unique_ptr<Impl> impl_;
};
}  // namespace robotcontroller::planning
