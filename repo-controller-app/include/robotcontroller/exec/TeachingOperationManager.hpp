// Non-RT 16-State Teaching Operation Lifecycle & Hardware-Isolated Coordinator (AI-TEACH-01-CF08, R3).
// D1-A: Clean boundaries with CF08B/CF08C/SH11 + real CF04/CF06/CF07B/SH09/SH10 integration (<100L, 0 hardware).
// D2-A: §1.b.3 principal separation, session ownership, zero-secret GetState & filtered LLM diagnostic projection.
// D3-A: Unlocked external calls (0 deadlock), cancel ack + terminal invariants, 16-state E-stop precedence.
#pragma once
#include "robotcontroller/exec/TeachingPreviewWorker.hpp"
#include "robotcontroller/planning/TeachingApprovalTransaction.hpp"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::planning { class TeachingApprovalTransactionManager; class TeachingTransactionJournal; struct SkillTemplateRecord; struct TeachingSkillCatalog; struct TeachingWorldSnapshot; }
namespace robotcontroller::exec {
struct LoweredTeachingProgram; struct TeachingPreviewContext; struct TeachingPoseObservation; struct TeachingPoseReverificationArtifact; class TeachingIdempotencyStore;
inline constexpr const char* kTeachingOperationSchemaV10 = "teaching-operation-state/1.0";
inline constexpr uint32_t kMinTeachingPreviewPollAfterMs = 50u, kDefaultTeachingPreviewPollAfterMs = 200u, kMaxTeachingPreviewPollAfterMs = 1000u;
inline constexpr std::size_t kMaxRetainedTeachingOperations = 64u, kMaxTeachingOperationSemanticBytes = 65536u;
enum class TeachingOperationState : uint8_t {
    CREATED = 0, VALIDATED = 1, PREVIEWING = 2, VERIFICATION_FAILED = 3, PREVIEW_READY = 4, REVIEW_OPEN = 5, REJECTED = 6,
    APPROVED_SIM = 7, REPLAYING = 8, COMPLETED = 9, CANCELLING = 10, CANCELLED = 11, INVALIDATED = 12, EXPIRED = 13, RECOVERY_REQUIRED = 14, FAULTED = 15
};
enum class TeachingOperationAction : uint8_t {
    CREATE = 0, VALIDATE = 1, PREVIEW = 2, BEGIN_APPROVAL = 3, COMMIT_APPROVAL = 4, REJECT_APPROVAL = 5, START_SIMULATION = 6, GET_STATE = 7, CANCEL = 8
};
enum class TeachingOperationStatus : uint8_t {
    OK = 0, ACCEPTED = 1, INVALID_ARGUMENT = 2, UNAUTHENTICATED_PRINCIPAL = 3, AUTHORITY_DENIED = 4, OPERATION_NOT_ACCESSIBLE = 5,
    NOT_FOUND = 6, INVALID_OPERATION_STATE = 7, VALIDATION_FAILED = 8, WORLD_OR_CATALOG_DRIFT = 9, PREVIEW_BUSY = 10,
    APPROVAL_FAILED = 11, SAFETY_INTERLOCK_BLOCKED = 12, RECOVERY_REQUIRED = 13, REPLAY_REJECTED = 14, CAPACITY_EXCEEDED = 15, INTERNAL_ERROR = 16, IDEMPOTENCY_CONFLICT = 17
};
enum class TeachingOperationResultKind : uint8_t { NONE = 0, PASS = 1, REJECTED = 2, ERROR = 3 };
const char* ToString(TeachingOperationState s) noexcept; const char* ToString(TeachingOperationAction a) noexcept;
const char* ToString(TeachingOperationStatus s) noexcept; const char* ToString(TeachingOperationResultKind r) noexcept;
bool IsTerminalTeachingOperationState(TeachingOperationState s) noexcept; bool IsActiveTeachingOperationState(TeachingOperationState s) noexcept;
bool IsMachineHmiPrincipal(planning::TeachingHmiPrincipalKind principal) noexcept;
bool IsValidTeachingOperationTransition(TeachingOperationState from, TeachingOperationState to) noexcept;
bool CanPrincipalPerformTeachingAction(planning::TeachingHmiPrincipalKind principal, TeachingOperationAction action, TeachingOperationState state, bool is_session_owner) noexcept;
struct TeachingOperationCaller { bool authenticated = false; planning::TeachingHmiPrincipalKind principal = planning::TeachingHmiPrincipalKind::UNSPECIFIED_OR_UNAUTHENTICATED; std::string client_id, session_id; };
class ITeachingReplayBackend {
public:
    virtual ~ITeachingReplayBackend() noexcept = default;
    virtual TeachingOperationStatus StartVerifiedReplay(std::string_view operation_id, const TeachingPreviewArtifactHandle& artifact, const planning::TeachingApprovalTransaction& approval, std::string* out_detail) noexcept = 0;
    virtual TeachingOperationStatus RequestStopReplay(std::string_view operation_id, std::string* out_detail) noexcept = 0;
    virtual TeachingOperationStatus AuthorizePoseReverifiedReplay(std::string_view, const TeachingPoseReverificationArtifact*, const planning::TeachingApprovalTransaction*, std::string* = nullptr) noexcept { return TeachingOperationStatus::OK; }
};
struct TeachingOperationStateView {
    std::string schema_version = kTeachingOperationSchemaV10, operation_id, request_id, idempotency_key, skill_version = "1.0", world_id, catalog_id, execution_backend = planning::kTeachingArtifactBackendSimOnly;
    uint64_t world_revision = 0ULL, catalog_revision = 0ULL, draft_revision = 0ULL, authority_epoch = 0ULL;
    std::string draft_sha256, preview_hash, approval_id, audit_receipt_id, fault_code;
    TeachingOperationState execution_state = TeachingOperationState::FAULTED; TeachingOperationResultKind result = TeachingOperationResultKind::NONE;
    bool recovery_required = false, cancel_acknowledged = false, terminal = false, auto_replay_authorized = false, restricted_ir_valid = false;
    std::size_t semantic_node_count = 0u, seam_group_count = 0u;
};
struct TeachingOperationCreateRequest { std::string request_id, idempotency_key, raw_semantic_flow_json, client_supplied_operation_id; std::shared_ptr<const planning::TeachingWorldSnapshot> world; std::shared_ptr<const planning::TeachingSkillCatalog> catalog; uint64_t now_monotonic_ns = 0ULL; };
struct TeachingOperationValidateRequest { std::string operation_id, request_id, idempotency_key, program_id = "teach_sim_program", module_name = "TEACH_SIM"; std::shared_ptr<const TeachingPreviewContext> context; };
struct TeachingOperationPreviewRequest {
    std::string operation_id, request_id, idempotency_key; std::shared_ptr<const TeachingPreviewContext> context;
    bool has_calibration = false, has_expected_pins = false, allow_repairable = false; planning::TeachingCalibrationHashInput calibration{}; planning::TeachingExecutionPins expected_pins{};
    std::shared_ptr<const robotcore::safety::ToolPayloadPod> optional_payload; std::shared_ptr<const robotcore::safety::RatedPayloadEnvelopePod> optional_rated_envelope; uint32_t poll_after_ms = kDefaultTeachingPreviewPollAfterMs;
};
struct TeachingOperationPreviewAccepted { std::string operation_id, draft_sha256; TeachingOperationState execution_state = TeachingOperationState::PREVIEWING; bool accepted = false; uint32_t poll_after_ms = kDefaultTeachingPreviewPollAfterMs; };
struct TeachingOperationBeginApprovalRequest { std::string operation_id, request_id, idempotency_key, template_id, expected_preview_hash; uint64_t expected_draft_revision = 0ULL, requested_ttl_ns = planning::kDefaultTeachingApprovalTtlNs; bool has_client_supplied_approval_identity = false, legacy_two_bool_freeze_attempted = false; const planning::SkillTemplateRecord* template_record = nullptr; };
struct TeachingOperationCommitApprovalRequest { std::string operation_id, request_id, idempotency_key, approval_id, preview_hash, one_time_challenge; uint64_t expected_draft_revision = 0ULL; bool has_client_supplied_approval_identity = false, legacy_two_bool_freeze_attempted = false; const planning::SkillTemplateRecord* template_record = nullptr; };
struct TeachingOperationRejectApprovalRequest { std::string operation_id, request_id, idempotency_key, approval_id, reason_code; };
struct TeachingOperationStartRequest { std::string operation_id, request_id, idempotency_key, approval_id, expected_preview_hash; };
struct TeachingOperationCancelRequest { std::string operation_id, request_id, idempotency_key, reason_code; uint64_t now_monotonic_ns = 0ULL; };
struct TeachingOperationCancelResult { std::string operation_id; TeachingOperationState execution_state = TeachingOperationState::FAULTED; bool cancel_acknowledged = false, terminal = false; };
class TeachingOperationManager {
public:
    TeachingOperationManager(TeachingPreviewWorker* preview_worker, planning::TeachingApprovalTransactionManager* approval_manager, planning::TeachingTransactionJournal* journal = nullptr, ITeachingReplayBackend* replay_backend = nullptr, TeachingIdempotencyStore* idempotency_store = nullptr);
    ~TeachingOperationManager() noexcept;
    TeachingOperationManager(const TeachingOperationManager&) = delete; TeachingOperationManager& operator=(const TeachingOperationManager&) = delete;
    TeachingOperationManager(TeachingOperationManager&&) = delete; TeachingOperationManager& operator=(TeachingOperationManager&&) = delete;
    TeachingOperationStatus CreateOperation(const TeachingOperationCaller& caller, const TeachingOperationCreateRequest& req, TeachingOperationStateView& out_state, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus ValidateOperation(const TeachingOperationCaller& caller, const TeachingOperationValidateRequest& req, TeachingOperationStateView& out_state, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus PreviewOperation(const TeachingOperationCaller& caller, const TeachingOperationPreviewRequest& req, TeachingOperationPreviewAccepted& out_accepted, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus BeginApproval(const TeachingOperationCaller& caller, const TeachingOperationBeginApprovalRequest& req, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalBeginResult& out_begin, TeachingOperationStateView* out_state = nullptr, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus CommitApproval(const TeachingOperationCaller& caller, const TeachingOperationCommitApprovalRequest& req, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransaction& out_approved, TeachingOperationStateView* out_state = nullptr, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus RejectApproval(const TeachingOperationCaller& caller, const TeachingOperationRejectApprovalRequest& req, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransaction& out_rejected, TeachingOperationStateView* out_state = nullptr, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus StartSimulation(const TeachingOperationCaller& caller, const TeachingOperationStartRequest& req, const planning::TeachingApprovalLiveSnapshot& live, TeachingOperationStateView& out_state, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus ReverifyApprovedPose(const TeachingOperationCaller& caller, std::string_view operation_id, const TeachingPoseObservation& observation, const planning::TeachingApprovalLiveSnapshot& live, TeachingPoseReverificationArtifact& out_reverified, TeachingOperationStateView* out_state = nullptr, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus GetOperationState(const TeachingOperationCaller& caller, std::string_view operation_id, TeachingOperationStateView& out_state, std::string* out_detail = nullptr) const noexcept;
    TeachingOperationStatus GetDiagnosticProjection(const TeachingOperationCaller& caller, std::string_view operation_id, std::string& out_diagnostic_json, std::string* out_detail = nullptr) const noexcept;
    TeachingOperationStatus GetPreviewArtifact(const TeachingOperationCaller& caller, std::string_view operation_id, TeachingPreviewArtifactHandle& out_artifact, std::string* out_detail = nullptr) const noexcept;
    TeachingOperationStatus CancelOperation(const TeachingOperationCaller& caller, const TeachingOperationCancelRequest& req, TeachingOperationCancelResult& out_result, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus CompleteReplay(std::string_view operation_id, bool succeeded, std::string_view fault_code = {}, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus AcknowledgeReplayStopped(std::string_view operation_id, std::string* out_detail = nullptr) noexcept;
    std::size_t OnSafetyInterlock(planning::TeachingInvalidationReason reason, uint64_t now_monotonic_ns, std::string_view fault_code = {}) noexcept;
    std::size_t OnAuthorityInterlock(planning::TeachingInvalidationReason reason, uint64_t now_monotonic_ns, uint64_t invalidated_epoch = 0ULL, std::string_view fault_code = {}) noexcept;
    std::size_t OnTeachingSessionDisconnected(std::string_view teaching_session_id, uint64_t now_monotonic_ns, std::string_view reason_code = {}, bool cancel_unreviewed_preview_ready = false) noexcept;
    void SetSafetyGateBlocked(bool blocked, planning::TeachingInvalidationReason active_reason = planning::TeachingInvalidationReason::NONE, bool hmi_authority_blocked = false) noexcept;
    std::size_t ExpireStale(uint64_t now_monotonic_ns) noexcept;
    TeachingOperationStatus ReconcileWithJournal(uint64_t current_boot_epoch, std::string* out_detail = nullptr) noexcept;
    bool IsRecoveryRequired() const noexcept;
private:
    struct Impl; std::shared_ptr<Impl> impl_;
};
}  // namespace robotcontroller::exec
