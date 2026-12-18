// Non-RT Atomic Durable Teaching Approval Journal & Crash Recovery (AI-TEACH-01-SH10, R3).
// D1-A: Hash-chained framed journal + 4-stage OS-synced commit barrier + frozen/receipt/quarantine layout.
// D2-A: Strict startup recovery (torn-tail quarantine, interior-tamper lock, lost-response reconciliation, 0 auto-replay).
// D3-A: Inherits ITeachingApprovalCommitSink (0 TeachingApprovalTransaction.hpp edits, 0 RTTI, compile-time isolated).
#pragma once
#include "robotcontroller/planning/TeachingApprovalTransaction.hpp"
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::planning {
inline constexpr const char* kTeachingJournalFrameSchemaV10 = "teaching-journal-frame/1.0";
inline constexpr const char* kTeachingApprovedRecordSchemaV10 = "teaching-approved-record/1.0";
inline constexpr const char* kTeachingApprovalReceiptSchemaV10 = "teaching-approval-receipt/1.0";
inline constexpr const char* kTeachingJournalGenesisHash64 = "0000000000000000000000000000000000000000000000000000000000000000";
inline constexpr std::size_t kMaxTeachingJournalFileBytes = 16777216u, kMaxTeachingJournalFrameBytes = 262144u, kMaxTeachingJournalFrames = 65536u;
enum class TeachingJournalStatus : uint8_t {
    OK = 0, NOT_RECOVERED = 1, INVALID_ARGUMENT = 2, IO_ERROR = 3, DISK_FULL = 4, CORRUPT_JOURNAL = 5,
    CHECKSUM_MISMATCH = 6, RECOVERY_REQUIRED = 7, CONFLICT = 8, NOT_FOUND = 9, SECRET_LEAK_BLOCKED = 10, INTERNAL_ERROR = 11
};
enum class TeachingJournalEventType : uint8_t {
    APPROVAL_BEGIN = 0, APPROVAL_COMMIT_INTENT = 1, APPROVAL_AUDIT = 2, APPROVAL_COMMITTED = 3, APPROVAL_REJECTED = 4, APPROVAL_INVALIDATED = 5, RECOVERY_QUARANTINE = 6
};
enum class TeachingJournalStage : uint8_t {
    NONE = 0, APPEND_BEGIN = 1, APPEND_COMMIT_INTENT = 2, APPEND_AUDIT = 3, WRITE_FROZEN_RECORD = 4, WRITE_APPROVAL_RECEIPT = 5,
    APPEND_COMMITTED_MARKER = 6, APPEND_REJECTED = 7, APPEND_INVALIDATED = 8, RECOVERY_ROTATE = 9, QUARANTINE_MOVE = 10
};
enum class TeachingRecoveredRecordState : uint8_t { COMMITTED = 0, INVALIDATED = 1, REJECTED = 2, QUARANTINED_INCOMPLETE = 3, QUARANTINED_CORRUPT = 4 };
const char* ToString(TeachingJournalStatus s) noexcept; const char* ToString(TeachingJournalEventType t) noexcept;
const char* ToString(TeachingJournalStage s) noexcept; const char* ToString(TeachingRecoveredRecordState s) noexcept;
class ITeachingJournalStorageOps {
public:
    virtual ~ITeachingJournalStorageOps() noexcept = default;
    virtual TeachingJournalStatus AppendAndSync(TeachingJournalStage stage, const std::filesystem::path& path, std::string_view bytes, std::string* out_detail) noexcept = 0;
    virtual TeachingJournalStatus WriteAtomicAndSync(TeachingJournalStage stage, const std::filesystem::path& target_path, std::string_view bytes, std::string* out_detail) noexcept = 0;
    virtual TeachingJournalStatus ReadRegularFile(const std::filesystem::path& path, std::size_t max_bytes, std::string& out_bytes, std::string* out_detail) noexcept = 0;
    virtual TeachingJournalStatus MoveToQuarantine(const std::filesystem::path& src_path, const std::filesystem::path& dst_path, std::string* out_detail) noexcept = 0;
};
struct TeachingRecoveredApprovalRecord {
    std::string approval_id, operation_id, template_id, world_id, owner_client_id, operator_session_id;
    std::string draft_sha256, preview_hash, trajectory_digest_sha256, audit_receipt_id, frozen_record_sha256, receipt_sha256;
    TeachingExecutionPins pins{};
    uint64_t world_revision = 0ULL, draft_revision = 0ULL, mastership_epoch = 0ULL, daemon_boot_epoch = 0ULL;
    uint64_t intent_seq = 0ULL, audit_seq = 0ULL, committed_seq = 0ULL, committed_at_monotonic_ns = 0ULL;
    TeachingRecoveredRecordState state = TeachingRecoveredRecordState::QUARANTINED_CORRUPT;
    TeachingInvalidationReason invalidation_reason = TeachingInvalidationReason::NONE;
    std::string reject_reason_code, quarantine_reason;
    bool auto_replay_authorized = false, live_permission_valid = false;
};
struct TeachingJournalRecoveryReport {
    TeachingJournalStatus status = TeachingJournalStatus::NOT_RECOVERED;
    bool recovery_required = true, journal_corrupt = false, had_torn_tail = false, auto_replay_authorized = false;
    uint64_t last_valid_seq = 0ULL; std::string last_valid_frame_sha256;
    std::size_t valid_frames_count = 0u, committed_count = 0u, invalidated_count = 0u, rejected_count = 0u, quarantined_count = 0u, orphan_files_quarantined = 0u;
    std::vector<std::string> quarantined_approval_ids, quarantined_operation_ids;
    std::string detail;
};
class TeachingTransactionJournal final : public ITeachingApprovalCommitSink {
public:
    explicit TeachingTransactionJournal(std::filesystem::path journal_dir, ITeachingJournalStorageOps* storage_ops = nullptr);
    ~TeachingTransactionJournal() noexcept override;
    TeachingTransactionJournal(const TeachingTransactionJournal&) = delete; TeachingTransactionJournal& operator=(const TeachingTransactionJournal&) = delete;
    TeachingTransactionJournal(TeachingTransactionJournal&&) = delete; TeachingTransactionJournal& operator=(TeachingTransactionJournal&&) = delete;
    TeachingJournalStatus Recover(uint64_t current_boot_epoch, TeachingJournalRecoveryReport& out_report, std::string* out_detail = nullptr) noexcept;
    bool IsReadyForMutation() const noexcept; bool IsRecoveryRequired() const noexcept; bool IsJournalCorrupt() const noexcept;
    TeachingJournalRecoveryReport LastRecoveryReport() const;
    TeachingApprovalStatus PersistCommittedApproval(const TeachingApprovalTransaction& committing_tx, std::string& out_audit_receipt_id, std::string* out_detail = nullptr) noexcept override;
    TeachingApprovalStatus PersistCommittedApprovalWithTemplate(const TeachingApprovalTransaction& committing_tx, const SkillTemplateRecord* optional_template, std::string& out_audit_receipt_id, std::string* out_detail = nullptr) noexcept;
    TeachingJournalStatus RecordBegin(const TeachingApprovalTransaction& tx, std::string* out_detail = nullptr) noexcept;
    TeachingJournalStatus RecordReject(const TeachingApprovalTransaction& tx, std::string* out_detail = nullptr) noexcept;
    TeachingJournalStatus RecordInvalidation(const TeachingApprovalTransaction& tx, uint64_t now_monotonic_ns, std::string* out_detail = nullptr) noexcept;
    TeachingJournalStatus FindCommittedReceiptByApprovalId(std::string_view approval_id, TeachingRecoveredApprovalRecord& out_record) const noexcept;
    TeachingJournalStatus FindLatestRecordByOperationId(std::string_view operation_id, TeachingRecoveredApprovalRecord& out_record) const noexcept;
    TeachingJournalStatus ReadVerifiedFrozenRecord(std::string_view approval_id, std::string& out_json, std::string* out_detail = nullptr) const noexcept;
    TeachingJournalStatus ReadVerifiedReceipt(std::string_view approval_id, std::string& out_json, std::string* out_detail = nullptr) const noexcept;
    std::vector<TeachingRecoveredApprovalRecord> ListRecords() const;
    static ITeachingJournalStorageOps& DefaultOsStorageOps() noexcept;
private:
    struct Impl; std::unique_ptr<Impl> impl_;
};
}  // namespace robotcontroller::planning
