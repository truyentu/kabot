// Non-RT Bounded & Durable Teaching Operation Idempotency Store (AI-TEACH-01-CF08B, R3).
// D1-A: Compile-time hardware-isolated (<100L, 0 friend/windows/nlohmann/motion/weld/IPC headers).
// D2-A: (principal, client_id, session_id, action, idempotency_key) dedup, canonical business digest, 0 secret replay.
// D3-A: Dual in-memory & hash-chained OS-synced durable recovery, quarantine incomplete/torn tail, 0 AB-BA deadlock.
#pragma once
#include "robotcontroller/exec/TeachingOperationManager.hpp"
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::planning { class ITeachingJournalStorageOps; }
namespace robotcontroller::exec {
inline constexpr const char* kTeachingIdempotencyFrameSchemaV10 = "teaching-idempotency-frame/1.0";
inline constexpr const char* kTeachingIdempotencyGenesisHash64 = "0000000000000000000000000000000000000000000000000000000000000000";
inline constexpr std::size_t kMaxRetainedTeachingIdempotencyEntries = 4096u;
inline constexpr std::size_t kMaxTeachingIdempotencyFileBytes = 16777216u, kMaxTeachingIdempotencyFrameBytes = 16384u, kMaxTeachingIdempotencyFrames = 65536u;
enum class TeachingIdempotencyStatus : uint8_t {
    OK = 0, ACQUIRED = 1, REPLAY_COMMITTED = 2, IN_PROGRESS = 3, CONFLICT = 4, NOT_RECOVERED = 5, RECOVERY_REQUIRED = 6,
    CORRUPT_JOURNAL = 7, SECRET_LEAK_BLOCKED = 8, CAPACITY_EXCEEDED = 9, IO_ERROR = 10, INVALID_ARGUMENT = 11, INTERNAL_ERROR = 12, NOT_FOUND = 13
};
enum class TeachingIdempotencyEntryState : uint8_t { IN_PROGRESS = 0, COMMITTED = 1, RECOVERED_COMMITTED = 2, RECOVERED_INCOMPLETE = 3 };
const char* ToString(TeachingIdempotencyStatus s) noexcept;
const char* ToString(TeachingIdempotencyEntryState s) noexcept;
struct TeachingIdempotencyKey {
    planning::TeachingHmiPrincipalKind principal = planning::TeachingHmiPrincipalKind::UNSPECIFIED_OR_UNAUTHENTICATED;
    std::string client_id, session_id;
    TeachingOperationAction action = TeachingOperationAction::CREATE;
    std::string idempotency_key;
};
struct TeachingIdempotencyCachedResult {
    TeachingOperationStatus status = TeachingOperationStatus::INTERNAL_ERROR;
    TeachingOperationState execution_state = TeachingOperationState::FAULTED;
    TeachingOperationResultKind result_kind = TeachingOperationResultKind::NONE;
    std::string operation_id, world_id, catalog_id, draft_sha256, preview_hash, approval_id, audit_receipt_id, fault_code, detail;
    uint64_t world_revision = 0ULL, catalog_revision = 0ULL, draft_revision = 0ULL, authority_epoch = 0ULL, daemon_boot_epoch = 0ULL;
    uint32_t poll_after_ms = kDefaultTeachingPreviewPollAfterMs;
    bool cancel_acknowledged = false, terminal = false, auto_replay_authorized = false, restricted_ir_valid = false;
    std::size_t semantic_node_count = 0u, seam_group_count = 0u;
};
struct TeachingIdempotencyRecord {
    TeachingIdempotencyKey key{};
    std::string request_digest_sha256;
    TeachingIdempotencyEntryState state = TeachingIdempotencyEntryState::RECOVERED_INCOMPLETE;
    uint64_t boot_epoch = 0ULL, begin_seq = 0ULL, commit_seq = 0ULL;
    TeachingIdempotencyCachedResult cached{};
};
struct TeachingIdempotencyRecoveryReport {
    TeachingIdempotencyStatus status = TeachingIdempotencyStatus::NOT_RECOVERED;
    bool recovery_required = true, journal_corrupt = false, had_torn_tail = false, auto_replay_authorized = false;
    uint64_t last_valid_seq = 0ULL;
    std::string last_valid_frame_sha256;
    std::size_t valid_frames_count = 0u, recovered_committed_count = 0u, recovered_incomplete_count = 0u, conflict_audit_count = 0u;
    std::string detail;
};
struct TeachingIdempotencyStats {
    std::size_t total_entries = 0u, in_progress_count = 0u, committed_count = 0u, incomplete_count = 0u;
    uint64_t acquired_count = 0ULL, replay_hit_count = 0ULL, in_progress_hit_count = 0ULL, conflict_count = 0ULL, aborted_count = 0ULL, evicted_count = 0ULL;
};
class TeachingIdempotencyStore {
public:
    explicit TeachingIdempotencyStore(std::filesystem::path store_dir = {}, planning::ITeachingJournalStorageOps* storage_ops = nullptr, std::size_t max_entries = kMaxRetainedTeachingIdempotencyEntries);
    ~TeachingIdempotencyStore() noexcept;
    TeachingIdempotencyStore(const TeachingIdempotencyStore&) = delete; TeachingIdempotencyStore& operator=(const TeachingIdempotencyStore&) = delete;
    TeachingIdempotencyStore(TeachingIdempotencyStore&&) = delete; TeachingIdempotencyStore& operator=(TeachingIdempotencyStore&&) = delete;
    TeachingIdempotencyStatus Recover(uint64_t current_boot_epoch, TeachingIdempotencyRecoveryReport& out_report, std::string* out_detail = nullptr) noexcept;
    bool IsDurable() const noexcept;
    bool IsReadyForMutation() const noexcept;
    bool IsRecoveryRequired() const noexcept;
    bool IsJournalCorrupt() const noexcept;
    TeachingIdempotencyStatus Reserve(const TeachingIdempotencyKey& key, std::string_view request_digest_sha256, std::string_view optional_operation_id, TeachingIdempotencyRecord& out_existing, uint64_t& out_token, std::string* out_detail = nullptr) noexcept;
    TeachingIdempotencyStatus Complete(uint64_t token, const TeachingIdempotencyCachedResult& result, std::string* out_detail = nullptr) noexcept;
    void AbortWithoutSideEffect(uint64_t token) noexcept;
    TeachingIdempotencyStatus Lookup(const TeachingIdempotencyKey& key, TeachingIdempotencyRecord& out_record) const noexcept;
    TeachingIdempotencyStats GetStats() const noexcept;
    TeachingIdempotencyRecoveryReport LastRecoveryReport() const;
    std::vector<TeachingIdempotencyRecord> ListRecords() const;
private:
    struct Impl; std::unique_ptr<Impl> impl_;
};
}  // namespace robotcontroller::exec
