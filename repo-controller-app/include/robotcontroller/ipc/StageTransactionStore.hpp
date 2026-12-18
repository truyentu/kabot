// Non-RT G-06 Two-Phase Atomic Stage-and-Swap 4-CAS Store, Durable Hash-Chained Receipt Journal & Tombstones (R3B-W2).
#pragma once
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <nlohmann/json.hpp>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

namespace robotcontroller::ipc {

enum class StageStoreStatus : uint8_t {
    OK = 0, NOT_RECOVERED = 1, INVALID_PAYLOAD = 2, STALE_CELL_BINDING = 3, REQUEST_ID_CONFLICT = 4,
    IN_PROGRESS = 5, PREPARED_STAGE_NOT_FOUND = 6, PREPARED_STAGE_EXPIRED = 7, PREPARED_STAGE_DIGEST_MISMATCH = 8,
    ARTIFACT_VERIFICATION_FAILED = 9, BUSY = 10, MASTERSHIP_HELD = 11, CROSS_OLP_CONFLICT = 12,
    START_CANCELLED = 13, IO_ERROR = 14, CORRUPT_JOURNAL = 15, NOT_FOUND = 16
};
const char* ToString(StageStoreStatus status) noexcept;

struct CellBindingTokens {
    std::string controller_boot_id, cell_id = "cell_default", cell_digest, binding_key_sha256, cell_context_sha256;
    std::string robot_instance_id = "robot_0", active_model_id, robot_model_digest, robot_package_digest;
    std::string motion_group_id = "arm_6r", active_tcp_id = "welding_torch", tool_catalog_sha256, calibration_digest;
    std::string runner_state = "IDLE", mastership_client_kind;
    uint64_t telemetry_epoch = 1ULL, robot_config_revision = 0ULL, cell_revision = 1ULL;
    uint64_t tool_catalog_revision = 0ULL, calibration_revision = 0ULL, frame_revision = 0ULL;
    uint64_t setup_revision = 1ULL, maintenance_revision = 0ULL;
    bool mastership_active = false;
};

struct StagePrepareOutput { std::string prepared_stage_id, prepared_stage_digest; nlohmann::json response_payload = nlohmann::json::object(); };
struct StageCommitMaterial {
    adapters::ConvertedWeldJob converted_job{}; jobs::PreparedJobArtifact prepared_job{};
    welding::WeldRecipe recipe{}; welding::WeaveConfig weave{}; std::string raw_weld_job_json;
    nlohmann::json receipt_payload = nlohmann::json::object();
};
struct StageActiveMeta {
    bool active = false, stale = false;
    uint64_t staging_revision = 0ULL, frame_revision = 0ULL;
    std::string stage_receipt_id, request_id, producer_app_id, process_domain, job_id, job_hash;
    std::string execution_manifest_sha256, binding_key_sha256, cell_context_sha256;
    std::string resolved_joint_path_digest, motion_plan_digest;
    std::string artifact_root, artifact_set_sha256, frame_binding_sha256, display_mesh_manifest_sha256, stl_sha256;
    std::string execution_intent = "DRY_RUN";
};

class StageTransactionStore {
public:
    static constexpr uint64_t kDefaultPrepareTtlMs = 30000ULL;
    explicit StageTransactionStore(std::filesystem::path store_dir, planning::ITeachingJournalStorageOps* storage_ops = nullptr);
    ~StageTransactionStore() noexcept;
    StageTransactionStore(const StageTransactionStore&) = delete;
    StageTransactionStore& operator=(const StageTransactionStore&) = delete;
    StageStoreStatus Recover(const std::string& current_boot_id, std::string* out_detail = nullptr) noexcept;
    bool IsReady() const noexcept; uint64_t StagingRevision() const noexcept;
    std::size_t PreparedCandidateCount() const noexcept; const StageActiveMeta& ActiveStage() const noexcept;
    nlohmann::json BuildActiveCellSnapshotPayload(const CellBindingTokens& cell) const;

    StageStoreStatus PrepareStage(const nlohmann::json& req_payload, const CellBindingTokens& cell,
                                  const jobs::PreflightSnapshot& pf_snap, const robotcore::safety::SafetyConfig& safety_cfg,
                                  uint64_t now_mono_ns, StagePrepareOutput& out, std::string& out_detail);
    StageStoreStatus CommitStage(const nlohmann::json& req_payload, const CellBindingTokens& cell,
                                 const jobs::PreflightSnapshot& pf_snap, const robotcore::safety::SafetyConfig& safety_cfg,
                                 uint64_t now_mono_ns, int64_t ts_ms, bool& out_is_replay,
                                 StageCommitMaterial& out_commit, std::string& out_detail);
    void MarkReceiptAuditDegraded(const std::string& stage_receipt_id, const std::string& detail,
                                  nlohmann::json& inout_receipt) noexcept;
    bool CanLegacyImportProceed(std::string& out_detail) const noexcept;
    void InvalidateOnCellOrConfigChange(const char* reason) noexcept;

    StageStoreStatus QueryStageReceipt(const nlohmann::json& query_payload, const std::string& current_job_state,
                                       nlohmann::json& out_receipt, std::string& out_detail) const;
    bool RegisterStopCancellationTombstone(const std::string& boot_id, const std::string& execution_attempt_id,
                                           uint64_t cancel_through_generation, const std::string& stage_receipt_id) noexcept;
    bool IsStartCancelledByTombstone(const std::string& boot_id, const std::string& execution_attempt_id,
                                     uint64_t operation_generation, std::string& out_detail) const noexcept;
    void RecordExecutionAttemptState(const std::string& execution_attempt_id, const std::string& stage_receipt_id,
                                     const std::string& job_id, const std::string& job_state, const std::string& runner_state,
                                     uint64_t operation_generation, bool is_terminal, int64_t ts_ms) noexcept;
    StageStoreStatus QueryExecutionReceipt(const nlohmann::json& query_payload, nlohmann::json& out_receipt,
                                           std::string& out_detail) const;
private:
    struct Impl; std::unique_ptr<Impl> impl_;
};
}  // namespace robotcontroller::ipc
