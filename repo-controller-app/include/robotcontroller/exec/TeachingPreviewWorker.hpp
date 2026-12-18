// Non-RT hardware-isolated async TeachingPreviewWorker & immutable TeachingPreviewArtifact (AI-TEACH-01-CF07B, R3).
// D1: 1 Non-RT thread/workcell, bounded queue (PREVIEW_BUSY), cooperative cancel, never publish PASS after cancel.
// D2: §4.8.1 fail-closed, dual HMI/LLM projections (visual_trace_ref=null on LLM), bounded trace chunk <= 65536 B.
#pragma once
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::exec {
struct BurstTrajectorySamplePod; struct LoweredTeachingProgram; struct TeachingPreviewContext;
struct TeachingPreviewTraceStore; struct TeachingSimulationTimelineMarker;
inline constexpr const char* kTeachingPreviewArtifactSchemaV10 = "teaching-preview-artifact/1.0";
inline constexpr const char* kTeachingTraceChunkSchemaV10 = "teaching-trace-chunk/1.0";
inline constexpr std::size_t kMaxPendingPreviewsPerWorkcell = 1u, kMaxRetainedPreviewArtifacts = 64u;
inline constexpr std::size_t kMaxTeachingTraceChunkBytes = 65536u, kDefaultTeachingTraceChunkBytes = 49152u;
enum class TeachingPreviewOutcome : uint8_t { PASS = 0, REJECTED = 1, ERROR = 2, CANCELLED = 3 };
enum class TeachingWorkerJobState : uint8_t {
    NOT_FOUND = 0, QUEUED = 1, RUNNING = 2, CANCELLING = 3,
    COMPLETED_PASS = 4, COMPLETED_REJECTED = 5, COMPLETED_ERROR = 6, COMPLETED_CANCELLED = 7
};
enum class TeachingWorkerStatus : uint8_t {
    OK = 0, ACCEPTED = 1, PREVIEW_BUSY = 2, CANCELLING = 3, ALREADY_TERMINAL = 4,
    NOT_FOUND = 5, INVALID_REQUEST = 6, WORKER_STOPPED = 7, TIMEOUT = 8
};
enum class TeachingTraceChunkStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, ARTIFACT_NOT_PASS = 2, INTEGRITY_MISMATCH = 3,
    PREVIEW_HASH_MISMATCH = 4, OUT_OF_RANGE = 5, CHUNK_BUDGET_TOO_SMALL = 6
};
const char* ToString(TeachingPreviewOutcome outcome) noexcept; const char* ToString(TeachingWorkerJobState state) noexcept;
const char* ToString(TeachingWorkerStatus status) noexcept; const char* ToString(TeachingTraceChunkStatus status) noexcept;
struct TeachingPreviewEnvelopeStats {
    bool nominal_checked = false, all_clear = false, has_min_clearance = false, has_max_tcp_speed = false;
    uint8_t corners_checked = 0u; int32_t failed_corner_index = -1;
    double min_clearance_mm = 0.0, max_tcp_speed_mm_s = 0.0; std::size_t nominal_bursts = 0u;
};
struct TeachingPreviewArtifact {
    std::string schema_version = kTeachingPreviewArtifactSchemaV10;
    std::string operation_id, world_id, catalog_id, execution_backend = planning::kTeachingArtifactBackendSimOnly;
    uint64_t world_revision = 0ULL, catalog_revision = 0ULL, calibration_revision = 0ULL;
    TeachingPreviewOutcome outcome = TeachingPreviewOutcome::ERROR;
    std::string failed_stage, diagnostic_code, detail;
    std::string semantic_sha256, native_skill_flow_sha256, draft_sha256, trajectory_digest_sha256, preview_hash, visual_trace_ref;
    planning::TeachingExecutionPins pins{}; TeachingPreviewEnvelopeStats envelope{};
    bool has_preview_diagnostic = false, repairable = false, hardware_isolated = true, is_t1_mode = true;
    std::string hmi_diagnostic_json, llm_diagnostic_json; std::size_t sample_count = 0u, marker_count = 0u;
    std::shared_ptr<const TeachingPreviewTraceStore> trace_store; std::string artifact_integrity_sha256;
};
using TeachingPreviewArtifactHandle = std::shared_ptr<const TeachingPreviewArtifact>;
struct TeachingTraceChunk {
    std::string schema_version = kTeachingTraceChunkSchemaV10, operation_id, preview_hash, trajectory_digest_sha256;
    std::size_t start_sample_index = 0u, sample_count = 0u, total_samples = 0u;
    bool is_final_chunk = false; std::string canonical_json, chunk_sha256;
};
struct TeachingPreviewRequest {
    std::string operation_id, raw_semantic_flow_json;
    std::shared_ptr<const TeachingPreviewContext> context;
    std::shared_ptr<const LoweredTeachingProgram> lowered_program;
    std::string program_id = "teach_sim_program", module_name = "TEACH_SIM", verifier_version = planning::kTeachingArtifactVerifierVersionV10;
    bool has_calibration = false, has_expected_pins = false, allow_repairable = false;
    planning::TeachingCalibrationHashInput calibration{}; planning::TeachingExecutionPins expected_pins{};
    std::shared_ptr<const robotcore::safety::ToolPayloadPod> optional_payload;
    std::shared_ptr<const robotcore::safety::RatedPayloadEnvelopePod> optional_rated_envelope;
};
struct TeachingPreviewWorkerStats {
    uint64_t submitted_count = 0ULL, rejected_busy_count = 0ULL, completed_pass_count = 0ULL;
    uint64_t completed_reject_count = 0ULL, completed_error_count = 0ULL, completed_cancel_count = 0ULL;
    uint32_t worker_thread_count = 0u;
};
bool VerifyTeachingPreviewArtifactIntegrity(const TeachingPreviewArtifact& artifact, std::string* out_detail = nullptr) noexcept;
const BurstTrajectorySamplePod* PreviewArtifactSampleAt(const TeachingPreviewArtifact& artifact, std::size_t index) noexcept;
const TeachingSimulationTimelineMarker* PreviewArtifactMarkerAt(const TeachingPreviewArtifact& artifact, std::size_t index) noexcept;
TeachingTraceChunkStatus ReadTeachingPreviewTraceChunk(const TeachingPreviewArtifact& artifact, std::string_view expected_preview_hash,
    std::size_t start_sample_index, std::size_t max_samples, std::size_t max_chunk_bytes, TeachingTraceChunk& out_chunk, std::string* out_detail = nullptr) noexcept;
bool VerifyTeachingTraceChunkIntegrity(const TeachingTraceChunk& chunk, std::string_view expected_preview_hash, std::string_view expected_trajectory_digest, std::string* out_detail = nullptr) noexcept;
bool SerializeTeachingPreviewArtifactSummaryJson(const TeachingPreviewArtifact& artifact, std::string& out_canonical_json, std::string* out_detail = nullptr) noexcept;
class TeachingPreviewWorker {
public:
    using CompletionCallback = std::function<void(const TeachingPreviewArtifactHandle&)>;
    TeachingPreviewWorker(); ~TeachingPreviewWorker() noexcept;
    TeachingPreviewWorker(const TeachingPreviewWorker&) = delete; TeachingPreviewWorker& operator=(const TeachingPreviewWorker&) = delete;
    TeachingPreviewWorker(TeachingPreviewWorker&&) = delete; TeachingPreviewWorker& operator=(TeachingPreviewWorker&&) = delete;
    TeachingWorkerStatus SubmitPreview(const TeachingPreviewRequest& request, CompletionCallback on_complete = {}, std::string* out_detail = nullptr) noexcept;
    TeachingWorkerStatus CancelPreview(std::string_view operation_id, std::string* out_detail = nullptr) noexcept;
    TeachingWorkerJobState GetJobState(std::string_view operation_id) const noexcept;
    TeachingPreviewArtifactHandle GetPreviewArtifact(std::string_view operation_id) const noexcept;
    TeachingWorkerStatus WaitForCompletion(std::string_view operation_id, uint32_t timeout_ms, TeachingPreviewArtifactHandle& out_artifact) noexcept;
    bool IsBusy() const noexcept; bool IsRunning() const noexcept; TeachingPreviewWorkerStats GetStats() const noexcept; void Stop() noexcept;
private:
    struct Impl; std::unique_ptr<Impl> impl_;
};
}  // namespace robotcontroller::exec
