// Non-RT SIM-Only Verified Trace Replay Backend & Post-Approval Pose Drift Reverification (AI-TEACH-01-CF08C, R3).
// D1-A: Compile-time hardware-isolated (<100L, 0 OS/JSON/motion/weld/IPC/registry headers).
// D2-A: §1.a.6 structural vs pose drift separation, full 6-stage preflight reverify, 0 reuse of stale pose trajectory.
// D3-A: Verified-trace-only replay (visual WELD_BARRIER markers, 0 weld/motion commands), 0 deadlock on Cancel/E-stop.
#pragma once
#include "robotcontroller/exec/TeachingOperationManager.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::exec {
inline constexpr const char* kTeachingReplaySnapshotSchemaV10 = "teaching-replay-snapshot/1.0";
inline constexpr const char* kTeachingPoseReverifySchemaV10 = "teaching-pose-reverification/1.0";
inline constexpr double kDefaultMinPoseScanConfidence = 0.88, kDefaultMaxPoseIcpRmsMm = 0.60;
inline constexpr uint64_t kDefaultSimReplayTickPeriodNs = 1000000ULL;
inline constexpr std::size_t kMaxRetainedReplaySessions = 64u;
enum class TeachingReplayClockMode : uint8_t { MANUAL_STEP = 0, ASYNC_SIM_CLOCK = 1 };
enum class TeachingReplaySessionState : uint8_t { NOT_FOUND = 0, REPLAYING = 1, COMPLETED = 2, STOPPED = 3, FAULTED = 4 };
enum class TeachingPoseReverifyStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, STRUCTURAL_OR_CALIBRATION_DRIFT = 2, OBSERVATION_PROVENANCE_INVALID = 3,
    OBSERVATION_STALE = 4, INVALID_OBSERVED_SE3 = 5, POSE_OUTSIDE_ENVELOPE = 6,
    IR_SHIFT_OR_POLICY_REJECTED = 7, PREFLIGHT_VERIFICATION_REJECTED = 8, ARTIFACT_SEAL_FAILED = 9
};
const char* ToString(TeachingReplayClockMode mode) noexcept;
const char* ToString(TeachingReplaySessionState state) noexcept;
const char* ToString(TeachingPoseReverifyStatus status) noexcept;
struct TeachingPoseObservation {
    std::string world_id, workpiece_frame_id, provenance_source = "SIM_FIXTURE", clock_domain = "SIMULATION", source_id, perception_model_sha256;
    uint64_t base_world_revision = 0ULL, nominal_calibration_revision = 0ULL, observation_revision = 0ULL;
    uint64_t observed_ts_ns = 0ULL, now_observation_ns = 0ULL, max_observation_age_ns = 0ULL;
    double confidence = 1.0, rms_residual_mm = 0.0, min_required_confidence = kDefaultMinPoseScanConfidence, max_allowed_rms_mm = kDefaultMaxPoseIcpRmsMm;
    std::array<double, 16> t_base_workpiece_observed{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<std::string> approved_perception_model_hashes; std::shared_ptr<const planning::TeachingWorldSnapshot> optional_observed_world;
};
struct TeachingPoseReverifyInput {
    std::string operation_id; std::shared_ptr<const TeachingPreviewContext> approved_context; std::shared_ptr<const LoweredTeachingProgram> lowered_program;
    TeachingPreviewArtifactHandle approved_artifact; planning::TeachingApprovalTransaction approval{}; TeachingPoseObservation observation{};
    uint64_t previous_observation_revision = 0ULL; const planning::TeachingCalibrationHashInput* optional_calibration = nullptr;
    planning::TeachingVerificationPolicyExtras policy_extras{}; const planning::SkillTemplateRecord* optional_template_record = nullptr;
};
struct TeachingPoseReverificationArtifact {
    std::string schema_version = kTeachingPoseReverifySchemaV10, operation_id, approval_id, world_id, draft_sha256;
    std::string approved_preview_hash, approved_trajectory_digest_sha256, reverified_preview_hash, reverified_trajectory_digest_sha256;
    uint64_t world_revision = 0ULL, nominal_calibration_revision = 0ULL, observation_revision = 0ULL, mastership_epoch = 0ULL, daemon_boot_epoch = 0ULL;
    planning::TeachingExecutionPins pins{};
    std::array<double, 16> nominal_T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, observed_T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::array<double, 3> pose_delta_xyz_mm{}, pose_delta_rpy_deg{}; double min_clearance_mm = 0.0, max_tcp_speed_mm_s = 0.0;
    std::size_t sample_count = 0u, marker_count = 0u; TeachingPreviewArtifactHandle execution_artifact; std::string grant_integrity_sha256;
};
TeachingPoseReverifyStatus ReverifyTeachingApprovedPose(const TeachingPoseReverifyInput& input, TeachingPoseReverificationArtifact& out_artifact, std::string* out_detail = nullptr) noexcept;
bool VerifyTeachingPoseReverificationArtifact(const TeachingPoseReverificationArtifact& artifact, const planning::TeachingApprovalTransaction& approval, std::string* out_detail = nullptr) noexcept;
struct TeachingReplaySampleView { std::size_t sample_index = 0u; std::array<double, 11> q_rad{}, qd_rad_s{}, qdd_rad_s2{}; double path_s_mm = 0.0; uint8_t span_flags = 0u; std::string node_id; };
struct TeachingReplayMarkerEvent { uint32_t block_index = 0u; uint64_t sample_index = 0ULL; bool is_arc_start = false; std::string recipe_id, native_node_id, semantic_node_id; };
struct TeachingReplaySnapshot {
    std::string schema_version = kTeachingReplaySnapshotSchemaV10, operation_id, approval_id, preview_hash, trajectory_digest_sha256, execution_backend = planning::kTeachingArtifactBackendSimOnly;
    TeachingReplaySessionState state = TeachingReplaySessionState::NOT_FOUND; uint64_t world_revision = 0ULL, observation_revision = 0ULL, simulated_elapsed_ns = 0ULL;
    std::size_t current_sample_index = 0u, samples_emitted = 0u, total_samples = 0u, emitted_marker_count = 0u, total_markers = 0u; TeachingReplaySampleView current_sample{};
    bool pose_reverified = false, sim_arc_visual_active = false, hardware_isolated = true; std::string active_sim_recipe_id, stop_or_fault_reason;
    uint64_t hardware_motion_commands_sent = 0ULL, welding_commands_sent = 0ULL;
};
struct TeachingTraceReplayConfig { TeachingReplayClockMode clock_mode = TeachingReplayClockMode::MANUAL_STEP; uint32_t async_batch_samples = 32u, async_sleep_us = 1000u; uint64_t sample_period_ns = kDefaultSimReplayTickPeriodNs; };
struct TeachingReplayStats { uint64_t started_count = 0ULL, rejected_count = 0ULL, completed_count = 0ULL, stopped_count = 0ULL, reverified_start_count = 0ULL, samples_emitted_count = 0ULL, markers_emitted_count = 0ULL; uint32_t worker_thread_count = 0u; };
class TeachingSimTraceReplay final : public ITeachingReplayBackend {
public:
    explicit TeachingSimTraceReplay(TeachingOperationManager* manager = nullptr, TeachingTraceReplayConfig config = {}); ~TeachingSimTraceReplay() noexcept override;
    TeachingSimTraceReplay(const TeachingSimTraceReplay&) = delete; TeachingSimTraceReplay& operator=(const TeachingSimTraceReplay&) = delete;
    TeachingSimTraceReplay(TeachingSimTraceReplay&&) = delete; TeachingSimTraceReplay& operator=(TeachingSimTraceReplay&&) = delete;
    void BindOperationManager(TeachingOperationManager* manager) noexcept;
    TeachingOperationStatus AuthorizePoseReverifiedReplay(std::string_view operation_id, const TeachingPoseReverificationArtifact* reverified, const planning::TeachingApprovalTransaction* approval, std::string* out_detail = nullptr) noexcept override;
    TeachingOperationStatus StartVerifiedReplay(std::string_view operation_id, const TeachingPreviewArtifactHandle& artifact, const planning::TeachingApprovalTransaction& approval, std::string* out_detail = nullptr) noexcept override;
    TeachingOperationStatus RequestStopReplay(std::string_view operation_id, std::string* out_detail = nullptr) noexcept override;
    TeachingOperationStatus StepReplay(std::string_view operation_id, std::size_t sample_steps, TeachingReplaySnapshot* out_snapshot = nullptr, std::string* out_detail = nullptr) noexcept;
    TeachingOperationStatus GetReplaySnapshot(std::string_view operation_id, TeachingReplaySnapshot& out_snapshot, std::string* out_detail = nullptr) const noexcept;
    TeachingOperationStatus GetEmittedTimelineMarkers(std::string_view operation_id, std::vector<TeachingReplayMarkerEvent>& out_markers, std::string* out_detail = nullptr) const noexcept;
    TeachingTraceChunkStatus ReadVerifiedReplayChunk(std::string_view operation_id, std::size_t start_sample_index, std::size_t max_samples, std::size_t max_chunk_bytes, TeachingTraceChunk& out_chunk, std::string* out_detail = nullptr) const noexcept;
    TeachingOperationStatus WaitForReplayTerminal(std::string_view operation_id, uint32_t timeout_ms, TeachingReplaySnapshot& out_snapshot) noexcept;
    bool IsReplayActive() const noexcept; TeachingReplayStats GetStats() const noexcept; void Stop() noexcept;
private:
    struct Impl; std::unique_ptr<Impl> impl_;
};
namespace detail {
std::shared_ptr<const planning::SkillTemplateRecord> CloneSkillTemplateRecord(const planning::SkillTemplateRecord* rec) noexcept;
planning::TeachingApprovalStatus VerifyAndPrepareStartSim(std::string_view op_id, const TeachingPreviewArtifactHandle& nom_art, const TeachingPreviewArtifactHandle& rev_art, std::string_view approval_id, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransactionManager& approval_mgr, planning::TeachingTransactionJournal* journal, const TeachingIdempotencyStore* idem_store, ITeachingReplayBackend* replay_backend, planning::TeachingApprovalTransaction& out_ltx, planning::TeachingInvalidationReason& out_inv_r, bool& out_should_inv, std::string& out_det) noexcept;
TeachingOperationStatus PrecheckPoseReverifyArgs(const TeachingOperationCaller& caller, std::string_view op_id, const planning::TeachingApprovalLiveSnapshot& live, const planning::TeachingApprovalTransactionManager* approval_mgr, const planning::TeachingTransactionJournal* journal, const TeachingIdempotencyStore* idem_store, std::string& out_det) noexcept;
TeachingOperationStatus RunUnlockedPoseReverification(std::string_view op_id, const TeachingPreviewRequest& preq, const TeachingPreviewArtifactHandle& nom_art, const planning::SkillTemplateRecord* opt_tpl, std::string_view approval_id, uint64_t prev_obs_rev, const TeachingPoseObservation& obs, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransactionManager& approval_mgr, planning::TeachingTransactionJournal* journal, const TeachingIdempotencyStore* idem_store, ITeachingReplayBackend* replay_backend, planning::TeachingInvalidationReason& out_inv_r, bool& out_should_inv, bool& out_perm_ok, TeachingPoseReverificationArtifact& out_rev, std::string& out_det) noexcept;
}  // namespace detail
}  // namespace robotcontroller::exec
