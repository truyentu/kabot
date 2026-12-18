// Non-RT 6-Stage Whole-Burst Preflight Pipeline, Evidence Capture & preview-diagnostic/1.0 Builder (ADR-008, SH05, CF05).
#pragma once
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include "robotcontroller/exec/BurstStepTrackerN.hpp"
#include "robotcontroller/planning/CellLogbookSubmitAndDrive.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <robotcore/kinematics/PositionerKinematics.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace robotcontroller::exec {
struct SemanticSourceMapEntry;
enum class BurstPreflightStage : uint8_t {
    NONE = 0, P1_IK_AND_WEAVE = 1, P2_VELOCITY_AND_T1 = 2, P3_SUBMIT_IO_CONFLICT = 3,
    P4_COLLISION = 4, P5_WORKSPACE_ZONES = 5, P6_SAFETY_SHIELD_DRY_RUN = 6,
    WORLD_VALIDATION = 7
};
enum class BurstPreflightStatus : uint8_t {
    OK = 0, INVALID_CONFIG = 1, EMPTY_BURST = 2, WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP = 3, IK_UNREACHABLE_OR_DISCONTINUOUS = 4,
    VELOCITY_OR_T1_EXCEEDED = 5, SUBMIT_IO_CONFLICT = 6, COLLISION_REJECTED = 7, WORKSPACE_ZONE_REJECTED = 8, SAFETY_SHIELD_REJECTED = 9,
    WORLD_REJECTED = 10
};
enum class SceneRequirement : uint8_t { LEGACY_OPTIONAL = 0, REQUIRED_VERIFIED_WORLD = 1 };
enum class DiagnosticClearanceScope : uint8_t { NOT_COMPUTED = 0, CHECKED_PREFIX = 1, FULL_TRAJECTORY = 2 };
enum class DiagnosticCheckState : uint8_t { NOT_RUN = 0, PASS = 1, FAIL = 2, UNAVAILABLE = 3 };
enum class DiagnosticAudience : uint8_t { MACHINE_HMI = 0, LLM_PROJECTION = 1 };
const char* ToString(BurstPreflightStage stage) noexcept;
const char* ToString(BurstPreflightStatus status) noexcept;
const char* ToString(SceneRequirement req) noexcept;
const char* ToString(DiagnosticClearanceScope scope) noexcept;
const char* ToString(DiagnosticCheckState state) noexcept;

// Aggregate call-site context. Under REQUIRED_VERIFIED_WORLD, verified_world & world_check are validated fail-closed
// before trajectory generation (optional_scene must be nullptr or &verified_world->collision_view; freshness uses
// world_check.now_monotonic_ns / max_age_ns, not legacy now_ns). Under LEGACY_OPTIONAL, verified_world must be nullptr.
struct BurstPreflightContext {
    const robotcore::config::RobotPackage& pkg; jobs::ToolFrameSnapshot active_tool{}; std::array<double, 11> start_q11{};
    bool is_t1_mode = true; double payload_velocity_scale = 1.0, payload_accel_jerk_scale = 1.0;
    const std::vector<planning::SubmitIoRule>* submit_rules = nullptr;
    const planning::ValidatedSceneView* optional_scene = nullptr; uint64_t now_ns = 0ULL;
    planning::CollisionCheckConfig col_cfg{}; const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr;
    const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg = nullptr;
    SceneRequirement scene_requirement = SceneRequirement::LEGACY_OPTIONAL;
    planning::TeachingWorldHandle verified_world{};
    planning::TeachingWorldRuntimeCheck world_check{};
};
struct BurstVerificationEvidence {
    bool has_collision_report = false; planning::CollisionReport collision{};
    bool has_zone_report = false; planning::TrajectoryZoneReport zone{};
    bool has_failed_sample = false; uint64_t failed_sample_index = 0ULL;
    std::array<double, 11> failed_sample_q11{}; double failed_sample_path_s_mm = 0.0;
    bool has_clearance = false; double min_clearance_mm = 0.0; bool clearance_complete = false;
    DiagnosticClearanceScope clearance_scope = DiagnosticClearanceScope::NOT_COMPUTED;
    bool has_shield_run = false; robotcore::safety::Verdict shield_verdict = robotcore::safety::Verdict::REJECT;
    bool singularity_check_enabled = false, has_observed_tcp_speed = false, zones_configured = false;
    uint64_t total_samples_checked = 0ULL;
};
struct BurstPreflightResult {
    BurstPreflightStatus status = BurstPreflightStatus::INVALID_CONFIG; BurstPreflightStage failed_stage = BurstPreflightStage::NONE;
    SourceSpanPod offending_span{}; std::string diagnostic_code, detail;
    uint64_t conflict_out_mask64 = 0ULL; uint16_t shield_violation_code = 0u; double max_tcp_speed_mm_s = 0.0;
    bool weave_cdis_suppressed_exact_stop = false, is_t1_compatible = false; std::vector<BurstTrajectorySamplePod> samples;
    planning::TeachingWorldStatus world_status = planning::TeachingWorldStatus::OK;
    BurstVerificationEvidence evidence{};
};
struct TeachingDiagnosticEnvelopeSummary {
    bool nominal_checked = false; uint8_t corners_checked = 0u; int32_t failed_corner_index = -1; bool all_clear = false;
};
struct TeachingDiagnosticBuildInput {
    std::string_view operation_id{}, world_id{}; uint64_t world_revision = 0ULL;
    std::string_view draft_sha256{}, preview_hash{}, visual_trace_ref{};
    const std::vector<SemanticSourceMapEntry>* source_map = nullptr;
    TeachingDiagnosticEnvelopeSummary envelope{};
    bool immutable_context_pins_match = false, allow_repairable = false;
    DiagnosticAudience audience = DiagnosticAudience::MACHINE_HMI;
};
struct TeachingDiagnosticChecks {
    DiagnosticCheckState ik = DiagnosticCheckState::NOT_RUN, reachability = DiagnosticCheckState::NOT_RUN;
    DiagnosticCheckState singularity = DiagnosticCheckState::NOT_RUN, collision = DiagnosticCheckState::NOT_RUN;
    DiagnosticCheckState workspace_zones = DiagnosticCheckState::NOT_RUN, t1_velocity = DiagnosticCheckState::NOT_RUN;
    DiagnosticCheckState submit_io = DiagnosticCheckState::NOT_RUN, shield = DiagnosticCheckState::NOT_RUN;
};
struct TeachingDiagnosticSummary {
    std::string result, failed_stage, diagnostic_code, semantic_node_id, native_node_id;
    bool has_sample_index = false, repairable = false; uint64_t sample_index = 0ULL;
    TeachingDiagnosticChecks checks{};
};
BurstPreflightStatus RunBurstPreflightPipeline(const BurstPreflightContext& ctx, const std::vector<MotionSegmentIr>& burst_segments, BurstPreflightResult& out);
bool BuildTeachingPreviewDiagnosticJson(const BurstPreflightResult& preflight, const TeachingDiagnosticBuildInput& input,
                                        std::string& out_canonical_json, TeachingDiagnosticSummary* out_summary = nullptr,
                                        std::string* out_error = nullptr) noexcept;
}  // namespace robotcontroller::exec
