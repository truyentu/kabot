// Non-RT hardware-isolated TeachingPreviewContext & Phase-1 Restricted IR Validator (AI-TEACH-01-CF06, R3).
// Strict compile-time isolation: ZERO dependency on MotionSimRunner, JobManager, HybridBurstOrchestrator,
// CellSharedContext, IWeldProcessPort, hardware ports, or mutable frame registries.
#pragma once
#include "robotcontroller/planning/CellLogbookSubmitAndDrive.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/safety/WorkspaceZoneMonitor.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::planning { struct TeachingWorldSnapshot; struct TeachingSkillCatalog; struct TeachingApprovedAssets; }
namespace robotcontroller::exec {
struct BurstProgramIr; struct BurstPreflightResult; struct SemanticSourceMapEntry;
struct TeachingDiagnosticBuildInput; struct TeachingDiagnosticSummary;
inline constexpr const char* kTeachingPreviewPolicyV10 = "teaching-preview-policy/1.0";
inline constexpr const char* kTeachingExecutionBackendSimOnly = "SIM_ONLY";
inline constexpr std::size_t kMaxRestrictedIrBlocks = 64u, kMaxRestrictedLinSegments = 512u, kMaxRestrictedArcPairs = 8u;
enum class TeachingPreviewStatus : uint8_t {
    OK = 0, INVALID_CONTEXT = 1, WORLD_INVALID = 2, CATALOG_OR_ASSETS_INVALID = 3,
    PACKAGE_OR_SINGULARITY_INVALID = 4, POLICY_VIOLATION = 5, IR_VALIDATION_FAILED = 6, PREFLIGHT_REJECTED = 7
};
enum class RestrictedIrStatus : uint8_t {
    OK = 0, INVALID_HEADER_OR_EMPTY = 1, FORBIDDEN_BLOCK_KIND = 2, FORBIDDEN_ISR_SUBROUTINE = 3,
    FORBIDDEN_MOTION_PRIMITIVE = 4, FORBIDDEN_MOTION_ATTRIBUTE = 5, FORBIDDEN_WELD_BARRIER = 6,
    BUDGET_EXCEEDED = 7, SOURCE_MAP_OR_RECIPE_MISMATCH = 8
};
enum class SimulationMarkerKind : uint8_t { ARC_START_MARKER = 0, ARC_END_MARKER = 1 };
const char* ToString(TeachingPreviewStatus status) noexcept;
const char* ToString(RestrictedIrStatus status) noexcept;
const char* ToString(SimulationMarkerKind kind) noexcept;

struct TeachingPreviewToolFrame { std::string tcp_id, frame_id = "base"; std::array<double, 3> tcp_xyz_mm{}, tcp_rpy_rad{}; };
struct TeachingPreviewCollisionPolicy {
    double floor_z_mm = -250.0, safety_margin_mm = 8.0, workpiece_torch_clearance_mm = 1.5;
    uint64_t max_scene_age_ns = 2000000000ULL; std::size_t substeps_per_segment = 16u; double max_tcp_substep_mm = 25.0;
    std::array<double, 11> link_radii_mm{}; std::size_t link_count = 0u;
    double track_radius_mm = 45.0, flange_radius_mm = 26.0, torch_radius_mm = 18.0; bool has_explicit_radii = false;
};
struct TeachingPreviewPoseEnvelope {
    double dx_max_mm = 15.0, dy_max_mm = 15.0, dz_max_mm = 8.0, droll_max_deg = 3.0, dpitch_max_deg = 3.0, dyaw_max_deg = 5.0;
};
struct TeachingPreviewContextPins {
    std::string robot_model_id, tcp_id, workpiece_frame_id, sensor_calibration_id, payload_id;
    std::string policy_version = kTeachingPreviewPolicyV10, execution_backend = kTeachingExecutionBackendSimOnly;
    uint64_t tcp_revision = 0ULL, workpiece_frame_revision = 0ULL, sensor_calib_revision = 0ULL;
    uint64_t workspace_zones_revision = 0ULL, payload_revision = 0ULL;
    bool require_sim_phase1 = true, require_fixture = true, require_clamp = true;
    std::vector<std::string> required_object_ids;
};
struct TeachingPreviewContextInput {
    std::shared_ptr<const planning::TeachingWorldSnapshot> world;
    std::shared_ptr<const planning::TeachingSkillCatalog> catalog;
    std::shared_ptr<const planning::TeachingApprovedAssets> assets;
    robotcore::config::RobotPackage package{}; TeachingPreviewToolFrame tool{}; std::array<double, 11> start_q11{};
    std::array<double, 16> nominal_T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingPreviewCollisionPolicy collision_policy{}; robotcore::safety::WorkspaceZoneSetPod zones{};
    std::vector<planning::SubmitIoRule> submit_rules; TeachingPreviewPoseEnvelope envelope{};
    TeachingPreviewContextPins pins{}; double payload_velocity_scale = 1.0, payload_accel_jerk_scale = 1.0;
    bool payload_verified = false; uint64_t now_monotonic_ns = 0ULL, max_world_age_ns = 0ULL;
};
struct TeachingPreviewContext : TeachingPreviewContextInput {
    bool is_t1_mode = true, require_verified_world = true, hardware_isolated = true;
    std::string context_integrity_sha256;
};
using TeachingPreviewContextHandle = std::shared_ptr<const TeachingPreviewContext>;
struct TeachingSimulationTimelineMarker {
    uint32_t block_index = 0u; uint64_t sample_index = 0ULL;
    SimulationMarkerKind kind = SimulationMarkerKind::ARC_START_MARKER;
    std::string recipe_id, native_node_id, semantic_node_id;
};
struct RestrictedIrReport {
    RestrictedIrStatus status = RestrictedIrStatus::INVALID_HEADER_OR_EMPTY; std::string diagnostic_code, detail;
    uint32_t offending_block_index = 0u, offending_segment_index = 0u;
    std::size_t motion_burst_count = 0u, lin_segment_count = 0u, weld_barrier_count = 0u, arc_pair_count = 0u;
    std::vector<std::string> resolved_recipe_ids; std::vector<TeachingSimulationTimelineMarker> simulation_markers;
};
struct IsolatedPreviewBurstOutcome {
    TeachingPreviewStatus status = TeachingPreviewStatus::INVALID_CONTEXT; std::string diagnostic_code, detail;
    std::size_t bursts_executed = 0u, total_samples = 0u; std::vector<TeachingSimulationTimelineMarker> simulation_markers;
};
TeachingPreviewStatus BuildVerifiedTeachingPreviewContext(
    const TeachingPreviewContextInput& input, TeachingPreviewContextHandle& out_ctx, std::string* out_detail = nullptr) noexcept;
bool VerifyTeachingPreviewContextIntegrity(const TeachingPreviewContext& ctx, std::string* out_detail = nullptr) noexcept;
RestrictedIrStatus ValidateTeachingRestrictedIr(
    const BurstProgramIr& ir, const TeachingPreviewContext& ctx, const std::vector<SemanticSourceMapEntry>* optional_source_map,
    RestrictedIrReport& out_report) noexcept;
TeachingPreviewStatus RunIsolatedPreviewPreflight(
    const TeachingPreviewContextHandle& ctx, const BurstProgramIr& ir, const std::vector<SemanticSourceMapEntry>* optional_source_map,
    IsolatedPreviewBurstOutcome& out_outcome, BurstPreflightResult* out_preflight = nullptr,
    const TeachingDiagnosticBuildInput* optional_diag_input = nullptr, std::string* out_diagnostic_json = nullptr,
    TeachingDiagnosticSummary* out_diag_summary = nullptr) noexcept;
}  // namespace robotcontroller::exec
