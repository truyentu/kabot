// Non-RT deterministic semantic-skill-flow/1.0 resolver, welding lowering & IR allowlist (AI-TEACH-01-CF04, R2).
// Compiles strictly through unmodified CompileSkillFlowToBurstIr with explicit recipes and per-span source maps.
#pragma once
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace robotcontroller::exec {

inline constexpr const char* kSemanticSkillFlowSchemaV10 = "semantic-skill-flow/1.0";
inline constexpr const char* kNativeSkillFlowSchemaV10 = "skill-flow/1.0";
inline constexpr const char* kSemanticLoweringPolicyV10 = "welding-lowering-policy/1.0";
inline constexpr std::size_t kMaxSemanticFlowJsonBytes = 65536u;
inline constexpr std::size_t kMinSemanticFlowNodes = 4u, kMaxSemanticFlowNodes = 32u, kMaxSemanticSeamGroups = 8u;
inline constexpr std::size_t kMaxSemanticNodeIdBytes = 24u, kMaxNativeNodeIdBytes = 35u;

enum class SemanticResolveStatus : uint8_t {
    OK = 0, PARSE_ERROR = 1, SCHEMA_INVALID = 2, CONTEXT_INVALID = 3, CONTEXT_MISMATCH = 4,
    SEMANTIC_SEQUENCE_INVALID = 5, REFERENCE_INVALID = 6, LOWERING_ERROR = 7, NATIVE_IR_POLICY_VIOLATION = 8
};
const char* ToString(SemanticResolveStatus status) noexcept;

struct SemanticFlowNode {
    std::string node_id, skill_id, version, workpiece_ref, seam_ref, recipe_ref, pose_ref;
};
struct SemanticSeamGroup {
    std::string select_node_id, entry_node_id, follow_node_id, exit_node_id;
    std::string workpiece_id, seam_id, frame_id, recipe_id, entry_pose_ref, exit_pose_ref, path_ref;
};
struct ParsedSemanticSkillFlow {
    std::string schema_version, world_id, catalog_id, canonical_semantic_json, semantic_sha256;
    uint64_t world_revision = 0ULL, catalog_revision = 0ULL;
    std::vector<SemanticFlowNode> nodes;
    std::vector<SemanticSeamGroup> groups;
};
struct SemanticSourceMapEntry {
    std::string native_node_id, semantic_node_id;
    uint32_t block_index = 0u, segment_index = 0u;
    bool is_weld_barrier = false;
};
struct SemanticLoweringOptions {
    std::string program_id = "teach_sim_program", module_name = "TEACH_SIM", policy_version = kSemanticLoweringPolicyV10;
    bool require_sim_phase1 = true;
};
struct LoweredTeachingProgram {
    ParsedSemanticSkillFlow semantic_flow{};
    std::string native_skill_flow_json, native_skill_flow_sha256;
    std::string recipe_content_hash, draft_sha256, policy_version;
    std::vector<std::string> resolved_recipe_ids;
    std::vector<SemanticSourceMapEntry> source_map;
    BurstProgramIr burst_ir{};
};

SemanticResolveStatus ResolveSemanticSkillFlow(
    std::string_view raw_semantic_flow_json, const planning::TeachingWorldSnapshot& world,
    const planning::TeachingSkillCatalog& catalog, const planning::TeachingApprovedAssets& assets,
    ParsedSemanticSkillFlow& out_flow, bool require_sim_phase1 = true, std::string* out_detail = nullptr) noexcept;

SemanticResolveStatus LowerResolvedSemanticFlow(
    const ParsedSemanticSkillFlow& resolved_flow, const planning::TeachingWorldSnapshot& world,
    const planning::TeachingSkillCatalog& catalog, const planning::TeachingApprovedAssets& assets,
    const SemanticLoweringOptions& options, LoweredTeachingProgram& out_program, std::string* out_detail = nullptr) noexcept;

SemanticResolveStatus ResolveAndLowerSemanticSkillFlow(
    std::string_view raw_semantic_flow_json, const planning::TeachingWorldSnapshot& world,
    const planning::TeachingSkillCatalog& catalog, const planning::TeachingApprovedAssets& assets,
    const SemanticLoweringOptions& options, LoweredTeachingProgram& out_program, std::string* out_detail = nullptr) noexcept;

SemanticResolveStatus VerifyLoweredNativeIrAllowlist(
    const BurstProgramIr& ir, const std::vector<std::string>& expected_recipe_ids,
    const std::vector<SemanticSourceMapEntry>& source_map, std::string* out_detail = nullptr) noexcept;

std::string_view LookupSemanticNodeForNativeId(
    const std::vector<SemanticSourceMapEntry>& source_map, std::string_view native_node_id) noexcept;
std::string_view LookupSemanticNodeForSpan(
    const std::vector<SemanticSourceMapEntry>& source_map, const SourceSpanPod& span) noexcept;

}  // namespace robotcontroller::exec
