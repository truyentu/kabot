// 4-group R3 verification suite for AI-TEACH-01-CF07:
// Canonical Content & Deterministic Artifact Hasher (Blocker B4 core, foundation for CF07B & SH08).
// Locked designs: D1 (structural scene/calib pins exclude observed pose), D2 (zero self-hash & §4.8.1 fail-closed),
// D3 (13/13 WeldRecipe parity, pure hardware-isolated header, unmodified CanonicalizeSkillFlowJson).
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/safety/PayloadAndCycleTiming.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::planning {
namespace {

using namespace robotcontroller::exec;

// Compile-time noexcept verification for all 15 public APIs in TeachingArtifactHasher.hpp.
static_assert(noexcept(ToString(TeachingHashStatus::OK)));
static_assert(noexcept(IsValidTeachingSha256Hex64(std::declval<std::string_view>())));
static_assert(noexcept(CanonicalizeTeachingJsonStrict(std::declval<std::string_view>(), std::declval<std::string&>(), nullptr, nullptr)));
static_assert(noexcept(CanonicalizeTeachingStringSet(std::declval<const std::vector<std::string>&>(), std::declval<std::vector<std::string>&>(), nullptr)));
static_assert(noexcept(ComputeTeachingNativeSkillFlowHash(std::declval<std::string_view>(), std::declval<std::string&>(), std::declval<std::string&>(), nullptr)));
static_assert(noexcept(ComputeTeachingRecipeContentHash(std::declval<const std::vector<welding::WeldRecipe>&>(), std::declval<std::string&>(), nullptr, nullptr, nullptr)));
static_assert(noexcept(ComputeTeachingSceneGeometryHash(std::declval<const TeachingWorldSnapshot&>(), std::declval<const TeachingApprovedAssets&>(), std::declval<std::string_view>(), std::declval<const std::array<double, 16>&>(), std::declval<std::string&>(), nullptr, nullptr)));
static_assert(noexcept(ComputeTeachingRobotPackageHash(std::declval<const robotcore::config::RobotPackage&>(), std::declval<const TeachingPreviewCollisionPolicy&>(), std::declval<std::string&>(), nullptr, nullptr)));
static_assert(noexcept(ComputeTeachingCalibrationContentHash(std::declval<const TeachingCalibrationHashInput&>(), std::declval<std::string&>(), nullptr, nullptr)));
static_assert(noexcept(ComputeTeachingVerificationPolicyHash(std::declval<const TeachingPreviewContext&>(), std::declval<const TeachingVerificationPolicyExtras&>(), std::declval<std::string&>(), nullptr, nullptr)));
static_assert(noexcept(ComputeTeachingDraftSha256(std::declval<const LoweredTeachingProgram&>(), std::declval<const TeachingWorldSnapshot&>(), std::declval<const TeachingSkillCatalog&>(), std::declval<const TeachingApprovedAssets&>(), std::declval<std::string&>(), nullptr, nullptr)));
static_assert(noexcept(ComputeTeachingTrajectoryDigest(std::declval<const std::vector<BurstTrajectorySamplePod>&>(), nullptr, std::declval<std::string&>(), nullptr)));
static_assert(noexcept(BuildTeachingExecutionPins(std::declval<const TeachingPreviewContext&>(), std::declval<const std::vector<std::string>&>(), std::declval<TeachingExecutionPins&>(), nullptr, std::declval<const TeachingVerificationPolicyExtras&>(), nullptr)));
static_assert(noexcept(ComputeTeachingPreviewHash(std::declval<const TeachingPreviewHashInput&>(), std::declval<TeachingPreviewHashResult&>(), nullptr, nullptr)));
static_assert(noexcept(VerifyTeachingExecutionPinsMatch(std::declval<const TeachingExecutionPins&>(), std::declval<const TeachingExecutionPins&>(), nullptr)));

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kSnapTsNs = 1000000000ULL;

// Exact REFERENCE_DIGESTS from repo-contracts/tests/test_teaching_schemas.py.
constexpr const char* kRefShaWorldB22 = "0aef4f1e2fdb5632ad6b66de1c97b9eb5818e622ac57921d270f4cd6845466ef";
constexpr const char* kRefShaCatalogWelding = "656da7636ea07f4efcc9679fe429313615a340afb79b2638e0e4f78d58535aec";
constexpr const char* kRefShaFlowB22 = "14c6aff4f9ab4e5938749b9bf12f2b323010c9526bcd22fcbc0b633802414c0b";
constexpr const char* kRefShaDiagPass = "26f912b6eca0242848459fb2ac86d3032c304689ee21c624aab3bd8bbf85d910";
constexpr const char* kRefShaDiagCollision = "41c9e2de51a0ff2964d6c473e4b64979b789d3661380cf348420f828eb97c77c";

const char* GoldenWorldB22Json() {
    return R"({
  "schema_version": "semantic-world/1.0",
  "world_id": "cell_b22_sim",
  "world_kind": "sim",
  "revision": 42,
  "calibration_revision": 7,
  "provenance": {"source": "SIM_FIXTURE", "clock_domain": "SIMULATION", "source_id": "bracket_fixture_v1"},
  "snapshot": {
    "schema_version": "world-snapshot/0.1",
    "ts_ns": 1000000000,
    "scene_revision": 42,
    "producer": "sim_fixture",
    "units": {"length": "mm", "angle": "rad"},
    "frames": [
      {
        "frame_id": "wp_b22",
        "parent_id": "base",
        "transform_parent_to_frame": [1, 0, 0, 400, 0, 1, 0, 0, 0, 0, 1, 500, 0, 0, 0, 1]
      }
    ],
    "obstacles": [
      {"obstacle_id": "obb_part_A", "frame_id": "wp_b22", "kind": "workpiece",
       "center_mm": [10, 0, -10], "half_extents_mm": [30, 20, 8], "quat_wxyz": [1, 0, 0, 0]},
      {"obstacle_id": "obb_fixture_B", "frame_id": "base", "kind": "fixture",
       "center_mm": [410, 0, 460], "half_extents_mm": [70, 50, 15], "quat_wxyz": [1, 0, 0, 0]},
      {"obstacle_id": "obb_clamp_C", "frame_id": "base", "kind": "keepout",
       "center_mm": [435, 30, 500], "half_extents_mm": [10, 10, 30], "quat_wxyz": [1, 0, 0, 0]}
    ]
  },
  "workpieces": [{"object_id": "part_A", "frame_id": "wp_b22", "obstacle_id": "obb_part_A"}],
  "fixtures": [{"object_id": "fixture_B", "frame_id": "base", "obstacle_id": "obb_fixture_B"}],
  "clamps": [{"object_id": "clamp_C", "frame_id": "base", "obstacle_id": "obb_clamp_C"}],
  "seams": [
    {
      "seam_id": "S1", "workpiece_id": "part_A", "frame_id": "wp_b22",
      "path_ref": "path_S1_v1", "entry_pose_ref": "S1_entry", "exit_pose_ref": "S1_exit",
      "approved_recipe_ids": ["mig_steel"]
    }
  ]
})";
}

const char* GoldenCatalogWeldingJson() {
    return R"({
  "schema_version": "skill-catalog/1.0",
  "catalog_id": "welding_mvp",
  "revision": 1,
  "skills": [
    {
      "skill_id": "SelectSeam",
      "version": "1.0",
      "input_schema": "SelectSeamArgs",
      "output_schema": "SeamBinding",
      "required_capabilities": ["SEMANTIC_WORLD"],
      "resource_footprint": ["WORLD_READ"],
      "preconditions": ["WORLD_VALID", "SEAM_EXISTS", "RECIPE_APPROVED"],
      "expected_effects": ["SEAM_BOUND"],
      "preview_required": true,
      "timeout_ms": 1000,
      "recovery_policy": "STOP_AND_REPORT"
    },
    {
      "skill_id": "MoveToApprovedPose",
      "version": "1.0",
      "input_schema": "MovePoseArgs",
      "output_schema": "PoseResult",
      "required_capabilities": ["CARTESIAN_LIN", "COLLISION_PREFLIGHT"],
      "resource_footprint": ["WORLD_READ", "SIM_ARM_EXCLUSIVE"],
      "preconditions": ["WORLD_VALID", "POSE_APPROVED"],
      "expected_effects": ["POSE_REACHED"],
      "preview_required": true,
      "timeout_ms": 10000,
      "recovery_policy": "STOP_AND_REPORT"
    },
    {
      "skill_id": "FollowSeam",
      "version": "1.0",
      "input_schema": "FollowSeamArgs",
      "output_schema": "SeamTrace",
      "required_capabilities": ["CARTESIAN_LIN", "WELD_TRACE", "COLLISION_PREFLIGHT"],
      "resource_footprint": ["WORLD_READ", "SIM_ARM_EXCLUSIVE", "SIM_WELD_PROCESS_EXCLUSIVE"],
      "preconditions": ["SEAM_SELECTED", "AT_SEAM_ENTRY", "RECIPE_APPROVED"],
      "expected_effects": ["SEAM_TRACE_GENERATED"],
      "preview_required": true,
      "timeout_ms": 30000,
      "recovery_policy": "STOP_AND_REPORT"
    }
  ]
})";
}

const char* GoldenFlowB22Json() {
    return R"({
  "schema_version": "semantic-skill-flow/1.0",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "catalog_id": "welding_mvp",
  "catalog_revision": 1,
  "nodes": [
    {"node_id": "s1", "skill_id": "SelectSeam", "version": "1.0",
     "args": {"workpiece_ref": "part_A", "seam_ref": "S1", "recipe_ref": "mig_steel"}},
    {"node_id": "s2", "skill_id": "MoveToApprovedPose", "version": "1.0",
     "args": {"pose_ref": "S1_entry"}},
    {"node_id": "s3", "skill_id": "FollowSeam", "version": "1.0",
     "args": {"seam_ref": "S1"}},
    {"node_id": "s4", "skill_id": "MoveToApprovedPose", "version": "1.0",
     "args": {"pose_ref": "S1_exit"}}
  ]
})";
}

const char* GoldenDiagPassJson() {
    return R"({
  "schema_version": "preview-diagnostic/1.0",
  "operation_id": "op_b22_0001",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "draft_sha256": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
  "preview_hash": "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb",
  "result": "PASS",
  "failed_stage": "NONE",
  "diagnostic_code": "PREVIEW_PASS",
  "source": {"semantic_node_id": null, "native_node_id": null, "sample_index": null},
  "checks": {
    "ik": "PASS", "reachability": "PASS", "singularity": "PASS", "collision": "PASS",
    "workspace_zones": "PASS", "t1_velocity": "PASS", "submit_io": "PASS", "shield": "PASS"
  },
  "collision": {
    "verdict": "CLEAR", "obstacle_id": null, "link_index": null,
    "min_clearance_mm": 12.5, "clearance_scope": "FULL_TRAJECTORY"
  },
  "workspace_zone": {"zone_id": null, "axis_index": null, "violating_step": null},
  "t1_velocity": {"limit_mm_s": 250, "max_observed_mm_s": 200},
  "shield": {"verdict": "ACCEPT", "violation_code": null, "reason": null},
  "envelope": {"nominal_checked": true, "corners_checked": 64, "failed_corner_index": -1, "all_clear": true},
  "repairable": false,
  "visual_trace_ref": "trace_b22_0001"
})";
}

const char* GoldenDiagCollisionJson() {
    return R"({
  "schema_version": "preview-diagnostic/1.0",
  "operation_id": "op_b22_0001",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "draft_sha256": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
  "preview_hash": null,
  "result": "REJECTED",
  "failed_stage": "P4_COLLISION",
  "diagnostic_code": "COLLISION_REJECTED",
  "source": {"semantic_node_id": "s3", "native_node_id": "s3_001", "sample_index": 418},
  "checks": {
    "ik": "PASS", "reachability": "PASS", "singularity": "NOT_RUN", "collision": "FAIL",
    "workspace_zones": "NOT_RUN", "t1_velocity": "NOT_RUN", "submit_io": "PASS", "shield": "NOT_RUN"
  },
  "collision": {
    "verdict": "OBB_COLLISION", "obstacle_id": "obb_clamp_C", "link_index": 5,
    "min_clearance_mm": -3.2, "clearance_scope": "CHECKED_PREFIX"
  },
  "workspace_zone": {"zone_id": null, "axis_index": null, "violating_step": null},
  "t1_velocity": {"limit_mm_s": 250, "max_observed_mm_s": null},
  "shield": {"verdict": "NOT_RUN", "violation_code": null, "reason": null},
  "envelope": {"nominal_checked": false, "corners_checked": 0, "failed_corner_index": -1, "all_clear": false},
  "repairable": false,
  "visual_trace_ref": "diag_trace_b22_0001"
})";
}

std::string FixturePath(const char* rel) { return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + rel; }

void SetSpanId(SourceSpanPod& sp, std::string_view id) noexcept {
    std::memset(sp.node_id, 0, sizeof(sp.node_id));
    const std::size_t n = std::min(id.size(), sizeof(sp.node_id) - 1u);
    if (n > 0u) std::memcpy(sp.node_id, id.data(), n);
}

bool ReadTextFile(const std::string& path, std::string& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) return false;
    std::ostringstream ss;
    ss << f.rdbuf();
    out = ss.str();
    return true;
}

std::array<double, 16> MakeSe3Deg(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_deg) noexcept {
    const double r = rpy_deg[0] * kDegToRad, p = rpy_deg[1] * kDegToRad, y = rpy_deg[2] * kDegToRad;
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp, cp * sr, cp * cr, xyz[2], 0.0, 0.0, 0.0, 1.0};
}

std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r)
        for (std::size_t k = 0u; k < 4u; ++k)
            for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0;
    return c;
}

welding::WeldRecipe MakeValidRecipe(const char* id = "mig_steel") {
    welding::WeldRecipe r{};
    r.recipe_id = id;
    r.wire_feed_mm_min = 6000.0;
    r.voltage_v = 20.5;
    r.current_a = 175.0;
    r.travel_speed_mm_s = 80.0;
    r.preflow_ns = 50000000ULL;
    r.ignition_timeout_ns = 100000000ULL;
    r.crater_fill_ns = 40000000ULL;
    r.crater_wire_feed_mm_min = 3200.0;
    r.crater_voltage_v = 16.5;
    r.postflow_ns = 60000000ULL;
    r.arc_loss_timeout_ns = 25000000ULL;
    r.stale_feedback_ns = 15000000ULL;
    return r;
}

bool JsonContainsKeyRecursive(const nlohmann::json& j, std::string_view key) {
    if (j.is_object()) {
        for (auto it = j.begin(); it != j.end(); ++it) {
            if (it.key() == key || JsonContainsKeyRecursive(it.value(), key)) return true;
        }
    } else if (j.is_array()) {
        for (const auto& item : j) if (JsonContainsKeyRecursive(item, key)) return true;
    }
    return false;
}

struct HasherRig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    jobs::ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets{};
    nlohmann::json base_world_json{};
    TeachingWorldHandle world{};
    LoweredTeachingProgram lowered_1s{};
    LoweredTeachingProgram lowered_2s{};
    std::string init_error{};

    bool Init() {
        const auto ls = robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg);
        if (!ls.ok) { init_error = std::string("LoadRobotPackage: ") + ls.message; return false; }
        tool.tcp_id = "torch_std"; tool.frame_id = "base";
        tool.tcp_xyz_mm = pkg.safety.tcp_xyz_mm;
        tool.tcp_rpy_rad = pkg.safety.tcp_rpy_rad;
        tool_snap = {tool.tcp_id, tool.frame_id, tool.tcp_xyz_mm, tool.tcp_rpy_rad};
        q_home = BuildPackageHomeJoints11(pkg);
        if (!ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home)) { init_error = "FK failed"; return false; }
        nominal_wp_tf = {1.0, 0.0, 0.0, xyz_home[0], 0.0, 1.0, 0.0, xyz_home[1], 0.0, 0.0, 1.0, xyz_home[2], 0.0, 0.0, 0.0, 1.0};

        base_world_json = nlohmann::json{
            {"schema_version", "semantic-world/1.0"}, {"world_id", "cell_cf07_sim"}, {"world_kind", "sim"},
            {"revision", 42}, {"calibration_revision", 7},
            {"provenance", {{"source", "SIM_FIXTURE"}, {"clock_domain", "SIMULATION"}, {"source_id", "cf07_sim_v1"}}},
            {"snapshot", {
                {"schema_version", "world-snapshot/0.1"}, {"ts_ns", kSnapTsNs}, {"scene_revision", 42}, {"producer", "sim_fixture"},
                {"units", {{"length", "mm"}, {"angle", "rad"}}},
                {"frames", nlohmann::json::array({{{"frame_id", "wp_b22"}, {"parent_id", "base"},
                    {"transform_parent_to_frame", {1.0, 0.0, 0.0, xyz_home[0], 0.0, 1.0, 0.0, xyz_home[1], 0.0, 0.0, 1.0, xyz_home[2], 0.0, 0.0, 0.0, 1.0}}}})},
                {"obstacles", nlohmann::json::array({
                    {{"obstacle_id", "obb_part_A"}, {"frame_id", "wp_b22"}, {"kind", "workpiece"}, {"center_mm", {10.0, 0.0, 140.0}}, {"half_extents_mm", {20.0, 15.0, 6.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_fixture_B"}, {"frame_id", "base"}, {"kind", "fixture"}, {"center_mm", {2500.0, 2500.0, 460.0}}, {"half_extents_mm", {70.0, 50.0, 15.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_clamp_C"}, {"frame_id", "base"}, {"kind", "keepout"}, {"center_mm", {2535.0, 2530.0, 500.0}}, {"half_extents_mm", {12.0, 12.0, 22.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_table_T"}, {"frame_id", "base"}, {"kind", "table"}, {"center_mm", {2500.0, -2500.0, 200.0}}, {"half_extents_mm", {200.0, 200.0, 20.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}
                })}
            }},
            {"workpieces", nlohmann::json::array({{{"object_id", "part_A"}, {"frame_id", "wp_b22"}, {"obstacle_id", "obb_part_A"}}})},
            {"fixtures", nlohmann::json::array({{{"object_id", "fixture_B"}, {"frame_id", "base"}, {"obstacle_id", "obb_fixture_B"}}})},
            {"clamps", nlohmann::json::array({{{"object_id", "clamp_C"}, {"frame_id", "base"}, {"obstacle_id", "obb_clamp_C"}}})},
            {"seams", nlohmann::json::array({
                {{"seam_id", "S1"}, {"workpiece_id", "part_A"}, {"frame_id", "wp_b22"},
                 {"path_ref", "path_S1_v1"}, {"entry_pose_ref", "S1_entry"}, {"exit_pose_ref", "S1_exit"},
                 {"approved_recipe_ids", nlohmann::json::array({"mig_steel", "mig_steel_alt"})}},
                {{"seam_id", "S2"}, {"workpiece_id", "part_A"}, {"frame_id", "wp_b22"},
                 {"path_ref", "path_S2_v1"}, {"entry_pose_ref", "S2_entry"}, {"exit_pose_ref", "S2_exit"},
                 {"approved_recipe_ids", nlohmann::json::array({"mig_steel_alt"})}}
            })}
        };

        std::string det;
        if (!BuildWorld(base_world_json, world, &det)) { init_error = "World: " + det; return false; }
        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) { init_error = "Catalog: " + det; return false; }

        TeachingApprovedAssetsInput ai{};
        ai.recipes.push_back(MakeValidRecipe("mig_steel"));
        auto rec2 = MakeValidRecipe("mig_steel_alt"); rec2.travel_speed_mm_s = 60.0;
        ai.recipes.push_back(rec2);

        ai.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.poses.push_back({"S1_exit", "wp_b22", {18.0, 0.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {12.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {18.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        ai.poses.push_back({"S2_entry", "wp_b22", {18.0, 5.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.poses.push_back({"S2_exit", "wp_b22", {8.0, 5.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.paths.push_back({"path_S2_v1", "wp_b22", {
            {18.0, 5.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {8.0, 5.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});

        if (BuildVerifiedTeachingApprovedAssets(ai, assets, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = "Assets: " + det; return false; }
        if (!LowerOneSeam(world, lowered_1s, &det)) { init_error = "Lower1s: " + det; return false; }
        if (!LowerTwoSeams(world, lowered_2s, &det)) { init_error = "Lower2s: " + det; return false; }
        return true;
    }

    static bool BuildWorld(const nlohmann::json& j, TeachingWorldHandle& out_w, std::string* det = nullptr) {
        TeachingWorldValidationPolicy pol{}; pol.require_sim_phase1 = true; pol.require_fixture = true; pol.require_clamp = true;
        return BuildVerifiedTeachingWorldSnapshot(j.dump(), kCapNs, pol, out_w, det) == TeachingWorldStatus::OK;
    }

    bool LowerOneSeam(const TeachingWorldHandle& w, LoweredTeachingProgram& out_p, std::string* det = nullptr) const {
        const nlohmann::json sf{
            {"schema_version", "semantic-skill-flow/1.0"}, {"world_id", w->world_id}, {"world_revision", w->revision},
            {"catalog_id", catalog->catalog_id}, {"catalog_revision", catalog->revision},
            {"nodes", nlohmann::json::array({
                {{"node_id", "s1"}, {"skill_id", "SelectSeam"}, {"version", "1.0"}, {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", "S1"}, {"recipe_ref", "mig_steel"}}}},
                {{"node_id", "s2"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_entry"}}}},
                {{"node_id", "s3"}, {"skill_id", "FollowSeam"}, {"version", "1.0"}, {"args", {{"seam_ref", "S1"}}}},
                {{"node_id", "s4"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_exit"}}}}
            })}
        };
        return ResolveAndLowerSemanticSkillFlow(sf.dump(), *w, *catalog, *assets, SemanticLoweringOptions{}, out_p, det) == SemanticResolveStatus::OK;
    }

    bool LowerTwoSeams(const TeachingWorldHandle& w, LoweredTeachingProgram& out_p, std::string* det = nullptr) const {
        const nlohmann::json sf{
            {"schema_version", "semantic-skill-flow/1.0"}, {"world_id", w->world_id}, {"world_revision", w->revision},
            {"catalog_id", catalog->catalog_id}, {"catalog_revision", catalog->revision},
            {"nodes", nlohmann::json::array({
                {{"node_id", "s1"}, {"skill_id", "SelectSeam"}, {"version", "1.0"}, {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", "S1"}, {"recipe_ref", "mig_steel"}}}},
                {{"node_id", "s2"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_entry"}}}},
                {{"node_id", "s3"}, {"skill_id", "FollowSeam"}, {"version", "1.0"}, {"args", {{"seam_ref", "S1"}}}},
                {{"node_id", "s4"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_exit"}}}},
                {{"node_id", "s5"}, {"skill_id", "SelectSeam"}, {"version", "1.0"}, {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", "S2"}, {"recipe_ref", "mig_steel_alt"}}}},
                {{"node_id", "s6"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S2_entry"}}}},
                {{"node_id", "s7"}, {"skill_id", "FollowSeam"}, {"version", "1.0"}, {"args", {{"seam_ref", "S2"}}}},
                {{"node_id", "s8"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S2_exit"}}}}
            })}
        };
        return ResolveAndLowerSemanticSkillFlow(sf.dump(), *w, *catalog, *assets, SemanticLoweringOptions{}, out_p, det) == SemanticResolveStatus::OK;
    }

    TeachingPreviewContextInput MakeContextInput(TeachingWorldHandle w = nullptr,
                                                 TeachingPreviewPoseEnvelope env = {4.0, 4.0, 3.0, 1.5, 1.5, 2.0}) const {
        TeachingPreviewContextInput in{};
        in.world = w ? w : world;
        in.catalog = catalog;
        in.assets = assets;
        in.package = pkg;
        in.tool = tool;
        in.start_q11 = q_home;
        in.nominal_T_base_workpiece = nominal_wp_tf;
        in.collision_policy.floor_z_mm = -250.0;
        in.collision_policy.safety_margin_mm = 8.0;
        in.collision_policy.workpiece_torch_clearance_mm = 1.5;
        in.collision_policy.max_scene_age_ns = 10000000000ULL;
        in.collision_policy.substeps_per_segment = 8u;
        in.collision_policy.max_tcp_substep_mm = 25.0;
        in.zones.cartesian_count = 1u;
        in.zones.cartesian[0].id = 1u;
        in.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_PERMITTED;
        in.zones.cartesian[0].min_xyz_mm = {-2000.0, -2000.0, -500.0};
        in.zones.cartesian[0].max_xyz_mm = {2000.0, 2000.0, 2500.0};
        in.zones.cartesian[0].check_flange_and_wrist = false;
        in.envelope = env;
        in.pins.robot_model_id = pkg.kinematics.name;
        in.pins.tcp_id = tool.tcp_id;
        in.pins.workpiece_frame_id = "wp_b22";
        in.pins.sensor_calibration_id = "calib_cf07_v1";
        in.pins.payload_id = "payload_torch_v1";
        in.pins.tcp_revision = 3ULL;
        in.pins.workpiece_frame_revision = 5ULL;
        in.pins.sensor_calib_revision = 7ULL;
        in.pins.workspace_zones_revision = 2ULL;
        in.pins.payload_revision = 4ULL;
        in.pins.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
        in.payload_verified = true;
        in.payload_velocity_scale = 1.0;
        in.payload_accel_jerk_scale = 1.0;
        in.now_monotonic_ns = kCapNs + 1000000ULL;
        in.max_world_age_ns = 10000000000ULL;
        return in;
    }

    TeachingCalibrationHashInput MakeCalibrationInput() const {
        TeachingCalibrationHashInput c{};
        c.tcp_id = tool.tcp_id;
        c.tcp_frame_id = tool.frame_id;
        c.tcp_revision = 3ULL;
        c.tcp_xyz_mm = tool.tcp_xyz_mm;
        c.tcp_rpy_rad = tool.tcp_rpy_rad;
        c.base_frame_id = "base";
        c.base_frame_revision = 1ULL;
        c.nominal_T_world_base = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        c.workpiece_frame_id = "wp_b22";
        c.workpiece_frame_revision = 5ULL;
        c.nominal_T_base_workpiece = nominal_wp_tf;
        c.sensor_calibration_id = "calib_cf07_v1";
        c.sensor_calib_revision = 7ULL;
        c.sensor_transforms.push_back({"laser_prof_1", "flange", MakeSe3Deg({12.0, -5.0, 80.0}, {1.0, -2.0, 3.0})});
        c.sensor_transforms.push_back({"cam_top_2", "base", MakeSe3Deg({300.0, 100.0, 900.0}, {0.0, 15.0, -10.0})});
        return c;
    }
};

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(TeachingContentHashUnit, GoldenContractFixturesMatchPythonReferenceDigests) {
    struct GoldenCase { const char* name; const char* json; const char* expected_sha; };
    const GoldenCase cases[5] = {
        {"world_b22", GoldenWorldB22Json(), kRefShaWorldB22},
        {"catalog_welding", GoldenCatalogWeldingJson(), kRefShaCatalogWelding},
        {"flow_b22", GoldenFlowB22Json(), kRefShaFlowB22},
        {"diag_pass", GoldenDiagPassJson(), kRefShaDiagPass},
        {"diag_collision", GoldenDiagCollisionJson(), kRefShaDiagCollision}
    };
    for (const auto& c : cases) {
        std::string canon, sha, det;
        EXPECT_EQ(CanonicalizeTeachingJsonStrict(c.json, canon, &sha, &det), TeachingHashStatus::OK) << c.name << ": " << det;
        EXPECT_EQ(sha, c.expected_sha) << c.name;
        EXPECT_EQ(ComputeSha256Hex(canon.data(), canon.size()), c.expected_sha) << c.name;
        // Idempotence & self-aliasing (in-place canonicalization)
        std::string alias = canon, sha2;
        EXPECT_EQ(CanonicalizeTeachingJsonStrict(alias, alias, &sha2, &det), TeachingHashStatus::OK) << c.name;
        EXPECT_EQ(alias, canon) << c.name;
        EXPECT_EQ(sha2, c.expected_sha) << c.name;
    }
}

TEST(TeachingContentHashUnit, StrictJsonParserNegativesAndEdgeCases) {
    std::string canon, sha, det;
    // Empty & whitespace
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    EXPECT_TRUE(canon.empty() && sha.empty());
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("   \t\r\n ", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    // Oversized (> 262144 bytes)
    std::string big = "\"" + std::string(kMaxCanonicalJsonBytes, 'a') + "\"";
    EXPECT_EQ(CanonicalizeTeachingJsonStrict(big, canon, &sha, &det), TeachingHashStatus::INVALID_INPUT);
    // UTF-8 BOM
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("\xEF\xBB\xBF{\"a\":1}", canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    // Invalid / overlong / surrogate UTF-8
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":\"\xC0\xAF\"}", canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":\"\xED\xA0\x80\"}", canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":\"\xF4\x90\x80\x80\"}", canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":\"\xE2\x82\"}", canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    // Raw NUL & decoded \u0000 in value and key
    std::string raw_nul("{\"a\":\"x\0y\"}", 11);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict(raw_nul, canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":\"x\\u0000y\"}", canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\\u0000b\":1}", canon, &sha, &det), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    // Unpaired UTF-16 surrogate
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":\"\\uD800\"}", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    // Duplicate keys (direct, unicode-escaped, nested)
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":1,\"a\":2}", canon, &sha, &det), TeachingHashStatus::DUPLICATE_KEY);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":1,\"\\u0061\":2}", canon, &sha, &det), TeachingHashStatus::DUPLICATE_KEY);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"x\":{\"k\":1,\"k\":1}}", canon, &sha, &det), TeachingHashStatus::DUPLICATE_KEY);
    // Nesting depth boundary: 64 OK, 65 REJECT
    std::string d64(64u, '['); d64 += "1"; d64 += std::string(64u, ']');
    EXPECT_EQ(CanonicalizeTeachingJsonStrict(d64, canon, &sha, &det), TeachingHashStatus::OK) << det;
    std::string d65(65u, '['); d65 += "1"; d65 += std::string(65u, ']');
    EXPECT_EQ(CanonicalizeTeachingJsonStrict(d65, canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    // Comments & trailing tokens
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("/*comment*/{\"a\":1}", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("//comment\n{\"a\":1}", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":1}{\"b\":2}", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":1} trailing", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    // Non-finite & out-of-range numbers & 64-bit integer overflow
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":NaN}", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":Infinity}", canon, &sha, &det), TeachingHashStatus::PARSE_ERROR);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":1e309}", canon, &sha, &det), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":18446744073709551616}", canon, &sha, &det), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    EXPECT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":-9223372036854775809}", canon, &sha, &det), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    // -0.0 == +0.0 normalization
    std::string c_neg, s_neg, c_pos, s_pos;
    ASSERT_EQ(CanonicalizeTeachingJsonStrict("{\"z\":-0.0,\"a\":[-0.0]}", c_neg, &s_neg), TeachingHashStatus::OK);
    ASSERT_EQ(CanonicalizeTeachingJsonStrict("{\"a\":[0.0],\"z\":0.0}", c_pos, &s_pos), TeachingHashStatus::OK);
    EXPECT_EQ(c_neg, c_pos);
    EXPECT_EQ(s_neg, s_pos);
    // UINT64_MAX & INT64_MIN exact preservation + valid UTF-8 non-ASCII
    ASSERT_EQ(CanonicalizeTeachingJsonStrict("{\"u\":18446744073709551615,\"i\":-9223372036854775808,\"t\":\"H\\u00e0n_\\u0111\\u01b0\\u1eddng\"}", canon, &sha), TeachingHashStatus::OK);
    EXPECT_NE(canon.find("18446744073709551615"), std::string::npos);
    EXPECT_NE(canon.find("-9223372036854775808"), std::string::npos);
    EXPECT_TRUE(IsValidTeachingSha256Hex64(sha));
    // Self-aliasing on failure clears output cleanly
    std::string bad_alias = "{\"a\":1,\"a\":2}";
    EXPECT_EQ(CanonicalizeTeachingJsonStrict(bad_alias, bad_alias, &sha, &det), TeachingHashStatus::DUPLICATE_KEY);
    EXPECT_TRUE(bad_alias.empty() && sha.empty());
}

TEST(TeachingContentHashUnit, StringSetAndNativeSkillFlowParityD3) {
    // String set sorting, dedup, self-aliasing & negatives
    std::vector<std::string> items{"clamp_C", "part_A", "fixture_B", "part_A"};
    ASSERT_EQ(CanonicalizeTeachingStringSet(items, items), TeachingHashStatus::OK);
    EXPECT_EQ(items, (std::vector<std::string>{"clamp_C", "fixture_B", "part_A"}));
    std::vector<std::string> out;
    EXPECT_EQ(CanonicalizeTeachingStringSet({""}, out), TeachingHashStatus::PARSE_ERROR);
    EXPECT_EQ(CanonicalizeTeachingStringSet({"\xEF\xBB\xBFok"}, out), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    EXPECT_EQ(CanonicalizeTeachingStringSet({std::string("a\0b", 3)}, out), TeachingHashStatus::INVALID_UTF8_OR_BOM);
    std::vector<std::string> too_many(1025u, "x");
    EXPECT_EQ(CanonicalizeTeachingStringSet(too_many, out), TeachingHashStatus::INVALID_INPUT);

    // Native skill-flow/1.0 parity with unmodified CanonicalizeSkillFlowJson
    std::string raw_native;
    ASSERT_TRUE(ReadTextFile(FixturePath("teaching/native-flow-b22.json"), raw_native));
    std::string cf07_c, cf07_sha, legacy_c, legacy_sha, det;
    ASSERT_EQ(ComputeTeachingNativeSkillFlowHash(raw_native, cf07_c, cf07_sha, &det), TeachingHashStatus::OK) << det;
    ASSERT_TRUE(CanonicalizeSkillFlowJson(raw_native, legacy_c, legacy_sha));
    EXPECT_EQ(cf07_c, legacy_c);
    EXPECT_EQ(cf07_sha, legacy_sha);
    // Preserves array order: swapping nodes[0] and nodes[4] changes hash
    auto doc = nlohmann::json::parse(raw_native);
    std::swap(doc["nodes"][0], doc["nodes"][4]);
    std::string swap_c, swap_sha;
    ASSERT_EQ(ComputeTeachingNativeSkillFlowHash(doc.dump(), swap_c, swap_sha), TeachingHashStatus::OK);
    EXPECT_NE(swap_sha, cf07_sha);
    // Rejects wrong schema_version, duplicate key, BOM
    EXPECT_EQ(ComputeTeachingNativeSkillFlowHash(GoldenFlowB22Json(), swap_c, swap_sha), TeachingHashStatus::INVALID_INPUT);
    EXPECT_EQ(ComputeTeachingNativeSkillFlowHash("{\"schema_version\":\"skill-flow/1.0\",\"a\":1,\"a\":2}", swap_c, swap_sha), TeachingHashStatus::DUPLICATE_KEY);
    EXPECT_EQ(ComputeTeachingNativeSkillFlowHash("\xEF\xBB\xBF" + raw_native, swap_c, swap_sha), TeachingHashStatus::INVALID_UTF8_OR_BOM);
}

TEST(TeachingContentHashUnit, WeldRecipe13FieldParityAndG504DriftD3) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // Exact byte-for-byte parity with TeachingApprovedAssets::recipe_content_hash & ComputeResolvedRecipeSetHash
    std::vector<welding::WeldRecipe> recs;
    for (auto it = rig.assets->recipes.rbegin(); it != rig.assets->recipes.rend(); ++it) recs.push_back(it->recipe);  // reversed order!
    std::string sha_all, canon_all, det;
    ASSERT_EQ(ComputeTeachingRecipeContentHash(recs, sha_all, &canon_all, &rig.pkg.safety, &det), TeachingHashStatus::OK) << det;
    EXPECT_EQ(sha_all, rig.assets->recipe_content_hash);

    std::string resolved_sha;
    ASSERT_EQ(ComputeResolvedRecipeSetHash(*rig.assets, {"mig_steel_alt", "mig_steel"}, resolved_sha), TeachingCatalogStatus::OK);
    EXPECT_EQ(sha_all, resolved_sha);

    // Identical duplicate deduped cleanly; conflicting duplicate -> DUPLICATE_KEY
    auto dup_same = recs; dup_same.push_back(recs.front());
    std::string sha_dup;
    ASSERT_EQ(ComputeTeachingRecipeContentHash(dup_same, sha_dup, nullptr, &rig.pkg.safety), TeachingHashStatus::OK);
    EXPECT_EQ(sha_dup, sha_all);
    auto dup_conflict = recs; dup_conflict.push_back(recs.front()); dup_conflict.back().voltage_v += 0.5;
    EXPECT_EQ(ComputeTeachingRecipeContentHash(dup_conflict, sha_dup, nullptr, &rig.pkg.safety, &det), TeachingHashStatus::DUPLICATE_KEY);
    EXPECT_TRUE(sha_dup.empty());

    // Explicit 13/13 WeldRecipe field sensitivity test (D3 + G5-04)
    const welding::WeldRecipe base = MakeValidRecipe("r_base");
    std::string base_sha;
    ASSERT_EQ(ComputeTeachingRecipeContentHash({base}, base_sha, nullptr, &rig.pkg.safety), TeachingHashStatus::OK);
    std::set<std::string> mutated_shas;
    auto check_mut = [&](const char* label, auto mut_fn) {
        auto r = base; mut_fn(r);
        std::string s;
        ASSERT_EQ(ComputeTeachingRecipeContentHash({r}, s, nullptr, &rig.pkg.safety), TeachingHashStatus::OK) << label;
        EXPECT_NE(s, base_sha) << label;
        EXPECT_TRUE(mutated_shas.insert(s).second) << "Collision on field: " << label;
    };
    check_mut("1_recipe_id", [](auto& r) { r.recipe_id = "r_base_2"; });
    check_mut("2_wire_feed_mm_min", [](auto& r) { r.wire_feed_mm_min += 10.0; });
    check_mut("3_voltage_v", [](auto& r) { r.voltage_v += 0.1; });
    check_mut("4_current_a", [](auto& r) { r.current_a += 1.0; });
    check_mut("5_travel_speed_mm_s", [](auto& r) { r.travel_speed_mm_s += 1.0; });
    check_mut("6_preflow_ns", [](auto& r) { r.preflow_ns += 1000ULL; });
    check_mut("7_ignition_timeout_ns", [](auto& r) { r.ignition_timeout_ns += 1000ULL; });
    check_mut("8_crater_fill_ns", [](auto& r) { r.crater_fill_ns += 1000ULL; });
    check_mut("9_crater_wire_feed_mm_min", [](auto& r) { r.crater_wire_feed_mm_min += 50.0; });
    check_mut("10_crater_voltage_v", [](auto& r) { r.crater_voltage_v += 0.2; });
    check_mut("11_postflow_ns", [](auto& r) { r.postflow_ns += 1000ULL; });
    check_mut("12_arc_loss_timeout_ns", [](auto& r) { r.arc_loss_timeout_ns += 1000ULL; });
    check_mut("13_stale_feedback_ns", [](auto& r) { r.stale_feedback_ns += 1000ULL; });
    EXPECT_EQ(mutated_shas.size(), 13u);

    // -0.0 == +0.0 invariance when crater_fill_ns == 0
    auto r_pos0 = base; r_pos0.crater_fill_ns = 0ULL; r_pos0.crater_wire_feed_mm_min = 0.0; r_pos0.crater_voltage_v = 0.0;
    auto r_neg0 = r_pos0; r_neg0.crater_wire_feed_mm_min = -0.0; r_neg0.crater_voltage_v = -0.0;
    std::string sp0, sn0;
    ASSERT_EQ(ComputeTeachingRecipeContentHash({r_pos0}, sp0), TeachingHashStatus::OK);
    ASSERT_EQ(ComputeTeachingRecipeContentHash({r_neg0}, sn0), TeachingHashStatus::OK);
    EXPECT_EQ(sp0, sn0);

    // Negatives: empty, NaN, out-of-bounds, SafetyConfig limit exceeded
    EXPECT_EQ(ComputeTeachingRecipeContentHash({}, sha_dup), TeachingHashStatus::INVALID_INPUT);
    auto r_nan = base; r_nan.voltage_v = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputeTeachingRecipeContentHash({r_nan}, sha_dup), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    auto r_oob = base; r_oob.voltage_v = 999.0;
    EXPECT_EQ(ComputeTeachingRecipeContentHash({r_oob}, sha_dup), TeachingHashStatus::INVALID_INPUT);
    auto r_fast = base; r_fast.travel_speed_mm_s = rig.pkg.safety.travel_speed_max_mm_s + 50.0;
    EXPECT_EQ(ComputeTeachingRecipeContentHash({r_fast}, sha_dup, nullptr, &rig.pkg.safety), TeachingHashStatus::POLICY_VIOLATION);
}

TEST(TeachingContentHashUnit, StructuralSceneGeometryPinExcludesObservedPoseD1) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // 1) Single-hop (base -> wp_b22): shift wp_b22 via BuildShiftedTeachingCornerWorld
    std::string nom_sha, nom_canon, det;
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *rig.assets, "wp_b22", rig.nominal_wp_tf, nom_sha, &nom_canon, &det), TeachingHashStatus::OK) << det;
    const auto t_obs = MulSe3(rig.nominal_wp_tf, MakeSe3Deg({12.5, -9.0, 6.25}, {2.5, -1.75, 4.0}));
    TeachingWorldValidationPolicy wpol{}; wpol.require_sim_phase1 = true; wpol.require_fixture = true; wpol.require_clamp = true;
    TeachingWorldHandle obs_world{};
    ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", rig.nominal_wp_tf, t_obs, wpol, obs_world, &det)) << det;
    // CF01 hashes MUST change (CF01 untouched!)
    EXPECT_NE(obs_world->world_sha256, rig.world->world_sha256);
    EXPECT_NE(obs_world->snapshot_sha256, rig.world->snapshot_sha256);
    EXPECT_NE(obs_world->scene_geometry_hash, rig.world->scene_geometry_hash);
    // CF07 structural scene_geometry_hash MUST remain BIT-FOR-BIT IDENTICAL (D1!)
    std::string obs_sha, obs_canon;
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*obs_world, *rig.assets, "wp_b22", rig.nominal_wp_tf, obs_sha, &obs_canon, &det), TeachingHashStatus::OK) << det;
    EXPECT_EQ(obs_sha, nom_sha);
    EXPECT_EQ(obs_canon, nom_canon);

    // 2) Multi-hop (base -> table_frame -> wp_b22 -> sub_jig): observed shift on wp_b22 stays 100% invariant
    const auto t_base_table = MakeSe3Deg({200.0, -50.0, 120.0}, {5.0, -10.0, 25.0});
    const auto t_table_wp = MakeSe3Deg({150.0, 40.0, 310.0}, {-3.0, 7.0, -15.0});
    const auto t_base_wp_mh = MulSe3(t_base_table, t_table_wp);
    const auto t_wp_subjig = MakeSe3Deg({5.0, 5.0, 5.0}, {0.0, 0.0, 10.0});
    auto mh_j = rig.base_world_json;
    mh_j["snapshot"]["frames"] = nlohmann::json::array({
        {{"frame_id", "table_frame"}, {"parent_id", "base"}, {"transform_parent_to_frame", t_base_table}},
        {{"frame_id", "wp_b22"}, {"parent_id", "table_frame"}, {"transform_parent_to_frame", t_table_wp}},
        {{"frame_id", "sub_jig"}, {"parent_id", "wp_b22"}, {"transform_parent_to_frame", t_wp_subjig}}
    });
    TeachingWorldHandle mh_nom{}, mh_obs{};
    ASSERT_TRUE(HasherRig::BuildWorld(mh_j, mh_nom, &det)) << det;
    const auto t_obs_mh = MulSe3(t_base_wp_mh, MakeSe3Deg({-8.0, 11.0, -4.5}, {-2.0, 2.5, -3.5}));
    ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*mh_nom, "wp_b22", t_base_wp_mh, t_obs_mh, wpol, mh_obs, &det)) << det;
    EXPECT_NE(mh_obs->scene_geometry_hash, mh_nom->scene_geometry_hash);
    std::string mh_nom_sha, mh_obs_sha;
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*mh_nom, *rig.assets, "wp_b22", t_base_wp_mh, mh_nom_sha, nullptr, &det), TeachingHashStatus::OK) << det;
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*mh_obs, *rig.assets, "wp_b22", t_base_wp_mh, mh_obs_sha, nullptr, &det), TeachingHashStatus::OK) << det;
    EXPECT_EQ(mh_obs_sha, mh_nom_sha);

    // 3) Structural mutations MUST change scene_geometry_hash
    std::string mut_sha;
    // (a) nominal_T_base_workpiece change
    const auto t_nom_shifted = MulSe3(rig.nominal_wp_tf, MakeSe3Deg({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}));
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *rig.assets, "wp_b22", t_nom_shifted, mut_sha), TeachingHashStatus::OK);
    EXPECT_NE(mut_sha, nom_sha);
    // (b) fixed clamp geometry change
    auto clamp_j = rig.base_world_json; clamp_j["snapshot"]["obstacles"][2]["center_mm"][0] = 2540.0;
    TeachingWorldHandle w_clamp{}; ASSERT_TRUE(HasherRig::BuildWorld(clamp_j, w_clamp));
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*w_clamp, *rig.assets, "wp_b22", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::OK);
    EXPECT_NE(mut_sha, nom_sha);
    // (c) workpiece OBB extent change
    auto part_j = rig.base_world_json; part_j["snapshot"]["obstacles"][0]["half_extents_mm"][2] = 9.0;
    TeachingWorldHandle w_part{}; ASSERT_TRUE(HasherRig::BuildWorld(part_j, w_part));
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*w_part, *rig.assets, "wp_b22", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::OK);
    EXPECT_NE(mut_sha, nom_sha);
    // (d) non-workpiece ancestor table_frame shift changes multi-hop hash
    auto mh_tbl_j = mh_j; mh_tbl_j["snapshot"]["frames"][0]["transform_parent_to_frame"] = MakeSe3Deg({205.0, -50.0, 120.0}, {5.0, -10.0, 25.0});
    TeachingWorldHandle mh_tbl{}; ASSERT_TRUE(HasherRig::BuildWorld(mh_tbl_j, mh_tbl));
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*mh_tbl, *rig.assets, "wp_b22", t_base_wp_mh, mut_sha), TeachingHashStatus::OK);
    EXPECT_NE(mut_sha, mh_nom_sha);
    // (e) approved pose & (f) approved path mutations change structural scene_geometry_hash (D1)
    auto rebuild_assets = [&](auto mut_fn) {
        TeachingApprovedAssetsInput ai{};
        for (const auto& re : rig.assets->recipes) ai.recipes.push_back(re.recipe);
        ai.poses = rig.assets->poses; ai.paths = rig.assets->paths;
        mut_fn(ai);
        TeachingApprovedAssetsHandle ah{};
        EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(ai, ah, &rig.pkg.safety), TeachingCatalogStatus::OK);
        return ah;
    };
    auto ah_pose = rebuild_assets([](auto& ai) { ai.poses[0].approach_speed_mm_s = 90.0; });
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *ah_pose, "wp_b22", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::OK);
    EXPECT_NE(mut_sha, nom_sha);
    auto ah_path = rebuild_assets([](auto& ai) { ai.paths[0].waypoints_xyz_rpy_mm_rad[1][0] += 0.5; });
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *ah_path, "wp_b22", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::OK);
    EXPECT_NE(mut_sha, nom_sha);
    // Self-aliasing wp_fid == out_sha
    std::string wp_alias = "wp_b22";
    ASSERT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *rig.assets, wp_alias, rig.nominal_wp_tf, wp_alias), TeachingHashStatus::OK);
    EXPECT_EQ(wp_alias, nom_sha);

    // 4) Fail-closed topology & integrity negatives
    EXPECT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *rig.assets, "base", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::INVALID_INPUT);
    EXPECT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *rig.assets, "missing_fr", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::INVALID_INPUT);
    auto non_rigid = rig.nominal_wp_tf; non_rigid[0] = 2.0;
    EXPECT_EQ(ComputeTeachingSceneGeometryHash(*rig.world, *rig.assets, "wp_b22", non_rigid, mut_sha), TeachingHashStatus::INVALID_INPUT);
    auto bad_fx_j = rig.base_world_json;
    bad_fx_j["snapshot"]["obstacles"][1]["frame_id"] = "wp_b22";
    bad_fx_j["fixtures"][0]["frame_id"] = "wp_b22";
    TeachingWorldHandle w_bad_fx{}; ASSERT_TRUE(HasherRig::BuildWorld(bad_fx_j, w_bad_fx));
    EXPECT_EQ(ComputeTeachingSceneGeometryHash(*w_bad_fx, *rig.assets, "wp_b22", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::POLICY_VIOLATION);
    auto bad_wp_j = rig.base_world_json;
    bad_wp_j["snapshot"]["obstacles"].push_back({{"obstacle_id", "obb_part_base"}, {"frame_id", "base"}, {"kind", "workpiece"}, {"center_mm", {100.0, 0.0, 100.0}}, {"half_extents_mm", {15.0, 15.0, 5.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}});
    bad_wp_j["workpieces"].push_back({{"object_id", "part_base"}, {"frame_id", "base"}, {"obstacle_id", "obb_part_base"}});
    TeachingWorldHandle w_bad_wp{}; ASSERT_TRUE(HasherRig::BuildWorld(bad_wp_j, w_bad_wp));
    EXPECT_EQ(ComputeTeachingSceneGeometryHash(*w_bad_wp, *rig.assets, "wp_b22", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::POLICY_VIOLATION);
    auto tampered_w = *rig.world; tampered_w.world_sha256[0] = (tampered_w.world_sha256[0] == 'a') ? 'b' : 'a';
    EXPECT_EQ(ComputeTeachingSceneGeometryHash(tampered_w, *rig.assets, "wp_b22", rig.nominal_wp_tf, mut_sha), TeachingHashStatus::INTEGRITY_MISMATCH);
}

TEST(TeachingContentHashUnit, CalibrationContentHashNominalOnlyAndG504) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    const auto base = rig.MakeCalibrationInput();
    std::string base_sha, det;
    ASSERT_EQ(ComputeTeachingCalibrationContentHash(base, base_sha, nullptr, &det), TeachingHashStatus::OK) << det;

    // Order-independence & identical duplicate dedup on sensor_transforms
    auto rev = base; std::reverse(rev.sensor_transforms.begin(), rev.sensor_transforms.end());
    std::string s_rev;
    ASSERT_EQ(ComputeTeachingCalibrationContentHash(rev, s_rev), TeachingHashStatus::OK);
    EXPECT_EQ(s_rev, base_sha);
    auto dup = base; dup.sensor_transforms.push_back(base.sensor_transforms.front());
    ASSERT_EQ(ComputeTeachingCalibrationContentHash(dup, s_rev), TeachingHashStatus::OK);
    EXPECT_EQ(s_rev, base_sha);
    // Conflicting duplicate sensor_id -> DUPLICATE_KEY
    dup.sensor_transforms.back().T_mount_sensor[3] += 1.0;
    EXPECT_EQ(ComputeTeachingCalibrationContentHash(dup, s_rev), TeachingHashStatus::DUPLICATE_KEY);

    // Every nominal calibration field change alters hash (G5-04)
    std::set<std::string> shas;
    auto check = [&](const char* lbl, auto fn) {
        auto c = base; fn(c);
        std::string s;
        ASSERT_EQ(ComputeTeachingCalibrationContentHash(c, s), TeachingHashStatus::OK) << lbl;
        EXPECT_NE(s, base_sha) << lbl;
        EXPECT_TRUE(shas.insert(s).second) << lbl;
    };
    check("tcp_id", [](auto& c) { c.tcp_id = "torch_alt"; });
    check("tcp_frame_flange", [](auto& c) { c.tcp_frame_id = "flange"; });
    check("tcp_rev", [](auto& c) { c.tcp_revision += 1ULL; });
    check("tcp_xyz", [](auto& c) { c.tcp_xyz_mm[2] += 0.5; });
    check("tcp_rpy", [](auto& c) { c.tcp_rpy_rad[0] += 0.01; });
    check("base_frame_id", [](auto& c) { c.base_frame_id = "cell_base"; });
    check("base_rev", [](auto& c) { c.base_frame_revision += 1ULL; });
    check("nom_T_world_base", [](auto& c) { c.nominal_T_world_base[3] += 10.0; });
    check("wp_frame_id", [](auto& c) { c.workpiece_frame_id = "wp_b22_alt"; });
    check("wp_rev", [](auto& c) { c.workpiece_frame_revision += 1ULL; });
    check("nom_T_base_wp", [](auto& c) { c.nominal_T_base_workpiece[7] += 1.0; });
    check("sensor_calib_id", [](auto& c) { c.sensor_calibration_id = "calib_v2"; });
    check("sensor_calib_rev", [](auto& c) { c.sensor_calib_revision += 1ULL; });
    check("sensor_tf", [](auto& c) { c.sensor_transforms[0].T_mount_sensor[11] += 2.0; });
    EXPECT_EQ(shas.size(), 14u);

    // Negatives
    auto bad = base; bad.tcp_frame_id = "wp_b22";
    EXPECT_EQ(ComputeTeachingCalibrationContentHash(bad, s_rev), TeachingHashStatus::INVALID_INPUT);
    bad = base; bad.workpiece_frame_id = "base";
    EXPECT_EQ(ComputeTeachingCalibrationContentHash(bad, s_rev), TeachingHashStatus::INVALID_INPUT);
    bad = base; bad.tcp_revision = 0ULL;
    EXPECT_EQ(ComputeTeachingCalibrationContentHash(bad, s_rev), TeachingHashStatus::INVALID_INPUT);
    bad = base; bad.tcp_xyz_mm[0] = 6000.0;
    EXPECT_EQ(ComputeTeachingCalibrationContentHash(bad, s_rev), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    bad = base; bad.nominal_T_base_workpiece[0] = 2.0;
    EXPECT_EQ(ComputeTeachingCalibrationContentHash(bad, s_rev), TeachingHashStatus::INVALID_INPUT);
    bad = base; bad.nominal_T_world_base[3] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputeTeachingCalibrationContentHash(bad, s_rev), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
}

TEST(TeachingContentHashUnit, RobotPackageAndVerificationPolicyHashes) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // RobotPackage hash sensitivity & negatives
    auto cin = rig.MakeContextInput();
    std::string pkg_base, s_mut, det;
    ASSERT_EQ(ComputeTeachingRobotPackageHash(rig.pkg, cin.collision_policy, pkg_base, nullptr, &det), TeachingHashStatus::OK) << det;
    auto pkg_s = rig.pkg; pkg_s.safety.sigma_min_threshold += 0.005;
    ASSERT_EQ(ComputeTeachingRobotPackageHash(pkg_s, cin.collision_policy, s_mut), TeachingHashStatus::OK);
    EXPECT_NE(s_mut, pkg_base);
    auto pkg_j = rig.pkg; pkg_j.motion.has_jerk_limits = true; pkg_j.motion.max_jerk_rad_s3.fill(10.0); pkg_j.motion.all_max_jerk_rad_s3.fill(10.0);
    ASSERT_EQ(ComputeTeachingRobotPackageHash(pkg_j, cin.collision_policy, s_mut), TeachingHashStatus::OK);
    EXPECT_NE(s_mut, pkg_base);
    auto cp_r = cin.collision_policy; cp_r.torch_radius_mm = 22.0;
    ASSERT_EQ(ComputeTeachingRobotPackageHash(rig.pkg, cp_r, s_mut), TeachingHashStatus::OK);
    EXPECT_NE(s_mut, pkg_base);
    auto cp_exp = cin.collision_policy; cp_exp.has_explicit_radii = true; cp_exp.link_count = 6u;
    for (std::size_t i = 0u; i < 6u; ++i) cp_exp.link_radii_mm[i] = 45.0;
    ASSERT_EQ(ComputeTeachingRobotPackageHash(rig.pkg, cp_exp, s_mut), TeachingHashStatus::OK);
    EXPECT_NE(s_mut, pkg_base);
    auto cp_bad = cin.collision_policy; cp_bad.torch_radius_mm = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputeTeachingRobotPackageHash(rig.pkg, cp_bad, s_mut), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    auto pkg_bad = rig.pkg; pkg_bad.kinematics.name = "CON";
    EXPECT_EQ(ComputeTeachingRobotPackageHash(pkg_bad, cin.collision_policy, s_mut), TeachingHashStatus::INVALID_INPUT);

    // VerificationPolicy hash: clock-independent on now_monotonic_ns, sensitive to policy/payload/verifier_version
    TeachingPreviewContextHandle ctx1{}, ctx_time{};
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, ctx1, &det), TeachingPreviewStatus::OK) << det;
    auto cin_time = cin; cin_time.now_monotonic_ns += 50000000ULL;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_time, ctx_time, &det), TeachingPreviewStatus::OK) << det;

    TeachingVerificationPolicyExtras ex{};
    std::string pol1, pol_time, pol_mut;
    ASSERT_EQ(ComputeTeachingVerificationPolicyHash(*ctx1, ex, pol1, nullptr, &det), TeachingHashStatus::OK) << det;
    ASSERT_EQ(ComputeTeachingVerificationPolicyHash(*ctx_time, ex, pol_time, nullptr, &det), TeachingHashStatus::OK) << det;
    EXPECT_EQ(pol1, pol_time);  // Monotonic timestamp MUST NOT leak into policy hash

    auto ex_ver = ex; ex_ver.verifier_version = "teaching-verifier/1.1";
    ASSERT_EQ(ComputeTeachingVerificationPolicyHash(*ctx1, ex_ver, pol_mut), TeachingHashStatus::OK);
    EXPECT_NE(pol_mut, pol1);

    // Optional ToolPayloadPod + RatedPayloadEnvelopePod with KSS §5.11 derating enforcement (MAJOR-3)
    robotcore::safety::ToolPayloadPod tp{}; tp.mass_kg = 3.5; tp.cog_xyz_mm = {0.0, 0.0, 80.0}; tp.principal_inertia_kgm2 = {0.02, 0.02, 0.01}; tp.load_verified = true;
    robotcore::safety::RatedPayloadEnvelopePod re{}; re.rated_mass_kg = 10.0; re.max_radial_moment_nm = 50.0; re.max_axial_moment_nm = 40.0; re.max_static_moment_nm = 60.0; re.max_flange_inertia_kgm2 = 1.0; re.min_derating_scale = 0.5;
    const auto pev = robotcore::safety::EvaluateToolPayloadEnvelope(re, tp);
    ASSERT_EQ(pev.verdict, robotcore::safety::PayloadVerdict::VALID);
    auto ex_pay = ex; ex_pay.optional_payload = &tp; ex_pay.optional_rated_envelope = &re;
    // Under-derated context (1.0 / 1.0 > pev scales) MUST fail closed with POLICY_VIOLATION
    EXPECT_EQ(ComputeTeachingVerificationPolicyHash(*ctx1, ex_pay, pol_mut, nullptr, &det), TeachingHashStatus::POLICY_VIOLATION);
    // Properly derated context PASSES and produces distinct verification_policy_hash
    auto cin_der = cin; cin_der.payload_velocity_scale = pev.velocity_scale; cin_der.payload_accel_jerk_scale = pev.accel_jerk_scale;
    TeachingPreviewContextHandle ctx_der{};
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_der, ctx_der, &det), TeachingPreviewStatus::OK) << det;
    ASSERT_EQ(ComputeTeachingVerificationPolicyHash(*ctx_der, ex_pay, pol_mut, nullptr, &det), TeachingHashStatus::OK) << det;
    EXPECT_NE(pol_mut, pol1);

    // Standalone payload & envelope physical bounds / non-physical inertia / overload negatives
    auto tp_unv = tp; tp_unv.load_verified = false;
    auto ex_unv = ex; ex_unv.optional_payload = &tp_unv;
    EXPECT_EQ(ComputeTeachingVerificationPolicyHash(*ctx1, ex_unv, pol_mut), TeachingHashStatus::POLICY_VIOLATION);
    auto tp_nonphys = tp; tp_nonphys.mass_kg = 0.0; tp_nonphys.principal_inertia_kgm2 = {1.0, 0.0, 0.0};
    auto ex_np = ex; ex_np.optional_payload = &tp_nonphys;
    EXPECT_EQ(ComputeTeachingVerificationPolicyHash(*ctx1, ex_np, pol_mut), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    auto tp_tri = tp; tp_tri.principal_inertia_kgm2 = {10.0, 1.0, 1.0};
    auto ex_tri = ex; ex_tri.optional_payload = &tp_tri;
    EXPECT_EQ(ComputeTeachingVerificationPolicyHash(*ctx1, ex_tri, pol_mut), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    auto re_big = re; re_big.rated_mass_kg = 2.0e6;
    auto ex_rebig = ex; ex_rebig.optional_rated_envelope = &re_big;
    EXPECT_EQ(ComputeTeachingVerificationPolicyHash(*ctx1, ex_rebig, pol_mut), TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE);
    auto tp_over = tp; tp_over.mass_kg = 25.0;
    auto ex_over = ex_pay; ex_over.optional_payload = &tp_over;
    EXPECT_EQ(ComputeTeachingVerificationPolicyHash(*ctx_der, ex_over, pol_mut), TeachingHashStatus::POLICY_VIOLATION);

    // Order-invariance on workspace zones (cartesian + axis) and submit_rules
    auto cin_z1 = cin;
    cin_z1.zones.cartesian_count = 2u;
    cin_z1.zones.cartesian[1] = cin_z1.zones.cartesian[0]; cin_z1.zones.cartesian[1].id = 2u; cin_z1.zones.cartesian[1].max_xyz_mm[2] = 2400.0;
    cin_z1.zones.axis_count = 2u;
    cin_z1.zones.axis[0].id = 10u; cin_z1.zones.axis[0].mode = robotcore::safety::ZoneMode::INSIDE_PERMITTED; cin_z1.zones.axis[0].axis_mask = 1u;
    cin_z1.zones.axis[0].min_rad.fill(-3.0); cin_z1.zones.axis[0].max_rad.fill(3.0);
    cin_z1.zones.axis[1] = cin_z1.zones.axis[0]; cin_z1.zones.axis[1].id = 20u; cin_z1.zones.axis[1].axis_mask = 2u;
    SubmitIoRule r1{}; r1.rule_id = "rule_a"; r1.op = SubmitRuleOp::COPY_IN; r1.in_a = 1u; r1.target_out_pin = 1u; r1.raw_statement = "OUT[1]=IN[1]";
    SubmitIoRule r2{}; r2.rule_id = "rule_b"; r2.op = SubmitRuleOp::COPY_IN; r2.in_a = 2u; r2.target_out_pin = 2u; r2.raw_statement = "OUT[2]=IN[2]";
    cin_z1.submit_rules = {r1, r2};
    auto cin_z2 = cin_z1;
    std::swap(cin_z2.zones.cartesian[0], cin_z2.zones.cartesian[1]);
    std::swap(cin_z2.zones.axis[0], cin_z2.zones.axis[1]);
    std::swap(cin_z2.submit_rules[0], cin_z2.submit_rules[1]);
    TeachingPreviewContextHandle ctx_z1{}, ctx_z2{};
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_z1, ctx_z1, &det), TeachingPreviewStatus::OK) << det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_z2, ctx_z2, &det), TeachingPreviewStatus::OK) << det;
    std::string pz1, pz2;
    ASSERT_EQ(ComputeTeachingVerificationPolicyHash(*ctx_z1, ex, pz1), TeachingHashStatus::OK);
    ASSERT_EQ(ComputeTeachingVerificationPolicyHash(*ctx_z2, ex, pz2), TeachingHashStatus::OK);
    EXPECT_EQ(pz1, pz2);
    EXPECT_NE(pz1, pol1);

    // Tampered context rejected
    auto tampered_ctx = *ctx1; tampered_ctx.collision_policy.safety_margin_mm = 0.0;
    EXPECT_EQ(ComputeTeachingVerificationPolicyHash(tampered_ctx, ex, pol_mut), TeachingHashStatus::INTEGRITY_MISMATCH);
}

TEST(TeachingContentHashUnit, DraftSha256ParityAndTamperDetection) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    std::string sha, canon, det;
    ASSERT_EQ(ComputeTeachingDraftSha256(rig.lowered_1s, *rig.world, *rig.catalog, *rig.assets, sha, &canon, &det), TeachingHashStatus::OK) << det;
    EXPECT_EQ(sha, rig.lowered_1s.draft_sha256);

    // Also computes cleanly when draft_sha256 is empty
    auto empty_draft = rig.lowered_1s; empty_draft.draft_sha256.clear();
    std::string sha_fresh;
    ASSERT_EQ(ComputeTeachingDraftSha256(empty_draft, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::OK);
    EXPECT_EQ(sha_fresh, rig.lowered_1s.draft_sha256);

    // Direct tamper on burst_ir fields (leaving semantic & native JSON untouched!) MUST fail closed (MAJOR-2)
    auto ir_tamper = rig.lowered_1s;
    ir_tamper.burst_ir.blocks[0].motion_segments[0].target_xyz_rpy_mm_rad[0] += 0.25;
    EXPECT_EQ(ComputeTeachingDraftSha256(ir_tamper, *rig.world, *rig.catalog, *rig.assets, sha_fresh, nullptr, &det), TeachingHashStatus::INTEGRITY_MISMATCH);
    EXPECT_TRUE(sha_fresh.empty());
    auto ir_qnan = rig.lowered_1s; ir_qnan.burst_ir.blocks[0].motion_segments[0].target_q_rad[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputeTeachingDraftSha256(ir_qnan, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
    auto ir_aux = rig.lowered_1s; ir_aux.burst_ir.blocks[0].motion_segments[0].aux_xyz_rpy_mm_rad[0] = 5.0;
    EXPECT_EQ(ComputeTeachingDraftSha256(ir_aux, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
    auto ir_wv = rig.lowered_1s; ir_wv.burst_ir.blocks[0].motion_segments[0].weave.pattern = welding::WeavePattern::TRIANGULAR;
    EXPECT_EQ(ComputeTeachingDraftSha256(ir_wv, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
    auto ir_wnan = rig.lowered_1s; ir_wnan.burst_ir.blocks[0].motion_segments[0].weave.amplitude_mm = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputeTeachingDraftSha256(ir_wnan, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
    auto ir_bweld = rig.lowered_1s; ir_bweld.burst_ir.blocks[0].weld.recipe_id = "mig_steel";
    EXPECT_EQ(ComputeTeachingDraftSha256(ir_bweld, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
    auto ir_wseg = rig.lowered_1s; ir_wseg.burst_ir.blocks[1].motion_segments.push_back(ir_wseg.burst_ir.blocks[0].motion_segments[0]);
    EXPECT_EQ(ComputeTeachingDraftSha256(ir_wseg, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);

    // Self-aliasing ComputeTeachingDraftSha256(..., prog.draft_sha256) MUST pass on valid & FAIL on tampered (MAJOR-1)
    auto alias_ok = rig.lowered_1s;
    ASSERT_EQ(ComputeTeachingDraftSha256(alias_ok, *rig.world, *rig.catalog, *rig.assets, alias_ok.draft_sha256), TeachingHashStatus::OK);
    EXPECT_EQ(alias_ok.draft_sha256, rig.lowered_1s.draft_sha256);
    auto alias_bad = rig.lowered_1s;
    alias_bad.draft_sha256 = std::string(64u, '0');
    EXPECT_EQ(ComputeTeachingDraftSha256(alias_bad, *rig.world, *rig.catalog, *rig.assets, alias_bad.draft_sha256), TeachingHashStatus::INTEGRITY_MISMATCH);
    EXPECT_TRUE(alias_bad.draft_sha256.empty());

    // Tampered draft_sha256, source_map, recipe_content_hash, native JSON
    auto bad_d = rig.lowered_1s; bad_d.draft_sha256[0] = (bad_d.draft_sha256[0] == '0') ? '1' : '0';
    EXPECT_EQ(ComputeTeachingDraftSha256(bad_d, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
    auto bad_sm = rig.lowered_1s; bad_sm.source_map[0].semantic_node_id = "s9";
    EXPECT_EQ(ComputeTeachingDraftSha256(bad_sm, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
    auto bad_rh = rig.lowered_1s; bad_rh.recipe_content_hash[0] = (bad_rh.recipe_content_hash[0] == 'a') ? 'b' : 'a';
    EXPECT_EQ(ComputeTeachingDraftSha256(bad_rh, *rig.world, *rig.catalog, *rig.assets, sha_fresh), TeachingHashStatus::INTEGRITY_MISMATCH);
}

TEST(TeachingContentHashUnit, EndToEndPreviewHashZeroSelfHashAnd481FailClosedD2) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    const auto cin = rig.MakeContextInput();
    TeachingPreviewContextHandle ctx{}; std::string det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, ctx, &det), TeachingPreviewStatus::OK) << det;

    // Live 65-pose SH07 verification on 2-seam lowered program
    TeachingEnvelopeReport env{};
    BurstPreflightResult pf{};
    ASSERT_EQ(VerifyTeachingEnvelopeOffline(ctx, rig.lowered_2s.burst_ir, &rig.lowered_2s.source_map, env, &pf), TemplateGateStatus::OK)
        << env.base.diagnostic_code << ": " << env.base.detail;

    // Build expected timeline markers from ValidateTeachingRestrictedIr with sample_index monotonic
    RestrictedIrReport ir_rep{};
    ASSERT_EQ(ValidateTeachingRestrictedIr(rig.lowered_2s.burst_ir, *ctx, &rig.lowered_2s.source_map, ir_rep), RestrictedIrStatus::OK);
    auto markers = ir_rep.simulation_markers;
    for (std::size_t i = 0u; i < markers.size(); ++i) markers[i].sample_index = static_cast<uint64_t>((i + 1u) * (pf.samples.size() / (markers.size() + 1u)));

    const auto calib = rig.MakeCalibrationInput();
    TeachingPreviewHashInput hin{};
    hin.context = ctx.get();
    hin.lowered_program = &rig.lowered_2s;
    hin.preflight = &pf;
    hin.envelope = &env;
    hin.optional_calibration = &calib;
    hin.optional_markers = &markers;

    TeachingPreviewHashResult res{};
    std::string preimage_json;
    ASSERT_EQ(ComputeTeachingPreviewHash(hin, res, &preimage_json, &det), TeachingHashStatus::OK) << det;
    EXPECT_TRUE(IsValidTeachingSha256Hex64(res.preview_hash));
    EXPECT_TRUE(IsValidTeachingSha256Hex64(res.trajectory_digest_sha256));
    EXPECT_EQ(res.draft_sha256, rig.lowered_2s.draft_sha256);
    EXPECT_EQ(res.pins.recipe_content_hash, rig.lowered_2s.recipe_content_hash);
    EXPECT_EQ(res.pins.skill_catalog_hash, rig.catalog->catalog_sha256);
    EXPECT_EQ(res.pins.execution_backend, kTeachingArtifactBackendSimOnly);

    // D2 Zero self-hash proof: "preview_hash" key MUST NOT exist anywhere in preimage_json
    EXPECT_EQ(preimage_json.find("preview_hash"), std::string::npos);
    const auto pre_doc = nlohmann::json::parse(preimage_json);
    EXPECT_FALSE(JsonContainsKeyRecursive(pre_doc, "preview_hash"));
    EXPECT_EQ(ComputeSha256Hex(preimage_json.data(), preimage_json.size()), res.preview_hash);

    // Self-aliasing safety: optional_expected_pins = &res.pins
    TeachingPreviewHashInput hin_alias = hin;
    hin_alias.optional_expected_pins = &res.pins;
    TeachingPreviewHashResult res_alias = res;
    ASSERT_EQ(ComputeTeachingPreviewHash(hin_alias, res_alias, nullptr, &det), TeachingHashStatus::OK) << det;
    EXPECT_EQ(res_alias.preview_hash, res.preview_hash);

    // CF05 Bridge: feed real preview_hash into BuildTeachingPreviewDiagnosticJson -> PASS with matching preview_hash
    TeachingDiagnosticBuildInput din{};
    din.operation_id = "op_cf07_e2e_01";
    din.world_id = ctx->world->world_id;
    din.world_revision = ctx->world->revision;
    din.draft_sha256 = res.draft_sha256;
    din.preview_hash = res.preview_hash;
    din.source_map = &rig.lowered_2s.source_map;
    din.envelope = {env.base.nominal_checked, static_cast<uint8_t>(env.base.corners_checked), env.base.failed_corner_index, env.base.all_clear};
    din.immutable_context_pins_match = (VerifyTeachingExecutionPinsMatch(res.pins, res.pins) == TeachingHashStatus::OK);
    din.visual_trace_ref = "trace_cf07_01";
    std::string diag_json, diag_err;
    ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf, din, diag_json, nullptr, &diag_err)) << diag_err;
    const auto diag_doc = nlohmann::json::parse(diag_json);
    EXPECT_EQ(diag_doc["result"], "PASS");
    EXPECT_EQ(diag_doc["diagnostic_code"], "PREVIEW_PASS");
    EXPECT_EQ(diag_doc["preview_hash"], res.preview_hash);

    // Sensitivity: mutating trajectory sample or timeline marker changes trajectory_digest & preview_hash
    auto pf_mut = pf; pf_mut.samples[0].q_rad[0] += 1.0e-5;
    TeachingPreviewHashInput hin_sm = hin; hin_sm.preflight = &pf_mut;
    TeachingPreviewHashResult res_sm{};
    ASSERT_EQ(ComputeTeachingPreviewHash(hin_sm, res_sm), TeachingHashStatus::OK);
    EXPECT_NE(res_sm.trajectory_digest_sha256, res.trajectory_digest_sha256);
    EXPECT_NE(res_sm.preview_hash, res.preview_hash);

    auto mk_mut = markers; mk_mut[0].sample_index += 1ULL;
    TeachingPreviewHashInput hin_mk = hin; hin_mk.optional_markers = &mk_mut;
    TeachingPreviewHashResult res_mk{};
    ASSERT_EQ(ComputeTeachingPreviewHash(hin_mk, res_mk), TeachingHashStatus::OK);
    EXPECT_NE(res_mk.trajectory_digest_sha256, res.trajectory_digest_sha256);
    EXPECT_NE(res_mk.preview_hash, res.preview_hash);

    // optional_markers == nullptr vs non-null both valid and produce distinct preview_hash
    TeachingPreviewHashInput hin_nomk = hin; hin_nomk.optional_markers = nullptr;
    TeachingPreviewHashResult res_nomk{};
    ASSERT_EQ(ComputeTeachingPreviewHash(hin_nomk, res_nomk), TeachingHashStatus::OK);
    EXPECT_NE(res_nomk.preview_hash, res.preview_hash);

    // optional_calibration mismatching context fails closed with INTEGRITY_MISMATCH
    auto bad_calib = calib; bad_calib.tcp_xyz_mm[0] += 5.0;
    TeachingPreviewHashInput hin_badc = hin; hin_badc.optional_calibration = &bad_calib;
    TeachingPreviewHashResult res_badc{};
    EXPECT_EQ(ComputeTeachingPreviewHash(hin_badc, res_badc), TeachingHashStatus::INTEGRITY_MISMATCH);
    EXPECT_TRUE(res_badc.preview_hash.empty());

    // Exhaustive §4.8.1 fail-closed negative matrix (every check MUST reject & leave preview_hash empty)
    auto expect_reject = [&](const char* lbl, TeachingHashStatus exp_st, auto mut_fn) {
        auto ctx_c = *ctx; auto prog_c = rig.lowered_2s; auto pf_c = pf; auto env_c = env; auto mk_c = markers; auto exp_p = res.pins;
        TeachingPreviewHashInput in_c = hin;
        in_c.context = &ctx_c; in_c.lowered_program = &prog_c; in_c.preflight = &pf_c; in_c.envelope = &env_c; in_c.optional_markers = &mk_c; in_c.optional_expected_pins = &exp_p;
        mut_fn(in_c, ctx_c, prog_c, pf_c, env_c, mk_c, exp_p);
        TeachingPreviewHashResult out_c{}; std::string out_p, out_d;
        EXPECT_EQ(ComputeTeachingPreviewHash(in_c, out_c, &out_p, &out_d), exp_st) << lbl << " (got detail=" << out_d << ")";
        EXPECT_TRUE(out_c.preview_hash.empty() && out_p.empty()) << lbl;
    };
    expect_reject("null_ctx", TeachingHashStatus::INVALID_INPUT, [](auto& in, auto&, auto&, auto&, auto&, auto&, auto&) { in.context = nullptr; });
    expect_reject("tampered_ctx", TeachingHashStatus::INTEGRITY_MISMATCH, [](auto&, auto& c, auto&, auto&, auto&, auto&, auto&) { c.is_t1_mode = false; });
    expect_reject("empty_draft_sha", TeachingHashStatus::INTEGRITY_MISMATCH, [](auto&, auto&, auto& p, auto&, auto&, auto&, auto&) { p.draft_sha256.clear(); });
    expect_reject("pf_status_bad", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.status = BurstPreflightStatus::COLLISION_REJECTED; });
    expect_reject("pf_stage_bad", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.failed_stage = BurstPreflightStage::P4_COLLISION; });
    expect_reject("pf_world_bad", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.world_status = TeachingWorldStatus::WORLD_STALE; });
    expect_reject("pf_conflict_mask", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.conflict_out_mask64 = 1ULL; });
    expect_reject("ev_failed_sample", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.has_failed_sample = true; });
    expect_reject("samples_mismatch", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.samples.pop_back(); });
    expect_reject("env_bursts_mismatch", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto&, auto& e2, auto&, auto&) { e2.nominal_bursts = 3u; });
    expect_reject("sample_span_unmapped", TeachingHashStatus::INTEGRITY_MISMATCH, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { SetSpanId(pf2.samples[0].span, "bogus_node"); });
    expect_reject("sample_span_dialect", TeachingHashStatus::INTEGRITY_MISMATCH, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.samples[0].span.dialect = SourceDialect::KRL_SRC; });
    expect_reject("env_corners_63", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto&, auto& e2, auto&, auto&) { e2.base.corners_checked = 63u; });
    expect_reject("env_not_nominal", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto&, auto& e2, auto&, auto&) { e2.base.nominal_checked = false; });
    expect_reject("env_not_all_clear", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto&, auto& e2, auto&, auto&) { e2.base.all_clear = false; });
    expect_reject("env_failed_corner", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto&, auto& e2, auto&, auto&) { e2.base.failed_corner_index = 7; });
    expect_reject("col_not_clear", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.collision.verdict = CollisionVerdict::OBB_COLLISION; });
    expect_reject("col_clear_dirty_id", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.collision.colliding_id = "obb_clamp_C"; });
    expect_reject("col_clear_dirty_link", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.collision.link_index = 2; });
    expect_reject("col_prefix_scope", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.clearance_scope = DiagnosticClearanceScope::CHECKED_PREFIX; });
    expect_reject("col_sentinel", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.min_clearance_mm = 1.0e9; pf2.evidence.collision.min_clearance_mm = 1.0e9; });
    expect_reject("col_neg_clearance", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.min_clearance_mm = -0.1; pf2.evidence.collision.min_clearance_mm = -0.1; });
    expect_reject("col_env_inconsistent", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto&, auto& e2, auto&, auto&) { e2.min_clearance_mm += 2.0; });
    expect_reject("zone_violation", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION; });
    expect_reject("zone_unconfigured", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.zones_configured = false; });
    expect_reject("shield_clamp", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.shield_verdict = robotcore::safety::Verdict::CLAMP; });
    expect_reject("shield_reject", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.shield_verdict = robotcore::safety::Verdict::REJECT; });
    expect_reject("shield_code_nz", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.shield_violation_code = 4u; });
    expect_reject("singularity_off", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.evidence.singularity_check_enabled = false; });
    expect_reject("t1_incompatible", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto&, auto&, auto&) { pf2.is_t1_compatible = false; });
    expect_reject("t1_over_250", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto& pf2, auto& e2, auto&, auto&) { pf2.max_tcp_speed_mm_s = 250.001; e2.max_tcp_speed_mm_s = 250.001; });
    expect_reject("verified_recipe_mismatch", TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, [](auto&, auto&, auto&, auto&, auto& e2, auto&, auto&) { e2.verified_recipe_ids.pop_back(); });
    expect_reject("marker_count_mismatch", TeachingHashStatus::INTEGRITY_MISMATCH, [](auto&, auto&, auto&, auto&, auto&, auto& mk2, auto&) { mk2.pop_back(); });
    expect_reject("marker_non_monotonic", TeachingHashStatus::INVALID_INPUT, [](auto&, auto&, auto&, auto&, auto&, auto& mk2, auto&) { if (mk2.size() >= 2u) mk2[1].sample_index = mk2[0].sample_index - 1ULL; });
    expect_reject("expected_pin_drift", TeachingHashStatus::INTEGRITY_MISMATCH, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& ep) { ep.calibration_content_hash[0] = (ep.calibration_content_hash[0] == 'a') ? 'b' : 'a'; });
    expect_reject("expected_backend_bad", TeachingHashStatus::POLICY_VIOLATION, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& ep) { ep.execution_backend = "REAL_HW"; });
}

// ============================================================================
// GROUP 2: PROPERTY TESTS
// ============================================================================

TEST(TeachingContentHashProperty, PermutationOrderInvarianceAndZeroSignNormalization) {
    // 1) All 24 key permutations of a 4-key JSON object produce identical canonical JSON & SHA-256
    std::vector<std::pair<std::string, std::string>> kv = {{"d", "1.5"}, {"a", "[3,2,1]"}, {"c", "{\"y\":-0.0,\"x\":true}"}, {"b", "\"str\""}};
    std::sort(kv.begin(), kv.end());
    std::string ref_c, ref_sha;
    int perms = 0;
    do {
        std::string raw = "{";
        for (std::size_t i = 0u; i < kv.size(); ++i) { if (i > 0u) raw += ","; raw += "\"" + kv[i].first + "\":" + kv[i].second; }
        raw += "}";
        std::string c, s;
        ASSERT_EQ(CanonicalizeTeachingJsonStrict(raw, c, &s), TeachingHashStatus::OK);
        if (perms == 0) { ref_c = c; ref_sha = s; } else { EXPECT_EQ(c, ref_c); EXPECT_EQ(s, ref_sha); }
        ++perms;
    } while (std::next_permutation(kv.begin(), kv.end()));
    EXPECT_EQ(perms, 24);

    // 2) All 6 permutations of 3 WeldRecipes produce identical recipe_content_hash
    std::vector<welding::WeldRecipe> r3 = {MakeValidRecipe("r_a"), MakeValidRecipe("r_b"), MakeValidRecipe("r_c")};
    r3[1].voltage_v = 22.0; r3[2].current_a = 210.0;
    std::vector<std::size_t> idx{0u, 1u, 2u};
    std::string rec_ref;
    int rperms = 0;
    do {
        std::vector<welding::WeldRecipe> p = {r3[idx[0]], r3[idx[1]], r3[idx[2]]};
        std::string s;
        ASSERT_EQ(ComputeTeachingRecipeContentHash(p, s), TeachingHashStatus::OK);
        if (rperms == 0) rec_ref = s; else EXPECT_EQ(s, rec_ref);
        ++rperms;
    } while (std::next_permutation(idx.begin(), idx.end()));
    EXPECT_EQ(rperms, 6);

    // 3) Trajectory digest -0.0 == +0.0 invariance and sample order sensitivity
    BurstTrajectorySamplePod s0{}, s1{};
    s0.q_rad[1] = -0.0; s0.q_rad[2] = 0.25; s0.path_s_mm = -0.0; SetSpanId(s0.span, "n1");
    s1.q_rad[0] = 0.1; s1.q_rad[2] = 0.30; s1.path_s_mm = 5.0; SetSpanId(s1.span, "n2");
    auto s0_pos = s0; s0_pos.q_rad[1] = 0.0; s0_pos.path_s_mm = 0.0;
    std::string td_neg, td_pos, td_rev;
    ASSERT_EQ(ComputeTeachingTrajectoryDigest({s0, s1}, nullptr, td_neg), TeachingHashStatus::OK);
    ASSERT_EQ(ComputeTeachingTrajectoryDigest({s0_pos, s1}, nullptr, td_pos), TeachingHashStatus::OK);
    ASSERT_EQ(ComputeTeachingTrajectoryDigest({s1, s0}, nullptr, td_rev), TeachingHashStatus::OK);
    EXPECT_EQ(td_neg, td_pos);
    EXPECT_NE(td_rev, td_pos);
}

TEST(TeachingContentHashProperty, Exhaustive128MaskExecutionPinMatchOracle) {
    const TeachingExecutionPins base{
        std::string(64u, '1'), std::string(64u, '2'), std::string(64u, '3'),
        std::string(64u, '4'), std::string(64u, '5'), std::string(64u, '6'), kTeachingArtifactBackendSimOnly
    };
    const char* kNames[6] = {"scene_geometry_hash", "recipe_content_hash", "robot_package_hash",
                             "skill_catalog_hash", "verification_policy_hash", "calibration_content_hash"};
    for (uint32_t mask = 0u; mask < 128u; ++mask) {
        auto act = base;
        auto flip = [](std::string& h) { h[0] = (h[0] == 'a') ? 'b' : 'a'; };
        if (mask & 1u) flip(act.scene_geometry_hash);
        if (mask & 2u) flip(act.recipe_content_hash);
        if (mask & 4u) flip(act.robot_package_hash);
        if (mask & 8u) flip(act.skill_catalog_hash);
        if (mask & 16u) flip(act.verification_policy_hash);
        if (mask & 32u) flip(act.calibration_content_hash);
        if (mask & 64u) act.execution_backend = "REAL_HW";

        std::string field;
        const auto st = VerifyTeachingExecutionPinsMatch(base, act, &field);
        if (mask == 0u) {
            EXPECT_EQ(st, TeachingHashStatus::OK);
            EXPECT_TRUE(field.empty());
        } else if (mask & 64u) {
            EXPECT_EQ(st, TeachingHashStatus::POLICY_VIOLATION) << "mask=" << mask;
            EXPECT_EQ(field, "execution_backend") << "mask=" << mask;
        } else {
            EXPECT_EQ(st, TeachingHashStatus::INTEGRITY_MISMATCH) << "mask=" << mask;
            int first_bit = 0; while (((mask >> first_bit) & 1u) == 0u) ++first_bit;
            EXPECT_EQ(field, kNames[first_bit]) << "mask=" << mask;
        }
    }
    // Malformed hex rejected with INVALID_INPUT
    auto bad_hex = base; bad_hex.scene_geometry_hash = "NOT_A_VALID_SHA256";
    std::string field;
    EXPECT_EQ(VerifyTeachingExecutionPinsMatch(base, bad_hex, &field), TeachingHashStatus::INVALID_INPUT);
}

// ============================================================================
// GROUP 3: FUZZ TESTS (>= 10,000 DETERMINISTIC ITERATIONS)
// ============================================================================

TEST(TeachingContentHashFuzz, Deterministic12000MutationFuzzZeroCrashZeroBypass) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    const auto base_calib = rig.MakeCalibrationInput();
    const auto base_recipe = MakeValidRecipe("fuzz_rec");
    const std::string base_json = GoldenWorldB22Json();

    std::mt19937_64 rng(0xCF07B420261217ULL);
    std::array<uint32_t, 10> mode_hits{};
    constexpr int kIters = 12000;
    int valid_json_hits = 0;

    for (int iter = 0; iter < kIters; ++iter) {
        const std::size_t mode = static_cast<std::size_t>(iter % 10);
        ++mode_hits[mode];
        std::string out_c, out_sha, det;
        if (mode == 0u) {
            // Mutate random bytes in JSON
            std::string s = base_json;
            const std::size_t pos = static_cast<std::size_t>(rng() % s.size());
            s[pos] = static_cast<char>(rng() & 0xFFu);
            const auto st = CanonicalizeTeachingJsonStrict(s, out_c, &out_sha, &det);
            if (st == TeachingHashStatus::OK) { ++valid_json_hits; EXPECT_TRUE(IsValidTeachingSha256Hex64(out_sha)); }
            else { EXPECT_TRUE(out_c.empty() && out_sha.empty()); }
        } else if (mode == 1u) {
            // Random invalid UTF-8 / BOM / NUL / duplicate key / deep nesting injections
            const uint64_t pick = rng() % 5u;
            std::string bad = (pick == 0u) ? ("\xEF\xBB\xBF{}") : (pick == 1u) ? std::string("{\"a\":\"\0\"}", 9) :
                              (pick == 2u) ? "{\"k\":1,\"k\":2}" : (pick == 3u) ? "{\"x\":1e309}" : (std::string(66u, '[') + std::string(66u, ']'));
            EXPECT_NE(CanonicalizeTeachingJsonStrict(bad, out_c, &out_sha, &det), TeachingHashStatus::OK);
            EXPECT_TRUE(out_c.empty() && out_sha.empty());
        } else if (mode == 2u) {
            // Random valid nested JSON objects with shuffled keys -> verify idempotence
            std::string s = "{\"b\":" + std::to_string(static_cast<int64_t>(rng() % 100000ULL) - 50000LL) +
                            ",\"a\":" + ((rng() & 1u) ? "-0.0" : "0.0") + ",\"c\":[\"" + std::to_string(rng() % 999u) + "\"]}";
            ASSERT_EQ(CanonicalizeTeachingJsonStrict(s, out_c, &out_sha, &det), TeachingHashStatus::OK);
            std::string c2, s2;
            ASSERT_EQ(CanonicalizeTeachingJsonStrict(out_c, c2, &s2), TeachingHashStatus::OK);
            EXPECT_EQ(c2, out_c); EXPECT_EQ(s2, out_sha);
        } else if (mode == 3u) {
            // WeldRecipe fuzz (NaN / negative / extreme / valid)
            auto r = base_recipe;
            const uint64_t pick = rng() % 4u;
            if (pick == 0u) r.voltage_v = std::numeric_limits<double>::quiet_NaN();
            else if (pick == 1u) r.travel_speed_mm_s = -1.0;
            else if (pick == 2u) r.recipe_id = "COM1";
            else r.current_a = 100.0 + static_cast<double>(rng() % 200u);
            const auto st = ComputeTeachingRecipeContentHash({r}, out_sha, &out_c, &rig.pkg.safety, &det);
            if (pick < 3u) { EXPECT_NE(st, TeachingHashStatus::OK); EXPECT_TRUE(out_sha.empty() && out_c.empty()); }
            else { EXPECT_EQ(st, TeachingHashStatus::OK); EXPECT_TRUE(IsValidTeachingSha256Hex64(out_sha)); }
        } else if (mode == 4u) {
            // Calibration non-rigid / NaN / bad ID fuzz
            auto c = base_calib;
            const uint64_t pick = rng() % 4u;
            constexpr std::size_t kRotIdx[9] = {0u, 1u, 2u, 4u, 5u, 6u, 8u, 9u, 10u};
            if (pick == 0u) c.nominal_T_base_workpiece[kRotIdx[static_cast<std::size_t>(rng() % 9u)]] += 0.35;
            else if (pick == 1u) c.tcp_xyz_mm[static_cast<std::size_t>(rng() % 3u)] = std::numeric_limits<double>::infinity();
            else if (pick == 2u) c.sensor_calib_revision = 0ULL;
            else c.workpiece_frame_id = "base";
            EXPECT_NE(ComputeTeachingCalibrationContentHash(c, out_sha, &out_c, &det), TeachingHashStatus::OK);
            EXPECT_TRUE(out_sha.empty() && out_c.empty());
        } else if (mode == 5u) {
            // Trajectory sample NaN / unterminated span / bad marker fuzz
            BurstTrajectorySamplePod smp{};
            const uint64_t pick = rng() % 3u;
            if (pick == 0u) smp.q_rad[static_cast<std::size_t>(rng() % 11u)] = std::numeric_limits<double>::quiet_NaN();
            else if (pick == 1u) smp.path_s_mm = std::numeric_limits<double>::infinity();
            else std::memset(smp.span.node_id, 'A', sizeof(smp.span.node_id));  // no NUL terminator
            EXPECT_NE(ComputeTeachingTrajectoryDigest({smp}, nullptr, out_sha, &det), TeachingHashStatus::OK);
            EXPECT_TRUE(out_sha.empty());
        } else if (mode == 6u) {
            // Timeline marker invalid kind / out-of-range sample_index / bad ID
            BurstTrajectorySamplePod smp{}; SetSpanId(smp.span, "n1");
            TeachingSimulationTimelineMarker m{}; m.recipe_id = "mig_steel"; m.native_node_id = "s3_on";
            const uint64_t pick = rng() % 3u;
            if (pick == 0u) m.sample_index = 99ULL;
            else if (pick == 1u) m.recipe_id = "NUL";
            else m.kind = static_cast<SimulationMarkerKind>(9u);
            std::vector<TeachingSimulationTimelineMarker> ms{m};
            EXPECT_NE(ComputeTeachingTrajectoryDigest({smp}, &ms, out_sha, &det), TeachingHashStatus::OK);
            EXPECT_TRUE(out_sha.empty());
        } else if (mode == 7u) {
            // Native SkillFlow fuzz: wrong schema or garbage
            std::string bad_sf = (rng() & 1u) ? "{\"schema_version\":\"skill-flow/2.0\"}" : "{\"schema_version\":\"skill-flow/1.0\",";
            EXPECT_NE(ComputeTeachingNativeSkillFlowHash(bad_sf, out_c, out_sha, &det), TeachingHashStatus::OK);
            EXPECT_TRUE(out_c.empty() && out_sha.empty());
        } else if (mode == 8u) {
            // StringSet fuzz: invalid bytes / empty strings
            std::vector<std::string> ss, res_s;
            ss.push_back((rng() & 1u) ? "" : "\xFF\xFE");
            EXPECT_NE(CanonicalizeTeachingStringSet(ss, res_s, &det), TeachingHashStatus::OK);
            EXPECT_TRUE(res_s.empty());
        } else {
            // Pin verification fuzz: random single-char tamper -> never returns OK
            TeachingExecutionPins p1{std::string(64u, 'a'), std::string(64u, 'b'), std::string(64u, 'c'),
                                     std::string(64u, 'd'), std::string(64u, 'e'), std::string(64u, 'f'), kTeachingArtifactBackendSimOnly};
            auto p2 = p1;
            const std::size_t idx_c = static_cast<std::size_t>(rng() % 64u);
            const uint64_t which = rng() % 7u;
            if (which == 0u) p2.scene_geometry_hash[idx_c] = '0';
            else if (which == 1u) p2.recipe_content_hash[idx_c] = '0';
            else if (which == 2u) p2.robot_package_hash[idx_c] = '0';
            else if (which == 3u) p2.skill_catalog_hash[idx_c] = '0';
            else if (which == 4u) p2.verification_policy_hash[idx_c] = '0';
            else if (which == 5u) p2.calibration_content_hash[idx_c] = '0';
            else p2.execution_backend = "UNKNOWN";
            EXPECT_NE(VerifyTeachingExecutionPinsMatch(p1, p2, &det), TeachingHashStatus::OK);
        }
    }
    for (std::size_t m = 0u; m < mode_hits.size(); ++m) EXPECT_EQ(mode_hits[m], 1200u) << "mode=" << m;
    (void)valid_json_hits;
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS
// ============================================================================

TEST(TeachingContentHashTiming, BoundedLatencyBenchmarks) {
    HasherRig rig;
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    const auto cin = rig.MakeContextInput();
    TeachingPreviewContextHandle ctx{};
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, ctx), TeachingPreviewStatus::OK);
    const auto calib = rig.MakeCalibrationInput();
    const std::string world_raw = GoldenWorldB22Json();
    std::vector<welding::WeldRecipe> recs = {MakeValidRecipe("mig_steel"), MakeValidRecipe("mig_steel_alt")};
    std::vector<BurstTrajectorySamplePod> samples(500u);
    for (std::size_t i = 0u; i < samples.size(); ++i) {
        samples[i].q_rad[0] = 0.001 * static_cast<double>(i);
        samples[i].path_s_mm = 0.5 * static_cast<double>(i);
        SetSpanId(samples[i].span, "s3_001");
    }

    auto measure = [](const char* name, int iters, double max_p50_us, double max_p99_us, auto fn) {
        std::vector<double> us; us.reserve(static_cast<std::size_t>(iters));
        for (int w = 0; w < 5; ++w) fn();  // warmup
        for (int i = 0; i < iters; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            fn();
            const auto t1 = std::chrono::steady_clock::now();
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        const double p50 = us[us.size() / 2u];
        const double p99 = us[(us.size() * 99u) / 100u];
        std::cout << "[CF07 TIMING] " << name << ": n=" << iters << " p50=" << p50 << " us p99=" << p99 << " us\n";
        EXPECT_LT(p50, max_p50_us) << name;
        EXPECT_LT(p99, max_p99_us) << name;
    };

    measure("canonicalize_world_b22_us", 1000, 500.0, 2500.0, [&]() {
        std::string c, s; ASSERT_EQ(CanonicalizeTeachingJsonStrict(world_raw, c, &s), TeachingHashStatus::OK);
    });
    measure("recipe_plus_calib_hash_us", 1000, 300.0, 2000.0, [&]() {
        std::string s1, s2;
        ASSERT_EQ(ComputeTeachingRecipeContentHash(recs, s1, nullptr, &rig.pkg.safety), TeachingHashStatus::OK);
        ASSERT_EQ(ComputeTeachingCalibrationContentHash(calib, s2), TeachingHashStatus::OK);
    });
    measure("build_execution_pins_us", 300, 2000.0, 8000.0, [&]() {
        TeachingExecutionPins pins{};
        ASSERT_EQ(BuildTeachingExecutionPins(*ctx, {"mig_steel", "mig_steel_alt"}, pins, &calib), TeachingHashStatus::OK);
    });
    measure("trajectory_digest_500_samples_us", 300, 600.0, 3000.0, [&]() {
        std::string s; ASSERT_EQ(ComputeTeachingTrajectoryDigest(samples, nullptr, s), TeachingHashStatus::OK);
    });
    auto tampered_ctx = *ctx; tampered_ctx.is_t1_mode = false;
    BurstPreflightResult dummy_pf{}; TeachingEnvelopeReport dummy_env{};
    TeachingPreviewHashInput bad_in{&tampered_ctx, &rig.lowered_1s, &dummy_pf, &dummy_env, nullptr, {}, nullptr, nullptr};
    measure("fast_reject_tampered_preview_us", 3000, 50.0, 300.0, [&]() {
        TeachingPreviewHashResult res{};
        EXPECT_EQ(ComputeTeachingPreviewHash(bad_in, res), TeachingHashStatus::INTEGRITY_MISMATCH);
    });
}

}  // namespace
}  // namespace robotcontroller::planning
