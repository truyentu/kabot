// Comprehensive regression, security, golden-lowering, property & fuzz suite for AI-TEACH-01-CF04 (R2).
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace robotcontroller::exec {
namespace {

constexpr const char* kGoldenFlowB22Sha256 =
    "14c6aff4f9ab4e5938749b9bf12f2b323010c9526bcd22fcbc0b633802414c0b";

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

const char* GoldenSemanticFlowB22Json() {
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

welding::WeldRecipe MakeRecipe(const std::string& id = "mig_steel", double travel_speed = 80.0) {
    welding::WeldRecipe r{};
    r.recipe_id = id;
    r.wire_feed_mm_min = 6000.0;
    r.voltage_v = 21.0;
    r.current_a = 180.0;
    r.travel_speed_mm_s = travel_speed;
    r.preflow_ns = 50000000ULL;
    r.ignition_timeout_ns = 100000000ULL;
    r.postflow_ns = 60000000ULL;
    r.stale_feedback_ns = 15000000ULL;
    return r;
}

struct B22Bundle {
    planning::TeachingWorldHandle world;
    planning::TeachingSkillCatalogHandle catalog;
    planning::TeachingApprovedAssetsHandle assets;
};

B22Bundle MakeB22Bundle(const nlohmann::json& world_json = nlohmann::json::parse(GoldenWorldB22Json()),
                        const planning::TeachingApprovedAssetsInput* custom_assets = nullptr,
                        bool require_sim = true) {
    B22Bundle b{};
    planning::TeachingWorldValidationPolicy pol{};
    pol.require_sim_phase1 = require_sim;
    std::string det;
    EXPECT_EQ(planning::BuildVerifiedTeachingWorldSnapshot(world_json.dump(), 5000000000ULL, pol, b.world, &det),
              planning::TeachingWorldStatus::OK) << det;
    EXPECT_EQ(planning::BuildDefaultWeldingMvpCatalog(b.catalog, &det), planning::TeachingCatalogStatus::OK) << det;
    planning::TeachingApprovedAssetsInput def_in{};
    if (custom_assets == nullptr) {
        def_in.recipes.push_back(MakeRecipe("mig_steel", 80.0));
        def_in.recipes.push_back(MakeRecipe("mig_steel_default", 95.0));
        def_in.recipes.push_back(MakeRecipe("mig_stainless", 65.0));
        def_in.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 100.0});
        def_in.poses.push_back({"S1_exit", "wp_b22", {14.0, 0.0, 40.0, 0.0, 0.0, 0.0}, 100.0});
        def_in.paths.push_back({"path_S1_v1", "wp_b22", {{5.0, 0.0, 0.0, 0.0, 0.0, 0.0}, {14.0, 0.0, 0.0, 0.0, 0.0, 0.0}}});
        custom_assets = &def_in;
    }
    EXPECT_EQ(planning::BuildVerifiedTeachingApprovedAssets(*custom_assets, b.assets, nullptr, &det),
              planning::TeachingCatalogStatus::OK) << det;
    return b;
}

std::string ReadGoldenNativeFixture() {
#ifdef ROBOTCONTROLLER_FIXTURE_DIR
    const auto p = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "teaching" / "native-flow-b22.json";
#else
    const auto p = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "teaching" / "native-flow-b22.json";
#endif
    std::ifstream ifs(p, std::ios::binary);
    EXPECT_TRUE(ifs.is_open()) << p.string();
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

std::array<double, 16> TestMakeSe3(const std::array<double, 6>& p) {
    const double cr = std::cos(p[3]), sr = std::sin(p[3]), cp = std::cos(p[4]), sp = std::sin(p[4]), cy = std::cos(p[5]), sy = std::sin(p[5]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, p[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, p[1],
            -sp, cp * sr, cp * cr, p[2], 0.0, 0.0, 0.0, 1.0};
}

std::array<double, 16> TestMulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r)
        for (std::size_t k = 0u; k < 4u; ++k)
            for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    return c;
}

nlohmann::json CloneFlow() { return nlohmann::json::parse(GoldenSemanticFlowB22Json()); }

void BuildMultiSeamFixture(std::size_t n_groups, std::size_t waypoints_per_seam,
                           nlohmann::json& out_world, nlohmann::json& out_flow,
                           planning::TeachingApprovedAssetsInput& out_assets,
                           const std::string& node_prefix = "g") {
    out_world = nlohmann::json::parse(GoldenWorldB22Json());
    out_world["seams"] = nlohmann::json::array();
    out_flow = CloneFlow();
    out_flow["nodes"] = nlohmann::json::array();
    out_assets = {};
    out_assets.recipes.push_back(MakeRecipe("mig_steel", 80.0));
    out_assets.recipes.push_back(MakeRecipe("mig_alt", 60.0));
    for (std::size_t i = 1u; i <= n_groups; ++i) {
        const std::string sid = "S" + std::to_string(i);
        const std::string entry_id = sid + "_entry";
        const std::string exit_id = sid + "_exit";
        const std::string path_id = "path_" + sid + "_v1";
        const std::string rec_id = (i % 2u == 1u) ? "mig_steel" : "mig_alt";
        const double y_off = static_cast<double>(i - 1u) * 5.0;
        out_world["seams"].push_back({
            {"seam_id", sid}, {"workpiece_id", "part_A"}, {"frame_id", "wp_b22"},
            {"path_ref", path_id}, {"entry_pose_ref", entry_id}, {"exit_pose_ref", exit_id},
            {"approved_recipe_ids", nlohmann::json::array({rec_id})}
        });
        std::vector<std::array<double, 6>> wps;
        wps.reserve(waypoints_per_seam);
        for (std::size_t w = 0u; w < waypoints_per_seam; ++w) {
            wps.push_back({5.0 + static_cast<double>(w) * 1.0, y_off, 0.0, 0.0, 0.0, 0.0});
        }
        out_assets.poses.push_back({entry_id, "wp_b22", wps.front(), 100.0});
        out_assets.poses.push_back({exit_id, "wp_b22", {wps.back()[0], y_off, 40.0, 0.0, 0.0, 0.0}, 100.0});
        out_assets.paths.push_back({path_id, "wp_b22", std::move(wps)});

        const std::string pfx = node_prefix + std::to_string(i) + "_";
        out_flow["nodes"].push_back({{"node_id", pfx + "1"}, {"skill_id", "SelectSeam"}, {"version", "1.0"},
                                     {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", sid}, {"recipe_ref", rec_id}}}});
        out_flow["nodes"].push_back({{"node_id", pfx + "2"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"},
                                     {"args", {{"pose_ref", entry_id}}}});
        out_flow["nodes"].push_back({{"node_id", pfx + "3"}, {"skill_id", "FollowSeam"}, {"version", "1.0"},
                                     {"args", {{"seam_ref", sid}}}});
        out_flow["nodes"].push_back({{"node_id", pfx + "4"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"},
                                     {"args", {{"pose_ref", exit_id}}}});
    }
}

TEST(SemanticSkillFlowResolverUnit, EnumStringsAndGoldenB22LoweringParity) {
    const std::array<const char*, 9u> kNames = {
        "OK", "PARSE_ERROR", "SCHEMA_INVALID", "CONTEXT_INVALID", "CONTEXT_MISMATCH",
        "SEMANTIC_SEQUENCE_INVALID", "REFERENCE_INVALID", "LOWERING_ERROR", "NATIVE_IR_POLICY_VIOLATION"
    };
    for (std::size_t i = 0u; i < kNames.size(); ++i) {
        EXPECT_STREQ(ToString(static_cast<SemanticResolveStatus>(i)), kNames[i]);
    }
    for (uint32_t v = 9u; v <= 255u; ++v) {
        EXPECT_STREQ(ToString(static_cast<SemanticResolveStatus>(v)), "UNKNOWN");
    }

    const auto b = MakeB22Bundle();
    SemanticLoweringOptions opts{};
    opts.program_id = "teach_b22_s1";
    opts.module_name = "TEACH_SIM";
    LoweredTeachingProgram prog1{}, prog2{};
    std::string det;
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, opts, prog1, &det),
              SemanticResolveStatus::OK) << det;
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, opts, prog2, &det),
              SemanticResolveStatus::OK) << det;

    // Golden CS02 semantic-flow-b22 canonical SHA-256 parity & strict determinism.
    EXPECT_EQ(prog1.semantic_flow.semantic_sha256, kGoldenFlowB22Sha256);
    EXPECT_EQ(prog1.native_skill_flow_json, prog2.native_skill_flow_json);
    EXPECT_EQ(prog1.native_skill_flow_sha256, prog2.native_skill_flow_sha256);
    EXPECT_EQ(prog1.draft_sha256, prog2.draft_sha256);
    EXPECT_EQ(prog1.recipe_content_hash, prog2.recipe_content_hash);

    // Byte-for-byte canonical parity with golden tests/fixtures/teaching/native-flow-b22.json.
    std::string golden_canon, golden_sha;
    ASSERT_TRUE(planning::CanonicalizeSkillFlowJson(ReadGoldenNativeFixture(), golden_canon, golden_sha));
    EXPECT_EQ(prog1.native_skill_flow_json, golden_canon);
    EXPECT_EQ(prog1.native_skill_flow_sha256, golden_sha);

    // Exact native block & explicit recipe structure: s2(LIN), s3_on(ARC_START), s3_001(LIN), s3_off(ARC_END), s4(LIN).
    ASSERT_EQ(prog1.burst_ir.blocks.size(), 5u);
    EXPECT_EQ(prog1.burst_ir.blocks[0].kind, IrBlockKind::MOTION_BURST);
    ASSERT_EQ(prog1.burst_ir.blocks[0].motion_segments.size(), 1u);
    EXPECT_STREQ(prog1.burst_ir.blocks[0].motion_segments[0].span.node_id, "s2");
    EXPECT_DOUBLE_EQ(prog1.burst_ir.blocks[0].motion_segments[0].target_xyz_rpy_mm_rad[0], 405.0);
    EXPECT_DOUBLE_EQ(prog1.burst_ir.blocks[0].motion_segments[0].target_xyz_rpy_mm_rad[2], 500.0);
    EXPECT_DOUBLE_EQ(prog1.burst_ir.blocks[0].motion_segments[0].speed_mm_s, 100.0);

    EXPECT_EQ(prog1.burst_ir.blocks[1].kind, IrBlockKind::WELD_BARRIER);
    EXPECT_EQ(prog1.burst_ir.blocks[1].weld.op, WeldBarrierOpKind::ARC_START);
    EXPECT_EQ(prog1.burst_ir.blocks[1].weld.recipe_id, "mig_steel");
    EXPECT_STREQ(prog1.burst_ir.blocks[1].weld.span.node_id, "s3_on");

    EXPECT_EQ(prog1.burst_ir.blocks[2].kind, IrBlockKind::MOTION_BURST);
    ASSERT_EQ(prog1.burst_ir.blocks[2].motion_segments.size(), 1u);
    EXPECT_STREQ(prog1.burst_ir.blocks[2].motion_segments[0].span.node_id, "s3_001");
    EXPECT_DOUBLE_EQ(prog1.burst_ir.blocks[2].motion_segments[0].target_xyz_rpy_mm_rad[0], 414.0);
    EXPECT_DOUBLE_EQ(prog1.burst_ir.blocks[2].motion_segments[0].speed_mm_s, 80.0);

    EXPECT_EQ(prog1.burst_ir.blocks[3].kind, IrBlockKind::WELD_BARRIER);
    EXPECT_EQ(prog1.burst_ir.blocks[3].weld.op, WeldBarrierOpKind::ARC_END);
    EXPECT_EQ(prog1.burst_ir.blocks[3].weld.recipe_id, "mig_steel");
    EXPECT_STREQ(prog1.burst_ir.blocks[3].weld.span.node_id, "s3_off");

    EXPECT_EQ(prog1.burst_ir.blocks[4].kind, IrBlockKind::MOTION_BURST);
    ASSERT_EQ(prog1.burst_ir.blocks[4].motion_segments.size(), 1u);
    EXPECT_STREQ(prog1.burst_ir.blocks[4].motion_segments[0].span.node_id, "s4");
    EXPECT_DOUBLE_EQ(prog1.burst_ir.blocks[4].motion_segments[0].target_xyz_rpy_mm_rad[0], 414.0);
    EXPECT_DOUBLE_EQ(prog1.burst_ir.blocks[4].motion_segments[0].target_xyz_rpy_mm_rad[2], 540.0);

    // Exact source map parity for every native node & MotionSegmentIr::span.
    ASSERT_EQ(prog1.source_map.size(), 5u);
    EXPECT_EQ(LookupSemanticNodeForSpan(prog1.source_map, prog1.burst_ir.blocks[0].motion_segments[0].span), "s2");
    EXPECT_EQ(LookupSemanticNodeForSpan(prog1.source_map, prog1.burst_ir.blocks[1].weld.span), "s3");
    EXPECT_EQ(LookupSemanticNodeForSpan(prog1.source_map, prog1.burst_ir.blocks[2].motion_segments[0].span), "s3");
    EXPECT_EQ(LookupSemanticNodeForSpan(prog1.source_map, prog1.burst_ir.blocks[3].weld.span), "s3");
    EXPECT_EQ(LookupSemanticNodeForSpan(prog1.source_map, prog1.burst_ir.blocks[4].motion_segments[0].span), "s4");
    EXPECT_TRUE(LookupSemanticNodeForNativeId(prog1.source_map, "").empty());
    EXPECT_TRUE(LookupSemanticNodeForNativeId(prog1.source_map, "unknown").empty());

    // Exact resolved recipe set hash matches CF03 ComputeResolvedRecipeSetHash.
    std::string exp_rec_hash;
    ASSERT_EQ(planning::ComputeResolvedRecipeSetHash(*b.assets, {"mig_steel"}, exp_rec_hash), planning::TeachingCatalogStatus::OK);
    EXPECT_EQ(prog1.recipe_content_hash, exp_rec_hash);
    EXPECT_EQ(prog1.resolved_recipe_ids, std::vector<std::string>({"mig_steel"}));
    EXPECT_EQ(prog1.draft_sha256.size(), 64u);

    // Changing policy_version changes draft_sha256 deterministically.
    opts.policy_version = "welding-lowering-policy/1.1";
    LoweredTeachingProgram prog3{};
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, opts, prog3),
              SemanticResolveStatus::OK);
    EXPECT_NE(prog3.draft_sha256, prog1.draft_sha256);

    // Direct LowerResolvedSemanticFlow happy-path parity with ResolveAndLowerSemanticSkillFlow.
    opts.policy_version = kSemanticLoweringPolicyV10;
    ParsedSemanticSkillFlow parsed_direct{};
    ASSERT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, parsed_direct), SemanticResolveStatus::OK);
    LoweredTeachingProgram prog_direct{};
    ASSERT_EQ(LowerResolvedSemanticFlow(parsed_direct, *b.world, *b.catalog, *b.assets, opts, prog_direct), SemanticResolveStatus::OK);
    EXPECT_EQ(prog_direct.native_skill_flow_json, prog1.native_skill_flow_json);
    EXPECT_EQ(prog_direct.draft_sha256, prog1.draft_sha256);
    EXPECT_EQ(prog_direct.recipe_content_hash, prog1.recipe_content_hash);
}

TEST(SemanticSkillFlowResolverUnit, StrictJsonAndAll49ForbiddenLlmFieldsRejected) {
    const auto b = MakeB22Bundle();
    const std::string valid = GoldenSemanticFlowB22Json();
    ParsedSemanticSkillFlow out{};
    std::string det;

    EXPECT_EQ(ResolveSemanticSkillFlow("", *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow(std::string(kMaxSemanticFlowJsonBytes + 1u, ' '), *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow(std::string("\xEF\xBB\xBF") + valid, *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow("/* comment */" + valid, *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow(valid + " {}", *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow("{\"a\":\"\\u0000\"}", *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow("{\"a\\u0000b\":1}", *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow("{\"a\":\"\\uD800\"}", *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow("{\"a\":1e309}", *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    std::string raw_nul = valid; raw_nul.push_back('\0');
    EXPECT_EQ(ResolveSemanticSkillFlow(raw_nul, *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);

    // RFC 3629 invalid UTF-8 sequences & JSON depth > 64 rejected.
    EXPECT_EQ(ResolveSemanticSkillFlow(std::string("{\"a\":\"") + "\xC0\x80" + "\"}", *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow(std::string("{\"a\":\"") + "\xED\xA0\x80" + "\"}", *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow(std::string("{\"a\":\"") + "\xF4\x90\x80\x80" + "\"}", *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow(std::string("{\"a\":\"") + "\xFF" + "\"}", *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::PARSE_ERROR);
    EXPECT_EQ(ResolveSemanticSkillFlow(std::string(66u, '[') + std::string(66u, ']'), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::PARSE_ERROR);

    // Duplicate JSON keys at root, nested node, and nested args (including \uXXXX escape).
    std::string dup = valid;
    const auto pos = dup.find("\"world_revision\": 42");
    ASSERT_NE(pos, std::string::npos);
    dup.replace(pos, 20u, "\"world_revision\": 42, \"world_re\\u0076ision\": 42");
    EXPECT_EQ(ResolveSemanticSkillFlow(dup, *b.world, *b.catalog, *b.assets, out, true, &det), SemanticResolveStatus::PARSE_ERROR);
    {
        std::string dup_node = valid;
        const auto p2 = dup_node.find("\"node_id\": \"s1\"");
        ASSERT_NE(p2, std::string::npos);
        dup_node.replace(p2, 15u, "\"node_id\": \"s1\", \"node_id\": \"s1\"");
        EXPECT_EQ(ResolveSemanticSkillFlow(dup_node, *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::PARSE_ERROR);
    }
    {
        std::string dup_args = valid;
        const auto p3 = dup_args.find("\"seam_ref\": \"S1\"");
        ASSERT_NE(p3, std::string::npos);
        dup_args.replace(p3, 16u, "\"seam_ref\": \"S1\", \"seam_ref\": \"S1\"");
        EXPECT_EQ(ResolveSemanticSkillFlow(dup_args, *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::PARSE_ERROR);
    }

    // All 49 forbidden LLM fields (§2.3.6 / test_teaching_schemas.py) rejected at root, node, and args.
    const std::array<const char*, 49u> kForbidden = {{
        "target_q_rad", "target_q_deg", "ext_q_rad", "target_xyz_rpy_mm_rad", "aux_xyz_rpy_mm_rad",
        "speed_mm_s", "vel_scale", "c_dis_mm", "use_rtcp", "ex_ax_ignore_mask",
        "wire_feed_mm_min", "voltage_v", "current_a", "travel_speed_mm_s",
        "pattern", "amplitude_mm", "wavelength_mm", "triggers", "out_pin", "out_val",
        "isr_subroutines", "mastership_token", "auto_start", "dry_run", "avoid_clamp",
        "relative_motion", "spline", "weld_timing_ms", "trim", "digital_mask", "loop",
        "condition", "interrupt", "transform_parent_to_frame", "half_extents_mm", "obstacle_edits",
        "safety_margin_mm", "bypass_safety", "speed_override", "allowed_pose_envelope", "user_role",
        "preview_3d_confirmed", "execution_backend", "ipc_type", "type", "recipe_id", "program_id",
        "module_name", "unknown_extra_field"
    }};
    for (const char* key : kForbidden) {
        { auto j = CloneFlow(); j[key] = 1; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID) << key; }
        for (std::size_t ni = 0u; ni < 4u; ++ni) {
            { auto j = CloneFlow(); j["nodes"][ni][key] = 1; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID) << key; }
            { auto j = CloneFlow(); j["nodes"][ni]["args"][key] = 1; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID) << key; }
        }
    }
}

TEST(SemanticSkillFlowResolverUnit, ContextSequenceNodeIdAndBindingRejections) {
    const auto b = MakeB22Bundle();
    ParsedSemanticSkillFlow out{};

    // World/catalog binding mismatches + strict 64-bit boundary precision (0, -1, 2^53 vs 2^53+1, UINT64_MAX, UINT64_MAX+1).
    { auto j = CloneFlow(); j["world_id"] = "other_cell"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::CONTEXT_MISMATCH); }
    { auto j = CloneFlow(); j["world_revision"] = 43; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::CONTEXT_MISMATCH); }
    { auto j = CloneFlow(); j["world_revision"] = 0; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    { auto j = CloneFlow(); j["world_revision"] = -1; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    { auto j = CloneFlow(); j["world_revision"] = 42.0; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    { auto j = CloneFlow(); j["catalog_id"] = "other_cat"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::CONTEXT_MISMATCH); }
    { auto j = CloneFlow(); j["catalog_revision"] = 2; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::CONTEXT_MISMATCH); }
    { auto j = CloneFlow(); j["catalog_revision"] = 0; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    { auto j = CloneFlow(); j["catalog_revision"] = -1; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    { auto j = CloneFlow(); j["catalog_revision"] = true; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    {
        const uint64_t kP53 = (1ULL << 53), kP53p1 = kP53 + 1ULL;
        auto wj = nlohmann::json::parse(GoldenWorldB22Json());
        wj["revision"] = kP53p1; wj["snapshot"]["scene_revision"] = kP53p1;
        const auto b53 = MakeB22Bundle(wj);
        auto fj = CloneFlow(); fj["world_revision"] = kP53;
        EXPECT_EQ(ResolveSemanticSkillFlow(fj.dump(), *b53.world, *b53.catalog, *b53.assets, out), SemanticResolveStatus::CONTEXT_MISMATCH);
        fj["world_revision"] = kP53p1;
        EXPECT_EQ(ResolveSemanticSkillFlow(fj.dump(), *b53.world, *b53.catalog, *b53.assets, out), SemanticResolveStatus::OK);

        const uint64_t kMaxU64 = std::numeric_limits<uint64_t>::max();
        wj["revision"] = kMaxU64; wj["snapshot"]["scene_revision"] = kMaxU64;
        const auto bmax = MakeB22Bundle(wj);
        fj["world_revision"] = kMaxU64;
        EXPECT_EQ(ResolveSemanticSkillFlow(fj.dump(), *bmax.world, *bmax.catalog, *bmax.assets, out), SemanticResolveStatus::OK);

        std::string ovf_w = GoldenSemanticFlowB22Json();
        const auto pw = ovf_w.find("\"world_revision\": 42"); ASSERT_NE(pw, std::string::npos);
        ovf_w.replace(pw, 20u, "\"world_revision\": 18446744073709551616");
        EXPECT_EQ(ResolveSemanticSkillFlow(ovf_w, *bmax.world, *bmax.catalog, *bmax.assets, out), SemanticResolveStatus::SCHEMA_INVALID);

        std::string ovf_c = GoldenSemanticFlowB22Json();
        const auto pc = ovf_c.find("\"catalog_revision\": 1"); ASSERT_NE(pc, std::string::npos);
        ovf_c.replace(pc, 21u, "\"catalog_revision\": 18446744073709551616");
        EXPECT_EQ(ResolveSemanticSkillFlow(ovf_c, *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID);
    }

    // Invalid SemanticLoweringOptions & dirty output clearing on error.
    {
        LoweredTeachingProgram dirty{};
        ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, SemanticLoweringOptions{}, dirty), SemanticResolveStatus::OK);
        SemanticLoweringOptions bad_opts{}; bad_opts.program_id = "CON";
        EXPECT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, bad_opts, dirty), SemanticResolveStatus::CONTEXT_INVALID);
        EXPECT_TRUE(dirty.native_skill_flow_json.empty()); EXPECT_TRUE(dirty.burst_ir.blocks.empty()); EXPECT_TRUE(dirty.draft_sha256.empty());

        ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, SemanticLoweringOptions{}, dirty), SemanticResolveStatus::OK);
        bad_opts = {}; bad_opts.policy_version = "bad policy!";
        EXPECT_EQ(LowerResolvedSemanticFlow(dirty.semantic_flow, *b.world, *b.catalog, *b.assets, bad_opts, dirty), SemanticResolveStatus::CONTEXT_INVALID);
        EXPECT_TRUE(dirty.native_skill_flow_json.empty()); EXPECT_TRUE(dirty.burst_ir.blocks.empty());

        ParsedSemanticSkillFlow dirty_pf{};
        ASSERT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, *b.assets, dirty_pf), SemanticResolveStatus::OK);
        EXPECT_EQ(ResolveSemanticSkillFlow("{bad", *b.world, *b.catalog, *b.assets, dirty_pf), SemanticResolveStatus::PARSE_ERROR);
        EXPECT_TRUE(dirty_pf.nodes.empty()); EXPECT_TRUE(dirty_pf.groups.empty()); EXPECT_TRUE(dirty_pf.semantic_sha256.empty());
    }

    // Node ID regex (^[A-Za-z][A-Za-z0-9_]{0,23}$) & DOS devices & duplicate node IDs.
    for (const char* bad_nid : {"", "1s", "_s", "s-1", "CON", "prn", "COM1", "lpt9", "aaaaaaaaaaaaaaaaaaaaaaaaa"}) {
        auto j = CloneFlow(); j["nodes"][0]["node_id"] = bad_nid;
        EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID) << bad_nid;
    }
    { auto j = CloneFlow(); j["nodes"][1]["node_id"] = "s1"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID); }

    // Skill order, missing/extra nodes, wrong version/skill.
    { auto j = CloneFlow(); j["nodes"].erase(3); EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    { auto j = CloneFlow(); j["nodes"].push_back(j["nodes"][1]); j["nodes"].back()["node_id"] = "s5"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID); }
    { auto j = CloneFlow(); std::swap(j["nodes"][1], j["nodes"][2]); EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID); }
    { auto j = CloneFlow(); j["nodes"][0]["version"] = "2.0"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }
    { auto j = CloneFlow(); j["nodes"][0]["skill_id"] = "InspectBead"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SCHEMA_INVALID); }

    // Unapproved recipe (including mig_steel_default!), unknown seam, wrong entry/exit/workpiece.
    { auto j = CloneFlow(); j["nodes"][0]["args"]["recipe_ref"] = "mig_steel_default"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::REFERENCE_INVALID); }
    { auto j = CloneFlow(); j["nodes"][0]["args"]["recipe_ref"] = "mig_stainless"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::REFERENCE_INVALID); }
    { auto j = CloneFlow(); j["nodes"][0]["args"]["seam_ref"] = "S99"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::REFERENCE_INVALID); }
    { auto j = CloneFlow(); j["nodes"][1]["args"]["pose_ref"] = "S1_exit"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID); }
    { auto j = CloneFlow(); j["nodes"][3]["args"]["pose_ref"] = "S1_entry"; EXPECT_EQ(ResolveSemanticSkillFlow(j.dump(), *b.world, *b.catalog, *b.assets, out), SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID); }

    // Phase 1 SIM-only requirement & tampered context fail closed.
    {
        auto wj = nlohmann::json::parse(GoldenWorldB22Json());
        wj["world_kind"] = "static"; wj["provenance"]["source"] = "CAD"; wj["provenance"]["clock_domain"] = "MONOTONIC";
        const auto b_static = MakeB22Bundle(wj, nullptr, false);
        EXPECT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b_static.world, *b_static.catalog, *b_static.assets, out, true),
                  SemanticResolveStatus::CONTEXT_INVALID);
        EXPECT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b_static.world, *b_static.catalog, *b_static.assets, out, false),
                  SemanticResolveStatus::OK);
    }
    {
        planning::TeachingWorldSnapshot tw = *b.world; tw.world_sha256[0] = (tw.world_sha256[0] == 'a') ? 'b' : 'a';
        EXPECT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), tw, *b.catalog, *b.assets, out), SemanticResolveStatus::CONTEXT_INVALID);
    }
    {
        planning::TeachingSkillCatalog tc = *b.catalog; tc.catalog_sha256[0] = (tc.catalog_sha256[0] == 'a') ? 'b' : 'a';
        EXPECT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, tc, *b.assets, out), SemanticResolveStatus::CONTEXT_INVALID);
    }
    {
        planning::TeachingApprovedAssets ta = *b.assets; ta.assets_content_hash[0] = (ta.assets_content_hash[0] == 'a') ? 'b' : 'a';
        EXPECT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), *b.world, *b.catalog, ta, out), SemanticResolveStatus::CONTEXT_INVALID);
    }
}

TEST(SemanticSkillFlowResolverUnit, MultiGroupCoalescingMax24CharIdsNoRepeatAndSingleWorkpiece) {
    // 8 seam groups (32 nodes, max allowed) with 4 waypoints/seam & max 24-char semantic node IDs.
    nlohmann::json wj, fj;
    planning::TeachingApprovedAssetsInput ai{};
    BuildMultiSeamFixture(8u, 4u, wj, fj, ai, "SeamGroupMaxLenIdPrefix");  // 23 + 1 + 1 + 1 -> trim below to exact 24
    // Set exact 24-char semantic IDs for group 1 to verify native IDs stay <= 28 <= 35 bytes.
    fj["nodes"][0]["node_id"] = "A1234567890123456789012a";
    fj["nodes"][1]["node_id"] = "A1234567890123456789012b";
    fj["nodes"][2]["node_id"] = "A1234567890123456789012c";
    fj["nodes"][3]["node_id"] = "A1234567890123456789012d";
    for (std::size_t g = 1u; g < 8u; ++g) {
        for (std::size_t k = 0u; k < 4u; ++k) {
            fj["nodes"][g * 4u + k]["node_id"] = "g" + std::to_string(g + 1u) + "_" + std::to_string(k + 1u);
        }
    }
    const auto b8 = MakeB22Bundle(wj, &ai);
    LoweredTeachingProgram prog{};
    std::string det;
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(fj.dump(), *b8.world, *b8.catalog, *b8.assets, SemanticLoweringOptions{}, prog, &det),
              SemanticResolveStatus::OK) << det;

    // Every native node_id <= 35 bytes and max-24-char follow node produces 28-byte suffixes.
    for (const auto& e : prog.source_map) {
        EXPECT_LE(e.native_node_id.size(), kMaxNativeNodeIdBytes);
    }
    EXPECT_EQ(LookupSemanticNodeForNativeId(prog.source_map, "A1234567890123456789012c_on"), "A1234567890123456789012c");
    EXPECT_EQ(LookupSemanticNodeForNativeId(prog.source_map, "A1234567890123456789012c_003"), "A1234567890123456789012c");
    EXPECT_EQ(LookupSemanticNodeForNativeId(prog.source_map, "A1234567890123456789012c_off"), "A1234567890123456789012c");

    // Verify MOTION_BURST coalescing preserves per-MotionSegmentIr::span source map (exit g1 + entry g2 coalesced into 1 burst, plus 3-segment weld bursts).
    bool saw_coalesced_transition = false, saw_multi_seg_weld = false;
    for (const auto& blk : prog.burst_ir.blocks) {
        if (blk.kind == IrBlockKind::MOTION_BURST && blk.motion_segments.size() == 2u) {
            saw_coalesced_transition = true;
            EXPECT_NE(LookupSemanticNodeForSpan(prog.source_map, blk.motion_segments[0].span),
                      LookupSemanticNodeForSpan(prog.source_map, blk.motion_segments[1].span));
        }
        if (blk.kind == IrBlockKind::MOTION_BURST && blk.motion_segments.size() == 3u) {
            saw_multi_seg_weld = true;
            const auto sem0 = LookupSemanticNodeForSpan(prog.source_map, blk.motion_segments[0].span);
            EXPECT_FALSE(sem0.empty());
            EXPECT_EQ(LookupSemanticNodeForSpan(prog.source_map, blk.motion_segments[1].span), sem0);
            EXPECT_EQ(LookupSemanticNodeForSpan(prog.source_map, blk.motion_segments[2].span), sem0);
        }
    }
    EXPECT_TRUE(saw_coalesced_transition);
    EXPECT_TRUE(saw_multi_seg_weld);

    // 9 groups (36 nodes) rejected SCHEMA_INVALID.
    {
        nlohmann::json w9, f9; planning::TeachingApprovedAssetsInput a9{};
        BuildMultiSeamFixture(9u, 2u, w9, f9, a9);
        const auto b9 = MakeB22Bundle(w9, &a9);
        ParsedSemanticSkillFlow pf{};
        EXPECT_EQ(ResolveSemanticSkillFlow(f9.dump(), *b9.world, *b9.catalog, *b9.assets, pf), SemanticResolveStatus::SCHEMA_INVALID);
    }

    // Repeated seam & multi-workpiece operation rejected SEMANTIC_SEQUENCE_INVALID.
    {
        nlohmann::json w2, f2; planning::TeachingApprovedAssetsInput a2{};
        BuildMultiSeamFixture(2u, 2u, w2, f2, a2);
        const auto b2 = MakeB22Bundle(w2, &a2);
        auto f_rep = f2;
        f_rep["nodes"][4]["args"]["seam_ref"] = f_rep["nodes"][6]["args"]["seam_ref"] = "S1";
        f_rep["nodes"][4]["args"]["recipe_ref"] = "mig_steel";
        f_rep["nodes"][5]["args"]["pose_ref"] = "S1_entry";
        f_rep["nodes"][7]["args"]["pose_ref"] = "S1_exit";
        ParsedSemanticSkillFlow pf{};
        EXPECT_EQ(ResolveSemanticSkillFlow(f_rep.dump(), *b2.world, *b2.catalog, *b2.assets, pf), SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID);

        // Native node ID collision across groups (group 2 entry named "g1_3_on" collides with group 1 FollowSeam arc_start!).
        auto f_col = f2;
        f_col["nodes"][5]["node_id"] = "g1_3_on";
        LoweredTeachingProgram lp{};
        EXPECT_EQ(ResolveAndLowerSemanticSkillFlow(f_col.dump(), *b2.world, *b2.catalog, *b2.assets, SemanticLoweringOptions{}, lp),
                  SemanticResolveStatus::LOWERING_ERROR);
        EXPECT_TRUE(lp.native_skill_flow_json.empty());
        EXPECT_TRUE(lp.burst_ir.blocks.empty());

        // Multi-workpiece operation forbidden.
        w2["snapshot"]["obstacles"].push_back({{"obstacle_id", "obb_part_B"}, {"frame_id", "wp_b22"}, {"kind", "workpiece"},
                                               {"center_mm", {80, 0, -10}}, {"half_extents_mm", {20, 20, 8}}, {"quat_wxyz", {1, 0, 0, 0}}});
        w2["workpieces"].push_back({{"object_id", "part_B"}, {"frame_id", "wp_b22"}, {"obstacle_id", "obb_part_B"}});
        w2["seams"][1]["workpiece_id"] = "part_B";
        f2["nodes"][4]["args"]["workpiece_ref"] = "part_B";
        const auto b_multi_wp = MakeB22Bundle(w2, &a2);
        EXPECT_EQ(ResolveSemanticSkillFlow(f2.dump(), *b_multi_wp.world, *b_multi_wp.catalog, *b_multi_wp.assets, pf),
                  SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID);
    }
}

TEST(SemanticSkillFlowResolverUnit, ChainedSe3FrameTransformTamperAndIrAllowlistDefenseInDepth) {
    // Chained SE(3) frame graph: base -> table_f (translate +100, 0, +200, rotZ +90deg) -> wp_b22 (translate +50, 0, 0).
    auto wj = nlohmann::json::parse(GoldenWorldB22Json());
    wj["snapshot"]["frames"] = nlohmann::json::array({
        {{"frame_id", "table_f"}, {"parent_id", "base"},
         {"transform_parent_to_frame", {0, -1, 0, 100, 1, 0, 0, 0, 0, 0, 1, 200, 0, 0, 0, 1}}},
        {{"frame_id", "wp_b22"}, {"parent_id", "table_f"},
         {"transform_parent_to_frame", {1, 0, 0, 50, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}}}
    });
    const auto bc = MakeB22Bundle(wj);
    LoweredTeachingProgram prog{};
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *bc.world, *bc.catalog, *bc.assets, SemanticLoweringOptions{}, prog),
              SemanticResolveStatus::OK);
    // Local S1_entry = (5, 0, 0) in wp_b22 -> (55, 0, 0) in table_f -> rotZ(+90deg) + (100, 0, 200) = (100, 55, 200), yaw = +pi/2.
    const auto& seg0 = prog.burst_ir.blocks[0].motion_segments[0];
    EXPECT_NEAR(seg0.target_xyz_rpy_mm_rad[0], 100.0, 1e-9);
    EXPECT_NEAR(seg0.target_xyz_rpy_mm_rad[1], 55.0, 1e-9);
    EXPECT_NEAR(seg0.target_xyz_rpy_mm_rad[2], 200.0, 1e-9);
    EXPECT_NEAR(seg0.target_xyz_rpy_mm_rad[5], 1.5707963267948966, 1e-9);

    // Tampered ParsedSemanticSkillFlow rejected by LowerResolvedSemanticFlow.
    {
        ParsedSemanticSkillFlow pf{};
        ASSERT_EQ(ResolveSemanticSkillFlow(GoldenSemanticFlowB22Json(), *bc.world, *bc.catalog, *bc.assets, pf), SemanticResolveStatus::OK);
        pf.groups[0].recipe_id = "mig_steel_default";
        LoweredTeachingProgram bad_prog{};
        EXPECT_EQ(LowerResolvedSemanticFlow(pf, *bc.world, *bc.catalog, *bc.assets, SemanticLoweringOptions{}, bad_prog),
                  SemanticResolveStatus::CONTEXT_INVALID);
        EXPECT_TRUE(bad_prog.burst_ir.blocks.empty());
    }

    // Defense-in-depth VerifyLoweredNativeIrAllowlist negative tests.
    ASSERT_EQ(VerifyLoweredNativeIrAllowlist(prog.burst_ir, prog.resolved_recipe_ids, prog.source_map), SemanticResolveStatus::OK);
    auto expect_ir_reject = [&](auto mutator, const char* label) {
        auto ir = prog.burst_ir;
        auto sm = prog.source_map;
        mutator(ir, sm);
        EXPECT_EQ(VerifyLoweredNativeIrAllowlist(ir, prog.resolved_recipe_ids, sm), SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION) << label;
    };
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].kind = MotionPrimitiveKind::PTP; }, "non_lin");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].space = TargetSpaceKind::JOINT_RAD; }, "joint_space");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].c_dis_mm = 1.0; }, "c_dis_nonzero");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].has_weave = true; }, "weave");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].use_rtcp = true; }, "rtcp");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].has_ext_axes = true; }, "ext_axes");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].triggers.push_back({}); }, "trigger");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[1].weld.recipe_id = "mig_steel_default"; }, "implicit_default_recipe");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[3].weld.recipe_id = "mig_stainless"; }, "mismatched_arc_end_recipe");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks.erase(ir.blocks.begin() + 2); }, "empty_arc_no_motion");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.isr_subroutines.push_back(IsrSubroutineIr{"isr1", 0u, {}, {}}); }, "isr_forbidden");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { IrBlock io{}; io.kind = IrBlockKind::IO_SYNC_BARRIER; ir.blocks.push_back(io); }, "io_block");
    expect_ir_reject([](BurstProgramIr&, std::vector<SemanticSourceMapEntry>& sm) { sm[0].block_index = 99u; }, "corrupt_source_map");
    // Strengthened defense-in-depth checks: duplicate native_node_id, blk.span mismatch, missing pre/post-arc LIN, adjacent arcs, non-NUL span, bad dialect/flags.
    expect_ir_reject([](BurstProgramIr& ir, std::vector<SemanticSourceMapEntry>& sm) {
        std::memset(ir.blocks[4].span.node_id, 0, sizeof(ir.blocks[4].span.node_id));
        std::memcpy(ir.blocks[4].span.node_id, "s2", 2u);
        std::memset(ir.blocks[4].motion_segments[0].span.node_id, 0, sizeof(ir.blocks[4].motion_segments[0].span.node_id));
        std::memcpy(ir.blocks[4].motion_segments[0].span.node_id, "s2", 2u);
        sm[4].native_node_id = "s2";
    }, "duplicate_native_node_id");
    expect_ir_reject([](BurstProgramIr& ir, auto&) {
        std::memset(ir.blocks[0].span.node_id, 0, sizeof(ir.blocks[0].span.node_id));
        std::memcpy(ir.blocks[0].span.node_id, "s4", 2u);
    }, "motion_burst_blk_span_mismatch");
    expect_ir_reject([](BurstProgramIr& ir, std::vector<SemanticSourceMapEntry>& sm) {
        ir.blocks.erase(ir.blocks.begin());
        sm.erase(sm.begin());
        for (auto& e : sm) --e.block_index;
    }, "missing_pre_arc_approach_lin");
    expect_ir_reject([](BurstProgramIr& ir, std::vector<SemanticSourceMapEntry>& sm) {
        ir.blocks.pop_back();
        sm.pop_back();
    }, "missing_post_arc_exit_lin");
    expect_ir_reject([](BurstProgramIr& ir, auto&) {
        std::memset(ir.blocks[0].motion_segments[0].span.node_id, 'a', sizeof(ir.blocks[0].motion_segments[0].span.node_id));
    }, "non_nul_terminated_36b_span");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].span.dialect = SourceDialect::KRL_SRC; }, "wrong_motion_dialect");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].span.flags = kSpanFlagRelativeMotion; }, "relative_motion_flag");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[0].motion_segments[0].span.flags = kSpanFlagInsideSeam; }, "wrong_inside_seam_flag");
    expect_ir_reject([](BurstProgramIr& ir, auto&) { ir.blocks[1].weld.span.dialect = SourceDialect::KRL_SRC; }, "wrong_weld_dialect");
    {
        // Adjacent ARC_END -> ARC_START without transition LIN rejected.
        nlohmann::json w2, f2; planning::TeachingApprovedAssetsInput a2{};
        BuildMultiSeamFixture(2u, 2u, w2, f2, a2);
        const auto b2 = MakeB22Bundle(w2, &a2);
        LoweredTeachingProgram p2{};
        ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(f2.dump(), *b2.world, *b2.catalog, *b2.assets, SemanticLoweringOptions{}, p2), SemanticResolveStatus::OK);
        // Block 4 is coalesced [g1_4, g2_2] between g1_3_off (block 3) and g2_3_on (block 5).
        ASSERT_EQ(p2.burst_ir.blocks.size(), 9u);
        auto ir_adj = p2.burst_ir;
        auto sm_adj = p2.source_map;
        ir_adj.blocks.erase(ir_adj.blocks.begin() + 4);
        sm_adj.erase(sm_adj.begin() + 4, sm_adj.begin() + 6);
        for (std::size_t i = 4u; i < sm_adj.size(); ++i) --sm_adj[i].block_index;
        EXPECT_EQ(VerifyLoweredNativeIrAllowlist(ir_adj, p2.resolved_recipe_ids, sm_adj), SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION);
    }

    // Gimbal-lock SE(3) extraction (pitch = +-pi/2, exact & perturbed within VerifyRigidTransformAndInverse 1e-6 tol, yaw = pi/2 & pi).
    constexpr double kPi = 3.14159265358979323846;
    struct GimbalCase { double tx, ty, tz, pitch, yaw, roll, eps_m8; };
    const std::array<GimbalCase, 8u> kGimbalCases = {{
        {400.0, 10.0, 500.0,  kPi * 0.5,  kPi * 0.5, 0.0,  0.0},
        {400.0, 10.0, 500.0, -kPi * 0.5,  kPi * 0.5, 0.0,  0.0},
        {400.0, 10.0, 500.0,  kPi * 0.5,  kPi,       0.0,  0.0},
        {400.0, 10.0, 500.0, -kPi * 0.5,  kPi,       0.3,  0.0},
        {400.0, 10.0, 500.0,  kPi * 0.5,  kPi * 0.5, 0.0,  8.0e-10},  // cos(asin) = 4e-5 >> 1e-6; passes SE(3) tol @ 500mm
        {400.0, 10.0, 500.0, -kPi * 0.5,  kPi,       0.0, -8.0e-10},  // cos(asin) = 4e-5 >> 1e-6; passes SE(3) tol @ 500mm
        {  0.0,  0.0,   0.0,  kPi * 0.5,  kPi * 0.5, 0.0,  2.0e-7},   // m[8] = -0.9999998; cos(asin) = 6.3e-4 >> 1e-6
        {  0.0,  0.0,   0.0, -kPi * 0.5,  kPi,       0.0, -2.0e-7}    // m[8] = +0.9999998; cos(asin) = 6.3e-4 >> 1e-6
    }};
    for (const auto& gc : kGimbalCases) {
        std::array<double, 16> T = TestMakeSe3({gc.tx, gc.ty, gc.tz, gc.roll, gc.pitch, gc.yaw});
        T[8] += gc.eps_m8;
        auto wg = nlohmann::json::parse(GoldenWorldB22Json());
        wg["snapshot"]["frames"][0]["transform_parent_to_frame"] = T;
        const auto bg = MakeB22Bundle(wg);
        ASSERT_NE(bg.world, nullptr);
        LoweredTeachingProgram pg{};
        std::string gdet;
        ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenSemanticFlowB22Json(), *bg.world, *bg.catalog, *bg.assets, SemanticLoweringOptions{}, pg, &gdet),
                  SemanticResolveStatus::OK) << gdet;
        const std::array<double, 6> local_entry{5.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        const auto expected_M = TestMulSe3(T, TestMakeSe3(local_entry));
        const auto reconstructed_M = TestMakeSe3(pg.burst_ir.blocks[0].motion_segments[0].target_xyz_rpy_mm_rad);
        for (std::size_t idx = 0u; idx < 12u; ++idx) {
            EXPECT_NEAR(reconstructed_M[idx], expected_M[idx], 1.0e-5) << "idx=" << idx << " pitch=" << gc.pitch << " yaw=" << gc.yaw;
        }
    }
}

TEST(SemanticSkillFlowResolverProperty, MultiGroupDeterminismAndFuzzNoCrash) {
    const auto b = MakeB22Bundle();
    uint64_t rng = 0x5EEDCF04ULL;
    auto next_u64 = [&]() -> uint64_t { rng = rng * 6364136223846793005ULL + 1442695040888963407ULL; return rng; };

    // Property: 60 random valid 1..8 seam group configurations lower deterministically and pass IR allowlist.
    for (int iter = 0; iter < 60; ++iter) {
        const std::size_t ng = 1u + static_cast<std::size_t>(next_u64() % 8u);
        const std::size_t nw = 2u + static_cast<std::size_t>(next_u64() % 5u);
        nlohmann::json wj, fj;
        planning::TeachingApprovedAssetsInput ai{};
        BuildMultiSeamFixture(ng, nw, wj, fj, ai);
        const auto bm = MakeB22Bundle(wj, &ai);
        LoweredTeachingProgram p1{}, p2{};
        ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(fj.dump(), *bm.world, *bm.catalog, *bm.assets, SemanticLoweringOptions{}, p1), SemanticResolveStatus::OK);
        ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(fj.dump(), *bm.world, *bm.catalog, *bm.assets, SemanticLoweringOptions{}, p2), SemanticResolveStatus::OK);
        EXPECT_EQ(p1.draft_sha256, p2.draft_sha256);
        EXPECT_EQ(p1.native_skill_flow_sha256, p2.native_skill_flow_sha256);
        EXPECT_EQ(p1.source_map.size(), ng * (4u + (nw - 1u)));
    }

    // Fuzz: 5000 mutated JSON buffers never crash, leak dirty output, or accept invalid flows.
    const std::string seed = GoldenSemanticFlowB22Json();
    for (int iter = 0; iter < 5000; ++iter) {
        std::string buf = seed;
        const uint64_t mode = next_u64() % 5u;
        if (mode == 0u) {
            buf.resize(static_cast<std::size_t>(next_u64() % buf.size()));
        } else if (mode == 1u) {
            buf[static_cast<std::size_t>(next_u64() % buf.size())] = static_cast<char>(next_u64() & 0xFFu);
        } else if (mode == 2u) {
            buf.insert(static_cast<std::size_t>(next_u64() % buf.size()), "\\u0000");
        } else if (mode == 3u) {
            buf.insert(0u, "\xEF\xBB\xBF");
        } else {
            const std::size_t idx = static_cast<std::size_t>(next_u64() % buf.size());
            buf[idx] = (buf[idx] == '"') ? '\'' : static_cast<char>('0' + (next_u64() % 10u));
        }
        LoweredTeachingProgram lp{};
        const auto st = ResolveAndLowerSemanticSkillFlow(buf, *b.world, *b.catalog, *b.assets, SemanticLoweringOptions{}, lp);
        if (st == SemanticResolveStatus::OK) {
            EXPECT_EQ(VerifyLoweredNativeIrAllowlist(lp.burst_ir, lp.resolved_recipe_ids, lp.source_map), SemanticResolveStatus::OK);
            EXPECT_EQ(lp.draft_sha256.size(), 64u);
        } else {
            EXPECT_TRUE(lp.native_skill_flow_json.empty());
            EXPECT_TRUE(lp.burst_ir.blocks.empty());
            EXPECT_TRUE(lp.draft_sha256.empty());
        }
    }
}

}  // namespace
}  // namespace robotcontroller::exec
