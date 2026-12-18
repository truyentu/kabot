// Regression, security, property & fuzz suite for AI-TEACH-01-CF03 (TeachingSkillCatalog & TeachingApprovedAssets, R2).
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::planning {
namespace {

constexpr const char* kGoldenWeldingCatalogSha256 =
    "656da7636ea07f4efcc9679fe429313615a340afb79b2638e0e4f78d58535aec";

const char* GoldenCatalogJson() {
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

nlohmann::json CloneGoldenCatalog() { return nlohmann::json::parse(GoldenCatalogJson()); }
nlohmann::json CloneGoldenWorld() { return nlohmann::json::parse(GoldenWorldB22Json()); }

welding::WeldRecipe MakeValidRecipe(const std::string& id = "mig_steel") {
    welding::WeldRecipe r{};
    r.recipe_id = id;
    r.wire_feed_mm_min = 6500.0;
    r.voltage_v = 21.5;
    r.current_a = 185.0;
    r.travel_speed_mm_s = 80.0;
    r.crater_wire_feed_mm_min = 0.0;
    r.crater_voltage_v = 0.0;
    r.preflow_ns = 50000000ULL;
    r.ignition_timeout_ns = 100000000ULL;
    r.crater_fill_ns = 0ULL;
    r.postflow_ns = 60000000ULL;
    r.arc_loss_timeout_ns = 25000000ULL;
    r.stale_feedback_ns = 15000000ULL;
    return r;
}

robotcore::safety::SafetyConfig MakeWeldSafetyConfig() {
    robotcore::safety::SafetyConfig sc{};
    sc.check_process = true;
    sc.wire_feed_max_mm_min = 12000.0;
    sc.travel_speed_max_mm_s = 120.0;
    return sc;
}

TeachingApprovedAssetsInput MakeValidB22AssetsInput() {
    TeachingApprovedAssetsInput in{};
    in.recipes.push_back(MakeValidRecipe("mig_steel"));
    auto r_ss = MakeValidRecipe("mig_stainless");
    r_ss.current_a = 160.0;
    r_ss.voltage_v = 19.5;
    in.recipes.push_back(r_ss);
    in.poses.push_back(TeachingApprovedPose{"S1_entry", "wp_b22", {5.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 100.0});
    in.poses.push_back(TeachingApprovedPose{"S1_exit", "wp_b22", {14.0, 0.0, 40.0, 0.0, 0.0, 0.0}, 100.0});
    in.paths.push_back(TeachingApprovedPath{"path_S1_v1", "wp_b22", {{5.0, 0.0, 0.0, 0.0, 0.0, 0.0}, {14.0, 0.0, 0.0, 0.0, 0.0, 0.0}}});
    return in;
}

TeachingWorldHandle BuildB22World(const nlohmann::json& j) {
    TeachingWorldHandle w;
    TeachingWorldValidationPolicy pol{};
    std::string det;
    EXPECT_EQ(BuildVerifiedTeachingWorldSnapshot(j.dump(), 5000000000ULL, pol, w, &det), TeachingWorldStatus::OK) << det;
    return w;
}

TEST(TeachingSkillCatalogUnit, EnumStringsAndCompileTimeImmutability) {
    static_assert(std::is_same_v<TeachingSkillCatalogHandle, std::shared_ptr<const TeachingSkillCatalog>>);
    static_assert(std::is_const_v<TeachingSkillCatalogHandle::element_type>);
    static_assert(std::is_same_v<TeachingApprovedAssetsHandle, std::shared_ptr<const TeachingApprovedAssets>>);
    static_assert(std::is_const_v<TeachingApprovedAssetsHandle::element_type>);

    const std::array<const char*, 9u> kExpected = {
        "OK", "PARSE_ERROR", "SCHEMA_INVALID", "POLICY_INVALID",
        "DUPLICATE_BINDING", "ASSET_INVALID", "SAFETY_LIMIT_EXCEEDED",
        "NOT_FOUND", "REFERENCE_INVALID"
    };
    for (std::size_t i = 0u; i < kExpected.size(); ++i) {
        EXPECT_STREQ(ToString(static_cast<TeachingCatalogStatus>(i)), kExpected[i]);
    }
    for (uint32_t v = 9u; v <= 255u; ++v) {
        EXPECT_STREQ(ToString(static_cast<TeachingCatalogStatus>(v)), "UNKNOWN");
    }
}

TEST(TeachingSkillCatalogUnit, GoldenWeldingCatalogDigestParityAndExactLookup) {
    TeachingSkillCatalogHandle def_cat, parsed_cat;
    std::string det;
    ASSERT_EQ(BuildDefaultWeldingMvpCatalog(def_cat, &det), TeachingCatalogStatus::OK) << det;
    ASSERT_NE(def_cat, nullptr);
    EXPECT_EQ(def_cat->schema_version, kTeachingSkillCatalogSchemaV10);
    EXPECT_EQ(def_cat->catalog_id, "welding_mvp");
    EXPECT_EQ(def_cat->revision, 1ULL);
    ASSERT_EQ(def_cat->skills.size(), 3u);
    EXPECT_EQ(def_cat->catalog_sha256, kGoldenWeldingCatalogSha256);
    EXPECT_TRUE(VerifyTeachingSkillCatalogIntegrity(*def_cat));

    ASSERT_EQ(BuildVerifiedTeachingSkillCatalog(GoldenCatalogJson(), parsed_cat, &det), TeachingCatalogStatus::OK) << det;
    ASSERT_NE(parsed_cat, nullptr);
    EXPECT_EQ(parsed_cat->catalog_sha256, kGoldenWeldingCatalogSha256);
    EXPECT_EQ(parsed_cat->canonical_json, def_cat->canonical_json);
    EXPECT_TRUE(VerifyTeachingSkillCatalogIntegrity(*parsed_cat));

    const auto* s1 = FindTeachingSkill(*def_cat, "SelectSeam");
    const auto* s2 = FindTeachingSkill(*def_cat, "MoveToApprovedPose");
    const auto* s3 = FindTeachingSkill(*def_cat, "FollowSeam");
    ASSERT_NE(s1, nullptr);
    ASSERT_NE(s2, nullptr);
    ASSERT_NE(s3, nullptr);
    EXPECT_EQ(s1->version, "1.0");
    EXPECT_EQ(s1->timeout_ms, 1000u);
    EXPECT_EQ(s2->timeout_ms, 10000u);
    EXPECT_EQ(s3->timeout_ms, 30000u);
    EXPECT_TRUE(s1->preview_required && s2->preview_required && s3->preview_required);

    EXPECT_EQ(FindTeachingSkill(*def_cat, ""), nullptr);
    EXPECT_EQ(FindTeachingSkill(*def_cat, "selectseam"), nullptr);
    EXPECT_EQ(FindTeachingSkill(*def_cat, "LocateWorkpiece"), nullptr);
    EXPECT_EQ(FindTeachingSkill(*def_cat, "InspectBead"), nullptr);
    EXPECT_EQ(FindTeachingSkill(*def_cat, "SelectSeam "), nullptr);
}

TEST(TeachingSkillCatalogUnit, StrictJsonParsingRejections) {
    TeachingSkillCatalogHandle out;
    std::string det;
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("", out, &det), TeachingCatalogStatus::PARSE_ERROR);
    EXPECT_EQ(out, nullptr);

    std::string oversized(kMaxTeachingSkillCatalogJsonBytes + 1u, ' ');
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(oversized, out, &det), TeachingCatalogStatus::PARSE_ERROR);

    const std::string valid = GoldenCatalogJson();
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(std::string("\xEF\xBB\xBF") + valid, out, &det), TeachingCatalogStatus::PARSE_ERROR);

    std::string raw_nul = valid;
    raw_nul.push_back('\0');
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(raw_nul, out, &det), TeachingCatalogStatus::PARSE_ERROR);

    const std::vector<std::string> bad_utf8 = {
        std::string("{\"a\":\"\xC0\xAF\"}"),
        std::string("{\"a\":\"\xED\xA0\x80\"}"),
        std::string("{\"a\":\"\xF4\x90\x80\x80\"}"),
        std::string("{\"a\":\"\x80\"}")
    };
    for (const auto& s : bad_utf8) {
        EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(s, out, &det), TeachingCatalogStatus::PARSE_ERROR);
    }

    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("{\"catalog_id\":\"a\\u0000b\"}", out, &det), TeachingCatalogStatus::PARSE_ERROR);
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("{\"a\\u0000b\":1}", out, &det), TeachingCatalogStatus::PARSE_ERROR);
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("{\"a\":\"\\uD800\"}", out, &det), TeachingCatalogStatus::PARSE_ERROR);

    // Duplicate root key, duplicate nested key, and duplicate via \uXXXX escape.
    std::string dup_root = valid;
    const auto pos = dup_root.find("\"revision\": 1");
    ASSERT_NE(pos, std::string::npos);
    dup_root.replace(pos, 13u, "\"revision\": 1, \"re\\u0076ision\": 2");
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(dup_root, out, &det), TeachingCatalogStatus::PARSE_ERROR);

    std::string dup_nested = valid;
    const auto tpos = dup_nested.find("\"timeout_ms\": 1000");
    ASSERT_NE(tpos, std::string::npos);
    dup_nested.replace(tpos, 18u, "\"timeout_ms\": 1000, \"timeout_ms\": 2000");
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(dup_nested, out, &det), TeachingCatalogStatus::PARSE_ERROR);

    std::string deep;
    for (int i = 0; i < 66; ++i) { deep += "{\"a\":"; }
    deep += "1";
    for (int i = 0; i < 66; ++i) { deep += "}"; }
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(deep, out, &det), TeachingCatalogStatus::PARSE_ERROR);

    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog(valid + " {}", out, &det), TeachingCatalogStatus::PARSE_ERROR);
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("/* comment */" + valid, out, &det), TeachingCatalogStatus::PARSE_ERROR);
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("{\"revision\":1e309}", out, &det), TeachingCatalogStatus::PARSE_ERROR);
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("[]", out, &det), TeachingCatalogStatus::PARSE_ERROR);
    EXPECT_EQ(BuildVerifiedTeachingSkillCatalog("\"hello\"", out, &det), TeachingCatalogStatus::PARSE_ERROR);
}

TEST(TeachingSkillCatalogUnit, SchemaCardinalityFixedMappingAndPolicyRejections) {
    auto run = [](const nlohmann::json& j, std::string* det = nullptr) {
        TeachingSkillCatalogHandle h;
        const auto st = BuildVerifiedTeachingSkillCatalog(j.dump(), h, det);
        if (st != TeachingCatalogStatus::OK) { EXPECT_EQ(h, nullptr); }
        return st;
    };

    // Root mutations
    { auto j = CloneGoldenCatalog(); j["schema_version"] = "skill-catalog/2.0"; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["extra"] = 1; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j.erase("revision"); EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["revision"] = 0; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["revision"] = -1; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["revision"] = 1.0; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["revision"] = true; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }

    for (const char* bad_id : {"", "../escape", "bad space", "CON", "prn", "Aux", "nul", "COM1", "lpt9"}) {
        auto j = CloneGoldenCatalog(); j["catalog_id"] = bad_id;
        EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID) << bad_id;
    }
    { auto j = CloneGoldenCatalog(); j["catalog_id"] = std::string(129u, 'a'); EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }

    // Cardinality & duplicate skill_id
    { auto j = CloneGoldenCatalog(); j["skills"].erase(2); EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"].push_back(j["skills"][0]); EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][2]["skill_id"] = "InspectBead"; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][1] = j["skills"][0]; EXPECT_EQ(run(j), TeachingCatalogStatus::DUPLICATE_BINDING); }

    // Skill scalar & policy mutations
    { auto j = CloneGoldenCatalog(); j["skills"][0]["extra"] = 1; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["version"] = "2.0"; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["preview_required"] = false; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["preview_required"] = 1; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["recovery_policy"] = "RETRY"; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["timeout_ms"] = 0; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["timeout_ms"] = 60001; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["timeout_ms"] = 1000.0; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["timeout_ms"] = true; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }

    // Input/output schema enum vs fixed mapping
    { auto j = CloneGoldenCatalog(); j["skills"][0]["input_schema"] = "BogusArgs"; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["input_schema"] = "MovePoseArgs"; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["output_schema"] = "BogusOut"; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["output_schema"] = "PoseResult"; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }

    // Array mutations: empty, outside enum, duplicate item, subset, superset, substitution
    { auto j = CloneGoldenCatalog(); j["skills"][0]["required_capabilities"] = nlohmann::json::array(); EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["required_capabilities"] = {"UNKNOWN_CAP"}; EXPECT_EQ(run(j), TeachingCatalogStatus::SCHEMA_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["preconditions"] = {"WORLD_VALID", "WORLD_VALID", "SEAM_EXISTS"}; EXPECT_EQ(run(j), TeachingCatalogStatus::DUPLICATE_BINDING); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["preconditions"] = {"WORLD_VALID", "SEAM_EXISTS"}; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][0]["required_capabilities"] = {"SEMANTIC_WORLD", "CARTESIAN_LIN"}; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][1]["resource_footprint"] = {"WORLD_READ", "SIM_WELD_PROCESS_EXCLUSIVE"}; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }
    { auto j = CloneGoldenCatalog(); j["skills"][2]["expected_effects"] = {"POSE_REACHED"}; EXPECT_EQ(run(j), TeachingCatalogStatus::POLICY_INVALID); }

    // Reordered valid skill order, reordered precondition array, and boundary revision/timeout values are accepted.
    {
        auto j = CloneGoldenCatalog();
        std::swap(j["skills"][0], j["skills"][2]);
        j["skills"][2]["preconditions"] = {"RECIPE_APPROVED", "WORLD_VALID", "SEAM_EXISTS"};
        j["skills"][0]["timeout_ms"] = 1u;
        j["skills"][1]["timeout_ms"] = kMaxTeachingSkillTimeoutMs;
        j["revision"] = (1ULL << 53) + 1ULL;
        TeachingSkillCatalogHandle h;
        ASSERT_EQ(BuildVerifiedTeachingSkillCatalog(j.dump(), h), TeachingCatalogStatus::OK);
        EXPECT_EQ(h->revision, (1ULL << 53) + 1ULL);
        EXPECT_TRUE(VerifyTeachingSkillCatalogIntegrity(*h));
        EXPECT_NE(h->catalog_sha256, kGoldenWeldingCatalogSha256);
    }
    {
        auto j = CloneGoldenCatalog();
        j["revision"] = std::numeric_limits<uint64_t>::max();
        TeachingSkillCatalogHandle h;
        ASSERT_EQ(BuildVerifiedTeachingSkillCatalog(j.dump(), h), TeachingCatalogStatus::OK);
        EXPECT_EQ(h->revision, std::numeric_limits<uint64_t>::max());
        EXPECT_TRUE(VerifyTeachingSkillCatalogIntegrity(*h));
    }
    {
        // UINT64_MAX + 1 overflows to float in JSON parser and must be rejected.
        std::string rev_overflow = GoldenCatalogJson();
        const auto pos = rev_overflow.find("\"revision\": 1");
        ASSERT_NE(pos, std::string::npos);
        rev_overflow.replace(pos, 13u, "\"revision\": 18446744073709551616");
        TeachingSkillCatalogHandle h;
        EXPECT_NE(BuildVerifiedTeachingSkillCatalog(rev_overflow, h), TeachingCatalogStatus::OK);
        EXPECT_EQ(h, nullptr);
    }
}

TEST(TeachingSkillCatalogUnit, CatalogIntegrityTamperDetection) {
    TeachingSkillCatalogHandle cat;
    ASSERT_EQ(BuildDefaultWeldingMvpCatalog(cat), TeachingCatalogStatus::OK);
    ASSERT_TRUE(VerifyTeachingSkillCatalogIntegrity(*cat));

    auto check_tamper = [&](auto mutator) {
        TeachingSkillCatalog copy = *cat;
        mutator(copy);
        EXPECT_FALSE(VerifyTeachingSkillCatalogIntegrity(copy));
    };
    check_tamper([](TeachingSkillCatalog& c) { c.catalog_sha256[0] = (c.catalog_sha256[0] == '0') ? '1' : '0'; });
    check_tamper([](TeachingSkillCatalog& c) { c.canonical_json += " "; });
    check_tamper([](TeachingSkillCatalog& c) { c.catalog_id = "tampered"; });
    check_tamper([](TeachingSkillCatalog& c) { c.revision = 99ULL; });
    check_tamper([](TeachingSkillCatalog& c) { c.schema_version = "skill-catalog/2.0"; });
    check_tamper([](TeachingSkillCatalog& c) { c.skills[0].timeout_ms = 2000u; });
    check_tamper([](TeachingSkillCatalog& c) { c.skills[0].preview_required = false; });
    check_tamper([](TeachingSkillCatalog& c) { c.skills[0].recovery_policy = "IGNORE"; });
    check_tamper([](TeachingSkillCatalog& c) { c.skills[0].preconditions.pop_back(); });
    check_tamper([](TeachingSkillCatalog& c) { c.skills.pop_back(); });
}

TEST(TeachingApprovedAssetsUnit, RecipeHashCoversAll13FieldsNegZeroAndSafetyLimits) {
    const auto base = MakeValidRecipe("mig_steel");
    std::string base_sha, base_json;
    ASSERT_EQ(ComputeCanonicalWeldRecipeHash(base, base_sha, &base_json), TeachingCatalogStatus::OK);
    EXPECT_EQ(base_sha.size(), 64u);

    // Every one of the 13 WeldRecipe fields must influence the canonical hash.
    auto expect_diff_hash = [&](auto mutator, const char* label) {
        auto r = base;
        mutator(r);
        std::string sha;
        ASSERT_EQ(ComputeCanonicalWeldRecipeHash(r, sha), TeachingCatalogStatus::OK) << label;
        EXPECT_NE(sha, base_sha) << label;
    };
    expect_diff_hash([](welding::WeldRecipe& r) { r.recipe_id = "mig_steel_v2"; }, "recipe_id");
    expect_diff_hash([](welding::WeldRecipe& r) { r.wire_feed_mm_min = 6501.0; }, "wire_feed_mm_min");
    expect_diff_hash([](welding::WeldRecipe& r) { r.voltage_v = 21.6; }, "voltage_v");
    expect_diff_hash([](welding::WeldRecipe& r) { r.current_a = 186.0; }, "current_a");
    expect_diff_hash([](welding::WeldRecipe& r) { r.travel_speed_mm_s = 81.0; }, "travel_speed_mm_s");
    expect_diff_hash([](welding::WeldRecipe& r) { r.crater_wire_feed_mm_min = 2000.0; }, "crater_wire_feed_mm_min");
    expect_diff_hash([](welding::WeldRecipe& r) { r.crater_voltage_v = 15.0; }, "crater_voltage_v");
    expect_diff_hash([](welding::WeldRecipe& r) { r.preflow_ns = 55000000ULL; }, "preflow_ns");
    expect_diff_hash([](welding::WeldRecipe& r) { r.ignition_timeout_ns = 120000000ULL; }, "ignition_timeout_ns");
    // Isolate crater_fill_ns strictly by holding crater_wire_feed_mm_min and crater_voltage_v constant.
    {
        auto crater_zero = base;
        crater_zero.crater_wire_feed_mm_min = 2500.0;
        crater_zero.crater_voltage_v = 16.0;
        crater_zero.crater_fill_ns = 0ULL;
        auto crater_active = crater_zero;
        crater_active.crater_fill_ns = 20000000ULL;
        std::string sha_zero, sha_active;
        ASSERT_EQ(ComputeCanonicalWeldRecipeHash(crater_zero, sha_zero), TeachingCatalogStatus::OK);
        ASSERT_EQ(ComputeCanonicalWeldRecipeHash(crater_active, sha_active), TeachingCatalogStatus::OK);
        EXPECT_NE(sha_zero, sha_active) << "crater_fill_ns isolated hash sensitivity";
    }
    expect_diff_hash([](welding::WeldRecipe& r) { r.postflow_ns = 65000000ULL; }, "postflow_ns");
    expect_diff_hash([](welding::WeldRecipe& r) { r.arc_loss_timeout_ns = 30000000ULL; }, "arc_loss_timeout_ns");
    expect_diff_hash([](welding::WeldRecipe& r) { r.stale_feedback_ns = 20000000ULL; }, "stale_feedback_ns");

    // -0.0 normalizes to +0.0 identically.
    auto neg_zero = base;
    neg_zero.crater_wire_feed_mm_min = -0.0;
    neg_zero.crater_voltage_v = -0.0;
    std::string nz_sha, nz_json;
    ASSERT_EQ(ComputeCanonicalWeldRecipeHash(neg_zero, nz_sha, &nz_json), TeachingCatalogStatus::OK);
    EXPECT_EQ(nz_sha, base_sha);
    EXPECT_EQ(nz_json, base_json);

    // Invalid recipes rejected fail-closed (including default-constructed WeldRecipe{}).
    std::string dummy;
    EXPECT_EQ(ComputeCanonicalWeldRecipeHash(welding::WeldRecipe{}, dummy), TeachingCatalogStatus::ASSET_INVALID);
    { auto r = base; r.recipe_id = "NUL"; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }
    { auto r = base; r.voltage_v = std::numeric_limits<double>::quiet_NaN(); EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }
    { auto r = base; r.voltage_v = 4.9; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }
    { auto r = base; r.current_a = 601.0; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }
    { auto r = base; r.crater_fill_ns = 1000000ULL; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }
    { auto r = base; r.ignition_timeout_ns = 0ULL; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }
    { auto r = base; r.stale_feedback_ns = 0ULL; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }
    { auto r = base; r.postflow_ns = 60000000001ULL; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy), TeachingCatalogStatus::ASSET_INVALID); }

    // SafetyConfig enforcement.
    auto sc = MakeWeldSafetyConfig();
    EXPECT_EQ(ComputeCanonicalWeldRecipeHash(base, dummy, nullptr, &sc), TeachingCatalogStatus::OK);
    { auto r = base; r.wire_feed_mm_min = 12001.0; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy, nullptr, &sc), TeachingCatalogStatus::SAFETY_LIMIT_EXCEEDED); }
    { auto r = base; r.crater_wire_feed_mm_min = 12001.0; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy, nullptr, &sc), TeachingCatalogStatus::SAFETY_LIMIT_EXCEEDED); }
    { auto r = base; r.travel_speed_mm_s = 121.0; EXPECT_EQ(ComputeCanonicalWeldRecipeHash(r, dummy, nullptr, &sc), TeachingCatalogStatus::SAFETY_LIMIT_EXCEEDED); }
    sc.check_process = false;
    EXPECT_EQ(ComputeCanonicalWeldRecipeHash(base, dummy, nullptr, &sc), TeachingCatalogStatus::ASSET_INVALID);
}

TEST(TeachingApprovedAssetsUnit, DuplicateBindingsOrderIndependenceZeroFallbackAndTamper) {
    const auto in1 = MakeValidB22AssetsInput();
    TeachingApprovedAssetsHandle a1, a2;
    std::string det;
    const auto sc = MakeWeldSafetyConfig();
    ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(in1, a1, &sc, &det), TeachingCatalogStatus::OK) << det;
    ASSERT_NE(a1, nullptr);
    EXPECT_TRUE(VerifyTeachingApprovedAssetsIntegrity(*a1));

    // Reordered inputs produce identical sorted content & hashes, and -0.0 normalizes to +0.0 on the exact mutated poses/paths.
    auto in2 = in1;
    std::reverse(in2.recipes.begin(), in2.recipes.end());
    std::reverse(in2.poses.begin(), in2.poses.end());
    in2.poses[0].xyz_rpy_mm_rad[1] = -0.0;  // S1_exit after reverse
    in2.poses[1].xyz_rpy_mm_rad[2] = -0.0;  // S1_entry after reverse
    in2.paths[0].waypoints_xyz_rpy_mm_rad[0][2] = -0.0;
    ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(in2, a2, &sc, &det), TeachingCatalogStatus::OK) << det;
    EXPECT_EQ(a1->recipe_content_hash, a2->recipe_content_hash);
    EXPECT_EQ(a1->assets_content_hash, a2->assets_content_hash);
    const auto* p_exit = FindApprovedPose(*a2, "S1_exit");
    const auto* p_entry = FindApprovedPose(*a2, "S1_entry");
    ASSERT_NE(p_exit, nullptr);
    ASSERT_NE(p_entry, nullptr);
    EXPECT_FALSE(std::signbit(p_exit->xyz_rpy_mm_rad[1]));
    EXPECT_FALSE(std::signbit(p_entry->xyz_rpy_mm_rad[2]));
    EXPECT_FALSE(std::signbit(a2->paths[0].waypoints_xyz_rpy_mm_rad[0][2]));

    // Duplicate bindings rejected across recipes, poses, and paths.
    { auto d = in1; d.recipes.push_back(MakeValidRecipe("mig_steel")); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::DUPLICATE_BINDING); }
    { auto d = in1; auto r2 = MakeValidRecipe("mig_steel"); r2.current_a = 210.0; d.recipes.push_back(r2); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::DUPLICATE_BINDING); }
    { auto d = in1; d.poses.push_back(d.poses.front()); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::DUPLICATE_BINDING); }
    { auto d = in1; d.paths.push_back(d.paths.front()); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::DUPLICATE_BINDING); }

    // Empty & invalid poses/paths rejected (including deg-vs-rad mixup, degenerate waypoints, safety speed limit).
    { auto d = in1; d.recipes.clear(); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::ASSET_INVALID); }
    { auto d = in1; d.poses.clear(); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::ASSET_INVALID); }
    { auto d = in1; d.paths.clear(); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::ASSET_INVALID); }
    { auto d = in1; d.poses[0].xyz_rpy_mm_rad[5] = 90.0; TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::ASSET_INVALID); }
    { auto d = in1; d.poses[0].approach_speed_mm_s = 121.0; TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h, &sc), TeachingCatalogStatus::SAFETY_LIMIT_EXCEEDED); }
    { auto d = in1; d.paths[0].waypoints_xyz_rpy_mm_rad.resize(1u); TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::ASSET_INVALID); }
    { auto d = in1; d.paths[0].waypoints_xyz_rpy_mm_rad[1] = d.paths[0].waypoints_xyz_rpy_mm_rad[0]; TeachingApprovedAssetsHandle h; EXPECT_EQ(BuildVerifiedTeachingApprovedAssets(d, h), TeachingCatalogStatus::ASSET_INVALID); }

    // Zero fallback even if "mig_steel_default" is explicitly present in store.
    auto with_default = in1;
    with_default.recipes.push_back(MakeValidRecipe("mig_steel_default"));
    TeachingApprovedAssetsHandle a_def;
    ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(with_default, a_def, &sc), TeachingCatalogStatus::OK);
    ASSERT_NE(FindApprovedRecipe(*a_def, "mig_steel"), nullptr);
    ASSERT_NE(FindApprovedRecipe(*a_def, "mig_steel_default"), nullptr);
    EXPECT_EQ(FindApprovedRecipe(*a_def, ""), nullptr);
    EXPECT_EQ(FindApprovedRecipe(*a_def, "default"), nullptr);
    EXPECT_EQ(FindApprovedRecipe(*a_def, "active"), nullptr);
    EXPECT_EQ(FindApprovedRecipe(*a_def, "slot_0"), nullptr);
    EXPECT_EQ(FindApprovedRecipe(*a_def, "MIG_STEEL"), nullptr);
    EXPECT_EQ(FindApprovedRecipe(*a_def, "mig_unknown"), nullptr);
    EXPECT_EQ(FindApprovedPose(*a_def, ""), nullptr);
    EXPECT_EQ(FindApprovedPose(*a_def, "s1_entry"), nullptr);
    EXPECT_EQ(FindApprovedPath(*a_def, ""), nullptr);
    EXPECT_EQ(FindApprovedPath(*a_def, "path_unknown"), nullptr);

    // Resolved recipe set hash: order-independent, deduplicates repeated references, matches full store hash, rejects unknown.
    std::string h_sub, h_all1, h_all2, h_dup;
    ASSERT_EQ(ComputeResolvedRecipeSetHash(*a1, {"mig_steel"}, h_sub), TeachingCatalogStatus::OK);
    ASSERT_EQ(ComputeResolvedRecipeSetHash(*a1, {"mig_steel", "mig_stainless"}, h_all1), TeachingCatalogStatus::OK);
    ASSERT_EQ(ComputeResolvedRecipeSetHash(*a1, {"mig_stainless", "mig_steel"}, h_all2), TeachingCatalogStatus::OK);
    ASSERT_EQ(ComputeResolvedRecipeSetHash(*a1, {"mig_steel", "mig_stainless", "mig_steel"}, h_dup), TeachingCatalogStatus::OK);
    EXPECT_NE(h_sub, h_all1);
    EXPECT_EQ(h_all1, a1->recipe_content_hash);
    EXPECT_EQ(h_all1, h_all2);
    EXPECT_EQ(h_all1, h_dup);
    EXPECT_EQ(ComputeResolvedRecipeSetHash(*a1, {"mig_unknown"}, h_sub), TeachingCatalogStatus::NOT_FOUND);
    EXPECT_EQ(ComputeResolvedRecipeSetHash(*a1, {}, h_sub), TeachingCatalogStatus::ASSET_INVALID);

    // Tamper detection on TeachingApprovedAssets.
    auto check_tamper = [&](auto mutator) {
        TeachingApprovedAssets copy = *a1;
        mutator(copy);
        EXPECT_FALSE(VerifyTeachingApprovedAssetsIntegrity(copy));
    };
    check_tamper([](TeachingApprovedAssets& x) { x.recipe_content_hash[0] = (x.recipe_content_hash[0] == 'a') ? 'b' : 'a'; });
    check_tamper([](TeachingApprovedAssets& x) { x.assets_content_hash[0] = (x.assets_content_hash[0] == 'a') ? 'b' : 'a'; });
    check_tamper([](TeachingApprovedAssets& x) { x.recipes[0].recipe.current_a += 1.0; });
    check_tamper([](TeachingApprovedAssets& x) { x.recipes[0].recipe.crater_voltage_v = -0.0; });
    check_tamper([](TeachingApprovedAssets& x) { x.poses[0].approach_speed_mm_s = 50.0; });
    check_tamper([](TeachingApprovedAssets& x) { x.paths[0].waypoints_xyz_rpy_mm_rad[1][0] += 0.5; });
    check_tamper([](TeachingApprovedAssets& x) { std::swap(x.recipes[0], x.recipes[1]); });
}

TEST(TeachingApprovedAssetsUnit, WorldAssetBindingsAndExactSeamRecipeResolution) {
    const auto world = BuildB22World(CloneGoldenWorld());
    ASSERT_NE(world, nullptr);
    auto in = MakeValidB22AssetsInput();
    in.recipes.push_back(MakeValidRecipe("mig_steel_default"));
    TeachingApprovedAssetsHandle assets;
    std::string det;
    ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(in, assets, nullptr, &det), TeachingCatalogStatus::OK) << det;

    EXPECT_EQ(VerifyWorldAssetBindings(*world, *assets, &det), TeachingCatalogStatus::OK) << det;

    // Exact seam recipe resolution: approved succeeds, unapproved-for-seam & default/empty fail closed.
    TeachingApprovedRecipeEntry resolved{};
    ASSERT_EQ(ResolveSeamExactRecipe(*world, *assets, "S1", "mig_steel", resolved, &det), TeachingCatalogStatus::OK) << det;
    EXPECT_EQ(resolved.recipe.recipe_id, "mig_steel");
    EXPECT_EQ(resolved.content_sha256.size(), 64u);

    auto expect_cleared = [](const TeachingApprovedRecipeEntry& e) {
        EXPECT_TRUE(e.recipe.recipe_id.empty());
        EXPECT_NE(e.recipe.recipe_id, "mig_steel_default");
        EXPECT_TRUE(e.canonical_json.empty());
        EXPECT_TRUE(e.content_sha256.empty());
        EXPECT_EQ(e.recipe.wire_feed_mm_min, 0.0);
        EXPECT_EQ(e.recipe.preflow_ns, 0ULL);
        EXPECT_EQ(e.recipe.ignition_timeout_ns, 0ULL);
        EXPECT_EQ(e.recipe.stale_feedback_ns, 0ULL);
    };
    EXPECT_EQ(ResolveSeamExactRecipe(*world, *assets, "S1", "mig_stainless", resolved, &det), TeachingCatalogStatus::REFERENCE_INVALID);
    expect_cleared(resolved);
    ASSERT_EQ(ResolveSeamExactRecipe(*world, *assets, "S1", "mig_steel", resolved, &det), TeachingCatalogStatus::OK);
    EXPECT_EQ(ResolveSeamExactRecipe(*world, *assets, "S1", "mig_steel_default", resolved, &det), TeachingCatalogStatus::REFERENCE_INVALID);
    expect_cleared(resolved);
    EXPECT_EQ(ResolveSeamExactRecipe(*world, *assets, "S1", "", resolved, &det), TeachingCatalogStatus::NOT_FOUND);
    expect_cleared(resolved);
    EXPECT_EQ(ResolveSeamExactRecipe(*world, *assets, "", "mig_steel", resolved, &det), TeachingCatalogStatus::NOT_FOUND);
    expect_cleared(resolved);
    EXPECT_EQ(ResolveSeamExactRecipe(*world, *assets, "S99", "mig_steel", resolved, &det), TeachingCatalogStatus::NOT_FOUND);
    expect_cleared(resolved);

    // Negative world-asset binding cases.
    {
        auto wj = CloneGoldenWorld(); wj["seams"][0]["path_ref"] = "missing_path";
        EXPECT_EQ(VerifyWorldAssetBindings(*BuildB22World(wj), *assets), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        auto bad = in; bad.paths[0].frame_id = "base";
        TeachingApprovedAssetsHandle ah; ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(bad, ah), TeachingCatalogStatus::OK);
        EXPECT_EQ(VerifyWorldAssetBindings(*world, *ah), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        auto wj = CloneGoldenWorld(); wj["seams"][0]["entry_pose_ref"] = "missing_entry";
        EXPECT_EQ(VerifyWorldAssetBindings(*BuildB22World(wj), *assets), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        auto bad = in; bad.poses[0].frame_id = "base";
        TeachingApprovedAssetsHandle ah; ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(bad, ah), TeachingCatalogStatus::OK);
        EXPECT_EQ(VerifyWorldAssetBindings(*world, *ah), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        auto bad = in; bad.poses[0].xyz_rpy_mm_rad[0] += 0.01;  // Entry pose != path start
        TeachingApprovedAssetsHandle ah; ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(bad, ah), TeachingCatalogStatus::OK);
        EXPECT_EQ(VerifyWorldAssetBindings(*world, *ah), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        auto wj = CloneGoldenWorld(); wj["seams"][0]["exit_pose_ref"] = "missing_exit";
        EXPECT_EQ(VerifyWorldAssetBindings(*BuildB22World(wj), *assets), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        auto bad = in; bad.poses[1].frame_id = "base";
        TeachingApprovedAssetsHandle ah; ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(bad, ah), TeachingCatalogStatus::OK);
        EXPECT_EQ(VerifyWorldAssetBindings(*world, *ah), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        auto wj = CloneGoldenWorld(); wj["seams"][0]["approved_recipe_ids"] = {"unregistered_recipe"};
        EXPECT_EQ(VerifyWorldAssetBindings(*BuildB22World(wj), *assets), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    // Tampered world & tampered assets fail closed.
    {
        TeachingWorldSnapshot tampered_w = *world;
        tampered_w.world_sha256[0] = (tampered_w.world_sha256[0] == '0') ? '1' : '0';
        EXPECT_EQ(VerifyWorldAssetBindings(tampered_w, *assets), TeachingCatalogStatus::REFERENCE_INVALID);
        EXPECT_EQ(ResolveSeamExactRecipe(tampered_w, *assets, "S1", "mig_steel", resolved), TeachingCatalogStatus::REFERENCE_INVALID);
    }
    {
        TeachingApprovedAssets tampered_a = *assets;
        tampered_a.assets_content_hash[0] = (tampered_a.assets_content_hash[0] == '0') ? '1' : '0';
        EXPECT_EQ(VerifyWorldAssetBindings(*world, tampered_a), TeachingCatalogStatus::ASSET_INVALID);
        EXPECT_EQ(ResolveSeamExactRecipe(*world, tampered_a, "S1", "mig_steel", resolved), TeachingCatalogStatus::ASSET_INVALID);
    }
}

TEST(TeachingSkillCatalogProperty, PermutationInvariantsAndFuzzNoCrash) {
    uint64_t rng = 0x5EEDCF03ULL;
    auto next_u64 = [&]() -> uint64_t { rng = rng * 6364136223846793005ULL + 1442695040888963407ULL; return rng; };

    // Property: 120 random valid skill/array permutations and timeouts always pass & verify.
    for (int iter = 0; iter < 120; ++iter) {
        auto j = CloneGoldenCatalog();
        j["revision"] = static_cast<uint64_t>(iter + 1);
        for (std::size_t k = 0u; k < 3u; ++k) {
            j["skills"][k]["timeout_ms"] = static_cast<uint32_t>(1u + (next_u64() % kMaxTeachingSkillTimeoutMs));
        }
        const std::size_t a = static_cast<std::size_t>(next_u64() % 3u), b = static_cast<std::size_t>(next_u64() % 3u);
        std::swap(j["skills"][a], j["skills"][b]);
        TeachingSkillCatalogHandle h;
        ASSERT_EQ(BuildVerifiedTeachingSkillCatalog(j.dump(), h), TeachingCatalogStatus::OK);
        ASSERT_TRUE(VerifyTeachingSkillCatalogIntegrity(*h));
        EXPECT_NE(FindTeachingSkill(*h, "SelectSeam"), nullptr);
        EXPECT_NE(FindTeachingSkill(*h, "MoveToApprovedPose"), nullptr);
        EXPECT_NE(FindTeachingSkill(*h, "FollowSeam"), nullptr);
    }

    // Fuzz: 5000 mutated JSON buffers never crash or accept invalid catalogs.
    const std::string seed = GoldenCatalogJson();
    for (int iter = 0; iter < 5000; ++iter) {
        std::string buf = seed;
        const uint64_t mode = next_u64() % 5u;
        if (mode == 0u) {
            buf.resize(static_cast<std::size_t>(next_u64() % buf.size()));
        } else if (mode == 1u) {
            const std::size_t idx = static_cast<std::size_t>(next_u64() % buf.size());
            buf[idx] = static_cast<char>(next_u64() & 0xFFu);
        } else if (mode == 2u) {
            const std::size_t idx = static_cast<std::size_t>(next_u64() % buf.size());
            buf.insert(idx, "\\u0000");
        } else if (mode == 3u) {
            buf.insert(0u, "\xEF\xBB\xBF");
        } else {
            const std::size_t idx = static_cast<std::size_t>(next_u64() % buf.size());
            buf[idx] = (buf[idx] == '"') ? '\'' : static_cast<char>('0' + (next_u64() % 10u));
        }
        TeachingSkillCatalogHandle h;
        const auto st = BuildVerifiedTeachingSkillCatalog(buf, h);
        if (st == TeachingCatalogStatus::OK) {
            ASSERT_NE(h, nullptr);
            EXPECT_EQ(h->skills.size(), 3u);
            EXPECT_TRUE(VerifyTeachingSkillCatalogIntegrity(*h));
        } else {
            EXPECT_EQ(h, nullptr);
        }
    }
}

}  // namespace
}  // namespace robotcontroller::planning
