// 4-group R3 verification suite for AI-TEACH-01-CF01 (Immutable TeachingWorldSnapshot & TeachingWorldValidator).
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::planning {
namespace {

constexpr const char* kGoldenWorldB22Sha256 =
    "0aef4f1e2fdb5632ad6b66de1c97b9eb5818e622ac57921d270f4cd6845466ef";
constexpr uint64_t kCapNs = 5000000000ULL;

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

nlohmann::json CloneGolden() { return nlohmann::json::parse(GoldenWorldB22Json()); }

nlohmann::json MakeFrame(const std::string& fid, const std::string& pid, double tx = 0.0) {
    return nlohmann::json{{"frame_id", fid}, {"parent_id", pid},
                          {"transform_parent_to_frame", {1, 0, 0, tx, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}}};
}

TeachingWorldStatus BuildJson(const nlohmann::json& j, TeachingWorldHandle& out,
                              const TeachingWorldValidationPolicy& pol = {},
                              uint64_t cap_ns = kCapNs, std::string* det = nullptr) {
    return BuildVerifiedTeachingWorldSnapshot(j.dump(), cap_ns, pol, out, det);
}

TeachingWorldStatus OracleVerifyHandle(const TeachingWorldHandle& h, const TeachingWorldRuntimeCheck& c) {
    if (!h) { return TeachingWorldStatus::WORLD_REQUIRED; }
    const auto& w = *h;
    if (!w.collision_view.valid || w.revision == 0ULL || w.calibration_revision == 0ULL ||
        w.snapshot_ts_ns == 0ULL || w.captured_ns == 0ULL) {
        return TeachingWorldStatus::WORLD_REQUIRED;
    }
    if (w.obstacles.empty() || w.collision_view.obstacles_base.empty()) { return TeachingWorldStatus::WORLD_EMPTY; }
    if ((w.world_kind == "sim") != (w.clock_domain == "SIMULATION")) { return TeachingWorldStatus::WORLD_CLOCK_MISMATCH; }
    if (c.require_sim_phase1 && w.world_kind != "sim") { return TeachingWorldStatus::WORLD_PROVENANCE_INVALID; }
    if (w.clock_domain == "MONOTONIC") {
        if (w.world_kind == "belief") {
            if (c.max_age_ns == 0ULL || c.now_monotonic_ns == 0ULL || c.now_monotonic_ns < w.captured_ns ||
                (c.now_monotonic_ns - w.captured_ns) > c.max_age_ns) {
                return TeachingWorldStatus::WORLD_STALE;
            }
        } else {
            if (c.now_monotonic_ns != 0ULL && c.now_monotonic_ns < w.captured_ns) { return TeachingWorldStatus::WORLD_STALE; }
            if (c.max_age_ns > 0ULL && (c.now_monotonic_ns == 0ULL || (c.now_monotonic_ns - w.captured_ns) > c.max_age_ns)) {
                return TeachingWorldStatus::WORLD_STALE;
            }
        }
    }
    if (!c.expected_world_id.empty() && w.world_id != c.expected_world_id) { return TeachingWorldStatus::WORLD_PROVENANCE_INVALID; }
    if (c.expected_revision != 0ULL && w.revision != c.expected_revision) { return TeachingWorldStatus::WORLD_REVISION_MISMATCH; }
    if (c.expected_calibration_revision != 0ULL && w.calibration_revision != c.expected_calibration_revision) {
        return TeachingWorldStatus::WORLD_CALIBRATION_MISMATCH;
    }
    if ((!c.expected_scene_geometry_hash.empty() && w.scene_geometry_hash != c.expected_scene_geometry_hash) ||
        (!c.expected_snapshot_sha256.empty() && w.snapshot_sha256 != c.expected_snapshot_sha256) ||
        (!c.expected_world_sha256.empty() && w.world_sha256 != c.expected_world_sha256)) {
        return TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH;
    }
    if (w.workpieces.empty() || w.seams.empty() ||
        (c.require_fixture && w.fixtures.empty()) || (c.require_clamp && w.clamps.empty())) {
        return TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING;
    }
    for (const auto& id : c.required_object_ids) {
        if (id.empty() || !HasTeachingWorldObject(w, id)) { return TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING; }
    }
    return TeachingWorldStatus::OK;
}

TEST(TeachingWorldSnapshotUnit, EnumStringsBoundsAndCompileTimeImmutability) {
    static_assert(std::is_same_v<TeachingWorldHandle, std::shared_ptr<const TeachingWorldSnapshot>>);
    static_assert(std::is_const_v<TeachingWorldHandle::element_type>);
    static_assert(!std::is_constructible_v<TeachingWorldSnapshot, ValidatedSceneView>);
    static_assert(!std::is_convertible_v<ValidatedSceneView, TeachingWorldHandle>);

    const std::array<const char*, 14> kExpected = {
        "OK", "WORLD_REQUIRED", "WORLD_EMPTY", "WORLD_STALE", "WORLD_REVISION_MISMATCH",
        "WORLD_PROVENANCE_INVALID", "WORLD_CLOCK_MISMATCH", "WORLD_GEOMETRY_MISMATCH",
        "WORLD_CALIBRATION_MISMATCH", "WORLD_REQUIRED_OBJECT_MISSING",
        "PARSE_ERROR", "SCHEMA_INVALID", "GEOMETRY_INVALID", "REFERENCE_INVALID"
    };
    for (std::size_t i = 0u; i < kExpected.size(); ++i) {
        EXPECT_STREQ(ToString(static_cast<TeachingWorldStatus>(i)), kExpected[i]);
    }
    for (uint32_t v = 14u; v <= 255u; ++v) {
        EXPECT_STREQ(ToString(static_cast<TeachingWorldStatus>(v)), "UNKNOWN");
    }
}

TEST(TeachingWorldSnapshotUnit, GoldenFixtureParityCanonicalDigestsAndCollisionViewProjection) {
    TeachingWorldHandle h;
    std::string det;
    const TeachingWorldValidationPolicy pol{};
    ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(GoldenWorldB22Json(), kCapNs, pol, h, &det), TeachingWorldStatus::OK) << det;
    ASSERT_NE(h, nullptr);
    EXPECT_TRUE(det.empty());
    EXPECT_EQ(h->world_id, "cell_b22_sim");
    EXPECT_EQ(h->world_kind, "sim");
    EXPECT_EQ(h->clock_domain, "SIMULATION");
    EXPECT_EQ(h->producer, "sim_fixture");
    EXPECT_EQ(h->provenance_source, "SIM_FIXTURE");
    EXPECT_EQ(h->provenance_source_id, "bracket_fixture_v1");
    EXPECT_FALSE(h->has_provenance_confidence);
    EXPECT_TRUE(h->provenance_model_sha256.empty());
    EXPECT_EQ(h->revision, 42ULL);
    EXPECT_EQ(h->calibration_revision, 7ULL);
    EXPECT_EQ(h->snapshot_ts_ns, 1000000000ULL);
    EXPECT_EQ(h->captured_ns, kCapNs);

    // Exact cross-language parity with repo-contracts/tests/test_teaching_schemas.py REFERENCE_DIGESTS["world_b22"]
    EXPECT_EQ(h->world_sha256, kGoldenWorldB22Sha256);
    EXPECT_EQ(h->snapshot_sha256, ComputeSha256Hex(h->canonical_snapshot_json.data(), h->canonical_snapshot_json.size()));
    EXPECT_EQ(h->scene_geometry_hash.size(), 64u);
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*h));

    // Verify collision_view base-frame projection: wp_b22(400,0,500) + local(10,0,-10) = base(410,0,490)
    ASSERT_TRUE(h->collision_view.valid);
    EXPECT_EQ(h->collision_view.scene_revision, 42ULL);
    EXPECT_EQ(h->collision_view.ts_ns, 1000000000ULL);
    ASSERT_EQ(h->collision_view.obstacles_base.size(), 3u);
    EXPECT_EQ(h->collision_view.obstacles_base[0].obstacle_id, "obb_part_A");
    EXPECT_NEAR(h->collision_view.obstacles_base[0].center_base_mm[0], 410.0, 1e-9);
    EXPECT_NEAR(h->collision_view.obstacles_base[0].center_base_mm[1], 0.0, 1e-9);
    EXPECT_NEAR(h->collision_view.obstacles_base[0].center_base_mm[2], 490.0, 1e-9);

    EXPECT_TRUE(HasTeachingWorldObject(*h, "part_A"));
    EXPECT_TRUE(HasTeachingWorldObject(*h, "fixture_B"));
    EXPECT_TRUE(HasTeachingWorldObject(*h, "clamp_C"));
    EXPECT_FALSE(HasTeachingWorldObject(*h, "unknown_obj"));
    const TeachingWorldSeam* s1 = FindTeachingWorldSeam(*h, "S1");
    ASSERT_NE(s1, nullptr);
    EXPECT_EQ(s1->workpiece_id, "part_A");
    EXPECT_EQ(s1->path_ref, "path_S1_v1");
    EXPECT_EQ(FindTeachingWorldSeam(*h, "S99"), nullptr);

    // Immutable handle copy outlives original handle
    TeachingWorldHandle copy = h;
    h.reset();
    ASSERT_NE(copy, nullptr);
    EXPECT_EQ(copy->world_sha256, kGoldenWorldB22Sha256);

    // -0.0 normalization produces identical digests to +0.0
    std::string neg_zero = GoldenWorldB22Json();
    const std::size_t pos = neg_zero.find("[10, 0, -10]");
    ASSERT_NE(pos, std::string::npos);
    neg_zero.replace(pos, 12u, "[10, -0.0, -10]");
    std::string pos_zero = GoldenWorldB22Json();
    pos_zero.replace(pos_zero.find("[10, 0, -10]"), 12u, "[10, 0.0, -10]");
    TeachingWorldHandle h_nz, h_pz;
    ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(neg_zero, kCapNs, pol, h_nz), TeachingWorldStatus::OK);
    ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(pos_zero, kCapNs, pol, h_pz), TeachingWorldStatus::OK);
    EXPECT_EQ(h_nz->canonical_world_json, h_pz->canonical_world_json);
    EXPECT_EQ(h_nz->world_sha256, h_pz->world_sha256);
    EXPECT_EQ(h_nz->snapshot_sha256, h_pz->snapshot_sha256);
    EXPECT_EQ(h_nz->scene_geometry_hash, h_pz->scene_geometry_hash);
}

TEST(TeachingWorldSnapshotUnit, StrictJsonParsingBomNulDupesNonFiniteDepthAndTrailing) {
    TeachingWorldHandle h;
    std::string det;
    const TeachingWorldValidationPolicy pol{};

    const std::vector<std::string> bad_raws = {
        "",
        " \r\n\t ",
        "{\"schema_version\":\"semantic-world/1.0\"",
        "{\"a\":1,}",
        std::string(GoldenWorldB22Json()) + "{\"extra\":1}",
        "{\"a\":\"\\q\"}",
        "[]", "123", "\"str\"", "null", "true",
        std::string("\xEF\xBB\xBF") + GoldenWorldB22Json(),
        std::string("{\"a\":\"\xFF\"}"),
        std::string("{\"a\":\"\xE2\x82\"}"),
        std::string("{\"a\":\"\xE0\x80\x80\"}"),
        std::string("{\"a\":\"\xED\xA0\x80\"}"),
        std::string("{\"a\":\"\xF0\x80\x80\x80\"}"),
        std::string("{\"a\":\"\xF4\x90\x80\x80\"}"),
        std::string("{\"a\":\"x") + std::string(1u, '\0') + "y\"}",
        R"({"a":"x\u0000y"})",
        R"({"a\u0000b":1})",
        R"({"a":"\ud800"})",
        R"({"a":1,"a":2})",
        R"({"a":1,"\u0061":2})",
        R"({"provenance":{"source":"CAD","source":"SIM_FIXTURE"}})",
        R"({"v":NaN})", R"({"v":Infinity})", R"({"v":-Infinity})", R"({"v":1e999})", R"({"v":-1e999})",
        std::string(70u, '[') + "1" + std::string(70u, ']'),
        std::string(kMaxTeachingWorldJsonBytes + 1u, ' ')
    };
    for (const auto& raw : bad_raws) {
        h = std::make_shared<TeachingWorldSnapshot>();  // verify fail-closed reset
        EXPECT_EQ(BuildVerifiedTeachingWorldSnapshot(raw, kCapNs, pol, h, &det), TeachingWorldStatus::PARSE_ERROR)
            << "raw_len=" << raw.size() << " det=" << det;
        EXPECT_EQ(h, nullptr);
    }

    // Valid deep object nesting exceeding kMaxWorldJsonDepth (64) triggers json_depth_exceeded (not syntax error)
    {
        std::string deep_obj;
        for (int i = 0; i < 65; ++i) { deep_obj += "{\"a\":"; }
        deep_obj += "1";
        deep_obj.append(65u, '}');
        EXPECT_EQ(BuildVerifiedTeachingWorldSnapshot(deep_obj, kCapNs, pol, h, &det), TeachingWorldStatus::PARSE_ERROR);
        EXPECT_EQ(det, "json_depth_exceeded");
        EXPECT_EQ(h, nullptr);
    }
    // Valid 4-byte UTF-8 passes UTF-8 layer and fails at schema layer (not invalid_utf8_sequence)
    {
        auto j = CloneGolden();
        j["world_id"] = "\xF0\x9F\x94\xA5";
        EXPECT_EQ(BuildJson(j, h, pol, kCapNs, &det), TeachingWorldStatus::SCHEMA_INVALID);
        EXPECT_NE(det, "invalid_utf8_sequence");
    }

    // Duplicate key injected inside otherwise valid golden JSON
    std::string dup_gold = GoldenWorldB22Json();
    const std::size_t p = dup_gold.find("\"world_id\"");
    ASSERT_NE(p, std::string::npos);
    dup_gold.insert(p, "\"world_id\":\"spoof\",");
    EXPECT_EQ(BuildVerifiedTeachingWorldSnapshot(dup_gold, kCapNs, pol, h, &det), TeachingWorldStatus::PARSE_ERROR);
    EXPECT_EQ(h, nullptr);
    EXPECT_EQ(det, "duplicate_json_key");
}

TEST(TeachingWorldSnapshotUnit, SchemaBoundsUint64IdsAndClosedObjects) {
    TeachingWorldHandle h;
    const TeachingWorldValidationPolicy pol{};

    // uint64 boundaries: 1, 2^53+1, 2^63, UINT64_MAX PASS
    const std::array<uint64_t, 4> ok_u64 = {1ULL, (1ULL << 53) + 1ULL, 1ULL << 63, std::numeric_limits<uint64_t>::max()};
    for (uint64_t v : ok_u64) {
        auto j = CloneGolden();
        j["revision"] = v; j["calibration_revision"] = v;
        j["snapshot"]["ts_ns"] = v; j["snapshot"]["scene_revision"] = v;
        ASSERT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::OK);
        EXPECT_EQ(h->revision, v);
        EXPECT_EQ(h->calibration_revision, v);
        EXPECT_EQ(h->snapshot_ts_ns, v);
    }
    // Invalid u64: 0, -0, -1, INT64_MIN, 42.0, 1.5, 1e5, 1e-400, true, "42", null, UINT64_MAX+1
    for (const char* raw_val : {"0", "-0", "-1", "-9223372036854775808", "42.0", "1.5", "1e5", "1e-400", "true", "\"42\"", "null", "18446744073709551616"}) {
        std::string s = GoldenWorldB22Json();
        const std::size_t p = s.find("\"calibration_revision\": 7");
        ASSERT_NE(p, std::string::npos);
        s.replace(p, 25u, std::string("\"calibration_revision\": ") + raw_val);
        const auto st = BuildVerifiedTeachingWorldSnapshot(s, kCapNs, pol, h);
        EXPECT_TRUE(st == TeachingWorldStatus::SCHEMA_INVALID || st == TeachingWorldStatus::PARSE_ERROR) << raw_val;
        EXPECT_EQ(h, nullptr);
    }

    // Closed objects: missing required key & extra key at every object level
    auto check_closed = [&](nlohmann::json base, auto getter) {
        std::vector<std::string> keys;
        for (auto it = getter(base).begin(); it != getter(base).end(); ++it) { keys.push_back(it.key()); }
        for (const auto& k : keys) {
            auto d = base;
            getter(d).erase(k);
            EXPECT_NE(BuildJson(d, h, pol), TeachingWorldStatus::OK) << "missing " << k;
            EXPECT_EQ(h, nullptr);
        }
        auto extra = base;
        getter(extra)["unexpected_field"] = 1;
        EXPECT_EQ(BuildJson(extra, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        EXPECT_EQ(h, nullptr);
    };
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d; });
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["provenance"]; });
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["snapshot"]; });
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["snapshot"]["units"]; });
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["snapshot"]["frames"][0]; });
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["snapshot"]["obstacles"][0]; });
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["workpieces"][0]; });
    check_closed(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["seams"][0]; });

    // Safe IDs & DOS devices
    for (const char* ok_id : {"a", "COM0", "COM10", "LPT0", "CON_A"}) {
        auto j = CloneGolden(); j["world_id"] = ok_id;
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::OK) << ok_id;
    }
    {
        auto j = CloneGolden(); j["world_id"] = std::string(128u, 'A');
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::OK);
        j["world_id"] = std::string(129u, 'A');
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
    }
    for (const char* bad_id : {"", "part A", "a/b", "a.b", "hàn", "CON", "con", "PRN", "PrN", "AUX", "NUL", "COM1", "com9", "LPT1", "lpt9"}) {
        auto j = CloneGolden(); j["world_id"] = bad_id;
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID) << bad_id;
    }

    // Confidence & model_sha256 & enums & units
    {
        auto j = CloneGolden(); j["provenance"]["confidence"] = 0.75; j["provenance"]["model_sha256"] = std::string(64u, 'a');
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::OK);
        EXPECT_TRUE(h->has_provenance_confidence);
        EXPECT_DOUBLE_EQ(h->provenance_confidence, 0.75);
        j["provenance"]["confidence"] = -0.01; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j["provenance"]["confidence"] = 1.01; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j["provenance"]["confidence"] = false; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j["provenance"]["confidence"] = 0.5;
        j["provenance"]["model_sha256"] = std::string(64u, 'A'); EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j["provenance"]["model_sha256"] = std::string(63u, 'a'); EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
    }
    {
        auto j = CloneGolden(); j["schema_version"] = "semantic-world/2.0"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["snapshot"]["schema_version"] = "world-snapshot/0.2"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["snapshot"]["units"]["length"] = "m"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["snapshot"]["units"]["angle"] = "deg"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["world_kind"] = "live"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["provenance"]["source"] = "LLM"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["provenance"]["clock_domain"] = "WALL"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["snapshot"]["obstacles"][0]["kind"] = "clamp"; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["seams"][0]["approved_recipe_ids"] = nlohmann::json::array(); EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["seams"][0]["approved_recipe_ids"] = {"r1", "r1"}; EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        j = CloneGolden(); j["snapshot"]["frames"] = nlohmann::json::array();
        for (int i = 0; i < 33; ++i) { j["snapshot"]["frames"].push_back(MakeFrame("f_" + std::to_string(i), "base")); }
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
        // Array max-bound overflows on obstacles (>64), workpieces (>16), fixtures (>32), clamps (>32), seams (>64), recipes (>16)
        auto push_n = [&](nlohmann::json base, auto getter, int n) {
            auto sample = getter(base)[0]; getter(base) = nlohmann::json::array();
            for (int i = 0; i < n; ++i) { getter(base).push_back(sample); }
            EXPECT_EQ(BuildJson(base, h, pol), TeachingWorldStatus::SCHEMA_INVALID) << "n=" << n;
        };
        push_n(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["snapshot"]["obstacles"]; }, 65);
        push_n(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["workpieces"]; }, 17);
        push_n(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["fixtures"]; }, 33);
        push_n(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["clamps"]; }, 33);
        push_n(CloneGolden(), [](nlohmann::json& d) -> nlohmann::json& { return d["seams"]; }, 65);
        j = CloneGolden(); j["seams"][0]["approved_recipe_ids"] = nlohmann::json::array();
        for (int i = 0; i < 17; ++i) { j["seams"][0]["approved_recipe_ids"].push_back("r_" + std::to_string(i)); }
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::SCHEMA_INVALID);
    }
}

TEST(TeachingWorldSnapshotUnit, GeometryFrameGraphBindingsProvenanceAndMandatoryObjects) {
    TeachingWorldHandle h;
    const TeachingWorldValidationPolicy pol{};

    // Valid empty frames (rebased to base) and 2-hop chain
    {
        auto j = CloneGolden();
        j["snapshot"]["frames"] = nlohmann::json::array();
        j["snapshot"]["obstacles"][0]["frame_id"] = "base";
        j["workpieces"][0]["frame_id"] = "base";
        j["seams"][0]["frame_id"] = "base";
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::OK);

        auto c = CloneGolden();
        c["snapshot"]["frames"] = {MakeFrame("wp_b22", "table_f", 400.0), MakeFrame("table_f", "base", 10.0)};
        ASSERT_EQ(BuildJson(c, h, pol), TeachingWorldStatus::OK);
        EXPECT_NEAR(h->collision_view.obstacles_base[0].center_base_mm[0], 420.0, 1e-9);
    }

    // Invalid frame graph: redefine base, self-loop, dup, 2-cycle, 3-cycle, orphan
    const std::vector<nlohmann::json> bad_frames = {
        nlohmann::json::array({MakeFrame("base", "wp_b22"), MakeFrame("wp_b22", "base")}),
        nlohmann::json::array({MakeFrame("wp_b22", "wp_b22")}),
        nlohmann::json::array({MakeFrame("wp_b22", "base"), MakeFrame("wp_b22", "base")}),
        nlohmann::json::array({MakeFrame("wp_b22", "f2"), MakeFrame("f2", "wp_b22")}),
        nlohmann::json::array({MakeFrame("wp_b22", "f2"), MakeFrame("f2", "f3"), MakeFrame("f3", "wp_b22")}),
        nlohmann::json::array({MakeFrame("wp_b22", "missing_parent")})
    };
    for (const auto& frs : bad_frames) {
        auto j = CloneGolden(); j["snapshot"]["frames"] = frs;
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);
    }

    // Invalid SE(3): reflect, scale, shear, tx>1e6, bottom row, inverse residual, composed base-frame overflow
    const std::vector<std::array<double, 16>> bad_se3 = {
        {-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1},
        {2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1},
        {1, 0.1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1},
        {1, 0, 0, 1e6 + 1.0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1},
        {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1e-8, 1},
        {1.00000001, 0, 0, 400, 0, 1, 0, 0, 0, 0, 1, 500, 0, 0, 0, 1}
    };
    for (const auto& tf : bad_se3) {
        auto j = CloneGolden(); j["snapshot"]["frames"][0]["transform_parent_to_frame"] = tf;
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::GEOMETRY_INVALID);
    }
    {
        auto ov = CloneGolden();
        ov["snapshot"]["frames"] = {MakeFrame("wp_b22", "f2", 800000.0), MakeFrame("f2", "base", 800000.0)};
        EXPECT_EQ(BuildJson(ov, h, pol), TeachingWorldStatus::GEOMETRY_INVALID);  // composed base center > 1e6
    }

    // OBB & Quaternion geometry bounds
    {
        auto j = CloneGolden(); j["snapshot"]["obstacles"][1]["center_mm"] = {1e6, 1.0, 0.0};
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::GEOMETRY_INVALID);
        j = CloneGolden(); j["snapshot"]["obstacles"][1]["half_extents_mm"] = {0.0, 10.0, 10.0};
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::GEOMETRY_INVALID);
        j = CloneGolden(); j["snapshot"]["obstacles"][1]["half_extents_mm"] = {20001.0, 10.0, 10.0};
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::GEOMETRY_INVALID);
        for (const auto& q : std::vector<std::array<double, 4>>{{0, 0, 0, 0}, {0.998, 0, 0, 0}, {1.002, 0, 0, 0}}) {
            j = CloneGolden(); j["snapshot"]["obstacles"][0]["quat_wxyz"] = q;
            EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::GEOMETRY_INVALID);
        }
        j = CloneGolden(); j["snapshot"]["obstacles"][0]["quat_wxyz"] = {1.0005, 0.0, 0.0, 0.0};
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::OK);
    }

    // Revision mismatch, empty obstacles, semantic bindings, mandatory objects
    {
        auto j = CloneGolden(); j["revision"] = 43;
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::WORLD_REVISION_MISMATCH);
        j = CloneGolden(); j["snapshot"]["obstacles"] = nlohmann::json::array();
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::WORLD_EMPTY);
        j = CloneGolden(); j["workpieces"] = nlohmann::json::array();
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
        j = CloneGolden(); j["seams"] = nlohmann::json::array();
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
        j = CloneGolden(); j["clamps"][0]["obstacle_id"] = "obb_fixture_B";
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);
        j = CloneGolden(); j["workpieces"][0]["frame_id"] = "base";
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);
        j = CloneGolden(); j["fixtures"][0]["object_id"] = "part_A";
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);
        j = CloneGolden(); j["workpieces"].push_back(nlohmann::json{{"object_id", "part_A2"}, {"frame_id", "wp_b22"}, {"obstacle_id", "obb_part_A"}});
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);  // duplicate obstacle binding
        j = CloneGolden(); j["seams"][0]["frame_id"] = "base";
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);
        j = CloneGolden(); j["seams"][0]["workpiece_id"] = "unknown_wp";
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);
        j = CloneGolden(); j["seams"].push_back(j["seams"][0]);
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);
        j = CloneGolden(); j["snapshot"]["obstacles"].push_back(j["snapshot"]["obstacles"][0]);
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);  // duplicate obstacle_id
        j = CloneGolden(); j["snapshot"]["obstacles"][1]["frame_id"] = "ghost_frame";
        EXPECT_EQ(BuildJson(j, h, pol), TeachingWorldStatus::REFERENCE_INVALID);  // obstacle unknown frame_id
    }

    // Mandatory fixture/clamp/named objects policy (table-only or fixture/clamp-missing rejected)
    {
        auto no_clamp = CloneGolden(); no_clamp["clamps"] = nlohmann::json::array();
        TeachingWorldValidationPolicy req_clamp{}; req_clamp.require_clamp = true;
        EXPECT_EQ(BuildJson(no_clamp, h, req_clamp), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);

        auto no_fix = CloneGolden(); no_fix["fixtures"] = nlohmann::json::array();
        TeachingWorldValidationPolicy req_fix{}; req_fix.require_fixture = true;
        EXPECT_EQ(BuildJson(no_fix, h, req_fix), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);

        TeachingWorldValidationPolicy req_named{}; req_named.required_object_ids = {"part_A", "clamp_C"};
        EXPECT_EQ(BuildJson(CloneGolden(), h, req_named), TeachingWorldStatus::OK);
        EXPECT_EQ(BuildJson(no_clamp, h, req_named), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
        TeachingWorldValidationPolicy bad_req_id{}; bad_req_id.required_object_ids = {"CON"};
        EXPECT_EQ(BuildJson(CloneGolden(), h, bad_req_id), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
    }

    // Provenance, clock_domain, Phase-1 SIM gate, policy bounds & captured_ns == 0
    {
        for (double bad_c : {std::numeric_limits<double>::quiet_NaN(), -0.1, 1.1}) {
            TeachingWorldValidationPolicy bad_pol{}; bad_pol.min_scan_confidence = bad_c;
            EXPECT_EQ(BuildJson(CloneGolden(), h, bad_pol), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
        }
        EXPECT_EQ(BuildJson(CloneGolden(), h, pol, 0ULL), TeachingWorldStatus::WORLD_CLOCK_MISMATCH);
        auto bad_clk = CloneGolden(); bad_clk["provenance"]["clock_domain"] = "MONOTONIC";
        EXPECT_EQ(BuildJson(bad_clk, h, pol), TeachingWorldStatus::WORLD_CLOCK_MISMATCH);

        // Allowed CAD + sim + SIMULATION
        auto cad_sim = CloneGolden(); cad_sim["provenance"]["source"] = "CAD";
        EXPECT_EQ(BuildJson(cad_sim, h, pol), TeachingWorldStatus::OK);

        TeachingWorldValidationPolicy disc{}; disc.require_sim_phase1 = false;
        // SIM_FIXTURE + non-sim rejected
        auto simfix_stat = CloneGolden();
        simfix_stat["world_kind"] = "static"; simfix_stat["provenance"]["clock_domain"] = "MONOTONIC";
        EXPECT_EQ(BuildJson(simfix_stat, h, disc), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
        // CAD + belief rejected
        auto cad_bel = CloneGolden();
        cad_bel["world_kind"] = "belief"; cad_bel["provenance"]["source"] = "CAD"; cad_bel["provenance"]["clock_domain"] = "MONOTONIC";
        EXPECT_EQ(BuildJson(cad_bel, h, disc), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
        // CALIBRATED_SCAN + sim rejected
        auto scan_sim = CloneGolden();
        scan_sim["provenance"]["source"] = "CALIBRATED_SCAN"; scan_sim["provenance"]["confidence"] = 0.9;
        scan_sim["provenance"]["model_sha256"] = std::string(64u, 'b');
        EXPECT_EQ(BuildJson(scan_sim, h, disc), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);

        auto stat = CloneGolden();
        stat["world_kind"] = "static"; stat["provenance"]["source"] = "CAD"; stat["provenance"]["clock_domain"] = "MONOTONIC";
        EXPECT_EQ(BuildJson(stat, h, pol), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);  // blocked in Phase 1
        EXPECT_EQ(BuildJson(stat, h, disc), TeachingWorldStatus::OK);

        auto belief = CloneGolden();
        belief["world_kind"] = "belief"; belief["provenance"]["source"] = "CALIBRATED_SCAN"; belief["provenance"]["clock_domain"] = "MONOTONIC";
        EXPECT_EQ(BuildJson(belief, h, disc), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);  // missing confidence/model_sha256
        belief["provenance"]["confidence"] = 0.85;
        EXPECT_EQ(BuildJson(belief, h, disc), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);  // valid confidence but missing model_sha256
        belief["provenance"]["confidence"] = 0.40;
        belief["provenance"]["model_sha256"] = std::string(64u, 'b');
        EXPECT_EQ(BuildJson(belief, h, disc), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);  // below min_scan_confidence
        belief["provenance"]["confidence"] = 0.85;
        EXPECT_EQ(BuildJson(belief, h, disc), TeachingWorldStatus::OK);
        EXPECT_EQ(BuildJson(belief, h, pol), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);  // Phase 1 still blocks belief
    }
}

TEST(TeachingWorldSnapshotUnit, HashInvariantsTamperDetectionAndRuntimeVerificationAllNineCodes) {
    const TeachingWorldValidationPolicy pol{};
    TeachingWorldHandle h1;
    ASSERT_EQ(BuildJson(CloneGolden(), h1, pol), TeachingWorldStatus::OK);

    // 1. Permutation invariance of scene_geometry_hash & metadata independence
    auto j_perm = CloneGolden();
    std::reverse(j_perm["snapshot"]["obstacles"].begin(), j_perm["snapshot"]["obstacles"].end());
    j_perm["revision"] = 99; j_perm["snapshot"]["scene_revision"] = 99;
    j_perm["snapshot"]["ts_ns"] = 2000000000ULL;
    j_perm["calibration_revision"] = 12;
    TeachingWorldHandle h_perm;
    ASSERT_EQ(BuildJson(j_perm, h_perm, pol, kCapNs + 999ULL), TeachingWorldStatus::OK);
    EXPECT_EQ(h1->scene_geometry_hash, h_perm->scene_geometry_hash);
    EXPECT_NE(h1->world_sha256, h_perm->world_sha256);
    EXPECT_NE(h1->snapshot_sha256, h_perm->snapshot_sha256);

    // 2. Geometry mutation sensitivity on scene_geometry_hash
    auto j_moved = CloneGolden();
    j_moved["snapshot"]["obstacles"][2]["center_mm"] = {436, 30, 500};
    TeachingWorldHandle h_moved;
    ASSERT_EQ(BuildJson(j_moved, h_moved, pol), TeachingWorldStatus::OK);
    EXPECT_NE(h1->scene_geometry_hash, h_moved->scene_geometry_hash);

    // 3. Digest & struct-vs-JSON tamper detection (including vector order, recipe order, and -0.0)
    auto tampered = *h1;
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(tampered));
    tampered.revision = 43; EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    tampered = *h1; tampered.world_sha256[0] = (tampered.world_sha256[0] == 'a') ? 'b' : 'a';
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    tampered = *h1; tampered.snapshot_sha256[0] = (tampered.snapshot_sha256[0] == 'a') ? 'b' : 'a';
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    tampered = *h1; tampered.scene_geometry_hash[0] = (tampered.scene_geometry_hash[0] == 'a') ? 'b' : 'a';
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    tampered = *h1; tampered.collision_view.obstacles_base[0].center_base_mm[0] += 1.0;
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    // Reorder obstacles desyncing world.obstacles vs collision_view
    tampered = *h1; std::reverse(tampered.obstacles.begin(), tampered.obstacles.end());
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    // Inject -0.0 into normalized double fields
    tampered = *h1; tampered.obstacles[0].center_mm[1] = -0.0;
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    tampered = *h1; tampered.frames[0].transform_parent_to_frame[1] = -0.0;
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    tampered = *h1; tampered.provenance_confidence = -0.0;
    EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(tampered));
    // Reorder seam approved_recipe_ids
    {
        auto j2r = CloneGolden(); j2r["seams"][0]["approved_recipe_ids"] = {"mig_steel", "tig_alu"};
        TeachingWorldHandle h2r; ASSERT_EQ(BuildJson(j2r, h2r, pol), TeachingWorldStatus::OK);
        auto t2r = *h2r; EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(t2r));
        std::reverse(t2r.seams[0].approved_recipe_ids.begin(), t2r.seams[0].approved_recipe_ids.end());
        EXPECT_FALSE(VerifyTeachingWorldDigestIntegrity(t2r));
    }

    // 4. All 9 authoritative WORLD_* diagnostic codes + forged handle & freshness fail-closed checks
    TeachingWorldRuntimeCheck ok_chk{};
    ok_chk.expected_world_id = "cell_b22_sim";
    ok_chk.expected_revision = 42ULL;
    ok_chk.expected_calibration_revision = 7ULL;
    ok_chk.expected_world_sha256 = h1->world_sha256;
    ok_chk.expected_snapshot_sha256 = h1->snapshot_sha256;
    ok_chk.expected_scene_geometry_hash = h1->scene_geometry_hash;
    ok_chk.require_fixture = true; ok_chk.require_clamp = true;
    ok_chk.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    ok_chk.max_age_ns = 1500000000ULL;
    ok_chk.now_monotonic_ns = kCapNs + 1000000000000000ULL;  // SIM must NOT expire on review time
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, ok_chk), TeachingWorldStatus::OK);

    // WORLD_REQUIRED (null, invalid collision_view, zero rev/cal/ts/cap, rev/size mismatch)
    TeachingWorldHandle null_h;
    EXPECT_EQ(VerifyTeachingWorldHandle(null_h, ok_chk), TeachingWorldStatus::WORLD_REQUIRED);
    auto forged = std::make_shared<TeachingWorldSnapshot>(*h1);
    forged->collision_view.valid = false;
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_REQUIRED);
    forged = std::make_shared<TeachingWorldSnapshot>(*h1); forged->revision = 0ULL;
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_REQUIRED);
    forged = std::make_shared<TeachingWorldSnapshot>(*h1); forged->collision_view.scene_revision = 99ULL;
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_REQUIRED);

    // Forged provenance fields on SIM_FIXTURE handle (MINOR-1)
    forged = std::make_shared<TeachingWorldSnapshot>(*h1);
    forged->has_provenance_confidence = true; forged->provenance_confidence = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
    forged = std::make_shared<TeachingWorldSnapshot>(*h1);
    forged->has_provenance_confidence = true; forged->provenance_confidence = 2.0;
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
    forged = std::make_shared<TeachingWorldSnapshot>(*h1);
    forged->provenance_confidence = 0.5;  // has_provenance_confidence == false
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
    forged = std::make_shared<TeachingWorldSnapshot>(*h1);
    forged->provenance_model_sha256 = "GARBAGE";
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
    forged = std::make_shared<TeachingWorldSnapshot>(*h1);
    forged->world_id = "CON";
    EXPECT_EQ(VerifyTeachingWorldHandle(forged, ok_chk), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);

    // WORLD_EMPTY
    auto empty_obs = std::make_shared<TeachingWorldSnapshot>(*h1);
    empty_obs->obstacles.clear(); empty_obs->collision_view.obstacles_base.clear();
    EXPECT_EQ(VerifyTeachingWorldHandle(empty_obs, ok_chk), TeachingWorldStatus::WORLD_EMPTY);

    // WORLD_STALE (belief fails closed on max_age_ns==0, now==0, >max_age, rollback; static rejects rollback)
    auto jb = CloneGolden();
    jb["world_kind"] = "belief"; jb["provenance"]["source"] = "CALIBRATED_SCAN"; jb["provenance"]["clock_domain"] = "MONOTONIC";
    jb["provenance"]["confidence"] = 0.9; jb["provenance"]["model_sha256"] = std::string(64u, 'c');
    TeachingWorldValidationPolicy disc{}; disc.require_sim_phase1 = false;
    TeachingWorldHandle hb;
    ASSERT_EQ(BuildJson(jb, hb, disc, kCapNs), TeachingWorldStatus::OK);
    TeachingWorldRuntimeCheck bchk{}; bchk.require_sim_phase1 = false;
    bchk.max_age_ns = 0ULL; bchk.now_monotonic_ns = kCapNs;
    EXPECT_EQ(VerifyTeachingWorldHandle(hb, bchk), TeachingWorldStatus::WORLD_STALE);  // belief + max_age==0 MUST fail closed
    bchk.max_age_ns = 1500000000ULL; bchk.now_monotonic_ns = 0ULL;
    EXPECT_EQ(VerifyTeachingWorldHandle(hb, bchk), TeachingWorldStatus::WORLD_STALE);  // now==0
    bchk.now_monotonic_ns = kCapNs + 1500000000ULL;
    EXPECT_EQ(VerifyTeachingWorldHandle(hb, bchk), TeachingWorldStatus::OK);
    bchk.now_monotonic_ns = kCapNs + 1500000001ULL;
    EXPECT_EQ(VerifyTeachingWorldHandle(hb, bchk), TeachingWorldStatus::WORLD_STALE);
    bchk.now_monotonic_ns = kCapNs - 1ULL;  // clock rollback
    EXPECT_EQ(VerifyTeachingWorldHandle(hb, bchk), TeachingWorldStatus::WORLD_STALE);

    // static MONOTONIC: max_age==0 allowed for discovery, but clock rollback still WORLD_STALE
    auto js = CloneGolden();
    js["world_kind"] = "static"; js["provenance"]["source"] = "CAD"; js["provenance"]["clock_domain"] = "MONOTONIC";
    TeachingWorldHandle hs; ASSERT_EQ(BuildJson(js, hs, disc, kCapNs), TeachingWorldStatus::OK);
    TeachingWorldRuntimeCheck schk{}; schk.require_sim_phase1 = false; schk.max_age_ns = 0ULL;
    schk.now_monotonic_ns = 0ULL; EXPECT_EQ(VerifyTeachingWorldHandle(hs, schk), TeachingWorldStatus::OK);
    schk.now_monotonic_ns = kCapNs; EXPECT_EQ(VerifyTeachingWorldHandle(hs, schk), TeachingWorldStatus::OK);
    schk.now_monotonic_ns = kCapNs - 1ULL; EXPECT_EQ(VerifyTeachingWorldHandle(hs, schk), TeachingWorldStatus::WORLD_STALE);

    // WORLD_REVISION_MISMATCH
    auto c = ok_chk; c.expected_revision = 43ULL;
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_REVISION_MISMATCH);
    // WORLD_PROVENANCE_INVALID
    c = ok_chk; c.expected_world_id = "other_cell";
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
    // WORLD_CLOCK_MISMATCH
    auto bad_clk_h = std::make_shared<TeachingWorldSnapshot>(*h1);
    bad_clk_h->clock_domain = "MONOTONIC";
    EXPECT_EQ(VerifyTeachingWorldHandle(bad_clk_h, ok_chk), TeachingWorldStatus::WORLD_CLOCK_MISMATCH);
    // WORLD_GEOMETRY_MISMATCH (scene_geometry_hash, snapshot_sha256, world_sha256)
    c = ok_chk; c.expected_scene_geometry_hash = h_moved->scene_geometry_hash;
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH);
    c = ok_chk; c.expected_snapshot_sha256 = h_moved->snapshot_sha256;
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH);
    c = ok_chk; c.expected_world_sha256 = h_moved->world_sha256;
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH);
    // WORLD_CALIBRATION_MISMATCH
    c = ok_chk; c.expected_calibration_revision = 8ULL;
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_CALIBRATION_MISMATCH);
    // WORLD_REQUIRED_OBJECT_MISSING (named, empty req_id, require_fixture)
    c = ok_chk; c.required_object_ids.push_back("missing_clamp");
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
    c = ok_chk; c.required_object_ids = {""};
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, c), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
    auto no_fix_h = std::make_shared<TeachingWorldSnapshot>(*h1); no_fix_h->fixtures.clear();
    EXPECT_EQ(VerifyTeachingWorldHandle(no_fix_h, ok_chk), TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
}

TEST(TeachingWorldSnapshotProperty, Over1024PolicyAndRuntimeCombinationsMatchIndependentOracle) {
    TeachingWorldValidationPolicy disc{}; disc.require_sim_phase1 = false;
    TeachingWorldHandle h_sim, h_belief, h_static, h_no_clamp;
    ASSERT_EQ(BuildJson(CloneGolden(), h_sim, disc, kCapNs), TeachingWorldStatus::OK);
    auto jb = CloneGolden();
    jb["world_kind"] = "belief"; jb["provenance"]["source"] = "CALIBRATED_SCAN"; jb["provenance"]["clock_domain"] = "MONOTONIC";
    jb["provenance"]["confidence"] = 0.9; jb["provenance"]["model_sha256"] = std::string(64u, 'd');
    ASSERT_EQ(BuildJson(jb, h_belief, disc, kCapNs), TeachingWorldStatus::OK);
    auto js = CloneGolden();
    js["world_kind"] = "static"; js["provenance"]["source"] = "CAD"; js["provenance"]["clock_domain"] = "MONOTONIC";
    ASSERT_EQ(BuildJson(js, h_static, disc, kCapNs), TeachingWorldStatus::OK);
    auto jnc = CloneGolden(); jnc["clamps"] = nlohmann::json::array();
    ASSERT_EQ(BuildJson(jnc, h_no_clamp, disc, kCapNs), TeachingWorldStatus::OK);

    const std::array<TeachingWorldHandle, 5> worlds = {TeachingWorldHandle{}, h_sim, h_belief, h_static, h_no_clamp};
    std::size_t cases = 0u;
    for (const auto& w : worlds) {
        for (int req_sim = 0; req_sim < 2; ++req_sim) {
            for (int age_m = 0; age_m < 4; ++age_m) {
                for (int id_m = 0; id_m < 2; ++id_m) {
                    for (int rev_m = 0; rev_m < 2; ++rev_m) {
                        for (int cal_m = 0; cal_m < 2; ++cal_m) {
                            for (int geom_m = 0; geom_m < 2; ++geom_m) {
                                for (int req_cl = 0; req_cl < 2; ++req_cl) {
                                    for (int req_nm = 0; req_nm < 2; ++req_nm) {
                                        TeachingWorldRuntimeCheck c{};
                                        c.require_sim_phase1 = (req_sim != 0);
                                        c.max_age_ns = (age_m == 0) ? 0ULL : 1000ULL;
                                        c.now_monotonic_ns = (age_m == 0) ? 0ULL
                                                           : ((age_m == 1) ? (kCapNs + 500ULL)
                                                           : ((age_m == 2) ? (kCapNs + 1001ULL) : (kCapNs - 1ULL)));
                                        c.expected_world_id = (id_m == 0) ? std::string_view{"cell_b22_sim"} : std::string_view{"wrong_id"};
                                        c.expected_revision = (rev_m == 0) ? 42ULL : 99ULL;
                                        c.expected_calibration_revision = (cal_m == 0) ? 7ULL : 8ULL;
                                        c.expected_scene_geometry_hash = (geom_m == 0 && w) ? std::string_view{w->scene_geometry_hash}
                                                                         : ((geom_m == 0) ? std::string_view{} : std::string_view{"0000000000000000000000000000000000000000000000000000000000000000"});
                                        c.require_clamp = (req_cl != 0);
                                        if (req_nm != 0) { c.required_object_ids = {"clamp_C"}; }
                                        EXPECT_EQ(VerifyTeachingWorldHandle(w, c), OracleVerifyHandle(w, c)) << "case=" << cases;
                                        ++cases;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    EXPECT_EQ(cases, 2560u);
}

TEST(TeachingWorldSnapshotFuzz, TenThousandDynamicMutationsFailClosedZeroCrash) {
    const std::string base = GoldenWorldB22Json();
    uint64_t rng = 0x51A7F00DCAFEBABEULL;
    auto next_u64 = [&]() -> uint64_t {
        rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng;
    };
    const std::array<const char*, 6> kBadTokens = {"NaN", "Infinity", "-Infinity", "1e999", "-1e999", "null"};
    const std::array<const char*, 5> kBadUtf8 = {"\xFF", "\xE2\x82", "\xE0\x80\x80", "\xED\xA0\x80", "\xF4\x90\x80\x80"};
    const std::array<const char*, 4> kDupKeys = {"\"world_id\"", "\"source\"", "\"producer\"", "\"seam_id\""};
    std::size_t ok_cnt = 0u, rej_cnt = 0u, depth_exceeded_cnt = 0u;
    TeachingWorldValidationPolicy pol{};
    for (std::size_t i = 0u; i < 10000u; ++i) {
        std::string s = base;
        const uint64_t r = next_u64();
        const std::size_t mode = static_cast<std::size_t>(r % 16u);
        uint64_t cap = kCapNs;
        if (mode == 0u) { s.resize(static_cast<std::size_t>(next_u64() % s.size())); }
        else if (mode == 1u) {
            const std::size_t flips = 1u + static_cast<std::size_t>(next_u64() % 4u);
            for (std::size_t f = 0u; f < flips; ++f) {
                s[static_cast<std::size_t>(next_u64() % s.size())] ^= static_cast<char>((next_u64() % 255u) + 1u);
            }
        }
        else if (mode == 2u) { s.insert(0u, "\xEF\xBB\xBF"); if (next_u64() & 1u) { s.resize(s.size() - static_cast<std::size_t>(next_u64() % 32u)); } }
        else if (mode == 3u) { s.insert(static_cast<std::size_t>(next_u64() % s.size()), 1u, '\0'); }
        else if (mode == 4u) { s.insert(static_cast<std::size_t>(next_u64() % s.size()), (next_u64() & 1u) ? "\\u0000" : kBadUtf8[next_u64() % kBadUtf8.size()]); }
        else if (mode == 5u) {
            const std::size_t d = 65u + static_cast<std::size_t>(next_u64() % 20u);
            if (next_u64() & 1u) {
                s = std::string(d, '[') + "1" + std::string(d, ']');
            } else {
                s.clear();
                for (std::size_t k = 0u; k < d; ++k) { s += "{\"k\":"; }
                s += "1"; s.append(d, '}');
            }
        }
        else if (mode == 6u) {
            const char* dk = kDupKeys[next_u64() % kDupKeys.size()];
            const std::size_t pos = s.find(dk);
            if (pos != std::string::npos) { s.insert(pos, std::string(dk) + ":\"dup_" + std::to_string(next_u64() % 1000u) + "\","); }
        }
        else if (mode == 7u) { s.replace(s.find("400"), 3u, kBadTokens[next_u64() % kBadTokens.size()]); }
        else if (mode == 8u) { s.replace(s.find("\"revision\": 42"), 14u, "\"revision\": " + std::to_string(43ULL + (next_u64() % 1000ULL))); }
        else if (mode == 9u) { s.replace(s.find("\"keepout\""), 9u, (next_u64() & 1u) ? "\"fixture\"" : "\"table\""); }
        else if (mode == 10u) { s.replace(s.find("\"SIMULATION\""), 12u, (next_u64() & 1u) ? "\"MONOTONIC\"" : "\"WALL\""); }
        else if (mode == 11u) { s.replace(s.find("\"sim\""), 5u, (next_u64() & 1u) ? "\"belief\"" : "\"static\""); }
        else if (mode == 12u) {
            const double bad_s = (next_u64() & 1u) ? -1.0 : (1.5 + static_cast<double>(next_u64() % 10u));
            s.replace(s.find("1, 0, 0, 400"), 12u, std::to_string(bad_s) + ", 0, 0, 400");
        }
        else if (mode == 13u) {
            const double bad_q = (next_u64() & 1u) ? 0.0 : (1.01 + 0.01 * static_cast<double>(next_u64() % 50u));
            s.replace(s.find("[1, 0, 0, 0]"), 12u, "[" + std::to_string(bad_q) + ", 0, 0, 0]");
        }
        else if (mode == 14u) { cap = (next_u64() & 1u) ? 0ULL : kCapNs; if (cap != 0ULL) { s.replace(s.find("\"part_A\""), 8u, "\"CON\""); } }
        else { s += std::string(1u + static_cast<std::size_t>(next_u64() % 12u), 'x'); }

        TeachingWorldHandle h;
        std::string det;
        const TeachingWorldStatus st = BuildVerifiedTeachingWorldSnapshot(s, cap, pol, h, &det);
        if (st == TeachingWorldStatus::OK) {
            ASSERT_NE(h, nullptr);
            EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*h));
            ++ok_cnt;
        } else {
            EXPECT_EQ(h, nullptr) << "iter=" << i << " mode=" << mode;
            EXPECT_FALSE(det.empty());
            if (det == "json_depth_exceeded") { ++depth_exceeded_cnt; }
            ++rej_cnt;
        }
    }
    EXPECT_GT(depth_exceeded_cnt, 400u);
    EXPECT_GT(rej_cnt, 9500u);
    EXPECT_EQ(ok_cnt + rej_cnt, 10000u);
}

TEST(TeachingWorldSnapshotTiming, FiftyThousandRuntimeVerifyAndLookupSamplesUnderBudget) {
    TeachingWorldHandle h;
    ASSERT_EQ(BuildJson(CloneGolden(), h), TeachingWorldStatus::OK);
    TeachingWorldRuntimeCheck ok_chk{};
    ok_chk.expected_world_id = "cell_b22_sim";
    ok_chk.expected_revision = 42ULL;
    ok_chk.expected_calibration_revision = 7ULL;
    ok_chk.expected_world_sha256 = h->world_sha256;
    ok_chk.expected_snapshot_sha256 = h->snapshot_sha256;
    ok_chk.expected_scene_geometry_hash = h->scene_geometry_hash;
    ok_chk.require_fixture = true; ok_chk.require_clamp = true;
    ok_chk.required_object_ids = {"part_A", "fixture_B", "clamp_C"};

    auto rej_chk = ok_chk;
    rej_chk.expected_revision = 43ULL;

    auto bench = [](const char* name, uint8_t expected_val, auto&& fn) {
        constexpr std::size_t kN = 50000u;
        std::vector<double> us; us.reserve(kN);
        std::size_t mismatches = 0u;
        volatile uint8_t sink = 0u;
        for (std::size_t i = 0u; i < 1000u; ++i) {
            const uint8_t v = fn();
            sink = v;
            if (v != expected_val) { ++mismatches; }
        }
        for (std::size_t i = 0u; i < kN; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const uint8_t v = fn();
            const auto t1 = std::chrono::steady_clock::now();
            sink = v;
            if (v != expected_val) { ++mismatches; }
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        const double p50 = us[kN / 2u], p99 = us[(kN * 99u) / 100u];
        std::printf("[CF01_TIMING] %s n=%zu p50=%.3f us p99=%.3f us\n", name, kN, p50, p99);
        EXPECT_EQ(mismatches, 0u) << name;
        EXPECT_EQ(static_cast<uint8_t>(sink), expected_val) << name;
        EXPECT_LT(p50, 10.0) << name;
        EXPECT_LT(p99, 50.0) << name;
    };

    bench("verify_handle_allow", static_cast<uint8_t>(TeachingWorldStatus::OK), [&]() -> uint8_t {
        return static_cast<uint8_t>(VerifyTeachingWorldHandle(h, ok_chk));
    });
    bench("verify_handle_reject_drift", static_cast<uint8_t>(TeachingWorldStatus::WORLD_REVISION_MISMATCH), [&]() -> uint8_t {
        return static_cast<uint8_t>(VerifyTeachingWorldHandle(h, rej_chk));
    });
    bench("lookup_object_and_seam", 1u, [&]() -> uint8_t {
        const bool a = HasTeachingWorldObject(*h, "clamp_C");
        const auto* s = FindTeachingWorldSeam(*h, "S1");
        return static_cast<uint8_t>(a && s != nullptr);
    });
}

}  // namespace
}  // namespace robotcontroller::planning
