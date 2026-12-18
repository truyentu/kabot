// 4-group R3 verification suite for AI-TEACH-01-SH08:
// Manifest skill-template/1.1, TeachingExecutionPins, storage namespace isolation & legacy execution rejection.
// Locked designs: D1-A (TeachingManifestV11.cpp companion), D2-A (std::optional<TeachingExecutionPins> + MODE_FORBIDDEN
// on legacy paths + VerifyTeachingRuntimeContext), D3-A (TemplateStorageNamespace physical isolation + strict JSON / 0 auto-upgrade).
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::planning {
namespace {

using namespace robotcontroller::exec;
using namespace robotcontroller::jobs;

// Compile-time aggregate & noexcept guarantees (D2-A / D3-A).
static_assert(std::is_aggregate_v<SkillTemplateManifest>);
static_assert(std::is_aggregate_v<SkillTemplateContextPin>);
static_assert(std::is_aggregate_v<EnvelopeVerificationContext>);
static_assert(noexcept(ToString(TemplateStorageNamespace::LEGACY_AUTONOMY_V10)));
static_assert(noexcept(CanExecuteTemplateInMode(std::declval<const SkillTemplateRecord&>(), OperationMode::MANUAL_T1)));
static_assert(noexcept(SerializeTeachingManifestV11RecordJson(std::declval<const SkillTemplateRecord&>(), std::declval<std::string&>(), nullptr)));
static_assert(noexcept(ParseTeachingManifestV11RecordJson(std::declval<std::string_view>(), std::declval<std::string_view>(), std::declval<SkillTemplateRecord&>(), nullptr)));

constexpr uint64_t kCapNs = 5000000000ULL;

std::string FixturePath(const char* rel) { return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string(); }

bool ReadFileBinary(const std::filesystem::path& p, std::string& out) {
    std::ifstream ifs(p, std::ios::binary);
    if (!ifs.is_open()) return false;
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out = oss.str();
    return true;
}

bool WriteFileBinary(const std::filesystem::path& p, std::string_view data) {
    std::error_code ec;
    std::filesystem::create_directories(p.parent_path(), ec);
    std::ofstream ofs(p, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open()) return false;
    ofs.write(data.data(), static_cast<std::streamsize>(data.size()));
    ofs.flush();
    return ofs.good();
}

std::filesystem::path MakeScratchDir(const char* tag) {
    static uint64_t seq = 0ULL;
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           (std::string("sh08_") + tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" + std::to_string(++seq));
}

std::string MakeHex64(const char* seed) {
    const std::string s(seed);
    return ComputeSha256Hex(s.data(), s.size());
}

std::string MakeValidSkillFlowJson(const std::array<double, 3>& p0, const std::array<double, 3>& rpy) {
    return nlohmann::json{
        {"schema_version", "skill-flow/1.0"},
        {"program_id", "sf_sh08_bracket"},
        {"module_name", "BRACKET_CELL"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n_app"}, {"target_xyz_rpy_mm_rad", {p0[0] + 5.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 100.0}},
            {{"type", "arc_start"}, {"node_id", "n_as"}, {"recipe_id", "mig_steel"}},
            {{"type", "lin"}, {"node_id", "n_w1"}, {"target_xyz_rpy_mm_rad", {p0[0] + 15.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 80.0}},
            {{"type", "arc_end"}, {"node_id", "n_ae"}, {"recipe_id", "mig_steel"}}
        }}
    }.dump();
}

TeachingExecutionPins MakeDeterministicPins(const char* salt = "v11") {
    TeachingExecutionPins p{};
    p.scene_geometry_hash = MakeHex64((std::string("scene_") + salt).c_str());
    p.recipe_content_hash = MakeHex64((std::string("recipe_") + salt).c_str());
    p.robot_package_hash = MakeHex64((std::string("robot_") + salt).c_str());
    p.skill_catalog_hash = MakeHex64((std::string("catalog_") + salt).c_str());
    p.verification_policy_hash = MakeHex64((std::string("policy_") + salt).c_str());
    p.calibration_content_hash = MakeHex64((std::string("calib_") + salt).c_str());
    p.execution_backend = kTeachingArtifactBackendSimOnly;
    return p;
}

SkillTemplateManifest MakeManifestV10(const std::string& sf_raw, const std::string& model_sha, const char* tid = "bracket_mig_v1") {
    SkillTemplateManifest m{};
    m.schema_version = kSkillTemplateSchemaV10;
    m.template_id = tid;
    std::string csf, sf_sha;
    EXPECT_TRUE(CanonicalizeSkillFlowJson(sf_raw, csf, sf_sha));
    m.skill_flow_json = csf;
    m.skill_flow_canonical_sha256 = sf_sha;
    m.robot_model_id = "robot_package_e2_valid";
    m.tcp_id = "torch_std";
    m.tcp_revision = 3;
    m.workpiece_frame_id = "wp_b22";
    m.workpiece_frame_revision = 5;
    m.sensor_calibration_id = "calib_b22_v1";
    m.sensor_calib_revision = 7;
    m.workspace_zones_revision = 2;
    m.payload_id = "payload_torch_v1";
    m.payload_revision = 4;
    m.approved_perception_model_hashes = {model_sha};
    m.allowed_pose_envelope = {4.0, 4.0, 3.0, 1.5, 1.5, 2.0};
    m.autonomy_limits.max_online_trim_ratio = 0.20;
    m.autonomy_limits.max_loop_iterations = 50;
    m.autonomy_limits.max_autonomous_rework_passes = 1;
    m.autonomy_limits.wait_timeout_ms = 5000;
    return m;
}

SkillTemplateManifest MakeManifestV11(const std::string& sf_raw, const std::string& model_sha,
                                      const TeachingExecutionPins& pins, const char* tid = "teach_bracket_v11") {
    SkillTemplateManifest m = MakeManifestV10(sf_raw, model_sha, tid);
    m.schema_version = kSkillTemplateSchemaV11;
    std::string csf, sf_sha;
    EXPECT_EQ(ComputeTeachingNativeSkillFlowHash(sf_raw, csf, sf_sha), TeachingHashStatus::OK);
    m.skill_flow_json = std::move(csf);
    m.skill_flow_canonical_sha256 = std::move(sf_sha);
    m.teaching_pins = pins;
    return m;
}

SkillTemplateRecord MakeApprovedFrozenV11Record(const SkillTemplateManifest& m_in, uint64_t srev = 2ULL, int64_t ts_ms = 1700000000000LL) {
    SkillTemplateRecord rec{};
    rec.status = SkillTemplateStatus::APPROVED_FROZEN;
    rec.manifest = m_in;
    auto& hs = rec.manifest.approved_perception_model_hashes;
    std::sort(hs.begin(), hs.end());
    hs.erase(std::unique(hs.begin(), hs.end()), hs.end());
    rec.manifest.template_sha256 = ComputeSkillTemplateSha256(rec.manifest);
    rec.saved_revision = srev;
    rec.approved_ts_ms = ts_ms;
    return rec;
}

SkillTemplateContextPin MakeLivePinFromManifest(const SkillTemplateManifest& m, const std::string& active_model_sha, bool include_teaching_pins) {
    SkillTemplateContextPin p{};
    p.robot_model_id = m.robot_model_id;
    p.tcp_id = m.tcp_id;
    p.tcp_revision = m.tcp_revision;
    p.workpiece_frame_id = m.workpiece_frame_id;
    p.workpiece_frame_revision = m.workpiece_frame_revision;
    p.sensor_calibration_id = m.sensor_calibration_id;
    p.sensor_calib_revision = m.sensor_calib_revision;
    p.workspace_zones_revision = m.workspace_zones_revision;
    p.payload_id = m.payload_id;
    p.payload_revision = m.payload_revision;
    p.payload_verified = true;
    p.active_perception_model_sha256 = active_model_sha;
    if (include_teaching_pins) p.teaching_pins = m.teaching_pins;
    return p;
}

std::string FlipLastHexChar(std::string hex) {
    if (!hex.empty()) hex.back() = (hex.back() == '0') ? '1' : '0';
    return hex;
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

struct ManifestTestRig {
    robotcore::config::RobotPackage pkg{};
    ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::string model_sha{};
    std::string sf_json{};

    bool InitBasic() {
        if (!robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok) return false;
        tool_snap = {"torch_std", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
        q_home = BuildPackageHomeJoints11(pkg);
        if (!ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home)) return false;
        nominal_wp_tf = {1, 0, 0, xyz_home[0], 0, 1, 0, xyz_home[1], 0, 0, 1, xyz_home[2], 0, 0, 0, 1};
        model_sha = MakeHex64("vision_model_sh08_v1");
        sf_json = MakeValidSkillFlowJson(xyz_home, rpy_home);
        return true;
    }
};

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(TeachingManifestV11Test, Unit1_V10CanonicalBytesAndSha256BitForBitUnchanged) {
    // Default initialization guarantees v1.0 never inherits SIM_ONLY teaching pins.
    const SkillTemplateManifest def_m{};
    const SkillTemplateContextPin def_p{};
    EXPECT_EQ(def_m.schema_version, kSkillTemplateSchemaV10);
    EXPECT_FALSE(def_m.teaching_pins.has_value());
    EXPECT_FALSE(def_p.teaching_pins.has_value());
    EXPECT_STREQ(ToString(TemplateStorageNamespace::LEGACY_AUTONOMY_V10), "LEGACY_AUTONOMY_V10");
    EXPECT_STREQ(ToString(TemplateStorageNamespace::TEACHING_SIM_V11), "TEACHING_SIM_V11");
    EXPECT_STREQ(ToString(static_cast<TemplateStorageNamespace>(99)), "UNKNOWN");

    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    auto m10 = MakeManifestV10(rig.sf_json, rig.model_sha, "legacy_gold_v10");

    // Independent oracle of exact v1.0 canonical 16-key JSON bytes (pre-SH08 baseline).
    const nlohmann::json oracle_j{
        {"schema", "skill-template/1.0"}, {"template_id", m10.template_id},
        {"skill_flow_canonical_sha256", m10.skill_flow_canonical_sha256},
        {"robot_model_id", m10.robot_model_id}, {"tcp_id", m10.tcp_id}, {"tcp_revision", m10.tcp_revision},
        {"workpiece_frame_id", m10.workpiece_frame_id}, {"workpiece_frame_revision", m10.workpiece_frame_revision},
        {"sensor_calibration_id", m10.sensor_calibration_id}, {"sensor_calib_revision", m10.sensor_calib_revision},
        {"workspace_zones_revision", m10.workspace_zones_revision},
        {"payload_id", m10.payload_id}, {"payload_revision", m10.payload_revision},
        {"approved_perception_model_hashes", nlohmann::json::array({rig.model_sha})},
        {"allowed_pose_envelope", {{"dx_max_mm", 4.0}, {"dy_max_mm", 4.0}, {"dz_max_mm", 3.0},
            {"droll_max_deg", 1.5}, {"dpitch_max_deg", 1.5}, {"dyaw_max_deg", 2.0}}},
        {"autonomy_limits", {{"max_online_trim_ratio", 0.20}, {"max_scene_age_ms", 1500u},
            {"min_confidence", 0.88}, {"min_inlier_ratio", 0.75}, {"max_icp_rms_mm", 0.60},
            {"max_perception_retries", 2u}, {"max_loop_iterations", 50u},
            {"max_autonomous_rework_passes", 1u}, {"wait_timeout_ms", 5000u}}}
    };
    const std::string expected_bytes = oracle_j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    const std::string expected_sha = ComputeSha256Hex(expected_bytes.data(), expected_bytes.size());

    std::string actual_bytes;
    ASSERT_TRUE(BuildCanonicalSkillTemplateJson(m10, actual_bytes));
    EXPECT_EQ(actual_bytes, expected_bytes);
    EXPECT_EQ(ComputeSkillTemplateSha256(m10), expected_sha);

    // Ensure v1.0 canonical JSON has exact 16 keys and ZERO v1.1 pin keys.
    const auto parsed10 = nlohmann::json::parse(actual_bytes);
    ASSERT_TRUE(parsed10.is_object());
    EXPECT_EQ(parsed10.size(), 16u);
    EXPECT_FALSE(parsed10.contains("execution_backend"));
    EXPECT_FALSE(parsed10.contains("scene_geometry_hash"));

    // Spoofed v1.0 carrying engaged teaching_pins MUST fail-closed everywhere.
    auto spoof10 = m10;
    spoof10.teaching_pins = MakeDeterministicPins("spoof10");
    std::string bad_bytes = "dirty";
    EXPECT_FALSE(BuildCanonicalSkillTemplateJson(spoof10, bad_bytes));
    EXPECT_TRUE(bad_bytes.empty());
    EXPECT_TRUE(ComputeSkillTemplateSha256(spoof10).empty());

    ApprovedSkillTemplateRegistry reg_legacy{};
    SkillTemplateRecord out{};
    EXPECT_EQ(reg_legacy.RegisterDraft(spoof10, out), TemplateGateStatus::MODE_FORBIDDEN);

    SkillTemplateRecord spoof_rec{SkillTemplateStatus::APPROVED_FROZEN, spoof10, 2ULL, 5000};
    EXPECT_FALSE(CanExecuteTemplateInMode(spoof_rec, OperationMode::MANUAL_T1));
    EXPECT_FALSE(CanExecuteTemplateInMode(spoof_rec, OperationMode::AUTO));
    EXPECT_FALSE(CanExecuteTemplateInMode(spoof_rec, OperationMode::EXT));
    std::string det;
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(spoof_rec, MakeLivePinFromManifest(m10, rig.model_sha, false), &det),
              TemplateGateStatus::MODE_FORBIDDEN);
}

TEST(TeachingManifestV11Test, Unit2_V11Canonical23KeysAndCf07RealExecutionPinsIntegration) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());

    // Build REAL CF07 TeachingExecutionPins from disk verified-workcell-b22.json + semantic-flow-b22.json.
    std::string raw_world;
    ASSERT_TRUE(ReadFileBinary(FixturePath("teaching/verified-workcell-b22.json"), raw_world));
    TeachingWorldValidationPolicy pol{};
    pol.require_sim_phase1 = true; pol.require_fixture = true; pol.require_clamp = true;
    TeachingWorldHandle world{};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets{};
    std::string det;
    ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(raw_world, kCapNs, pol, world, &det), TeachingWorldStatus::OK) << det;
    ASSERT_EQ(BuildDefaultWeldingMvpCatalog(catalog, &det), TeachingCatalogStatus::OK) << det;

    TeachingApprovedAssetsInput ai{};
    ai.recipes.push_back(MakeValidRecipe("mig_steel"));
    ai.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}, 100.0});
    ai.poses.push_back({"S1_exit", "wp_b22", {18.0, 0.0, 8.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}, 100.0});
    ai.paths.push_back({"path_S1_v1", "wp_b22", {
        {5.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]},
        {12.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]},
        {18.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}
    }});
    ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(ai, assets, &rig.pkg.safety, &det), TeachingCatalogStatus::OK) << det;

    LoweredTeachingProgram lowered{};
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world, *catalog, *assets, SemanticLoweringOptions{}, lowered, &det),
              SemanticResolveStatus::OK) << det;

    TeachingPreviewContextInput cin{};
    cin.world = world; cin.catalog = catalog; cin.assets = assets; cin.package = rig.pkg;
    cin.tool = {"torch_std", "base", rig.pkg.safety.tcp_xyz_mm, rig.pkg.safety.tcp_rpy_rad};
    cin.start_q11 = rig.q_home;
    cin.nominal_T_base_workpiece = world->frames[0].transform_parent_to_frame;
    cin.collision_policy.floor_z_mm = -250.0; cin.collision_policy.safety_margin_mm = 8.0;
    cin.collision_policy.workpiece_torch_clearance_mm = 1.5; cin.collision_policy.max_scene_age_ns = 10000000000ULL;
    cin.collision_policy.substeps_per_segment = 8u; cin.collision_policy.max_tcp_substep_mm = 25.0;
    cin.zones.cartesian_count = 1u; cin.zones.cartesian[0].id = 1u;
    cin.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_PERMITTED;
    cin.zones.cartesian[0].min_xyz_mm = {-2000.0, -2000.0, -500.0}; cin.zones.cartesian[0].max_xyz_mm = {2000.0, 2000.0, 2500.0};
    cin.envelope = {4.0, 4.0, 3.0, 1.5, 1.5, 2.0};
    cin.pins.robot_model_id = rig.pkg.kinematics.name; cin.pins.tcp_id = "torch_std";
    cin.pins.workpiece_frame_id = "wp_b22"; cin.pins.sensor_calibration_id = "calib_b22_v1"; cin.pins.payload_id = "payload_torch_v1";
    cin.pins.tcp_revision = 3ULL; cin.pins.workpiece_frame_revision = 5ULL; cin.pins.sensor_calib_revision = 7ULL;
    cin.pins.workspace_zones_revision = 2ULL; cin.pins.payload_revision = 4ULL;
    cin.pins.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    cin.payload_verified = true; cin.now_monotonic_ns = kCapNs + 1000000ULL; cin.max_world_age_ns = 10000000000ULL;

    TeachingPreviewContextHandle pctx{};
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, pctx, &det), TeachingPreviewStatus::OK) << det;

    TeachingExecutionPins real_pins{};
    ASSERT_EQ(BuildTeachingExecutionPins(*pctx, lowered.resolved_recipe_ids, real_pins, nullptr, {}, &det), TeachingHashStatus::OK) << det;

    auto m11 = MakeManifestV11(lowered.native_skill_flow_json, rig.model_sha, real_pins, "b22_real_teach_v11");
    std::string canon11;
    ASSERT_TRUE(BuildCanonicalSkillTemplateJson(m11, canon11));
    const auto j11 = nlohmann::json::parse(canon11);
    ASSERT_TRUE(j11.is_object());
    EXPECT_EQ(j11.size(), 23u);
    EXPECT_EQ(j11["schema"], "skill-template/1.1");
    EXPECT_EQ(j11["scene_geometry_hash"], real_pins.scene_geometry_hash);
    EXPECT_EQ(j11["recipe_content_hash"], real_pins.recipe_content_hash);
    EXPECT_EQ(j11["robot_package_hash"], real_pins.robot_package_hash);
    EXPECT_EQ(j11["skill_catalog_hash"], real_pins.skill_catalog_hash);
    EXPECT_EQ(j11["verification_policy_hash"], real_pins.verification_policy_hash);
    EXPECT_EQ(j11["calibration_content_hash"], real_pins.calibration_content_hash);
    EXPECT_EQ(j11["execution_backend"], "SIM_ONLY");

    const std::string sha11 = ComputeSkillTemplateSha256(m11);
    ASSERT_TRUE(IsValidSha256Hex64(sha11));
    EXPECT_EQ(sha11, ComputeSha256Hex(canon11.data(), canon11.size()));

    // Compare against matching v1.0 manifest -> SHA MUST differ.
    auto m10 = MakeManifestV10(lowered.native_skill_flow_json, rig.model_sha, "b22_real_teach_v11");
    EXPECT_NE(sha11, ComputeSkillTemplateSha256(m10));

    // Any invalid/missing pin or non-SIM backend MUST fail-closed on canonicalization & hashing.
    { auto bad = m11; bad.teaching_pins.reset(); EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->execution_backend = "REAL_HARDWARE"; EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->execution_backend = "sim_only"; EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->execution_backend.clear(); EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->scene_geometry_hash = "not_a_sha"; EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->recipe_content_hash[0] = 'A'; EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->robot_package_hash.pop_back(); EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->skill_catalog_hash.push_back('0'); EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->verification_policy_hash[3] = 'g'; EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.teaching_pins->calibration_content_hash.clear(); EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.skill_flow_canonical_sha256.clear(); EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
    { auto bad = m11; bad.schema_version = "skill-template/1.2"; EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty()); }
}

TEST(TeachingManifestV11Test, Unit3_StorageNamespaceIsolationAndZeroAutoUpgrade) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const auto base_dir = MakeScratchDir("ns_iso");

    ApprovedSkillTemplateRegistry reg_legacy(base_dir);
    ApprovedSkillTemplateRegistry reg_teach(base_dir, TemplateStorageNamespace::TEACHING_SIM_V11);
    EXPECT_EQ(reg_legacy.StorageNamespace(), TemplateStorageNamespace::LEGACY_AUTONOMY_V10);
    EXPECT_EQ(reg_teach.StorageNamespace(), TemplateStorageNamespace::TEACHING_SIM_V11);

    // Distinct physical storage paths even with identical base directory & template_id.
    const auto p_leg = reg_legacy.ResolveStoragePath("shared_tpl");
    const auto p_tch = reg_teach.ResolveStoragePath("shared_tpl");
    EXPECT_EQ(p_leg, base_dir / "shared_tpl.template.json");
    EXPECT_EQ(p_tch, base_dir / "teaching_sim_v11" / "shared_tpl.teaching_v11.json");
    EXPECT_NE(p_leg, p_tch);
    EXPECT_TRUE(reg_legacy.ResolveStoragePath("../escape").empty());
    EXPECT_TRUE(reg_teach.ResolveStoragePath("CON").empty());
    EXPECT_TRUE(reg_teach.ResolveStoragePath("").empty());

    const auto pins = MakeDeterministicPins("ns");
    const auto m10 = MakeManifestV10(rig.sf_json, rig.model_sha, "shared_tpl");
    const auto m11 = MakeManifestV11(rig.sf_json, rig.model_sha, pins, "shared_tpl");

    // Cross-namespace RegisterDraft MUST fail-closed (no auto-upgrade 1.0 -> 1.1, no v1.1 in legacy).
    SkillTemplateRecord tmp{};
    EXPECT_EQ(reg_legacy.RegisterDraft(m11, tmp), TemplateGateStatus::MODE_FORBIDDEN);
    EXPECT_EQ(reg_teach.RegisterDraft(m10, tmp), TemplateGateStatus::MODE_FORBIDDEN);
    {
        auto bad_be = m11;
        bad_be.teaching_pins->execution_backend = "LIVE_HW";
        EXPECT_EQ(reg_teach.RegisterDraft(bad_be, tmp), TemplateGateStatus::MODE_FORBIDDEN);
    }

    // Same ID registered in both namespaces coexists cleanly with zero collision.
    SkillTemplateRecord rec10{}, rec11{};
    ASSERT_EQ(reg_legacy.RegisterDraft(m10, rec10), TemplateGateStatus::OK);
    ASSERT_EQ(reg_teach.RegisterDraft(m11, rec11), TemplateGateStatus::OK);
    EXPECT_TRUE(std::filesystem::exists(p_leg));
    EXPECT_TRUE(std::filesystem::exists(p_tch));
    EXPECT_EQ(rec11.status, SkillTemplateStatus::DRAFT_PROPOSAL);
    EXPECT_EQ(rec11.saved_revision, 1ULL);
    EXPECT_EQ(rec11.approved_ts_ms, 0);
    EXPECT_TRUE(rec11.manifest.template_sha256.empty());

    // Freeze legacy 1.0 in legacy namespace -> teaching namespace MUST stay DRAFT_PROPOSAL & unaffected.
    EnvelopeVerificationContext vctx{rig.pkg, rig.tool_snap, rig.q_home, rig.nominal_wp_tf, true, 1.0, 1.0};
    EnvelopeVerificationReport vrep{};
    SkillTemplateRecord frozen10{};
    ASSERT_EQ(reg_legacy.VerifyAndFreezeTemplate("shared_tpl", vctx, true, true, 5000, frozen10, vrep), TemplateGateStatus::OK);

    // Reload from fresh registries verifies complete isolation.
    ApprovedSkillTemplateRegistry reg_leg2(base_dir, TemplateStorageNamespace::LEGACY_AUTONOMY_V10);
    ApprovedSkillTemplateRegistry reg_tch2(base_dir, TemplateStorageNamespace::TEACHING_SIM_V11);
    SkillTemplateRecord ld10{}, ld11{};
    ASSERT_EQ(reg_leg2.LoadFromDisk("shared_tpl", ld10), TemplateGateStatus::OK);
    ASSERT_EQ(reg_tch2.LoadFromDisk("shared_tpl", ld11), TemplateGateStatus::OK);
    EXPECT_EQ(ld10.manifest.schema_version, kSkillTemplateSchemaV10);
    EXPECT_EQ(ld10.status, SkillTemplateStatus::APPROVED_FROZEN);
    EXPECT_FALSE(ld10.manifest.teaching_pins.has_value());
    EXPECT_EQ(ld11.manifest.schema_version, kSkillTemplateSchemaV11);
    EXPECT_EQ(ld11.status, SkillTemplateStatus::DRAFT_PROPOSAL);
    ASSERT_TRUE(ld11.manifest.teaching_pins.has_value());
    EXPECT_EQ(ld11.manifest.teaching_pins->scene_geometry_hash, pins.scene_geometry_hash);

    // Cross-copy attack 1: Copy frozen 1.0 file directly into teaching_sim_v11 -> MUST reject (0 auto-upgrade 1.0 -> 1.1)!
    std::string raw10, raw11;
    ASSERT_TRUE(ReadFileBinary(p_leg, raw10));
    ASSERT_TRUE(ReadFileBinary(p_tch, raw11));
    ASSERT_TRUE(WriteFileBinary(p_tch, raw10));
    SkillTemplateRecord spoof_out{};
    spoof_out.manifest.template_id = "stale_before_fail";
    EXPECT_EQ(reg_tch2.LoadFromDisk("shared_tpl", spoof_out), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
    EXPECT_TRUE(spoof_out.manifest.template_id.empty());
    // Also test under a separate template_id matching file content to verify exact error detail.
    auto j10_spoof = nlohmann::json::parse(raw10);
    j10_spoof["template_id"] = "spoof_v10_in_v11";
    ASSERT_TRUE(WriteFileBinary(base_dir / "teaching_sim_v11" / "spoof_v10_in_v11.teaching_v11.json", j10_spoof.dump(2)));
    EXPECT_EQ(reg_tch2.LoadFromDisk("spoof_v10_in_v11", spoof_out), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
    std::string pdet;
    EXPECT_EQ(ParseTeachingManifestV11RecordJson(j10_spoof.dump(), "spoof_v10_in_v11", spoof_out, &pdet),
              TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
    EXPECT_EQ(pdet, "legacy_v10_auto_upgrade_forbidden");
    // Restore original shared_tpl v11 file on disk.
    ASSERT_TRUE(WriteFileBinary(p_tch, raw11));

    // Cross-copy attack 2: Copy v1.1 file into legacy directory -> MUST reject!
    auto j11_spoof = nlohmann::json::parse(raw11);
    j11_spoof["template_id"] = "spoof_v11_in_v10";
    ASSERT_TRUE(WriteFileBinary(base_dir / "spoof_v11_in_v10.template.json", j11_spoof.dump(2)));
    EXPECT_EQ(reg_leg2.LoadFromDisk("spoof_v11_in_v10", spoof_out), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);

    // Cross-copy attack 3 (non-vacuous): Start from a 100% VALID frozen v1.0 file (confirmed OK before injection),
    // then inject EACH of the 7 v1.1 keys one-by-one without changing any v1.0 field or template_sha256 -> ALL 7 MUST reject!
    {
        const auto m10_inj = MakeManifestV10(rig.sf_json, rig.model_sha, "leg_inject_v10");
        SkillTemplateRecord d_inj{}, f_inj{}, ok_chk{};
        ASSERT_EQ(reg_legacy.RegisterDraft(m10_inj, d_inj), TemplateGateStatus::OK);
        ASSERT_EQ(reg_legacy.VerifyAndFreezeTemplate("leg_inject_v10", vctx, true, true, 5100, f_inj, vrep), TemplateGateStatus::OK);
        const auto p_inj = reg_legacy.ResolveStoragePath("leg_inject_v10");
        std::string raw_valid_v10;
        ASSERT_TRUE(ReadFileBinary(p_inj, raw_valid_v10));
        ASSERT_EQ(reg_leg2.LoadFromDisk("leg_inject_v10", ok_chk), TemplateGateStatus::OK);
        EXPECT_EQ(ok_chk.manifest.template_sha256, f_inj.manifest.template_sha256);

        const auto valid_j = nlohmann::json::parse(raw_valid_v10);
        const struct { const char* key; const char* val; } kInject[7] = {
            {"scene_geometry_hash", pins.scene_geometry_hash.c_str()},
            {"recipe_content_hash", pins.recipe_content_hash.c_str()},
            {"robot_package_hash", pins.robot_package_hash.c_str()},
            {"skill_catalog_hash", pins.skill_catalog_hash.c_str()},
            {"verification_policy_hash", pins.verification_policy_hash.c_str()},
            {"calibration_content_hash", pins.calibration_content_hash.c_str()},
            {"execution_backend", "SIM_ONLY"}
        };
        for (const auto& inj : kInject) {
            auto j_mod = valid_j;
            j_mod[inj.key] = inj.val;
            ASSERT_TRUE(WriteFileBinary(p_inj, j_mod.dump(2)));
            spoof_out = ok_chk;
            EXPECT_EQ(reg_leg2.LoadFromDisk("leg_inject_v10", spoof_out), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT) << inj.key;
            EXPECT_TRUE(spoof_out.manifest.template_id.empty()) << inj.key;
        }
        // Restore valid v1.0 and re-confirm OK (proves rejection above was strictly due to HasAnyV11Key).
        ASSERT_TRUE(WriteFileBinary(p_inj, raw_valid_v10));
        ASSERT_EQ(reg_leg2.LoadFromDisk("leg_inject_v10", ok_chk), TemplateGateStatus::OK);
    }

    // Cross-file rename attack in teaching_sim_v11 -> MUST reject!
    ASSERT_TRUE(WriteFileBinary(base_dir / "teaching_sim_v11" / "renamed_tpl.teaching_v11.json", raw11));
    EXPECT_EQ(reg_tch2.LoadFromDisk("renamed_tpl", spoof_out), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);

    // ConfigurePath(dir) preserves TEACHING_SIM_V11 and clears cached records; 2-arg switches namespace & clears.
    reg_tch2.ConfigurePath(base_dir / "other_model");
    EXPECT_EQ(reg_tch2.StorageNamespace(), TemplateStorageNamespace::TEACHING_SIM_V11);
    EXPECT_TRUE(reg_tch2.ListTemplates().empty());
    reg_tch2.ConfigurePath(base_dir, TemplateStorageNamespace::LEGACY_AUTONOMY_V10);
    EXPECT_EQ(reg_tch2.StorageNamespace(), TemplateStorageNamespace::LEGACY_AUTONOMY_V10);

    // Corrupted namespace enum fails closed on every method.
    ApprovedSkillTemplateRegistry reg_corrupt(base_dir, static_cast<TemplateStorageNamespace>(99));
    EXPECT_TRUE(reg_corrupt.ResolveStoragePath("shared_tpl").empty());
    EXPECT_EQ(reg_corrupt.RegisterDraft(m11, tmp), TemplateGateStatus::INVALID_ARGUMENT);
    EXPECT_EQ(reg_corrupt.LoadFromDisk("shared_tpl", tmp), TemplateGateStatus::INVALID_ARGUMENT);
    EXPECT_EQ(reg_corrupt.VerifyAndFreezeTemplate("shared_tpl", vctx, true, true, 5000, tmp, vrep), TemplateGateStatus::MODE_FORBIDDEN);
}

TEST(TeachingManifestV11Test, Unit4_LegacyExecutionAndFreezePathsStrictlyRejectV11AndSimOnly) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const auto base_dir = MakeScratchDir("legacy_deny");
    const auto pins = MakeDeterministicPins("deny");
    const auto m10 = MakeManifestV10(rig.sf_json, rig.model_sha, "leg_exec_v10");
    const auto m11 = MakeManifestV11(rig.sf_json, rig.model_sha, pins, "teach_exec_v11");

    const auto frozen11 = MakeApprovedFrozenV11Record(m11, 2ULL, 9000);
    ASSERT_TRUE(IsValidSha256Hex64(frozen11.manifest.template_sha256));

    // 1. CanExecuteTemplateInMode MUST reject v1.1 across ALL modes & ALL statuses.
    const OperationMode all_modes[4] = {OperationMode::MANUAL_T1, OperationMode::MANUAL_T2, OperationMode::AUTO, OperationMode::EXT};
    const SkillTemplateStatus all_st[4] = {SkillTemplateStatus::DRAFT_PROPOSAL, SkillTemplateStatus::VERIFIED_OFFLINE,
                                           SkillTemplateStatus::APPROVED_FROZEN, SkillTemplateStatus::INVALIDATED_DRIFT};
    for (auto st : all_st) {
        auto r = frozen11; r.status = st;
        for (auto md : all_modes) {
            EXPECT_FALSE(CanExecuteTemplateInMode(r, md)) << ToString(st);
        }
    }

    // 2. Legacy VerifyRuntimeContext MUST reject v1.1 & any engaged teaching_pins with MODE_FORBIDDEN.
    const auto live11 = MakeLivePinFromManifest(m11, rig.model_sha, true);
    const auto live10 = MakeLivePinFromManifest(m10, rig.model_sha, false);
    std::string det;
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen11, live11, &det), TemplateGateStatus::MODE_FORBIDDEN);
    EXPECT_EQ(det, "teaching_sim_only_template_forbidden_on_legacy_execution_path");
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen11, live10, &det), TemplateGateStatus::MODE_FORBIDDEN);

    // Legacy v1.0 frozen record with live_ctx carrying teaching_pins also rejected with MODE_FORBIDDEN.
    ApprovedSkillTemplateRegistry reg_leg(base_dir);
    SkillTemplateRecord d10{}, f10{};
    EnvelopeVerificationContext vctx{rig.pkg, rig.tool_snap, rig.q_home, rig.nominal_wp_tf, true, 1.0, 1.0};
    EnvelopeVerificationReport vrep{};
    ASSERT_EQ(reg_leg.RegisterDraft(m10, d10), TemplateGateStatus::OK);
    ASSERT_EQ(reg_leg.VerifyAndFreezeTemplate(m10.template_id, vctx, true, true, 5000, f10, vrep), TemplateGateStatus::OK);
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(f10, live10, &det), TemplateGateStatus::OK);
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(f10, live11, &det), TemplateGateStatus::MODE_FORBIDDEN);

    // 3. Legacy 2-boolean VerifyAndFreezeTemplate MUST unconditionally reject teaching v1.1 registry.
    ApprovedSkillTemplateRegistry reg_teach(base_dir, TemplateStorageNamespace::TEACHING_SIM_V11);
    SkillTemplateRecord d11{}, freeze_out{};
    ASSERT_EQ(reg_teach.RegisterDraft(m11, d11), TemplateGateStatus::OK);
    EXPECT_EQ(reg_teach.VerifyAndFreezeTemplate(m11.template_id, vctx, true, true, 9000, freeze_out, vrep), TemplateGateStatus::MODE_FORBIDDEN);
    EXPECT_EQ(vrep.status, TemplateGateStatus::MODE_FORBIDDEN);
    EXPECT_EQ(vrep.diagnostic_code, "LEGACY_FREEZE_FORBIDDEN_FOR_TEACHING_V11");
    SkillTemplateRecord still_draft{};
    ASSERT_EQ(reg_teach.GetTemplate(m11.template_id, still_draft), TemplateGateStatus::OK);
    EXPECT_EQ(still_draft.status, SkillTemplateStatus::DRAFT_PROPOSAL);

    // 4. Legacy VerifyTemplateEnvelopeOffline (untouched SH07 file) MUST also reject v1.1!
    EnvelopeVerificationReport env_rep{};
    EXPECT_EQ(VerifyTemplateEnvelopeOffline(vctx, m11, env_rep), TemplateGateStatus::INVALID_ARGUMENT);
    EXPECT_EQ(env_rep.diagnostic_code, "INVALID_MANIFEST");

    // 5. Reverse check: VerifyTeachingRuntimeContext MUST reject legacy v1.0 frozen record (MODE_FORBIDDEN).
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(f10, live10, &det), TemplateGateStatus::MODE_FORBIDDEN);
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(f10, live11, &det), TemplateGateStatus::MODE_FORBIDDEN);
}

TEST(TeachingManifestV11Test, Unit5_VerifyTeachingRuntimeContextAllPinsAndDriftMatrix) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const auto pins = MakeDeterministicPins("rt");
    const auto m11 = MakeManifestV11(rig.sf_json, rig.model_sha, pins, "teach_rt_v11");
    const auto frozen11 = MakeApprovedFrozenV11Record(m11, 2ULL, 123456);
    const auto live_ok = MakeLivePinFromManifest(m11, rig.model_sha, true);

    std::string det;
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, live_ok, &det), TemplateGateStatus::OK);
    EXPECT_EQ(det, "OK");

    // Every single one of the 6 SHA-256 TeachingExecutionPins MUST be caught with exact pin field detail.
    auto check_pin_drift = [&](auto mutate, const char* expected_det) {
        auto lp = live_ok;
        mutate(*lp.teaching_pins);
        std::string d;
        EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp, &d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_EQ(d, expected_det);
    };
    check_pin_drift([](TeachingExecutionPins& p) { p.scene_geometry_hash = FlipLastHexChar(p.scene_geometry_hash); }, "teaching_pin_drift:scene_geometry_hash");
    check_pin_drift([](TeachingExecutionPins& p) { p.recipe_content_hash = FlipLastHexChar(p.recipe_content_hash); }, "teaching_pin_drift:recipe_content_hash");
    check_pin_drift([](TeachingExecutionPins& p) { p.robot_package_hash = FlipLastHexChar(p.robot_package_hash); }, "teaching_pin_drift:robot_package_hash");
    check_pin_drift([](TeachingExecutionPins& p) { p.skill_catalog_hash = FlipLastHexChar(p.skill_catalog_hash); }, "teaching_pin_drift:skill_catalog_hash");
    check_pin_drift([](TeachingExecutionPins& p) { p.verification_policy_hash = FlipLastHexChar(p.verification_policy_hash); }, "teaching_pin_drift:verification_policy_hash");
    check_pin_drift([](TeachingExecutionPins& p) { p.calibration_content_hash = FlipLastHexChar(p.calibration_content_hash); }, "teaching_pin_drift:calibration_content_hash");

    // Non-SIM execution backend on either manifest or live_ctx -> MODE_FORBIDDEN.
    {
        auto lp = live_ok; lp.teaching_pins->execution_backend = "HARDWARE";
        EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp, &det), TemplateGateStatus::MODE_FORBIDDEN);
    }
    {
        auto rf = frozen11; rf.manifest.teaching_pins->execution_backend = "HARDWARE";
        EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok, &det), TemplateGateStatus::MODE_FORBIDDEN);
    }

    // Every base context pin MUST trigger TEMPLATE_CONTEXT_DRIFT.
    { auto lp = live_ok; lp.payload_verified = false; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.robot_model_id = "other_robot"; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.tcp_id = "other_tcp"; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.tcp_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.workpiece_frame_id = "other_wp"; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.workpiece_frame_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.sensor_calibration_id = "other_cal"; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.sensor_calib_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.workspace_zones_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.payload_id = "other_pay"; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.payload_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.active_perception_model_sha256 = MakeHex64("unapproved"); EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto lp = live_ok; lp.teaching_pins.reset(); EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }

    // Record tamper / status / metadata checks.
    { auto rf = frozen11; rf.status = SkillTemplateStatus::DRAFT_PROPOSAL; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.status = SkillTemplateStatus::VERIFIED_OFFLINE; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.status = SkillTemplateStatus::INVALIDATED_DRIFT; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.saved_revision = 0ULL; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.approved_ts_ms = 0; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.approved_ts_ms = -1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.manifest.template_sha256 = FlipLastHexChar(rf.manifest.template_sha256); EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.manifest.teaching_pins->recipe_content_hash = FlipLastHexChar(rf.manifest.teaching_pins->recipe_content_hash); EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.manifest.skill_flow_json += " "; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto rf = frozen11; rf.manifest.teaching_pins.reset(); EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
}

TEST(TeachingManifestV11Test, Unit6_StrictV11DiskCodecNegativesTamperAndIoRollback) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const auto base_dir = MakeScratchDir("codec");
    const std::string h1 = MakeHex64("m_alpha"), h2 = MakeHex64("m_beta");
    auto m11 = MakeManifestV11(rig.sf_json, h1, MakeDeterministicPins("codec"), "codec_tpl_v11");
    m11.approved_perception_model_hashes = {h2, h1};

    // Round-trip APPROVED_FROZEN via SerializeTeachingManifestV11RecordJson -> disk -> LoadFromDisk.
    const auto frozen11 = MakeApprovedFrozenV11Record(m11, 3ULL, 555555);
    std::string serialized, sdet;
    ASSERT_TRUE(SerializeTeachingManifestV11RecordJson(frozen11, serialized, &sdet)) << sdet;

    ApprovedSkillTemplateRegistry reg_teach(base_dir, TemplateStorageNamespace::TEACHING_SIM_V11);
    const auto dst = reg_teach.ResolveStoragePath("codec_tpl_v11");
    ASSERT_TRUE(WriteFileBinary(dst, serialized));

    SkillTemplateRecord loaded{};
    ASSERT_EQ(reg_teach.LoadFromDisk("codec_tpl_v11", loaded), TemplateGateStatus::OK);
    EXPECT_EQ(loaded.status, SkillTemplateStatus::APPROVED_FROZEN);
    EXPECT_EQ(loaded.saved_revision, 3ULL);
    EXPECT_EQ(loaded.approved_ts_ms, 555555);
    EXPECT_EQ(loaded.manifest.template_sha256, frozen11.manifest.template_sha256);
    ASSERT_TRUE(loaded.manifest.teaching_pins.has_value());
    EXPECT_EQ(loaded.manifest.teaching_pins->calibration_content_hash, frozen11.manifest.teaching_pins->calibration_content_hash);
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(loaded, MakeLivePinFromManifest(loaded.manifest, h1, true)),
              TemplateGateStatus::OK);

    // SerializeTeachingManifestV11RecordJson negative guards.
    {
        std::string tmp_s;
        auto bad = frozen11; bad.status = SkillTemplateStatus::INVALIDATED_DRIFT;
        EXPECT_FALSE(SerializeTeachingManifestV11RecordJson(bad, tmp_s));
        bad = frozen11; bad.saved_revision = 0;
        EXPECT_FALSE(SerializeTeachingManifestV11RecordJson(bad, tmp_s));
        bad = frozen11; bad.approved_ts_ms = 0;
        EXPECT_FALSE(SerializeTeachingManifestV11RecordJson(bad, tmp_s));
        bad = frozen11; bad.manifest.template_sha256 = FlipLastHexChar(bad.manifest.template_sha256);
        EXPECT_FALSE(SerializeTeachingManifestV11RecordJson(bad, tmp_s));
        bad = frozen11; bad.manifest.schema_version = kSkillTemplateSchemaV10;
        EXPECT_FALSE(SerializeTeachingManifestV11RecordJson(bad, tmp_s));
    }

    // Strict JSON & closed-schema negative payloads (asserting exact detail & out_record cleared on failure).
    auto expect_parse_fail = [&](std::string_view payload, TemplateGateStatus exp_st, const char* exp_det, const char* label) {
        SkillTemplateRecord out = frozen11;
        std::string d;
        EXPECT_EQ(ParseTeachingManifestV11RecordJson(payload, "codec_tpl_v11", out, &d), exp_st) << label << " detail=" << d;
        EXPECT_TRUE(out.manifest.template_id.empty()) << label;
        if (exp_det != nullptr && exp_det[0] != '\0') { EXPECT_EQ(d, exp_det) << label; }
    };

    expect_parse_fail("", TemplateGateStatus::CORRUPT_TEMPLATE, "v11_file_empty_or_oversized", "empty");
    expect_parse_fail(std::string(kMaxCanonicalJsonBytes + 1u, ' '), TemplateGateStatus::CORRUPT_TEMPLATE, "v11_file_empty_or_oversized", "oversized");
    expect_parse_fail(std::string("\xEF\xBB\xBF") + serialized, TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "utf8_bom_forbidden", "utf8_bom");
    {
        std::string nul_s = serialized;
        nul_s.insert(nul_s.begin() + 5, '\0');
        expect_parse_fail(nul_s, TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "raw_nul_byte_forbidden", "raw_nul");
    }
    {
        // Decoded \u0000 in outer JSON string -> MUST fail closed.
        const auto pos = serialized.find("\"torch_std\"");
        ASSERT_NE(pos, std::string::npos);
        std::string esc_nul = serialized;
        esc_nul.replace(pos, 11u, "\"torch\\u0000std\"");
        expect_parse_fail(esc_nul, TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "decoded_nul_in_string", "decoded_nul_outer");
    }
    {
        // Outer JSON depth > 64 -> MUST fail closed without stack overflow.
        std::string deep_outer = std::string(70u, '[') + std::string(70u, ']');
        expect_parse_fail(deep_outer, TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "json_depth_exceeded", "outer_depth_gt_64");
    }
    {
        // Duplicate key injection (raw and \uXXXX escaped).
        const auto pos = serialized.find("\"execution_backend\":\"SIM_ONLY\"");
        ASSERT_NE(pos, std::string::npos);
        std::string dup1 = serialized;
        dup1.insert(pos, "\"execution_backend\":\"REAL_HW\",");
        expect_parse_fail(dup1, TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "duplicate_json_key", "dup_key_raw");
        std::string dup2 = serialized;
        dup2.insert(pos, "\"\\u0065xecution_backend\":\"REAL_HW\",");
        expect_parse_fail(dup2, TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "duplicate_json_key", "dup_key_unicode");
    }
    const auto base_j = nlohmann::json::parse(serialized);
    { auto j = base_j; j["extra_top_key"] = true; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unexpected_v11_top_level_key_count", "extra_top_key"); }
    { auto j = base_j; j["allowed_pose_envelope"]["extra_env"] = 1.0; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unexpected_nested_key_count", "extra_env_key"); }
    { auto j = base_j; j["autonomy_limits"]["extra_lim"] = 1; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unexpected_nested_key_count", "extra_lim_key"); }
    { auto j = base_j; j["approved_perception_model_hashes"] = nlohmann::json::array({h1, h1}); expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unsorted_or_duplicate_perception_model_hashes", "dup_perception_hash"); }
    { auto j = base_j; const std::string hi = std::max(h1, h2), lo = std::min(h1, h2); j["approved_perception_model_hashes"] = nlohmann::json::array({hi, lo}); expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unsorted_or_duplicate_perception_model_hashes", "unsorted_perception_hash"); }
    { auto j = base_j; j["skill_flow_json"] = j["skill_flow_json"].get<std::string>() + " "; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "skill_flow_canonical_sha256_mismatch", "non_canonical_skill_flow"); }
    { auto j = base_j; j["tcp_revision"] = 3.0; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_or_invalid_v11_required_field", "float_for_u64"); }
    { auto j = base_j; j["tcp_revision"] = true; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_or_invalid_v11_required_field", "bool_for_u64"); }
    { auto j = base_j; j["tcp_revision"] = -1; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_or_invalid_v11_required_field", "neg_for_u64"); }
    { auto j = base_j; j["allowed_pose_envelope"]["dx_max_mm"] = true; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "invalid_envelope_or_autonomy_limits", "bool_for_fin"); }
    { auto j = base_j; j["saved_revision"] = 0; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_or_invalid_v11_required_field", "srev0"); }
    { auto j = base_j; j["approved_ts_ms"] = 0; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "template_sha256_tampered", "frozen_ats0"); }
    { auto j = base_j; j["approved_ts_ms"] = 9223372036854775808ULL; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_or_invalid_v11_required_field", "ats_overflow"); }
    { auto j = base_j; j["status"] = "DRAFT_PROPOSAL"; j["template_sha256"] = ""; j["approved_ts_ms"] = 10; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unapproved_must_have_zero_ts_and_empty_sha", "draft_nonzero_ats"); }
    { auto j = base_j; j["status"] = "DRAFT_PROPOSAL"; j["approved_ts_ms"] = 0; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unapproved_must_have_zero_ts_and_empty_sha", "draft_nonempty_sha"); }
    { auto j = base_j; j["status"] = "INVALIDATED_DRIFT"; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unsupported_persisted_status", "invalidated_status"); }
    { auto j = base_j; j["execution_backend"] = "REAL_ROBOT"; expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "non_sim_execution_backend_forbidden", "non_sim_backend"); }
    { auto j = base_j; j["recipe_content_hash"] = FlipLastHexChar(j["recipe_content_hash"].get<std::string>()); expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "template_sha256_tampered", "tampered_recipe_hash"); }

    // Embedded skill_flow_json strictness (MAJOR-2 / Spec MAJOR-1): depth > 64 (no stack overflow!), decoded \u0000, BOM, dup key, -0.0 parity with CF07.
    {
        const std::string deep_sf = std::string("{\"schema_version\":\"skill-flow/1.0\",\"extra\":") +
                                    std::string(80u, '[') + std::string(80u, ']') + "}";
        auto j = base_j; j["skill_flow_json"] = deep_sf;
        expect_parse_fail(j.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "json_depth_exceeded", "embedded_sf_depth_gt_64");

        auto m_deep = m11; m_deep.skill_flow_json = deep_sf;
        SkillTemplateRecord tmp_r{};
        EXPECT_EQ(reg_teach.RegisterDraft(m_deep, tmp_r), TemplateGateStatus::COMPILE_FAILED);

        // Decoded \u0000 inside embedded skill_flow_json -> MUST fail closed.
        std::string nul_sf = frozen11.manifest.skill_flow_json;
        const auto mpos = nul_sf.find("BRACKET_CELL");
        ASSERT_NE(mpos, std::string::npos);
        nul_sf.replace(mpos, 12u, "BRACKET\\u0000CELL");
        auto j_nul = base_j; j_nul["skill_flow_json"] = nul_sf;
        expect_parse_fail(j_nul.dump(), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "decoded_nul_in_string", "embedded_sf_decoded_nul");

        // Duplicate key & UTF-8 BOM in RegisterDraft(TEACHING_SIM_V11) -> MUST reject (COMPILE_FAILED).
        std::string dup_sf = frozen11.manifest.skill_flow_json;
        const auto kpos = dup_sf.find("\"module_name\":\"BRACKET_CELL\"");
        ASSERT_NE(kpos, std::string::npos);
        dup_sf.insert(kpos, "\"module_name\":\"DUP\",");
        auto m_dup = m11; m_dup.skill_flow_json = dup_sf;
        EXPECT_EQ(reg_teach.RegisterDraft(m_dup, tmp_r), TemplateGateStatus::COMPILE_FAILED);
        auto m_bom = m11; m_bom.skill_flow_json = std::string("\xEF\xBB\xBF") + frozen11.manifest.skill_flow_json;
        EXPECT_EQ(reg_teach.RegisterDraft(m_bom, tmp_r), TemplateGateStatus::COMPILE_FAILED);

        // -0.0 inside skill_flow_json in RegisterDraft(TEACHING_SIM_V11) normalizes identically to CF07 ComputeTeachingNativeSkillFlowHash!
        auto j_neg0 = nlohmann::json::parse(frozen11.manifest.skill_flow_json);
        j_neg0["nodes"][0]["target_xyz_rpy_mm_rad"][1] = 0.0;
        std::string neg0_sf = j_neg0.dump();
        const auto zpos = neg0_sf.find(",0.0,");
        ASSERT_NE(zpos, std::string::npos);
        neg0_sf.replace(zpos, 5u, ",-0.0,");
        std::string cf07_canon, cf07_sha;
        ASSERT_EQ(ComputeTeachingNativeSkillFlowHash(neg0_sf, cf07_canon, cf07_sha), TeachingHashStatus::OK);
        auto m_neg0 = m11; m_neg0.template_id = "neg0_parity_v11"; m_neg0.skill_flow_json = neg0_sf;
        SkillTemplateRecord d_neg0{};
        ASSERT_EQ(reg_teach.RegisterDraft(m_neg0, d_neg0), TemplateGateStatus::OK);
        EXPECT_EQ(d_neg0.manifest.skill_flow_json, cf07_canon);
        EXPECT_EQ(d_neg0.manifest.skill_flow_canonical_sha256, cf07_sha);
    }

    // Self-aliasing safety regression tests (MAJOR-1 + MINOR-2): heap-allocated template_id (> 32 chars) & aliased buffers.
    {
        const std::string long_tid = "heap_allocated_self_alias_template_id_0123456789";
        auto m_long = MakeManifestV11(rig.sf_json, h1, MakeDeterministicPins("alias"), long_tid.c_str());
        const auto f_long = MakeApprovedFrozenV11Record(m_long, 2ULL, 424242);
        std::string long_ser;
        ASSERT_TRUE(SerializeTeachingManifestV11RecordJson(f_long, long_ser));

        // 1) ParseTeachingManifestV11RecordJson(raw, rec.manifest.template_id, rec, &det) with heap template_id
        SkillTemplateRecord rec_alias = f_long;
        std::string alias_det;
        ASSERT_EQ(ParseTeachingManifestV11RecordJson(long_ser, rec_alias.manifest.template_id, rec_alias, &alias_det), TemplateGateStatus::OK) << alias_det;
        EXPECT_EQ(rec_alias.manifest.template_id, long_tid);
        EXPECT_EQ(rec_alias.manifest.template_sha256, f_long.manifest.template_sha256);

        // 2) ParseTeachingManifestV11RecordJson where raw_json aliases rec.manifest.skill_flow_json
        rec_alias = f_long;
        rec_alias.manifest.skill_flow_json = long_ser;
        ASSERT_EQ(ParseTeachingManifestV11RecordJson(rec_alias.manifest.skill_flow_json, rec_alias.manifest.template_id, rec_alias, &alias_det), TemplateGateStatus::OK);
        EXPECT_EQ(rec_alias.manifest.skill_flow_json, f_long.manifest.skill_flow_json);

        // 3) SerializeTeachingManifestV11RecordJson aliasing out_json with rec.manifest.skill_flow_json, and out_detail == &out_json on error
        rec_alias = f_long;
        ASSERT_TRUE(SerializeTeachingManifestV11RecordJson(rec_alias, rec_alias.manifest.skill_flow_json, &alias_det));
        EXPECT_EQ(rec_alias.manifest.skill_flow_json, long_ser);
        SkillTemplateRecord bad_ser_rec = f_long; bad_ser_rec.saved_revision = 0ULL;
        std::string same_buf = "preexisting";
        EXPECT_FALSE(SerializeTeachingManifestV11RecordJson(bad_ser_rec, same_buf, &same_buf));
        EXPECT_TRUE(same_buf.empty());

        // 4) BuildCanonicalSkillTemplateJson aliasing output with manifest.skill_flow_json
        auto m10_a = MakeManifestV10(rig.sf_json, h1, "alias_v10");
        const std::string exp_sha10 = ComputeSkillTemplateSha256(m10_a);
        ASSERT_TRUE(BuildCanonicalSkillTemplateJson(m10_a, m10_a.skill_flow_json));
        EXPECT_EQ(ComputeSha256Hex(m10_a.skill_flow_json.data(), m10_a.skill_flow_json.size()), exp_sha10);
        auto m11_a = m_long;
        const std::string exp_sha11 = ComputeSkillTemplateSha256(m11_a);
        ASSERT_TRUE(BuildCanonicalSkillTemplateJson(m11_a, m11_a.skill_flow_json));
        EXPECT_EQ(ComputeSha256Hex(m11_a.skill_flow_json.data(), m11_a.skill_flow_json.size()), exp_sha11);

        // 5) LoadFromDisk(rec.manifest.template_id, rec) both success and failure clearing stale rec
        const auto p_long = reg_teach.ResolveStoragePath(long_tid);
        ASSERT_TRUE(WriteFileBinary(p_long, long_ser));
        rec_alias = f_long;
        ASSERT_EQ(reg_teach.LoadFromDisk(rec_alias.manifest.template_id, rec_alias), TemplateGateStatus::OK);
        EXPECT_EQ(rec_alias.manifest.template_id, long_tid);
        ASSERT_TRUE(WriteFileBinary(p_long, "{corrupt"));
        EXPECT_EQ(reg_teach.LoadFromDisk(rec_alias.manifest.template_id, rec_alias), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_TRUE(rec_alias.manifest.template_id.empty());
    }

    // saved_revision == UINT64_MAX overflow guard (MINOR-1) & non-regular file (directory) rejection (MINOR-5).
    {
        const auto max_rec = MakeApprovedFrozenV11Record(MakeManifestV11(rig.sf_json, h1, MakeDeterministicPins("maxrev"), "maxrev_v11"),
                                                         std::numeric_limits<uint64_t>::max(), 1000);
        std::string max_ser;
        ASSERT_TRUE(SerializeTeachingManifestV11RecordJson(max_rec, max_ser));
        ASSERT_TRUE(WriteFileBinary(reg_teach.ResolveStoragePath("maxrev_v11"), max_ser));
        SkillTemplateRecord ld_max{}, upd_max{};
        ASSERT_EQ(reg_teach.LoadFromDisk("maxrev_v11", ld_max), TemplateGateStatus::OK);
        EXPECT_EQ(ld_max.saved_revision, std::numeric_limits<uint64_t>::max());
        EXPECT_EQ(reg_teach.RegisterDraft(max_rec.manifest, upd_max), TemplateGateStatus::INVALID_ARGUMENT);

        std::error_code dec;
        std::filesystem::create_directories(reg_teach.ResolveStoragePath("dir_not_file"), dec);
        EXPECT_EQ(reg_teach.LoadFromDisk("dir_not_file", upd_max), TemplateGateStatus::CORRUPT_TEMPLATE);
    }

    // Empty file on disk returns CORRUPT_TEMPLATE via LoadFromDisk.
    ASSERT_TRUE(WriteFileBinary(base_dir / "teaching_sim_v11" / "empty_tpl.teaching_v11.json", ""));
    SkillTemplateRecord tmp{};
    EXPECT_EQ(reg_teach.LoadFromDisk("empty_tpl", tmp), TemplateGateStatus::CORRUPT_TEMPLATE);

    // Transactional RegisterDraft preserves prior in-memory record on Windows locked-file IO_ERROR & cleans up .tmp.*.
    const auto io_dir = MakeScratchDir("io_rb");
    ApprovedSkillTemplateRegistry reg_io(io_dir, TemplateStorageNamespace::TEACHING_SIM_V11);
    SkillTemplateRecord d1{}, after{};
    ASSERT_EQ(reg_io.RegisterDraft(m11, d1), TemplateGateStatus::OK);
    const auto lock_path = reg_io.ResolveStoragePath(m11.template_id);
    {
        std::ifstream lock_in(lock_path, std::ios::binary);
        ASSERT_TRUE(lock_in.is_open());
        auto m11_upd = m11;
        m11_upd.tcp_revision += 1;
        SkillTemplateRecord failed{};
        EXPECT_EQ(reg_io.RegisterDraft(m11_upd, failed), TemplateGateStatus::IO_ERROR);
        ASSERT_EQ(reg_io.GetTemplate(m11.template_id, after), TemplateGateStatus::OK);
        EXPECT_EQ(after.saved_revision, 1ULL);
        EXPECT_EQ(after.manifest.tcp_revision, m11.tcp_revision);
    }
    int leftover_tmps = 0;
    for (const auto& entry : std::filesystem::directory_iterator(lock_path.parent_path())) {
        if (entry.path().filename().string().find(".tmp.") != std::string::npos) ++leftover_tmps;
    }
    EXPECT_EQ(leftover_tmps, 0);
}

// ============================================================================
// GROUP 2: PROPERTY TESTS
// ============================================================================

TEST(TeachingManifestV11Test, Property1_Exhaustive128PinDriftMaskAndModeStatusMatrix) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const auto pins = MakeDeterministicPins("prop128");
    const auto m11 = MakeManifestV11(rig.sf_json, rig.model_sha, pins, "prop_128_v11");
    const auto frozen11 = MakeApprovedFrozenV11Record(m11, 2ULL, 7777);
    const auto live_base = MakeLivePinFromManifest(m11, rig.model_sha, true);

    // Exhaustive 2^7 = 128 bitmask over all 7 TeachingExecutionPins fields.
    for (uint32_t mask = 0u; mask < 128u; ++mask) {
        auto lp = live_base;
        auto& p = *lp.teaching_pins;
        if ((mask & (1u << 0u)) != 0u) p.scene_geometry_hash = FlipLastHexChar(p.scene_geometry_hash);
        if ((mask & (1u << 1u)) != 0u) p.recipe_content_hash = FlipLastHexChar(p.recipe_content_hash);
        if ((mask & (1u << 2u)) != 0u) p.robot_package_hash = FlipLastHexChar(p.robot_package_hash);
        if ((mask & (1u << 3u)) != 0u) p.skill_catalog_hash = FlipLastHexChar(p.skill_catalog_hash);
        if ((mask & (1u << 4u)) != 0u) p.verification_policy_hash = FlipLastHexChar(p.verification_policy_hash);
        if ((mask & (1u << 5u)) != 0u) p.calibration_content_hash = FlipLastHexChar(p.calibration_content_hash);
        if ((mask & (1u << 6u)) != 0u) p.execution_backend = "REAL_HW";

        const auto st = ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp);
        if (mask == 0u) EXPECT_EQ(st, TemplateGateStatus::OK) << "mask=0";
        else if ((mask & (1u << 6u)) != 0u) EXPECT_EQ(st, TemplateGateStatus::MODE_FORBIDDEN) << "mask=" << mask;
        else EXPECT_EQ(st, TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT) << "mask=" << mask;

        // Legacy VerifyRuntimeContext MUST ALWAYS deny v1.1 with MODE_FORBIDDEN regardless of mask!
        EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen11, lp), TemplateGateStatus::MODE_FORBIDDEN) << "mask=" << mask;
    }

    // Exhaustive (schema x has_pins x status x mode) truth table for CanExecuteTemplateInMode.
    const char* schemas[4] = {kSkillTemplateSchemaV10, kSkillTemplateSchemaV11, "", "skill-template/2.0"};
    const SkillTemplateStatus statuses[5] = {SkillTemplateStatus::DRAFT_PROPOSAL, SkillTemplateStatus::VERIFIED_OFFLINE,
                                             SkillTemplateStatus::APPROVED_FROZEN, SkillTemplateStatus::INVALIDATED_DRIFT,
                                             static_cast<SkillTemplateStatus>(99)};
    const OperationMode modes[4] = {OperationMode::MANUAL_T1, OperationMode::MANUAL_T2, OperationMode::AUTO, OperationMode::EXT};
    for (int si = 0; si < 4; ++si) {
        for (int hp = 0; hp < 2; ++hp) {
            for (auto st : statuses) {
                for (auto md : modes) {
                    SkillTemplateRecord rec{};
                    rec.status = st;
                    rec.manifest = m11;
                    rec.manifest.schema_version = schemas[si];
                    if (hp == 0) rec.manifest.teaching_pins.reset();
                    const bool exp = (si == 0) && (hp == 0) &&
                        ((st == SkillTemplateStatus::APPROVED_FROZEN && (md == OperationMode::MANUAL_T1 || md == OperationMode::AUTO || md == OperationMode::EXT)) ||
                         ((st == SkillTemplateStatus::DRAFT_PROPOSAL || st == SkillTemplateStatus::VERIFIED_OFFLINE) && md == OperationMode::MANUAL_T1));
                    EXPECT_EQ(CanExecuteTemplateInMode(rec, md), exp);
                }
            }
        }
    }
}

TEST(TeachingManifestV11Test, Property2_CanonicalInvarianceAndCrossVersionSeparation) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const std::string h1 = MakeHex64("p_h1"), h2 = MakeHex64("p_h2"), h3 = MakeHex64("p_h3");
    const auto pins = MakeDeterministicPins("prop2");
    auto base10 = MakeManifestV10(rig.sf_json, h1, "prop_inv_tpl");
    base10.allowed_pose_envelope = {0.0, 4.0, 0.0, 0.0, 1.5, 0.0};
    base10.autonomy_limits.max_online_trim_ratio = 0.0;
    base10.approved_perception_model_hashes = {h1, h2, h3};
    auto base11 = base10;
    base11.schema_version = kSkillTemplateSchemaV11;
    base11.teaching_pins = pins;

    const std::string ref_sha10 = ComputeSkillTemplateSha256(base10);
    const std::string ref_sha11 = ComputeSkillTemplateSha256(base11);
    ASSERT_TRUE(IsValidSha256Hex64(ref_sha10));
    ASSERT_TRUE(IsValidSha256Hex64(ref_sha11));
    EXPECT_NE(ref_sha10, ref_sha11);

    std::mt19937_64 rng(0x5408BEEFULL);
    for (int i = 0; i < 64; ++i) {
        auto t10 = base10;
        auto t11 = base11;
        std::vector<std::string> hs = {h1, h2, h3, h1, h3};
        std::shuffle(hs.begin(), hs.end(), rng);
        t10.approved_perception_model_hashes = hs;
        t11.approved_perception_model_hashes = hs;
        if ((i & 1) != 0) { t10.allowed_pose_envelope.dx_max_mm = -0.0; t11.allowed_pose_envelope.dx_max_mm = -0.0; }
        if ((i & 2) != 0) { t10.allowed_pose_envelope.dz_max_mm = -0.0; t11.allowed_pose_envelope.dz_max_mm = -0.0; }
        if ((i & 4) != 0) { t10.autonomy_limits.max_online_trim_ratio = -0.0; t11.autonomy_limits.max_online_trim_ratio = -0.0; }
        EXPECT_EQ(ComputeSkillTemplateSha256(t10), ref_sha10);
        EXPECT_EQ(ComputeSkillTemplateSha256(t11), ref_sha11);
    }
}

// ============================================================================
// GROUP 3: FUZZ TEST (>= 10,000 deterministic mutations, 0 crash, 0 bypass)
// ============================================================================

TEST(TeachingManifestV11Test, Fuzz_12kManifestV11CodecValidationAndLegacyRejectionNeverBypasses) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const auto pins = MakeDeterministicPins("fuzz12k");
    const auto m11 = MakeManifestV11(rig.sf_json, rig.model_sha, pins, "fuzz_tpl_v11");
    const auto frozen11 = MakeApprovedFrozenV11Record(m11, 2ULL, 88888);
    const auto live_ok = MakeLivePinFromManifest(m11, rig.model_sha, true);
    std::string valid_json;
    ASSERT_TRUE(SerializeTeachingManifestV11RecordJson(frozen11, valid_json));

    std::mt19937_64 rng(0x5408F022ULL);
    ApprovedSkillTemplateRegistry reg_leg{}, reg_tch({}, TemplateStorageNamespace::TEACHING_SIM_V11);
    int positive_controls = 0;

    for (int i = 0; i < 12000; ++i) {
        const uint64_t mode = rng() % 10u;
        if (mode == 0u) {
            // Single-byte mutation in serialized v1.1 JSON -> MUST fail-closed on Parse.
            std::string mut = valid_json;
            const std::size_t idx = static_cast<std::size_t>(rng() % (mut.size() - 1u));
            mut[idx] = (mut[idx] == 'z') ? 'y' : 'z';
            if (mut != valid_json) {
                SkillTemplateRecord out{};
                EXPECT_NE(ParseTeachingManifestV11RecordJson(mut, "fuzz_tpl_v11", out), TemplateGateStatus::OK);
            }
        } else if (mode == 1u) {
            // Mutate 1 of 6 pin hashes in live_ctx -> MUST fail-closed TEMPLATE_CONTEXT_DRIFT.
            auto lp = live_ok;
            auto& p = *lp.teaching_pins;
            switch (rng() % 6u) {
                case 0u: p.scene_geometry_hash = FlipLastHexChar(p.scene_geometry_hash); break;
                case 1u: p.recipe_content_hash = FlipLastHexChar(p.recipe_content_hash); break;
                case 2u: p.robot_package_hash = FlipLastHexChar(p.robot_package_hash); break;
                case 3u: p.skill_catalog_hash = FlipLastHexChar(p.skill_catalog_hash); break;
                case 4u: p.verification_policy_hash = FlipLastHexChar(p.verification_policy_hash); break;
                default: p.calibration_content_hash = FlipLastHexChar(p.calibration_content_hash); break;
            }
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        } else if (mode == 2u) {
            // Non-SIM execution backend -> MODE_FORBIDDEN & empty SHA.
            static const char* const kBadBe[5] = {"", "REAL_HARDWARE", "sim_only", "SIM_ONLY ", "AUTO"};
            auto m = m11;
            m.teaching_pins->execution_backend = kBadBe[rng() % 5u];
            EXPECT_TRUE(ComputeSkillTemplateSha256(m).empty());
            SkillTemplateRecord out{};
            EXPECT_EQ(reg_tch.RegisterDraft(m, out), TemplateGateStatus::MODE_FORBIDDEN);
        } else if (mode == 3u) {
            // Legacy execution & verification MUST always reject v1.1.
            auto opm = static_cast<OperationMode>(rng() % 4u);
            EXPECT_FALSE(CanExecuteTemplateInMode(frozen11, opm));
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen11, live_ok), TemplateGateStatus::MODE_FORBIDDEN);
        } else if (mode == 4u) {
            // Corrupt template_sha256 in frozen11 -> TEMPLATE_CONTEXT_DRIFT.
            auto rf = frozen11;
            const std::size_t idx = static_cast<std::size_t>(rng() % rf.manifest.template_sha256.size());
            rf.manifest.template_sha256[idx] = (rf.manifest.template_sha256[idx] == 'a') ? 'b' : 'a';
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(rf, live_ok), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        } else if (mode == 5u) {
            // Random garbage / BOM / NUL / truncated strings to ParseTeachingManifestV11RecordJson.
            const std::size_t len = 1u + static_cast<std::size_t>(rng() % 64u);
            std::string junk(len, '\0');
            for (std::size_t k = 0; k < len; ++k) junk[k] = static_cast<char>(rng() & 0xFFu);
            SkillTemplateRecord out{};
            EXPECT_NE(ParseTeachingManifestV11RecordJson(junk, "fuzz_tpl_v11", out), TemplateGateStatus::OK);
        } else if (mode == 6u) {
            // Cross-namespace RegisterDraft attacks.
            SkillTemplateRecord out{};
            if ((rng() & 1u) == 0u) {
                EXPECT_EQ(reg_leg.RegisterDraft(m11, out), TemplateGateStatus::MODE_FORBIDDEN);
            } else {
                auto m10 = MakeManifestV10(rig.sf_json, rig.model_sha, "fuzz_tpl_v10");
                EXPECT_EQ(reg_tch.RegisterDraft(m10, out), TemplateGateStatus::MODE_FORBIDDEN);
            }
        } else if (mode == 7u) {
            // Random base pin drift on VerifyTeachingRuntimeContext.
            auto lp = live_ok;
            switch (rng() % 6u) {
                case 0u: lp.tcp_revision += 1ULL + (rng() % 3ULL); break;
                case 1u: lp.workpiece_frame_revision += 1ULL; break;
                case 2u: lp.sensor_calib_revision += 1ULL; break;
                case 3u: lp.workspace_zones_revision += 1ULL; break;
                case 4u: lp.payload_revision += 1ULL; break;
                default: lp.payload_verified = false; break;
            }
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, lp), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        } else if (mode == 8u) {
            // Non-finite envelope/limits on v1.1 -> empty SHA & INVALID_ARGUMENT.
            auto bad = m11;
            bad.allowed_pose_envelope.dx_max_mm = ((rng() & 1u) == 0u) ? std::numeric_limits<double>::quiet_NaN() : -0.1;
            EXPECT_TRUE(ComputeSkillTemplateSha256(bad).empty());
            SkillTemplateRecord out{};
            EXPECT_EQ(reg_tch.RegisterDraft(bad, out), TemplateGateStatus::INVALID_ARGUMENT);
        } else {
            // Positive control (~10% of cases).
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, live_ok), TemplateGateStatus::OK);
            ++positive_controls;
        }
    }
    EXPECT_GT(positive_controls, 800);
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS (Strict unrelaxed thresholds)
// ============================================================================

TEST(TeachingManifestV11Test, Timing_V11HashVerifyParseAndLegacyRejectMeetBudgets) {
    ManifestTestRig rig{};
    ASSERT_TRUE(rig.InitBasic());
    const auto pins = MakeDeterministicPins("timing");
    const auto m11 = MakeManifestV11(rig.sf_json, rig.model_sha, pins, "timing_tpl_v11");
    const auto frozen11 = MakeApprovedFrozenV11Record(m11, 2ULL, 99999);
    const auto live_ok = MakeLivePinFromManifest(m11, rig.model_sha, true);
    std::string serialized;
    ASSERT_TRUE(SerializeTeachingManifestV11RecordJson(frozen11, serialized));

    auto measure_us = [](int n, auto fn) {
        for (int w = 0; w < 10; ++w) fn();
        std::vector<double> samples(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            fn();
            samples[static_cast<std::size_t>(i)] =
                std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        }
        std::sort(samples.begin(), samples.end());
        return std::pair<double, double>{
            samples[static_cast<std::size_t>(n) / 2u],
            samples[static_cast<std::size_t>((static_cast<std::size_t>(n) * 99u) / 100u)]
        };
    };

    const auto [hash_p50, hash_p99] = measure_us(500, [&]() {
        const auto h = ComputeSkillTemplateSha256(m11);
        ASSERT_EQ(h.size(), 64u);
    });
    const auto [ver_p50, ver_p99] = measure_us(500, [&]() {
        ASSERT_EQ(ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(frozen11, live_ok), TemplateGateStatus::OK);
    });
    const auto [parse_p50, parse_p99] = measure_us(200, [&]() {
        SkillTemplateRecord out{};
        ASSERT_EQ(ParseTeachingManifestV11RecordJson(serialized, "timing_tpl_v11", out), TemplateGateStatus::OK);
    });
    const auto [rej_p50, rej_p99] = measure_us(2000, [&]() {
        ASSERT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen11, live_ok), TemplateGateStatus::MODE_FORBIDDEN);
        ASSERT_FALSE(CanExecuteTemplateInMode(frozen11, OperationMode::AUTO));
    });

    std::cout << "[SH08_TIMING]"
              << " hash_p50_us=" << hash_p50 << " hash_p99_us=" << hash_p99
              << " verify_p50_us=" << ver_p50 << " verify_p99_us=" << ver_p99
              << " parse_p50_us=" << parse_p50 << " parse_p99_us=" << parse_p99
              << " legacy_reject_p50_us=" << rej_p50 << " legacy_reject_p99_us=" << rej_p99 << "\n";

    EXPECT_LT(hash_p50, 200.0);
    EXPECT_LT(hash_p99, 1500.0);
    EXPECT_LT(ver_p50, 250.0);
    EXPECT_LT(ver_p99, 1500.0);
    EXPECT_LT(parse_p50, 500.0);
    EXPECT_LT(parse_p99, 3000.0);
    EXPECT_LT(rej_p50, 5.0);
    EXPECT_LT(rej_p99, 50.0);
}

}  // namespace
}  // namespace robotcontroller::planning
