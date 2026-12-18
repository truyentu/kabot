// 4-group R3 verification suite for AI-TEACH-01-CF05:
// Preflight verification evidence capture before out.samples.clear() & preview-diagnostic/1.0 canonical builder.
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace robotcontroller::exec {
namespace {

using namespace robotcontroller::planning;

static_assert(std::is_aggregate_v<BurstPreflightContext>, "BurstPreflightContext must remain a C++17 aggregate");
static_assert(noexcept(ToString(DiagnosticClearanceScope::FULL_TRAJECTORY)));
static_assert(noexcept(ToString(DiagnosticCheckState::UNAVAILABLE)));
static_assert(noexcept(BuildTeachingPreviewDiagnosticJson(
    std::declval<const BurstPreflightResult&>(), std::declval<const TeachingDiagnosticBuildInput&>(),
    std::declval<std::string&>(), nullptr, nullptr)));

constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kSnapTsNs = 1000000000ULL;
constexpr const char* kDraftSha = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
constexpr const char* kPreviewSha = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
constexpr const char* kGoldenCollisionDiagSha256 = "41c9e2de51a0ff2964d6c473e4b64979b789d3661380cf348420f828eb97c77c";

std::string FixturePath(const char* rel) {
    return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + rel;
}

bool IsSafeOracleId(const std::string& s) {
    if (s.empty() || s.size() > 128u) return false;
    for (unsigned char c : s) {
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    }
    std::string up = s;
    for (char& c : up) if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    static const std::set<std::string> kDos = {
        "CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9",
        "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"
    };
    return kDos.count(up) == 0u;
}

bool IsLowerHex64(const std::string& s) {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}

bool IsValidCodeOracle(const std::string& s) {
    if (s.empty() || s.size() > 96u) return false;
    for (unsigned char c : s) if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) return false;
    return true;
}

bool IsExactUnsignedInt(const nlohmann::json& j, uint64_t lo, uint64_t hi) {
    if (j.is_boolean() || !j.is_number_integer()) return false;
    if (j.is_number_unsigned()) { const auto v = j.get<uint64_t>(); return v >= lo && v <= hi; }
    const auto v = j.get<int64_t>();
    return v >= 0 && static_cast<uint64_t>(v) >= lo && static_cast<uint64_t>(v) <= hi;
}

bool IsExactSignedInt(const nlohmann::json& j, int64_t lo, int64_t hi) {
    if (j.is_boolean() || !j.is_number_integer()) return false;
    if (j.is_number_unsigned()) {
        const auto v = j.get<uint64_t>();
        return hi >= 0 && v <= static_cast<uint64_t>(hi) && static_cast<int64_t>(v) >= lo;
    }
    const auto v = j.get<int64_t>();
    return v >= lo && v <= hi;
}

// Independent mirror of repo-contracts/tests/test_teaching_schemas.py::validate_diagnostic()
// verifying all 18 required closed keys, bounds, clearance matrix, code_fail_checks, §2.4.6 PASS iff, and LLM projection.
void ExpectValidPreviewDiagnosticContract(const std::string& raw_json, bool for_llm_projection, bool expect_pass,
                                          std::string* out_diag_code = nullptr) {
    ASSERT_FALSE(raw_json.empty());
    ASSERT_EQ(raw_json.find('\0'), std::string::npos);
    const auto j = nlohmann::json::parse(raw_json, nullptr, false);
    ASSERT_FALSE(j.is_discarded()) << raw_json;
    ASSERT_TRUE(j.is_object());

    static const std::set<std::string> kRootKeys = {
        "schema_version", "operation_id", "world_id", "world_revision", "draft_sha256", "preview_hash",
        "result", "failed_stage", "diagnostic_code", "source", "checks", "collision", "workspace_zone",
        "t1_velocity", "shield", "envelope", "repairable", "visual_trace_ref"
    };
    ASSERT_EQ(j.size(), kRootKeys.size()) << raw_json;
    for (const auto& k : kRootKeys) ASSERT_TRUE(j.contains(k)) << "missing key: " << k;

    EXPECT_EQ(j["schema_version"], "preview-diagnostic/1.0");
    ASSERT_TRUE(j["operation_id"].is_string()); EXPECT_TRUE(IsSafeOracleId(j["operation_id"].get<std::string>()));
    ASSERT_TRUE(j["world_id"].is_string()); EXPECT_TRUE(IsSafeOracleId(j["world_id"].get<std::string>()));
    EXPECT_TRUE(IsExactUnsignedInt(j["world_revision"], 1ULL, std::numeric_limits<uint64_t>::max()));
    ASSERT_TRUE(j["draft_sha256"].is_string()); EXPECT_TRUE(IsLowerHex64(j["draft_sha256"].get<std::string>()));
    if (!j["preview_hash"].is_null()) {
        ASSERT_TRUE(j["preview_hash"].is_string()); EXPECT_TRUE(IsLowerHex64(j["preview_hash"].get<std::string>()));
    }

    static const std::set<std::string> kResults = {"PASS", "REJECTED", "ERROR"};
    static const std::set<std::string> kStages = {
        "NONE", "P1_IK_AND_WEAVE", "P2_VELOCITY_AND_T1", "P3_SUBMIT_IO_CONFLICT", "P4_COLLISION",
        "P5_WORKSPACE_ZONES", "P6_SAFETY_SHIELD_DRY_RUN", "WORLD_VALIDATION", "SEMANTIC_VALIDATION", "ENVELOPE_VERIFICATION"
    };
    ASSERT_TRUE(j["result"].is_string());
    const std::string res = j["result"].get<std::string>();
    EXPECT_EQ(kResults.count(res), 1u);
    ASSERT_TRUE(j["failed_stage"].is_string());
    const std::string stg = j["failed_stage"].get<std::string>();
    EXPECT_EQ(kStages.count(stg), 1u);
    ASSERT_TRUE(j["diagnostic_code"].is_string());
    const std::string code = j["diagnostic_code"].get<std::string>();
    EXPECT_TRUE(IsValidCodeOracle(code)) << code;
    if (out_diag_code != nullptr) *out_diag_code = code;

    // source
    const auto& src = j["source"];
    ASSERT_TRUE(src.is_object()); ASSERT_EQ(src.size(), 3u);
    ASSERT_TRUE(src.contains("semantic_node_id") && src.contains("native_node_id") && src.contains("sample_index"));
    for (const char* k : {"semantic_node_id", "native_node_id"}) {
        if (!src[k].is_null()) { ASSERT_TRUE(src[k].is_string()); EXPECT_TRUE(IsSafeOracleId(src[k].get<std::string>())); }
    }
    if (!src["sample_index"].is_null()) {
        EXPECT_TRUE(IsExactUnsignedInt(src["sample_index"], 0ULL, std::numeric_limits<uint64_t>::max()));
    }

    // checks
    const auto& chk = j["checks"];
    static const std::set<std::string> kChkKeys = {
        "ik", "reachability", "singularity", "collision", "workspace_zones", "t1_velocity", "submit_io", "shield"
    };
    static const std::set<std::string> kChkVals = {"PASS", "FAIL", "NOT_RUN", "UNAVAILABLE"};
    ASSERT_TRUE(chk.is_object()); ASSERT_EQ(chk.size(), kChkKeys.size());
    bool all_checks_pass = true;
    for (const auto& k : kChkKeys) {
        ASSERT_TRUE(chk.contains(k) && chk[k].is_string());
        const std::string v = chk[k].get<std::string>();
        EXPECT_EQ(kChkVals.count(v), 1u) << k << "=" << v;
        if (v != "PASS") all_checks_pass = false;
    }

    // collision
    const auto& col = j["collision"];
    ASSERT_TRUE(col.is_object()); ASSERT_EQ(col.size(), 5u);
    ASSERT_TRUE(col.contains("verdict") && col.contains("obstacle_id") && col.contains("link_index") &&
                col.contains("min_clearance_mm") && col.contains("clearance_scope"));
    const std::string cver = col["verdict"].get<std::string>();
    const std::string cscp = col["clearance_scope"].get<std::string>();
    static const std::set<std::string> kColVer = {
        "CLEAR", "INVALID_INPUT", "SCENE_PARSE_ERROR", "SCENE_STALE", "FLOOR_COLLISION", "SELF_COLLISION", "OBB_COLLISION", "NOT_RUN"
    };
    static const std::set<std::string> kColScp = {"FULL_TRAJECTORY", "CHECKED_PREFIX", "NOT_COMPUTED"};
    EXPECT_EQ(kColVer.count(cver), 1u); EXPECT_EQ(kColScp.count(cscp), 1u);
    if (!col["obstacle_id"].is_null()) { ASSERT_TRUE(col["obstacle_id"].is_string()); EXPECT_TRUE(IsSafeOracleId(col["obstacle_id"].get<std::string>())); }
    if (!col["link_index"].is_null()) { EXPECT_TRUE(IsExactUnsignedInt(col["link_index"], 0ULL, std::numeric_limits<uint64_t>::max())); }
    const bool has_mc = !col["min_clearance_mm"].is_null();
    double mc = 0.0;
    if (has_mc) {
        ASSERT_TRUE(!col["min_clearance_mm"].is_boolean() && col["min_clearance_mm"].is_number());
        mc = col["min_clearance_mm"].get<double>();
        ASSERT_TRUE(std::isfinite(mc));
        EXPECT_FALSE(std::signbit(mc) && mc == 0.0);
    }
    if (cver == "CLEAR") {
        EXPECT_EQ(cscp, "FULL_TRAJECTORY"); EXPECT_TRUE(has_mc); EXPECT_GE(mc, 0.0); EXPECT_LT(mc, 1.0e9);
    } else if (cver == "FLOOR_COLLISION" || cver == "SELF_COLLISION" || cver == "OBB_COLLISION") {
        EXPECT_EQ(chk["collision"], "FAIL"); EXPECT_EQ(cscp, "CHECKED_PREFIX"); EXPECT_TRUE(has_mc); EXPECT_LT(mc, 0.0); EXPECT_GT(mc, -1.0e9);
    } else if (cver == "NOT_RUN" || cver == "SCENE_PARSE_ERROR" || cver == "SCENE_STALE") {
        EXPECT_EQ(cscp, "NOT_COMPUTED"); EXPECT_FALSE(has_mc); EXPECT_NE(chk["collision"], "PASS");
    } else {
        EXPECT_NE(chk["collision"], "PASS"); EXPECT_NE(cscp, "FULL_TRAJECTORY");
    }
    if (cscp == "NOT_COMPUTED") { EXPECT_FALSE(has_mc); }
    else { EXPECT_TRUE(has_mc); EXPECT_LT(std::fabs(mc), 1.0e9); }

    // workspace_zone
    const auto& wz = j["workspace_zone"];
    ASSERT_TRUE(wz.is_object()); ASSERT_EQ(wz.size(), 3u);
    if (!wz["zone_id"].is_null()) { EXPECT_TRUE(IsExactUnsignedInt(wz["zone_id"], 0ULL, 255ULL)); }
    if (!wz["axis_index"].is_null()) { EXPECT_TRUE(IsExactUnsignedInt(wz["axis_index"], 0ULL, 10ULL)); }
    if (!wz["violating_step"].is_null()) { EXPECT_TRUE(IsExactUnsignedInt(wz["violating_step"], 0ULL, std::numeric_limits<uint64_t>::max())); }

    // t1_velocity
    const auto& t1 = j["t1_velocity"];
    ASSERT_TRUE(t1.is_object()); ASSERT_EQ(t1.size(), 2u);
    EXPECT_TRUE(IsExactUnsignedInt(t1["limit_mm_s"], 250ULL, 250ULL));
    const bool has_obs = !t1["max_observed_mm_s"].is_null();
    double obs = 0.0;
    if (has_obs) {
        ASSERT_TRUE(!t1["max_observed_mm_s"].is_boolean() && t1["max_observed_mm_s"].is_number());
        obs = t1["max_observed_mm_s"].get<double>();
        ASSERT_TRUE(std::isfinite(obs) && obs >= 0.0);
    }

    // shield
    const auto& sh = j["shield"];
    ASSERT_TRUE(sh.is_object()); ASSERT_EQ(sh.size(), 3u);
    const std::string shv = sh["verdict"].get<std::string>();
    static const std::set<std::string> kShVer = {"ACCEPT", "CLAMP", "REJECT", "NOT_RUN"};
    EXPECT_EQ(kShVer.count(shv), 1u);
    if (!sh["violation_code"].is_null()) { EXPECT_TRUE(IsExactUnsignedInt(sh["violation_code"], 0ULL, 65535ULL)); }
    if (!sh["reason"].is_null()) { ASSERT_TRUE(sh["reason"].is_string()); EXPECT_LE(sh["reason"].get<std::string>().size(), 96u); }
    if (shv == "ACCEPT") { EXPECT_TRUE(sh["violation_code"].is_null() || sh["violation_code"].get<uint64_t>() == 0ULL); }
    if (shv == "CLAMP" || shv == "REJECT") { EXPECT_EQ(chk["shield"], "FAIL"); }
    if (!sh["violation_code"].is_null() && sh["violation_code"].get<uint64_t>() == 5ULL) {
        EXPECT_EQ(chk["singularity"], "FAIL"); EXPECT_EQ(chk["shield"], "FAIL");
    }

    // code_fail_checks parity
    if (code == "SUBMIT_IO_CONFLICT") { EXPECT_EQ(chk["submit_io"], "FAIL"); }
    if (code == "START_Q_OUT_OF_LIMITS") { EXPECT_EQ(chk["ik"], "FAIL"); }
    if (code == "CART_IK_UNREACHABLE") { EXPECT_EQ(chk["reachability"], "FAIL"); }
    if (code == "T1_SPEED_LIMIT_EXCEEDED" || code == "T1_TCP_SPEED_EXCEEDED") { EXPECT_EQ(chk["t1_velocity"], "FAIL"); }
    if (code == "WORKSPACE_ZONE_REJECTED") { EXPECT_EQ(chk["workspace_zones"], "FAIL"); }
    if (code == "COLLISION_REJECTED") { EXPECT_EQ(chk["collision"], "FAIL"); }
    if (code == "SAFETY_SHIELD_REJECTED") { EXPECT_EQ(chk["shield"], "FAIL"); }
    if (code == "SINGULARITY_CHECK_UNAVAILABLE") { EXPECT_EQ(chk["singularity"], "UNAVAILABLE"); }
    if (code == "IK_UNREACHABLE_OR_DISCONTINUOUS") { EXPECT_TRUE(chk["ik"] == "FAIL" || chk["reachability"] == "FAIL"); }

    // envelope & visual_trace_ref
    const auto& env = j["envelope"];
    ASSERT_TRUE(env.is_object()); ASSERT_EQ(env.size(), 4u);
    ASSERT_TRUE(env["nominal_checked"].is_boolean() && env["all_clear"].is_boolean() && j["repairable"].is_boolean());
    EXPECT_TRUE(IsExactUnsignedInt(env["corners_checked"], 0ULL, 64ULL));
    EXPECT_TRUE(IsExactSignedInt(env["failed_corner_index"], -1, 63));
    if (!j["visual_trace_ref"].is_null()) {
        ASSERT_TRUE(j["visual_trace_ref"].is_string()); EXPECT_TRUE(IsSafeOracleId(j["visual_trace_ref"].get<std::string>()));
    }
    if (for_llm_projection) { EXPECT_TRUE(j["visual_trace_ref"].is_null()); }

    // §2.4.6 PASS iff
    static const std::array<const char*, 14u> kFailToks = {
        "REJECTED", "FAILED", "EXCEEDED", "CONFLICT", "UNREACHABLE", "INVALID", "EMPTY",
        "FORBIDDEN", "OUT_OF_LIMITS", "STALE", "MISSING", "MISMATCH", "UNAVAILABLE", "ERROR"
    };
    bool is_fail_code = (code == "WORLD_REQUIRED");
    for (const char* t : kFailToks) if (code.find(t) != std::string::npos) is_fail_code = true;
    const bool pass_eligible =
        stg == "NONE" && !is_fail_code && all_checks_pass &&
        cver == "CLEAR" && cscp == "FULL_TRAJECTORY" && has_mc && mc >= 0.0 && mc < 1.0e9 &&
        col["obstacle_id"].is_null() && col["link_index"].is_null() &&
        wz["zone_id"].is_null() && wz["axis_index"].is_null() && wz["violating_step"].is_null() &&
        shv == "ACCEPT" && (sh["violation_code"].is_null() || sh["violation_code"].get<uint64_t>() == 0ULL) && sh["reason"].is_null() &&
        env["nominal_checked"].get<bool>() && env["corners_checked"].get<uint64_t>() == 64ULL &&
        env["failed_corner_index"].get<int64_t>() == -1 && env["all_clear"].get<bool>() &&
        !j["preview_hash"].is_null() && has_obs && obs >= 0.0 && obs <= 250.0;
    EXPECT_EQ(res == "PASS", pass_eligible) << raw_json;
    EXPECT_EQ(res == "PASS", expect_pass) << raw_json;
}

struct LiveRig {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner{fb};
    jobs::ToolFrameSnapshot tool{};
    std::array<double, 11> q_home{}, q_mid{}, q_far{};
    std::array<double, 3> xyz_home{}, rpy_home{}, xyz_mid{}, rpy_mid{}, xyz_far{}, rpy_far{};

    bool Init() {
        if (runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")) != jobs::MotionStatus::OK) return false;
        tool.tcp_id = "torch_std"; tool.frame_id = "base";
        tool.tcp_xyz_mm = runner.Package().safety.tcp_xyz_mm;
        tool.tcp_rpy_rad = runner.Package().safety.tcp_rpy_rad;
        q_home = runner.CurrentAllJointPositions();
        q_mid = q_home; q_mid[0] += 0.06; q_mid[1] -= 0.03;
        q_far = q_home; q_far[0] += 0.16; q_far[1] -= 0.07;
        return ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_home, xyz_home, rpy_home) &&
               ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_mid, xyz_mid, rpy_mid) &&
               ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_far, xyz_far, rpy_far);
    }

    nlohmann::json MakeClearWorldJson() const {
        return nlohmann::json{
            {"schema_version", "semantic-world/1.0"}, {"world_id", "cell_b22_sim"}, {"world_kind", "sim"},
            {"revision", 42}, {"calibration_revision", 7},
            {"provenance", {{"source", "SIM_FIXTURE"}, {"clock_domain", "SIMULATION"}, {"source_id", "cf05_sim_v1"}}},
            {"snapshot", {
                {"schema_version", "world-snapshot/0.1"}, {"ts_ns", kSnapTsNs}, {"scene_revision", 42}, {"producer", "sim_fixture"},
                {"units", {{"length", "mm"}, {"angle", "rad"}}},
                {"frames", nlohmann::json::array({{{"frame_id", "wp_b22"}, {"parent_id", "base"},
                    {"transform_parent_to_frame", {1.0, 0.0, 0.0, xyz_home[0], 0.0, 1.0, 0.0, xyz_home[1], 0.0, 0.0, 1.0, xyz_home[2], 0.0, 0.0, 0.0, 1.0}}}})},
                {"obstacles", nlohmann::json::array({
                    {{"obstacle_id", "obb_part_A"}, {"frame_id", "wp_b22"}, {"kind", "workpiece"}, {"center_mm", {0.0, 0.0, 120.0}}, {"half_extents_mm", {30.0, 20.0, 8.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_fixture_B"}, {"frame_id", "base"}, {"kind", "fixture"}, {"center_mm", {2500.0, 2500.0, 460.0}}, {"half_extents_mm", {70.0, 50.0, 15.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_clamp_C"}, {"frame_id", "base"}, {"kind", "keepout"}, {"center_mm", {2535.0, 2530.0, 500.0}}, {"half_extents_mm", {12.0, 12.0, 22.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}
                })}
            }},
            {"workpieces", nlohmann::json::array({{{"object_id", "part_A"}, {"frame_id", "wp_b22"}, {"obstacle_id", "obb_part_A"}}})},
            {"fixtures", nlohmann::json::array({{{"object_id", "fixture_B"}, {"frame_id", "base"}, {"obstacle_id", "obb_fixture_B"}}})},
            {"clamps", nlohmann::json::array({{{"object_id", "clamp_C"}, {"frame_id", "base"}, {"obstacle_id", "obb_clamp_C"}}})},
            {"seams", nlohmann::json::array({{{"seam_id", "S1"}, {"workpiece_id", "part_A"}, {"frame_id", "wp_b22"},
                {"path_ref", "path_S1_v1"}, {"entry_pose_ref", "S1_entry"}, {"exit_pose_ref", "S1_exit"},
                {"approved_recipe_ids", nlohmann::json::array({"mig_steel"})}}})}
        };
    }

    TeachingWorldHandle BuildWorld(const nlohmann::json& j) const {
        TeachingWorldValidationPolicy pol{}; pol.require_sim_phase1 = true;
        TeachingWorldHandle h; std::string det;
        EXPECT_EQ(BuildVerifiedTeachingWorldSnapshot(j.dump(), kCapNs, pol, h, &det), TeachingWorldStatus::OK) << det;
        return h;
    }

    TeachingWorldRuntimeCheck MatchingCheck(const TeachingWorldHandle& h) const {
        TeachingWorldRuntimeCheck c{};
        c.require_sim_phase1 = true; c.require_fixture = true; c.require_clamp = true;
        c.expected_world_id = h->world_id; c.expected_revision = h->revision;
        c.expected_calibration_revision = h->calibration_revision;
        c.expected_world_sha256 = h->world_sha256; c.expected_snapshot_sha256 = h->snapshot_sha256;
        c.expected_scene_geometry_hash = h->scene_geometry_hash;
        c.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
        return c;
    }

    MotionSegmentIr MakeJointSeg(const std::array<double, 11>& q, uint32_t line_no, const char* nid, double vscale = 0.18) const {
        MotionSegmentIr s{}; s.kind = MotionPrimitiveKind::PTP; s.space = TargetSpaceKind::JOINT_RAD;
        s.target_q_rad = q; s.vel_scale = vscale; s.speed_mm_s = 100.0; s.span.line_no = line_no;
        std::snprintf(s.span.node_id, sizeof(s.span.node_id), "%s", nid);
        return s;
    }
};

TeachingDiagnosticBuildInput MakeValidInput(const std::vector<SemanticSourceMapEntry>* sm = nullptr,
                                            DiagnosticAudience aud = DiagnosticAudience::MACHINE_HMI) {
    TeachingDiagnosticBuildInput in{};
    in.operation_id = "op_b22_0001"; in.world_id = "cell_b22_sim"; in.world_revision = 42ULL;
    in.draft_sha256 = kDraftSha; in.preview_hash = kPreviewSha; in.visual_trace_ref = "trace_b22_0001";
    in.source_map = sm;
    in.envelope = {true, 64u, -1, true};
    in.immutable_context_pins_match = true;
    in.allow_repairable = false;
    in.audience = aud;
    return in;
}

TEST(TeachingDiagnosticCaptureR3, UnitEnumStringsAndGoldenPassCollisionParityAndAudienceProjection) {
    EXPECT_STREQ(ToString(DiagnosticClearanceScope::NOT_COMPUTED), "NOT_COMPUTED");
    EXPECT_STREQ(ToString(DiagnosticClearanceScope::CHECKED_PREFIX), "CHECKED_PREFIX");
    EXPECT_STREQ(ToString(DiagnosticClearanceScope::FULL_TRAJECTORY), "FULL_TRAJECTORY");
    EXPECT_STREQ(ToString(static_cast<DiagnosticClearanceScope>(255u)), "UNKNOWN");
    EXPECT_STREQ(ToString(DiagnosticCheckState::NOT_RUN), "NOT_RUN");
    EXPECT_STREQ(ToString(DiagnosticCheckState::PASS), "PASS");
    EXPECT_STREQ(ToString(DiagnosticCheckState::FAIL), "FAIL");
    EXPECT_STREQ(ToString(DiagnosticCheckState::UNAVAILABLE), "UNAVAILABLE");
    EXPECT_STREQ(ToString(static_cast<DiagnosticCheckState>(255u)), "UNKNOWN");

    const std::vector<SemanticSourceMapEntry> sm = {
        {"s2", "s2", 0u, 0u, false}, {"s3_on", "s3", 1u, 0u, true}, {"s3_001", "s3", 2u, 0u, false},
        {"s3_off", "s3", 3u, 0u, true}, {"s4", "s4", 4u, 0u, false}
    };

    // 1. Golden diagnostic-collision.json exact byte-for-byte canonical SHA-256 parity
    {
        BurstPreflightResult pf{};
        pf.status = BurstPreflightStatus::COLLISION_REJECTED;
        pf.failed_stage = BurstPreflightStage::P4_COLLISION;
        pf.diagnostic_code = "COLLISION_REJECTED";
        pf.detail = "OBB_COLLISION";
        std::snprintf(pf.offending_span.node_id, sizeof(pf.offending_span.node_id), "s3_001");
        pf.evidence.has_collision_report = true;
        pf.evidence.collision = {CollisionVerdict::OBB_COLLISION, "obb_clamp_C", 418u, 5, -3.2};
        pf.evidence.has_clearance = true;
        pf.evidence.min_clearance_mm = -3.2;
        pf.evidence.clearance_complete = false;
        pf.evidence.clearance_scope = DiagnosticClearanceScope::CHECKED_PREFIX;
        pf.evidence.has_failed_sample = true;
        pf.evidence.failed_sample_index = 418ULL;

        TeachingDiagnosticBuildInput in = MakeValidInput(&sm, DiagnosticAudience::MACHINE_HMI);
        in.preview_hash = "";
        in.visual_trace_ref = "diag_trace_b22_0001";
        in.envelope = {false, 0u, -1, false};

        std::string json_hmi, err;
        TeachingDiagnosticSummary sum{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf, in, json_hmi, &sum, &err)) << err;
        ExpectValidPreviewDiagnosticContract(json_hmi, false, false);
        EXPECT_EQ(ComputeSha256Hex(json_hmi.data(), json_hmi.size()), kGoldenCollisionDiagSha256) << json_hmi;
        EXPECT_EQ(sum.result, "REJECTED");
        EXPECT_EQ(sum.failed_stage, "P4_COLLISION");
        EXPECT_EQ(sum.semantic_node_id, "s3");
        EXPECT_EQ(sum.native_node_id, "s3_001");
        EXPECT_TRUE(sum.has_sample_index);
        EXPECT_EQ(sum.sample_index, 418ULL);

        // LLM projection strips visual_trace_ref to null
        in.audience = DiagnosticAudience::LLM_PROJECTION;
        std::string json_llm;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf, in, json_llm, nullptr, &err)) << err;
        ExpectValidPreviewDiagnosticContract(json_llm, true, false);
        EXPECT_TRUE(nlohmann::json::parse(json_llm)["visual_trace_ref"].is_null());
    }

    // 2. Golden diagnostic-pass.json exact structural parity + LLM projection + UINT64_MAX precision
    {
        BurstPreflightResult pf{};
        pf.status = BurstPreflightStatus::OK;
        pf.failed_stage = BurstPreflightStage::NONE;
        pf.diagnostic_code = "OK";
        pf.max_tcp_speed_mm_s = 200.0;
        pf.is_t1_compatible = true;
        pf.evidence.has_collision_report = true;
        pf.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, 12.5};
        pf.evidence.has_clearance = true;
        pf.evidence.min_clearance_mm = 12.5;
        pf.evidence.clearance_complete = true;
        pf.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        pf.evidence.zones_configured = true;
        pf.evidence.has_zone_report = true;
        pf.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
        pf.evidence.has_shield_run = true;
        pf.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
        pf.evidence.singularity_check_enabled = true;
        pf.evidence.has_observed_tcp_speed = true;
        pf.evidence.total_samples_checked = 100ULL;

        TeachingDiagnosticBuildInput in = MakeValidInput(&sm, DiagnosticAudience::MACHINE_HMI);
        std::string json_pass, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf, in, json_pass, nullptr, &err)) << err;
        ExpectValidPreviewDiagnosticContract(json_pass, false, true);
        const auto doc = nlohmann::json::parse(json_pass);
        EXPECT_EQ(doc["diagnostic_code"], "PREVIEW_PASS");
        EXPECT_EQ(doc["preview_hash"], kPreviewSha);
        EXPECT_EQ(doc["visual_trace_ref"], "trace_b22_0001");
        EXPECT_DOUBLE_EQ(doc["collision"]["min_clearance_mm"].get<double>(), 12.5);
        EXPECT_DOUBLE_EQ(doc["t1_velocity"]["max_observed_mm_s"].get<double>(), 200.0);
        EXPECT_TRUE(doc["source"]["semantic_node_id"].is_null());
        EXPECT_TRUE(doc["source"]["native_node_id"].is_null());
        EXPECT_TRUE(doc["source"]["sample_index"].is_null());

        // UINT64_MAX world_revision exact integer preservation + LLM projection null trace
        in.world_revision = std::numeric_limits<uint64_t>::max();
        in.audience = DiagnosticAudience::LLM_PROJECTION;
        std::string json_u64;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf, in, json_u64, nullptr, &err)) << err;
        ExpectValidPreviewDiagnosticContract(json_u64, true, true);
        EXPECT_NE(json_u64.find("\"world_revision\":18446744073709551615"), std::string::npos);
        EXPECT_TRUE(nlohmann::json::parse(json_u64)["visual_trace_ref"].is_null());
    }

    // 3. Fail-closed metadata & anti-tamper rejections
    {
        BurstPreflightResult ok_pf{}; ok_pf.status = BurstPreflightStatus::OK;
        std::string out, err;
        for (const char* bad_id : {"", "CON", "AuX", "nul", "COM1", "LPT9", "bad id", "a.b"}) {
            auto in = MakeValidInput(); in.operation_id = bad_id;
            EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)) << bad_id;
            EXPECT_TRUE(out.empty());
        }
        { auto in = MakeValidInput(); in.world_revision = 0ULL; EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)); }
        { auto in = MakeValidInput(); in.draft_sha256 = "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA"; EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)); }
        { auto in = MakeValidInput(); in.preview_hash = "short"; EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)); }
        { auto in = MakeValidInput(); in.visual_trace_ref = "PRN"; EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)); }
        { auto in = MakeValidInput(); in.envelope.corners_checked = 65u; EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)); }
        { auto in = MakeValidInput(); in.envelope.failed_corner_index = 64; EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)); }
        { auto in = MakeValidInput(); in.audience = static_cast<DiagnosticAudience>(9u); EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(ok_pf, in, out, nullptr, &err)); }
        // Tampered rejected result containing executable samples MUST fail closed
        {
            BurstPreflightResult bad_pf{};
            bad_pf.status = BurstPreflightStatus::COLLISION_REJECTED;
            bad_pf.failed_stage = BurstPreflightStage::P4_COLLISION;
            bad_pf.samples.resize(2u);
            EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(bad_pf, MakeValidInput(), out, nullptr, &err));
            EXPECT_EQ(err, "rejected_preflight_contains_samples");
        }
    }
}

TEST(TeachingDiagnosticCaptureR3, UnitLivePipelineCapturesAllStagesZeroSamplesOnRejectAndExactZoneStep) {
    LiveRig rig{};
    ASSERT_TRUE(rig.Init());

    // Build lowered CF04 semantic program anchored at home TCP so live LIN moves are reachable & smooth
    const auto clear_world_j = rig.MakeClearWorldJson();
    const auto clear_world = rig.BuildWorld(clear_world_j);
    TeachingSkillCatalogHandle catalog; std::string det;
    ASSERT_EQ(BuildDefaultWeldingMvpCatalog(catalog, &det), TeachingCatalogStatus::OK) << det;

    welding::WeldRecipe rec{};
    rec.recipe_id = "mig_steel"; rec.wire_feed_mm_min = 6000.0; rec.voltage_v = 21.0; rec.current_a = 180.0;
    rec.travel_speed_mm_s = 80.0; rec.preflow_ns = 50000000ULL; rec.ignition_timeout_ns = 100000000ULL;
    rec.postflow_ns = 60000000ULL; rec.stale_feedback_ns = 15000000ULL;

    TeachingApprovedAssetsInput ain{};
    ain.recipes.push_back(rec);
    const std::array<double, 6> p_entry{0.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]};
    const std::array<double, 6> p_end{0.0, 24.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]};
    const std::array<double, 6> p_exit{0.0, 24.0, 12.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]};
    ain.poses.push_back({"S1_entry", "wp_b22", p_entry, 100.0});
    ain.poses.push_back({"S1_exit", "wp_b22", p_exit, 100.0});
    ain.paths.push_back({"path_S1_v1", "wp_b22", {p_entry, p_end}});
    TeachingApprovedAssetsHandle assets;
    ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(ain, assets, nullptr, &det), TeachingCatalogStatus::OK) << det;

    const char* kFlow = R"({
      "schema_version":"semantic-skill-flow/1.0","world_id":"cell_b22_sim","world_revision":42,
      "catalog_id":"welding_mvp","catalog_revision":1,
      "nodes":[
        {"node_id":"s1","skill_id":"SelectSeam","version":"1.0","args":{"workpiece_ref":"part_A","seam_ref":"S1","recipe_ref":"mig_steel"}},
        {"node_id":"s2","skill_id":"MoveToApprovedPose","version":"1.0","args":{"pose_ref":"S1_entry"}},
        {"node_id":"s3","skill_id":"FollowSeam","version":"1.0","args":{"seam_ref":"S1"}},
        {"node_id":"s4","skill_id":"MoveToApprovedPose","version":"1.0","args":{"pose_ref":"S1_exit"}}
      ]})";
    LoweredTeachingProgram prog{};
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(kFlow, *clear_world, *catalog, *assets, {}, prog, &det), SemanticResolveStatus::OK) << det;
    ASSERT_GE(prog.burst_ir.blocks.size(), 3u);
    ASSERT_EQ(prog.burst_ir.blocks[2].kind, IrBlockKind::MOTION_BURST);
    const auto& seam_segs = prog.burst_ir.blocks[2].motion_segments;  // native node s3_001 -> semantic s3

    // Collect all live-generated diagnostic JSONs for optional cross-repo Python Draft-2020-12 schema conformance check.
    std::vector<std::pair<bool, std::string>> live_samples;
    auto record_and_check = [&](const std::string& dj, bool for_llm, bool exp_pass) {
        ExpectValidPreviewDiagnosticContract(dj, for_llm, exp_pass);
        live_samples.emplace_back(for_llm, dj);
    };

    robotcore::safety::WorkspaceZoneSetPod empty_valid_zones{};

    // A. Full PASS with verified world + configured zones + singularity enabled
    {
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world;
        ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::OK) << res.diagnostic_code << ":" << res.detail;
        EXPECT_FALSE(res.samples.empty());
        EXPECT_TRUE(res.evidence.has_collision_report);
        EXPECT_EQ(res.evidence.collision.verdict, CollisionVerdict::CLEAR);
        EXPECT_TRUE(res.evidence.has_clearance && res.evidence.clearance_complete);
        EXPECT_EQ(res.evidence.clearance_scope, DiagnosticClearanceScope::FULL_TRAJECTORY);
        EXPECT_GE(res.evidence.min_clearance_mm, 0.0);
        EXPECT_LT(res.evidence.min_clearance_mm, 1.0e9);
        EXPECT_TRUE(res.evidence.zones_configured && res.evidence.has_zone_report);
        EXPECT_EQ(res.evidence.zone.verdict, robotcore::safety::ZoneVerdict::CLEAR);
        EXPECT_TRUE(res.evidence.has_shield_run);
        EXPECT_EQ(res.evidence.shield_verdict, robotcore::safety::Verdict::ACCEPT);
        EXPECT_TRUE(res.evidence.singularity_check_enabled);
        EXPECT_TRUE(res.evidence.has_observed_tcp_speed);
        EXPECT_FALSE(res.evidence.has_failed_sample);
        EXPECT_EQ(res.evidence.total_samples_checked, res.samples.size());

        std::string diag_json, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), diag_json, nullptr, &err)) << err;
        record_and_check(diag_json, false, true);
        std::string diag_llm;
        auto in_pass_rep = MakeValidInput(&prog.source_map, DiagnosticAudience::LLM_PROJECTION);
        in_pass_rep.allow_repairable = true;  // PASS must NEVER be marked repairable
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, in_pass_rep, diag_llm, nullptr, &err)) << err;
        record_and_check(diag_llm, true, true);
        EXPECT_FALSE(nlohmann::json::parse(diag_llm)["repairable"].get<bool>());

        // Regression (CODE MINOR-1): inactive tail tolerance (1e-12) on start_q11 must not break P5 WorkspaceZoneMonitor
        auto q_tail = rig.q_home;
        q_tail[6] = 1.0e-12;
        BurstPreflightContext ctx_tail{rig.runner.Package(), rig.tool, q_tail, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx_tail.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx_tail.verified_world = clear_world; ctx_tail.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res_tail{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx_tail, seam_segs, res_tail), BurstPreflightStatus::OK) << res_tail.diagnostic_code << ":" << res_tail.detail;
    }

    // B. P4 OBB Collision with clamp_C along s3_001 -> captures evidence BEFORE samples.clear(), zero samples, maps s3_001 -> s3
    {
        auto hit_j = clear_world_j;
        hit_j["snapshot"]["obstacles"][2]["center_mm"] = {rig.xyz_home[0], rig.xyz_home[1] + 20.0, rig.xyz_home[2]};
        hit_j["snapshot"]["obstacles"][2]["half_extents_mm"] = {8.0, 8.0, 12.0};
        const auto hit_world = rig.BuildWorld(hit_j);
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = hit_world;
        ctx.world_check = rig.MatchingCheck(hit_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_TRUE(res.samples.empty());  // Zero executable samples on reject
        EXPECT_TRUE(res.evidence.has_collision_report);
        EXPECT_EQ(res.evidence.collision.verdict, CollisionVerdict::OBB_COLLISION);
        EXPECT_EQ(res.evidence.collision.colliding_id, "obb_clamp_C");
        EXPECT_GE(res.evidence.collision.link_index, 0);
        EXPECT_TRUE(res.evidence.has_clearance && !res.evidence.clearance_complete);
        EXPECT_EQ(res.evidence.clearance_scope, DiagnosticClearanceScope::CHECKED_PREFIX);
        EXPECT_LT(res.evidence.min_clearance_mm, 0.0);
        EXPECT_TRUE(res.evidence.has_failed_sample);
        EXPECT_EQ(res.evidence.collision.segment_index, res.evidence.failed_sample_index);
        EXPECT_STREQ(res.offending_span.node_id, "s3_001");
        EXPECT_FALSE(res.evidence.has_shield_run);
        EXPECT_FALSE(res.evidence.has_observed_tcp_speed);

        std::string diag_json, err;
        TeachingDiagnosticSummary sum{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), diag_json, &sum, &err)) << err;
        record_and_check(diag_json, false, false);
        std::string diag_llm;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map, DiagnosticAudience::LLM_PROJECTION), diag_llm, nullptr, &err)) << err;
        record_and_check(diag_llm, true, false);
        EXPECT_EQ(sum.semantic_node_id, "s3");
        EXPECT_EQ(sum.native_node_id, "s3_001");
        EXPECT_TRUE(sum.has_sample_index);
        EXPECT_EQ(sum.sample_index, res.evidence.failed_sample_index);
        const auto dj = nlohmann::json::parse(diag_json);
        EXPECT_EQ(dj["collision"]["obstacle_id"], "obb_clamp_C");
        EXPECT_EQ(dj["collision"]["clearance_scope"], "CHECKED_PREFIX");
        EXPECT_TRUE(dj["t1_velocity"]["max_observed_mm_s"].is_null());
        EXPECT_TRUE(dj["preview_hash"].is_null());
        EXPECT_FALSE(sum.repairable);

        // With allow_repairable=true, OBB_COLLISION is repairable
        auto in_rep = MakeValidInput(&prog.source_map, DiagnosticAudience::LLM_PROJECTION);
        in_rep.allow_repairable = true;
        TeachingDiagnosticSummary rep_sum{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, in_rep, diag_llm, &rep_sum, &err)) << err;
        EXPECT_TRUE(rep_sum.repairable);
    }

    // B2. Live P4 OBB collision at sample_index > 0 (proves prefix clearance accumulation before hit)
    {
        auto hit_far_j = clear_world_j;
        hit_far_j["snapshot"]["obstacles"][2]["center_mm"] = {rig.xyz_far[0], rig.xyz_far[1], rig.xyz_far[2]};
        hit_far_j["snapshot"]["obstacles"][2]["half_extents_mm"] = {15.0, 15.0, 15.0};
        const auto hit_far_world = rig.BuildWorld(hit_far_j);
        const std::vector<MotionSegmentIr> move_far = {rig.MakeJointSeg(rig.q_far, 15u, "s3_001")};
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = hit_far_world; ctx.world_check = rig.MatchingCheck(hit_far_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, move_far, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.evidence.collision.verdict, CollisionVerdict::OBB_COLLISION);
        EXPECT_GT(res.evidence.failed_sample_index, 0ULL);
        EXPECT_EQ(res.evidence.clearance_scope, DiagnosticClearanceScope::CHECKED_PREFIX);
        EXPECT_LT(res.evidence.min_clearance_mm, 0.0);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
    }

    // B3. Live P4 SELF_COLLISION and INVALID_INPUT (invalid col_cfg -> non-repairable)
    {
        CollisionCheckConfig self_cfg{}; self_cfg.floor_z_mm = -5000.0; self_cfg.safety_margin_mm = 200.0;
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, self_cfg, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.evidence.collision.verdict, CollisionVerdict::SELF_COLLISION);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        EXPECT_EQ(nlohmann::json::parse(dj)["collision"]["verdict"], "SELF_COLLISION");
    }
    {
        CollisionCheckConfig bad_cfg{}; bad_cfg.safety_margin_mm = -1.0;
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, bad_cfg, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.evidence.collision.verdict, CollisionVerdict::INVALID_INPUT);
        EXPECT_EQ(res.evidence.clearance_scope, DiagnosticClearanceScope::NOT_COMPUTED);
        auto in_rep = MakeValidInput(&prog.source_map); in_rep.allow_repairable = true;
        std::string dj, err; TeachingDiagnosticSummary sum{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, in_rep, dj, &sum, &err)) << err;
        record_and_check(dj, false, false);
        EXPECT_FALSE(sum.repairable);
        EXPECT_EQ(nlohmann::json::parse(dj)["collision"]["verdict"], "INVALID_INPUT");
    }

    // C. P4 Floor Collision & Legacy SCENE_STALE (uncomputed clearance -> null)
    {
        CollisionCheckConfig floor_cfg{}; floor_cfg.floor_z_mm = 5000.0;
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, floor_cfg, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.evidence.collision.verdict, CollisionVerdict::FLOOR_COLLISION);
        EXPECT_EQ(res.evidence.clearance_scope, DiagnosticClearanceScope::CHECKED_PREFIX);
        EXPECT_LT(res.evidence.min_clearance_mm, 0.0);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
    }
    {
        const ValidatedSceneView stale_scene = clear_world->collision_view;
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, &stale_scene, kSnapTsNs + 9000000000ULL};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.evidence.collision.verdict, CollisionVerdict::SCENE_STALE);
        EXPECT_FALSE(res.evidence.has_clearance);
        EXPECT_EQ(res.evidence.clearance_scope, DiagnosticClearanceScope::NOT_COMPUTED);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["collision"]["verdict"], "SCENE_STALE");
        EXPECT_EQ(doc["collision"]["clearance_scope"], "NOT_COMPUTED");
        EXPECT_TRUE(doc["collision"]["min_clearance_mm"].is_null());
    }

    // D. P5 Workspace Zone (Cartesian + Axis) verifying EXACT 0-indexed violating_step (fix for BurstPreflightPipeline.cpp:145)
    {
        robotcore::safety::WorkspaceZoneSetPod zones{};
        zones.cartesian_count = 1u;
        zones.cartesian[0].id = 7u;
        zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
        zones.cartesian[0].check_flange_and_wrist = false;
        zones.cartesian[0].min_xyz_mm = {rig.xyz_far[0] - 12.0, rig.xyz_far[1] - 12.0, rig.xyz_far[2] - 12.0};
        zones.cartesian[0].max_xyz_mm = {rig.xyz_far[0] + 12.0, rig.xyz_far[1] + 12.0, rig.xyz_far[2] + 12.0};

        const std::vector<MotionSegmentIr> two_segs = {
            rig.MakeJointSeg(rig.q_mid, 10u, "seg_first"),
            rig.MakeJointSeg(rig.q_far, 20u, "seg_second")
        };
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, two_segs, res), BurstPreflightStatus::WORKSPACE_ZONE_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P5_WORKSPACE_ZONES);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_TRUE(res.evidence.has_collision_report && res.evidence.clearance_scope == DiagnosticClearanceScope::FULL_TRAJECTORY);
        EXPECT_TRUE(res.evidence.has_zone_report);
        EXPECT_EQ(res.evidence.zone.verdict, robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
        EXPECT_EQ(res.evidence.zone.violated_zone_id, 7u);
        EXPECT_TRUE(res.evidence.has_failed_sample);
        EXPECT_EQ(res.evidence.failed_sample_index, res.evidence.zone.violating_step);
        EXPECT_GT(res.evidence.failed_sample_index, 0ULL);
        EXPECT_STREQ(res.offending_span.node_id, "seg_second");
        // Mathematical proof of exact 0-indexed sample capture (old off-by-one step-1 would be outside the box!)
        auto sc_tool = rig.runner.Package().safety;
        sc_tool.tcp_xyz_mm = rig.tool.tcp_xyz_mm; sc_tool.tcp_rpy_rad = rig.tool.tcp_rpy_rad;
        const auto check_q = robotcore::safety::EvaluateWorkspaceZones(sc_tool, zones, res.evidence.failed_sample_q11);
        EXPECT_EQ(check_q.verdict, robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
        EXPECT_EQ(check_q.violated_zone_id, 7u);

        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["workspace_zone"]["zone_id"], 7);
        EXPECT_TRUE(doc["workspace_zone"]["axis_index"].is_null());
        EXPECT_EQ(doc["workspace_zone"]["violating_step"], res.evidence.failed_sample_index);
        EXPECT_EQ(doc["checks"]["collision"], "PASS");
        EXPECT_EQ(doc["checks"]["workspace_zones"], "FAIL");
    }
    {
        robotcore::safety::WorkspaceZoneSetPod az{};
        az.axis_count = 1u;
        az.axis[0].id = 3u; az.axis[0].mode = robotcore::safety::ZoneMode::OUTSIDE_STOP; az.axis[0].axis_mask = 0x0001u;
        az.axis[0].min_rad[0] = rig.q_home[0] - 0.05; az.axis[0].max_rad[0] = rig.q_home[0] + 0.08;
        const std::vector<MotionSegmentIr> segs = {rig.MakeJointSeg(rig.q_far, 30u, "seg_ax")};
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &az};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, segs, res), BurstPreflightStatus::WORKSPACE_ZONE_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.evidence.zone.verdict, robotcore::safety::ZoneVerdict::AXIS_ZONE_VIOLATION);
        EXPECT_EQ(res.evidence.zone.violated_axis_index, 0);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["workspace_zone"]["zone_id"], 3);
        EXPECT_EQ(doc["workspace_zone"]["axis_index"], 0);
        EXPECT_EQ(doc["workspace_zone"]["violating_step"], res.evidence.failed_sample_index);
    }
    {
        // Live P5 ZoneVerdict::INVALID_CONFIG -> ERROR & repairable=false even when allow_repairable=true
        robotcore::safety::WorkspaceZoneSetPod bad_z{};
        bad_z.cartesian_count = 1u; bad_z.cartesian[0].id = 9u;
        bad_z.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
        bad_z.cartesian[0].min_xyz_mm = {100.0, 0.0, 0.0}; bad_z.cartesian[0].max_xyz_mm = {-100.0, 0.0, 0.0};
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &bad_z};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::WORKSPACE_ZONE_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.evidence.zone.verdict, robotcore::safety::ZoneVerdict::INVALID_CONFIG);
        auto in_rep = MakeValidInput(&prog.source_map); in_rep.allow_repairable = true;
        std::string dj, err; TeachingDiagnosticSummary sum{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, in_rep, dj, &sum, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["result"], "ERROR");
        EXPECT_FALSE(doc["repairable"].get<bool>());
        EXPECT_FALSE(sum.repairable);
        EXPECT_TRUE(doc["workspace_zone"]["zone_id"].is_null());
        EXPECT_TRUE(doc["workspace_zone"]["axis_index"].is_null());
        EXPECT_TRUE(doc["workspace_zone"]["violating_step"].is_null());
    }

    // E. P6 SafetyShield REJECT, CLAMP, SINGULARITY (code=5), and SINGULARITY_CHECK_UNAVAILABLE
    {
        auto pkg_cart = rig.runner.Package();
        pkg_cart.safety.workspace_y_max = rig.xyz_home[1] + 5.0;
        BurstPreflightContext ctx{pkg_cart, rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::SAFETY_SHIELD_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_TRUE(res.evidence.has_shield_run && res.evidence.has_failed_sample);
        EXPECT_EQ(res.evidence.shield_verdict, robotcore::safety::Verdict::REJECT);
        EXPECT_EQ(res.shield_violation_code, static_cast<uint16_t>(robotcore::safety::ViolationCode::CARTESIAN_LIMIT));
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["shield"]["verdict"], "REJECT");
        EXPECT_EQ(doc["shield"]["violation_code"], 4);
    }
    {
        auto pkg_proc = rig.runner.Package();
        pkg_proc.safety.check_process = true;
        pkg_proc.safety.torch_angle_max_deg = 0.01;
        pkg_proc.safety.work_normal = {1.0, 0.0, 0.0};  // Live P6 Shield PROCESS_LIMIT rejection on torch angle
        BurstPreflightContext ctx{pkg_proc, rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::SAFETY_SHIELD_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_TRUE(res.evidence.has_shield_run && res.evidence.has_failed_sample);
        EXPECT_EQ(res.evidence.shield_verdict, robotcore::safety::Verdict::REJECT);
        EXPECT_EQ(res.shield_violation_code, static_cast<uint16_t>(robotcore::safety::ViolationCode::PROCESS_LIMIT));
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["shield"]["verdict"], "REJECT");
        EXPECT_EQ(doc["shield"]["violation_code"], static_cast<int>(robotcore::safety::ViolationCode::PROCESS_LIMIT));
        // Also verify Verdict::CLAMP diagnostic mapping (non-ACCEPT Shield output is always FAIL/REJECTED)
        res.evidence.shield_verdict = robotcore::safety::Verdict::CLAMP;
        res.shield_violation_code = static_cast<uint16_t>(robotcore::safety::ViolationCode::JOINT_VEL_LIMIT);
        res.detail = "JOINT_VEL_LIMIT";
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto clamp_doc = nlohmann::json::parse(dj);
        EXPECT_EQ(clamp_doc["shield"]["verdict"], "CLAMP");
        EXPECT_EQ(clamp_doc["checks"]["shield"], "FAIL");
        EXPECT_EQ(clamp_doc["result"], "REJECTED");
    }
    {
        auto pkg_sing = rig.runner.Package();
        pkg_sing.safety.sigma_min_threshold = 10.0;  // Guaranteed singularity violation
        BurstPreflightContext ctx{pkg_sing, rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::SAFETY_SHIELD_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_EQ(res.shield_violation_code, static_cast<uint16_t>(robotcore::safety::ViolationCode::SINGULARITY));
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["checks"]["singularity"], "FAIL");
        EXPECT_EQ(doc["checks"]["shield"], "FAIL");
    }
    {
        auto pkg_nosing = rig.runner.Package();
        pkg_nosing.safety.check_singularity = false;
        BurstPreflightContext ctx{pkg_nosing, rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::OK);
        EXPECT_FALSE(res.evidence.singularity_check_enabled);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["diagnostic_code"], "SINGULARITY_CHECK_UNAVAILABLE");
        EXPECT_EQ(doc["checks"]["singularity"], "UNAVAILABLE");
        EXPECT_TRUE(doc["preview_hash"].is_null());
    }

    // F. WORLD_VALIDATION, P1 (START_Q + CART_IK), P2 (early & late T1), P3 (SUBMIT_IO), P4/P6 FK_FAILED, repairable & inconsistency guards
    {
        auto q_oob = rig.q_home;
        q_oob[0] = rig.runner.Package().safety.q_max[0] + 0.05;
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, q_oob, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS);
        EXPECT_EQ(res.diagnostic_code, "START_Q_OUT_OF_LIMITS");
        EXPECT_TRUE(res.samples.empty());
        auto in_rep = MakeValidInput(&prog.source_map); in_rep.allow_repairable = true;
        std::string dj, err; TeachingDiagnosticSummary sum{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, in_rep, dj, &sum, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["checks"]["ik"], "FAIL");
        EXPECT_FALSE(sum.repairable);
    }
    {
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, seam_segs, res), BurstPreflightStatus::WORLD_REJECTED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_FALSE(res.evidence.has_collision_report);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        EXPECT_EQ(nlohmann::json::parse(dj)["diagnostic_code"], "WORLD_REQUIRED");
    }
    {
        MotionSegmentIr bad_cart{}; bad_cart.kind = MotionPrimitiveKind::LIN; bad_cart.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
        bad_cart.target_xyz_rpy_mm_rad = {99999.0, 0.0, 0.0, 0.0, 0.0, 0.0}; bad_cart.speed_mm_s = 80.0;
        std::snprintf(bad_cart.span.node_id, sizeof(bad_cart.span.node_id), "s3_001");
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {bad_cart}, res), BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS);
        EXPECT_TRUE(res.samples.empty());
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["checks"]["reachability"], "FAIL");
        EXPECT_EQ(doc["checks"]["singularity"], "NOT_RUN");  // §2.4.5: never infer singularity from generic IK
    }
    {
        auto fast_segs = seam_segs; fast_segs[0].speed_mm_s = 300.0;
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, fast_segs, res), BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED);
        EXPECT_TRUE(res.samples.empty());
        EXPECT_FALSE(res.evidence.has_observed_tcp_speed);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["diagnostic_code"], "T1_SPEED_LIMIT_EXCEEDED");
        EXPECT_EQ(doc["checks"]["t1_velocity"], "FAIL");
        EXPECT_TRUE(doc["t1_velocity"]["max_observed_mm_s"].is_null());
    }
    {
        SubmitIoRule rule{}; rule.rule_id = "r12"; rule.op = SubmitRuleOp::SET_CONST; rule.target_out_pin = 12; rule.const_val = true;
        std::vector<SubmitIoRule> rules{rule};
        auto trig_segs = seam_segs;
        TriggerActionIr tr{}; tr.out_pin = 12u; tr.out_val = true; tr.at_end = true; tr.span = trig_segs[0].span;
        trig_segs[0].triggers.push_back(tr);
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, &rules, nullptr, 0ULL, {}, &empty_valid_zones};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = clear_world; ctx.world_check = rig.MatchingCheck(clear_world);
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, trig_segs, res), BurstPreflightStatus::SUBMIT_IO_CONFLICT);
        EXPECT_TRUE(res.samples.empty());
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(res, MakeValidInput(&prog.source_map), dj, nullptr, &err)) << err;
        record_and_check(dj, false, false);
        EXPECT_EQ(nlohmann::json::parse(dj)["checks"]["submit_io"], "FAIL");
    }

    // G. Late P2 T1_TCP_SPEED_EXCEEDED, FK_FAILED / DYNAMIC_OBB_FK_FAILED, repairable matrix & fail-closed inconsistency guards
    {
        // Late P2 T1_TCP_SPEED_EXCEEDED (defense-in-depth path after P4/P5 when P6 observes > 250 mm/s)
        BurstPreflightResult late_t1{};
        late_t1.status = BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED;
        late_t1.failed_stage = BurstPreflightStage::P2_VELOCITY_AND_T1;
        late_t1.diagnostic_code = "T1_TCP_SPEED_EXCEEDED";
        late_t1.max_tcp_speed_mm_s = 268.5;
        std::snprintf(late_t1.offending_span.node_id, sizeof(late_t1.offending_span.node_id), "s3_001");
        late_t1.evidence.has_collision_report = true; late_t1.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, 15.0};
        late_t1.evidence.has_clearance = true; late_t1.evidence.min_clearance_mm = 15.0;
        late_t1.evidence.clearance_complete = true; late_t1.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        late_t1.evidence.zones_configured = true; late_t1.evidence.has_zone_report = true;
        late_t1.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
        late_t1.evidence.has_observed_tcp_speed = true;
        late_t1.evidence.has_failed_sample = true; late_t1.evidence.failed_sample_index = 42ULL;
        auto in_rep = MakeValidInput(&prog.source_map); in_rep.allow_repairable = true;
        std::string dj, err; TeachingDiagnosticSummary sum{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(late_t1, in_rep, dj, &sum, &err)) << err;
        record_and_check(dj, false, false);
        const auto doc = nlohmann::json::parse(dj);
        EXPECT_EQ(doc["checks"]["collision"], "PASS");
        EXPECT_EQ(doc["checks"]["workspace_zones"], "PASS");
        EXPECT_EQ(doc["checks"]["t1_velocity"], "FAIL");
        EXPECT_EQ(doc["checks"]["shield"], "NOT_RUN");
        EXPECT_DOUBLE_EQ(doc["t1_velocity"]["max_observed_mm_s"].get<double>(), 268.5);
        EXPECT_EQ(doc["source"]["sample_index"], 42);
        EXPECT_TRUE(sum.repairable);

        // FK_FAILED & DYNAMIC_OBB_FK_FAILED -> ERROR & repairable=false
        for (const char* fatal_fk : {"FK_FAILED", "DYNAMIC_OBB_FK_FAILED"}) {
            BurstPreflightResult fk_pf{};
            fk_pf.status = (std::string(fatal_fk) == "FK_FAILED") ? BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS : BurstPreflightStatus::COLLISION_REJECTED;
            fk_pf.failed_stage = (std::string(fatal_fk) == "FK_FAILED") ? BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN : BurstPreflightStage::P4_COLLISION;
            fk_pf.diagnostic_code = fatal_fk;
            ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(fk_pf, in_rep, dj, &sum, &err)) << err;
            record_and_check(dj, false, false);
            EXPECT_EQ(sum.result, "ERROR");
            EXPECT_FALSE(sum.repairable);
        }

        // OK preflight with !has_shield_run -> shield.verdict stays "NOT_RUN" (honest, fail-closed) & repairable=false
        BurstPreflightResult no_sh{};
        no_sh.status = BurstPreflightStatus::OK; no_sh.failed_stage = BurstPreflightStage::NONE;
        no_sh.max_tcp_speed_mm_s = 120.0; no_sh.evidence.has_observed_tcp_speed = true;
        no_sh.evidence.has_collision_report = true; no_sh.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, 10.0};
        no_sh.evidence.has_clearance = true; no_sh.evidence.min_clearance_mm = 10.0;
        no_sh.evidence.clearance_complete = true; no_sh.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        no_sh.evidence.zones_configured = true; no_sh.evidence.has_zone_report = true;
        no_sh.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
        no_sh.evidence.singularity_check_enabled = true; no_sh.evidence.has_shield_run = false;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(no_sh, in_rep, dj, &sum, &err)) << err;
        record_and_check(dj, false, false);
        const auto no_sh_doc = nlohmann::json::parse(dj);
        EXPECT_EQ(no_sh_doc["shield"]["verdict"], "NOT_RUN");
        EXPECT_EQ(no_sh_doc["checks"]["shield"], "FAIL");
        EXPECT_FALSE(sum.repairable);

        // Fail-closed guards for contradictory preflight structs (Round-1 review regressions)
        auto bad_zone_ev = no_sh; bad_zone_ev.evidence.zones_configured = false;
        EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(bad_zone_ev, in_rep, dj, nullptr, &err));
        EXPECT_EQ(err, "inconsistent_zone_evidence");

        BurstPreflightResult bad_sing{};
        bad_sing.status = BurstPreflightStatus::SAFETY_SHIELD_REJECTED;
        bad_sing.failed_stage = BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN;
        bad_sing.diagnostic_code = "SINGULARITY_CHECK_UNAVAILABLE";
        bad_sing.shield_violation_code = static_cast<uint16_t>(robotcore::safety::ViolationCode::SINGULARITY);
        bad_sing.evidence.has_shield_run = true; bad_sing.evidence.shield_verdict = robotcore::safety::Verdict::REJECT;
        EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(bad_sing, in_rep, dj, nullptr, &err));
        EXPECT_EQ(err, "inconsistent_preflight_diagnostic_code");

        BurstPreflightResult bad_col_code = late_t1;
        bad_col_code.diagnostic_code = "COLLISION_REJECTED";
        EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(bad_col_code, in_rep, dj, nullptr, &err));
        EXPECT_EQ(err, "inconsistent_preflight_diagnostic_code");

        BurstPreflightResult bad_sh_code = late_t1;
        bad_sh_code.diagnostic_code = "SAFETY_SHIELD_REJECTED";
        bad_sh_code.evidence.has_shield_run = true; bad_sh_code.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
        EXPECT_FALSE(BuildTeachingPreviewDiagnosticJson(bad_sh_code, in_rep, dj, nullptr, &err));
        EXPECT_EQ(err, "inconsistent_preflight_diagnostic_code");
    }

#ifdef ROBOTCONTROLLER_TEST_SCRATCH_DIR
    const auto marker = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ".dump_cf05";
    std::error_code ec;
    if (std::filesystem::exists(marker, ec)) {
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& kv : live_samples) arr.push_back({{"for_llm", kv.first}, {"doc", nlohmann::json::parse(kv.second)}});
        std::ofstream ofs(std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "cf05_schema_samples.json", std::ios::binary | std::ios::trunc);
        ofs << arr.dump(2);
    }
#endif
}

TEST(TeachingDiagnosticCaptureR3, PropertyExhaustivePassPredicateAndStageMatrixMatchesIndependentOracle) {
    // 2^10 = 1,024 combinations across all §2.4.6 PASS gate dimensions & audience/repairable flags
    int checked = 0, pass_count = 0;
    for (int col_ok = 0; col_ok < 2; ++col_ok)
    for (int zone_ok = 0; zone_ok < 2; ++zone_ok)
    for (int sing_en = 0; sing_en < 2; ++sing_en)
    for (int sh_ok = 0; sh_ok < 2; ++sh_ok)
    for (int t1_ok = 0; t1_ok < 2; ++t1_ok)
    for (int env_nom = 0; env_nom < 2; ++env_nom)
    for (int env_64 = 0; env_64 < 2; ++env_64)
    for (int pins_ok = 0; pins_ok < 2; ++pins_ok)
    for (int hash_ok = 0; hash_ok < 2; ++hash_ok)
    for (int aud_i = 0; aud_i < 2; ++aud_i) {
        BurstPreflightResult pf{};
        pf.status = BurstPreflightStatus::OK;
        pf.failed_stage = BurstPreflightStage::NONE;
        pf.diagnostic_code = "OK";
        pf.max_tcp_speed_mm_s = t1_ok ? 249.5 : 250.0005;
        pf.evidence.has_collision_report = (col_ok == 1);
        if (col_ok) {
            pf.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, 14.2};
            pf.evidence.has_clearance = true; pf.evidence.min_clearance_mm = 14.2;
            pf.evidence.clearance_complete = true; pf.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        }
        pf.evidence.zones_configured = (zone_ok == 1);
        pf.evidence.has_zone_report = (zone_ok == 1);
        if (zone_ok) pf.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
        pf.evidence.singularity_check_enabled = (sing_en == 1);
        pf.evidence.has_shield_run = true;
        pf.evidence.shield_verdict = sh_ok ? robotcore::safety::Verdict::ACCEPT : robotcore::safety::Verdict::CLAMP;
        pf.shield_violation_code = sh_ok ? 0u : static_cast<uint16_t>(robotcore::safety::ViolationCode::JOINT_VEL_LIMIT);
        pf.evidence.has_observed_tcp_speed = true;
        pf.evidence.total_samples_checked = 64ULL;

        TeachingDiagnosticBuildInput in = MakeValidInput(nullptr, aud_i ? DiagnosticAudience::LLM_PROJECTION : DiagnosticAudience::MACHINE_HMI);
        in.envelope = {env_nom == 1, static_cast<uint8_t>(env_64 ? 64u : 63u), -1, (env_nom == 1 && env_64 == 1)};
        in.immutable_context_pins_match = (pins_ok == 1);
        in.preview_hash = hash_ok ? kPreviewSha : "";
        in.allow_repairable = true;

        const bool expected_pass = (col_ok && zone_ok && sing_en && sh_ok && t1_ok && env_nom && env_64 && pins_ok && hash_ok);
        std::string dj, err;
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf, in, dj, nullptr, &err)) << err;
        ExpectValidPreviewDiagnosticContract(dj, aud_i == 1, expected_pass);
        if (expected_pass) ++pass_count;
        ++checked;
    }
    EXPECT_EQ(checked, 1024);
    EXPECT_EQ(pass_count, 2);  // Exactly 1 PASS for HMI + 1 PASS for LLM_PROJECTION
}

TEST(TeachingDiagnosticCaptureR3, FuzzTenThousandDeterministicMutationsZeroCrashZeroFalsePass) {
    uint64_t rng = 0xCF05CAFEBABE1337ULL;
    auto next_u64 = [&]() noexcept {
        rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng;
    };

    const std::vector<SemanticSourceMapEntry> sm = {{"s3_001", "s3", 2u, 0u, false}};
    std::array<int, 16> mode_hits{};
    int valid_emitted = 0, rejected_inputs = 0;

    for (int iter = 0; iter < 10000; ++iter) {
        const int mode = static_cast<int>(next_u64() % 16ULL);
        ++mode_hits[static_cast<std::size_t>(mode)];

        BurstPreflightResult pf{};
        pf.status = BurstPreflightStatus::COLLISION_REJECTED;
        pf.failed_stage = BurstPreflightStage::P4_COLLISION;
        pf.diagnostic_code = "COLLISION_REJECTED";
        std::snprintf(pf.offending_span.node_id, sizeof(pf.offending_span.node_id), "s3_001");
        pf.evidence.has_collision_report = true;
        pf.evidence.collision = {CollisionVerdict::OBB_COLLISION, "obb_clamp_C", 10u, 4, -2.5};
        pf.evidence.has_clearance = true; pf.evidence.min_clearance_mm = -2.5;
        pf.evidence.clearance_complete = false; pf.evidence.clearance_scope = DiagnosticClearanceScope::CHECKED_PREFIX;
        pf.evidence.has_failed_sample = true; pf.evidence.failed_sample_index = 10ULL;

        TeachingDiagnosticBuildInput in = MakeValidInput(&sm, (next_u64() & 1ULL) ? DiagnosticAudience::LLM_PROJECTION : DiagnosticAudience::MACHINE_HMI);
        in.allow_repairable = ((next_u64() & 2ULL) != 0ULL);
        bool expect_pass = false;

        switch (mode) {
            case 0: pf.evidence.min_clearance_mm = std::numeric_limits<double>::quiet_NaN(); break;
            case 1: pf.evidence.min_clearance_mm = std::numeric_limits<double>::infinity(); break;
            case 2: pf.evidence.min_clearance_mm = 1.0e9; break;
            case 3: pf.evidence.min_clearance_mm = -1.0e9; break;
            case 4: pf.evidence.min_clearance_mm = -0.0; pf.evidence.collision.verdict = CollisionVerdict::CLEAR;
                    pf.evidence.clearance_complete = true; pf.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY; break;
            case 5: pf.samples.resize(1u); break;  // Tampered samples on reject -> must return false
            case 6: pf.status = static_cast<BurstPreflightStatus>(50u + (next_u64() % 100ULL)); break;
            case 7: pf.failed_stage = static_cast<BurstPreflightStage>(30u + (next_u64() % 100ULL)); break;
            case 8: pf.evidence.collision.verdict = static_cast<CollisionVerdict>(next_u64() % 12ULL);
                    pf.evidence.clearance_scope = static_cast<DiagnosticClearanceScope>(next_u64() % 4ULL); break;
            case 9: pf.status = BurstPreflightStatus::SAFETY_SHIELD_REJECTED; pf.failed_stage = BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN;
                    pf.diagnostic_code = ((next_u64() & 3ULL) == 0ULL) ? "SINGULARITY_CHECK_UNAVAILABLE" : "SAFETY_SHIELD_REJECTED";
                    pf.evidence.has_shield_run = true;
                    pf.evidence.shield_verdict = (next_u64() & 1ULL) ? robotcore::safety::Verdict::CLAMP : robotcore::safety::Verdict::REJECT;
                    pf.shield_violation_code = static_cast<uint16_t>(next_u64() % 15ULL);
                    pf.detail = std::string(40u, 'X') + "\"\\quote\\slash\x01\x02\x7F\x80\xFF\n\r\t" + std::string(90u, 'Y'); break;
            case 10: pf.status = BurstPreflightStatus::WORKSPACE_ZONE_REJECTED; pf.failed_stage = BurstPreflightStage::P5_WORKSPACE_ZONES;
                     pf.diagnostic_code = "WORKSPACE_ZONE_REJECTED";
                     pf.evidence.zones_configured = ((next_u64() & 3ULL) != 0ULL);
                     pf.evidence.has_zone_report = true;
                     pf.evidence.zone.verdict = static_cast<robotcore::safety::ZoneVerdict>(next_u64() % 7ULL);
                     pf.evidence.zone.violated_zone_id = static_cast<uint8_t>(next_u64() % 256ULL);
                     pf.evidence.zone.violated_axis_index = static_cast<int8_t>((next_u64() % 16ULL) - 2);
                     pf.evidence.zone.violating_step = static_cast<std::size_t>(next_u64() % 10000ULL); break;
            case 11: std::memset(pf.offending_span.node_id, 'A', sizeof(pf.offending_span.node_id)); break;  // Non-null-terminated 36B
            case 12: in.operation_id = (next_u64() & 1ULL) ? "CON" : "bad/id"; break;
            case 13: in.world_revision = (next_u64() & 1ULL) ? 0ULL : std::numeric_limits<uint64_t>::max(); break;
            case 14: {
                pf.status = BurstPreflightStatus::OK; pf.failed_stage = BurstPreflightStage::NONE;
                pf.diagnostic_code = "OK"; pf.max_tcp_speed_mm_s = (next_u64() & 1ULL) ? -0.0 : 250.0005;
                const double clr_val = (next_u64() & 2ULL) ? 0.0 : 1.0e9;
                pf.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, clr_val};
                pf.evidence.min_clearance_mm = clr_val;
                pf.evidence.clearance_complete = true; pf.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
                pf.evidence.zones_configured = ((next_u64() & 8ULL) != 0ULL);
                pf.evidence.has_zone_report = pf.evidence.zones_configured;
                pf.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
                pf.evidence.has_shield_run = true; pf.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
                pf.evidence.singularity_check_enabled = ((next_u64() & 4ULL) != 0ULL);
                pf.evidence.has_observed_tcp_speed = true;
                expect_pass = (pf.max_tcp_speed_mm_s <= 250.0 && clr_val < 1.0e9 && pf.evidence.zones_configured && pf.evidence.singularity_check_enabled);
                break;
            }
            case 15: pf.status = BurstPreflightStatus::OK; pf.failed_stage = BurstPreflightStage::NONE;
                     pf.evidence.has_shield_run = true; pf.evidence.shield_verdict = robotcore::safety::Verdict::REJECT;
                     pf.shield_violation_code = static_cast<uint16_t>(robotcore::safety::ViolationCode::SINGULARITY);
                     pf.evidence.singularity_check_enabled = true; pf.evidence.has_observed_tcp_speed = true; break;
        }

        std::string dj, err;
        const bool ok = BuildTeachingPreviewDiagnosticJson(pf, in, dj, nullptr, &err);
        if (ok) {
            ++valid_emitted;
            ExpectValidPreviewDiagnosticContract(dj, in.audience == DiagnosticAudience::LLM_PROJECTION, expect_pass);
        } else {
            ++rejected_inputs;
            EXPECT_TRUE(dj.empty());
            EXPECT_FALSE(err.empty());
        }
    }
    for (int m = 0; m < 16; ++m) EXPECT_GT(mode_hits[static_cast<std::size_t>(m)], 450) << "mode=" << m;
    EXPECT_GT(valid_emitted, 5000);
    EXPECT_GT(rejected_inputs, 1000);
}

TEST(TeachingDiagnosticCaptureR3, TimingFastRejectCaptureAndDiagnosticBuilderBoundedLatency) {
    LiveRig rig{};
    ASSERT_TRUE(rig.Init());
    const std::vector<MotionSegmentIr> segs = {rig.MakeJointSeg(rig.q_mid, 10u, "s2")};
    const std::vector<SemanticSourceMapEntry> sm = {{"s3_001", "s3", 2u, 0u, false}};

    auto measure = [](const char* label, int n, double p50_lim_us, double p99_lim_us, auto&& fn) {
        for (int i = 0; i < 300; ++i) fn();
        std::vector<double> us; us.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            fn();
            const auto t1 = std::chrono::steady_clock::now();
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        const double p50 = us[static_cast<std::size_t>(n) / 2u];
        const double p99 = us[static_cast<std::size_t>(n) * 99u / 100u];
        std::printf("[CF05_TIMING] %-28s p50=%6.2f us  p99=%6.2f us  (n=%d)\n", label, p50, p99, n);
        EXPECT_LT(p50, p50_lim_us) << label;
        EXPECT_LT(p99, p99_lim_us) << label;
    };

    BurstPreflightContext ctx_null{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
    ctx_null.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
    BurstPreflightResult res{};
    measure("preflight_world_fast_reject", 10000, 10.0, 50.0, [&]() {
        const auto st = RunBurstPreflightPipeline(ctx_null, segs, res);
        ASSERT_EQ(st, BurstPreflightStatus::WORLD_REJECTED);
    });

    BurstPreflightResult col_pf{};
    col_pf.status = BurstPreflightStatus::COLLISION_REJECTED;
    col_pf.failed_stage = BurstPreflightStage::P4_COLLISION;
    col_pf.diagnostic_code = "COLLISION_REJECTED";
    std::snprintf(col_pf.offending_span.node_id, sizeof(col_pf.offending_span.node_id), "s3_001");
    col_pf.evidence.has_collision_report = true;
    col_pf.evidence.collision = {CollisionVerdict::OBB_COLLISION, "obb_clamp_C", 418u, 5, -3.2};
    col_pf.evidence.has_clearance = true; col_pf.evidence.min_clearance_mm = -3.2;
    col_pf.evidence.clearance_complete = false; col_pf.evidence.clearance_scope = DiagnosticClearanceScope::CHECKED_PREFIX;
    col_pf.evidence.has_failed_sample = true; col_pf.evidence.failed_sample_index = 418ULL;
    const auto in_col = MakeValidInput(&sm, DiagnosticAudience::LLM_PROJECTION);
    std::string out_json;
    measure("diag_build_collision_llm", 10000, 50.0, 250.0, [&]() {
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(col_pf, in_col, out_json));
    });

    BurstPreflightResult pass_pf{};
    pass_pf.status = BurstPreflightStatus::OK; pass_pf.failed_stage = BurstPreflightStage::NONE;
    pass_pf.max_tcp_speed_mm_s = 180.0;
    pass_pf.evidence.has_collision_report = true; pass_pf.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, 12.5};
    pass_pf.evidence.has_clearance = true; pass_pf.evidence.min_clearance_mm = 12.5;
    pass_pf.evidence.clearance_complete = true; pass_pf.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
    pass_pf.evidence.zones_configured = true; pass_pf.evidence.has_zone_report = true;
    pass_pf.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
    pass_pf.evidence.has_shield_run = true; pass_pf.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
    pass_pf.evidence.singularity_check_enabled = true; pass_pf.evidence.has_observed_tcp_speed = true;
    const auto in_pass = MakeValidInput(&sm, DiagnosticAudience::MACHINE_HMI);
    measure("diag_build_pass_hmi", 10000, 50.0, 250.0, [&]() {
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pass_pf, in_pass, out_json));
    });
}

}  // namespace
}  // namespace robotcontroller::exec
