// 4-group R3 verification suite for AI-TEACH-01-SH05 (BurstPreflightPipeline SceneRequirement::REQUIRED_VERIFIED_WORLD).
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::exec {
namespace {

using namespace robotcontroller::planning;

constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kSnapTsNs = 1000000000ULL;

std::string FixturePath(const char* file) {
    return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + file;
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

nlohmann::json CloneFarClearWorldJson() {
    auto j = nlohmann::json::parse(GoldenWorldB22Json());
    // Place all workcell obstacles far from robot home/target move so collision check passes when clear.
    j["snapshot"]["frames"][0]["transform_parent_to_frame"][3] = 2500.0;
    j["snapshot"]["frames"][0]["transform_parent_to_frame"][7] = 2500.0;
    j["snapshot"]["obstacles"][1]["center_mm"] = {2510.0, 2500.0, 460.0};
    j["snapshot"]["obstacles"][2]["center_mm"] = {2535.0, 2530.0, 500.0};
    return j;
}

nlohmann::json MakeCollidingWorldJson(const std::array<double, 3>& hit_xyz_mm) {
    auto j = CloneFarClearWorldJson();
    j["snapshot"]["obstacles"][2]["center_mm"] = {hit_xyz_mm[0], hit_xyz_mm[1], hit_xyz_mm[2]};
    j["snapshot"]["obstacles"][2]["half_extents_mm"] = {15.0, 15.0, 15.0};
    return j;
}

TeachingWorldHandle BuildWorldOrFail(const nlohmann::json& j, bool require_sim = false, uint64_t cap_ns = kCapNs) {
    TeachingWorldValidationPolicy pol{};
    pol.require_sim_phase1 = require_sim;
    TeachingWorldHandle h;
    std::string det;
    const auto st = BuildVerifiedTeachingWorldSnapshot(j.dump(), cap_ns, pol, h, &det);
    EXPECT_EQ(st, TeachingWorldStatus::OK) << det;
    EXPECT_NE(h, nullptr);
    return h;
}

struct TestRig {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner{fb};
    jobs::ToolFrameSnapshot tool{};
    std::array<double, 11> q_home{}, q1{};
    std::array<double, 3> xyz1{}, rpy1{};

    bool Init() {
        if (runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")) != jobs::MotionStatus::OK) {
            return false;
        }
        tool.tcp_id = "torch_std";
        tool.frame_id = "base";
        tool.tcp_xyz_mm = runner.Package().safety.tcp_xyz_mm;
        tool.tcp_rpy_rad = runner.Package().safety.tcp_rpy_rad;
        q_home = runner.CurrentAllJointPositions();
        q1 = q_home;
        q1[0] += 0.08;
        q1[1] -= 0.04;
        return ComputeAuthoritativeTcpPose11(runner.Package(), tool, q1, xyz1, rpy1);
    }

    MotionSegmentIr MakeReachableJointSeg(uint32_t line_no = 10u) const {
        MotionSegmentIr s{};
        s.kind = MotionPrimitiveKind::PTP;
        s.space = TargetSpaceKind::JOINT_RAD;
        s.target_q_rad = q1;
        s.vel_scale = 0.20;
        s.speed_mm_s = 100.0;
        s.span.line_no = line_no;
        std::snprintf(s.span.node_id, sizeof(s.span.node_id), "s_ok");
        return s;
    }

    MotionSegmentIr MakeUnreachableCartSeg(uint32_t line_no = 77u) const {
        MotionSegmentIr s{};
        s.kind = MotionPrimitiveKind::LIN;
        s.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
        s.target_xyz_rpy_mm_rad = {99999.0, 99999.0, 99999.0, 0.0, 0.0, 0.0};
        s.speed_mm_s = 80.0;
        s.span.line_no = line_no;
        std::snprintf(s.span.node_id, sizeof(s.span.node_id), "s_unreach");
        return s;
    }
};

BurstPreflightResult MakeDirtyResult() {
    BurstPreflightResult r{};
    r.status = BurstPreflightStatus::OK;
    r.failed_stage = BurstPreflightStage::NONE;
    r.diagnostic_code = "STALE_OK";
    r.detail = "stale_detail";
    r.is_t1_compatible = true;
    r.max_tcp_speed_mm_s = 123.4;
    r.samples.resize(3u);
    r.world_status = TeachingWorldStatus::OK;
    return r;
}

TeachingWorldRuntimeCheck MakeMatchingSimCheck(const TeachingWorldHandle& h) {
    TeachingWorldRuntimeCheck chk{};
    chk.require_sim_phase1 = true;
    chk.require_fixture = true;
    chk.require_clamp = true;
    chk.expected_world_id = h->world_id;
    chk.expected_revision = h->revision;
    chk.expected_calibration_revision = h->calibration_revision;
    chk.expected_world_sha256 = h->world_sha256;
    chk.expected_snapshot_sha256 = h->snapshot_sha256;
    chk.expected_scene_geometry_hash = h->scene_geometry_hash;
    chk.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    return chk;
}

ValidatedSceneView MakeLegacyScene(uint64_t ts_ns, const std::array<double, 3>& center_mm) {
    ValidatedSceneView s{};
    s.valid = true;
    s.ts_ns = ts_ns;
    s.scene_revision = 42ULL;
    SceneObbInBase obb{};
    obb.obstacle_id = "legacy_fixture";
    obb.kind = "fixture";
    obb.center_base_mm = center_mm;
    obb.half_extents_mm = {15.0, 15.0, 15.0};
    s.obstacles_base.push_back(std::move(obb));
    return s;
}

// Independent oracle for Property & Fuzz verification (does not call production pipeline helpers).
struct OracleVerdict {
    bool reject_at_world_gate = false;
    BurstPreflightStatus status = BurstPreflightStatus::OK;
    TeachingWorldStatus world_status = TeachingWorldStatus::OK;
    const char* code = "";
};

OracleVerdict OracleEvaluateWorldGate(const BurstPreflightContext& ctx, bool tamper_integrity_fails) {
    const uint8_t req_u = static_cast<uint8_t>(ctx.scene_requirement);
    if (req_u > 1u) {
        return {true, BurstPreflightStatus::INVALID_CONFIG, TeachingWorldStatus::WORLD_REQUIRED, "INVALID_SCENE_REQUIREMENT"};
    }
    if (ctx.scene_requirement == SceneRequirement::LEGACY_OPTIONAL) {
        if (ctx.verified_world != nullptr) {
            return {true, BurstPreflightStatus::INVALID_CONFIG, TeachingWorldStatus::WORLD_REQUIRED, "INVALID_SCENE_REQUIREMENT"};
        }
        return {false, BurstPreflightStatus::OK, TeachingWorldStatus::OK, ""};
    }
    const auto& h = ctx.verified_world;
    const auto& c = ctx.world_check;
    if (!h) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REQUIRED, "WORLD_REQUIRED"};
    }
    const auto& w = *h;
    if (!w.collision_view.valid || w.revision == 0ULL || w.calibration_revision == 0ULL ||
        w.snapshot_ts_ns == 0ULL || w.captured_ns == 0ULL ||
        w.collision_view.scene_revision != w.revision || w.collision_view.ts_ns != w.snapshot_ts_ns ||
        w.collision_view.obstacles_base.size() != w.obstacles.size() ||
        w.canonical_world_json.empty() || w.canonical_snapshot_json.empty()) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REQUIRED, "WORLD_REQUIRED"};
    }
    if (w.obstacles.empty() || w.collision_view.obstacles_base.empty()) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_EMPTY, "WORLD_EMPTY"};
    }
    if ((w.world_kind == "sim") != (w.clock_domain == "SIMULATION")) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_CLOCK_MISMATCH, "WORLD_CLOCK_MISMATCH"};
    }
    if (c.require_sim_phase1 && w.world_kind != "sim") {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "WORLD_PROVENANCE_INVALID"};
    }
    if (w.clock_domain == "MONOTONIC") {
        if (w.world_kind == "belief") {
            if (c.max_age_ns == 0ULL || c.now_monotonic_ns == 0ULL || c.now_monotonic_ns < w.captured_ns ||
                (c.now_monotonic_ns - w.captured_ns) > c.max_age_ns) {
                return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_STALE, "WORLD_STALE"};
            }
        } else {
            if (c.now_monotonic_ns != 0ULL && c.now_monotonic_ns < w.captured_ns) {
                return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_STALE, "WORLD_STALE"};
            }
            if (c.max_age_ns > 0ULL && (c.now_monotonic_ns == 0ULL || (c.now_monotonic_ns - w.captured_ns) > c.max_age_ns)) {
                return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_STALE, "WORLD_STALE"};
            }
        }
    }
    if (!c.expected_world_id.empty() && w.world_id != c.expected_world_id) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "WORLD_PROVENANCE_INVALID"};
    }
    if (c.expected_revision != 0ULL && w.revision != c.expected_revision) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REVISION_MISMATCH, "WORLD_REVISION_MISMATCH"};
    }
    if (c.expected_calibration_revision != 0ULL && w.calibration_revision != c.expected_calibration_revision) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_CALIBRATION_MISMATCH, "WORLD_CALIBRATION_MISMATCH"};
    }
    if ((!c.expected_scene_geometry_hash.empty() && w.scene_geometry_hash != c.expected_scene_geometry_hash) ||
        (!c.expected_snapshot_sha256.empty() && w.snapshot_sha256 != c.expected_snapshot_sha256) ||
        (!c.expected_world_sha256.empty() && w.world_sha256 != c.expected_world_sha256)) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH"};
    }
    if (w.workpieces.empty() || w.seams.empty() || (c.require_fixture && w.fixtures.empty()) || (c.require_clamp && w.clamps.empty())) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING"};
    }
    for (const auto& id : c.required_object_ids) {
        if (id.empty() || !HasTeachingWorldObject(w, id)) {
            return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING"};
        }
    }
    if (ctx.optional_scene != nullptr && ctx.optional_scene != &h->collision_view) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH"};
    }
    if (tamper_integrity_fails) {
        return {true, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH"};
    }
    return {false, BurstPreflightStatus::OK, TeachingWorldStatus::OK, ""};
}

// ============================================================================
// Group 1 — Unit Tests
// ============================================================================

TEST(TeachingRequiredSceneUnit, EnumStringsBoundsAndAggregateCompatibility) {
    static_assert(std::is_aggregate_v<BurstPreflightContext>);
    static_assert(std::is_aggregate_v<BurstPreflightResult>);

    const std::array<const char*, 8> kStages = {
        "NONE", "P1_IK_AND_WEAVE", "P2_VELOCITY_AND_T1", "P3_SUBMIT_IO_CONFLICT",
        "P4_COLLISION", "P5_WORKSPACE_ZONES", "P6_SAFETY_SHIELD_DRY_RUN", "WORLD_VALIDATION"
    };
    for (std::size_t i = 0u; i < kStages.size(); ++i) {
        EXPECT_STREQ(ToString(static_cast<BurstPreflightStage>(i)), kStages[i]);
    }
    for (uint32_t v = 8u; v <= 255u; ++v) {
        EXPECT_STREQ(ToString(static_cast<BurstPreflightStage>(v)), "UNKNOWN");
    }

    const std::array<const char*, 11> kStatuses = {
        "OK", "INVALID_CONFIG", "EMPTY_BURST", "WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP",
        "IK_UNREACHABLE_OR_DISCONTINUOUS", "VELOCITY_OR_T1_EXCEEDED", "SUBMIT_IO_CONFLICT",
        "COLLISION_REJECTED", "WORKSPACE_ZONE_REJECTED", "SAFETY_SHIELD_REJECTED", "WORLD_REJECTED"
    };
    for (std::size_t i = 0u; i < kStatuses.size(); ++i) {
        EXPECT_STREQ(ToString(static_cast<BurstPreflightStatus>(i)), kStatuses[i]);
    }
    for (uint32_t v = 11u; v <= 255u; ++v) {
        EXPECT_STREQ(ToString(static_cast<BurstPreflightStatus>(v)), "UNKNOWN");
    }

    EXPECT_STREQ(ToString(SceneRequirement::LEGACY_OPTIONAL), "LEGACY_OPTIONAL");
    EXPECT_STREQ(ToString(SceneRequirement::REQUIRED_VERIFIED_WORLD), "REQUIRED_VERIFIED_WORLD");
    for (uint32_t v = 2u; v <= 255u; ++v) {
        EXPECT_STREQ(ToString(static_cast<SceneRequirement>(v)), "UNKNOWN");
    }

    TestRig rig;
    ASSERT_TRUE(rig.Init());
    // Existing 11-arg and 12-arg aggregate initialization remain valid and default to LEGACY_OPTIONAL.
    BurstPreflightContext c11{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr};
    BurstPreflightContext c12{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, nullptr};
    EXPECT_EQ(c11.scene_requirement, SceneRequirement::LEGACY_OPTIONAL);
    EXPECT_EQ(c11.verified_world, nullptr);
    EXPECT_EQ(c12.scene_requirement, SceneRequirement::LEGACY_OPTIONAL);
    EXPECT_EQ(c12.verified_world, nullptr);
}

TEST(TeachingRequiredSceneUnit, AllNineWorldCodesTamperAndPolicyRejectBeforeTrajectoryGeneration) {
    TestRig rig;
    ASSERT_TRUE(rig.Init());
    const auto unreach = rig.MakeUnreachableCartSeg(77u);
    const auto h_sim = BuildWorldOrFail(CloneFarClearWorldJson(), true, kCapNs);
    const auto ok_chk = MakeMatchingSimCheck(h_sim);

    auto j_belief = CloneFarClearWorldJson();
    j_belief["world_kind"] = "belief";
    j_belief["provenance"]["source"] = "CALIBRATED_SCAN";
    j_belief["provenance"]["clock_domain"] = "MONOTONIC";
    j_belief["provenance"]["confidence"] = 0.92;
    j_belief["provenance"]["model_sha256"] = std::string(64u, 'b');
    const auto h_belief = BuildWorldOrFail(j_belief, false, kCapNs);

    auto j_static = CloneFarClearWorldJson();
    j_static["world_kind"] = "static";
    j_static["provenance"]["source"] = "CAD";
    j_static["provenance"]["clock_domain"] = "MONOTONIC";
    const auto h_static = BuildWorldOrFail(j_static, false, kCapNs);

    auto expect_world_reject = [&](const BurstPreflightContext& ctx, const std::vector<MotionSegmentIr>& segs,
                                   BurstPreflightStatus exp_st, TeachingWorldStatus exp_wst,
                                   const char* exp_code, const char* label) {
        BurstPreflightResult res = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, segs, res), exp_st) << label;
        EXPECT_EQ(res.status, exp_st) << label;
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::WORLD_VALIDATION) << label;
        EXPECT_EQ(res.world_status, exp_wst) << label;
        EXPECT_EQ(res.diagnostic_code, exp_code) << label;
        EXPECT_FALSE(res.detail.empty()) << label;
        EXPECT_TRUE(res.samples.empty()) << label;
        EXPECT_FALSE(res.is_t1_compatible) << label;
        EXPECT_DOUBLE_EQ(res.max_tcp_speed_mm_s, 0.0) << label;
        if (!segs.empty()) {
            EXPECT_EQ(res.offending_span.line_no, segs.front().span.line_no) << label;
        }
    };

    auto make_req_ctx = [&](TeachingWorldHandle w, TeachingWorldRuntimeCheck chk) {
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = std::move(w);
        ctx.world_check = std::move(chk);
        return ctx;
    };

    // 1. WORLD_REQUIRED: null handle, null handle even with valid optional_scene, and invalid collision_view.
    expect_world_reject(make_req_ctx(nullptr, ok_chk), {unreach},
                        BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REQUIRED, "WORLD_REQUIRED", "null_world");
    {
        auto legacy_sc = MakeLegacyScene(kSnapTsNs, {2500.0, 2500.0, 500.0});
        auto ctx = make_req_ctx(nullptr, ok_chk);
        ctx.optional_scene = &legacy_sc;
        ctx.now_ns = kSnapTsNs;
        expect_world_reject(ctx, {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED, "WORLD_REQUIRED", "no_elevation_from_optional_scene");
    }
    {
        auto inv = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        inv->collision_view.valid = false;
        expect_world_reject(make_req_ctx(inv, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED, "WORLD_REQUIRED", "invalid_collision_view");
    }

    // 2. WORLD_EMPTY: zero obstacles.
    {
        auto empty_w = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        empty_w->obstacles.clear();
        empty_w->collision_view.obstacles_base.clear();
        expect_world_reject(make_req_ctx(empty_w, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_EMPTY, "WORLD_EMPTY", "empty_obstacles");
    }

    // 3. WORLD_STALE: belief max_age==0, now==0, expired, rollback; static rollback & expired.
    {
        TeachingWorldRuntimeCheck bc{};
        bc.require_sim_phase1 = false;
        bc.max_age_ns = 0ULL;
        bc.now_monotonic_ns = kCapNs;
        expect_world_reject(make_req_ctx(h_belief, bc), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_STALE, "WORLD_STALE", "belief_zero_max_age");
        bc.max_age_ns = 1500000000ULL;
        bc.now_monotonic_ns = 0ULL;
        expect_world_reject(make_req_ctx(h_belief, bc), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_STALE, "WORLD_STALE", "belief_zero_now");
        bc.now_monotonic_ns = kCapNs + 1500000001ULL;
        expect_world_reject(make_req_ctx(h_belief, bc), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_STALE, "WORLD_STALE", "belief_expired");
        bc.now_monotonic_ns = kCapNs - 1ULL;
        expect_world_reject(make_req_ctx(h_belief, bc), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_STALE, "WORLD_STALE", "belief_rollback");

        TeachingWorldRuntimeCheck sc{};
        sc.require_sim_phase1 = false;
        sc.max_age_ns = 0ULL;
        sc.now_monotonic_ns = kCapNs - 1ULL;
        expect_world_reject(make_req_ctx(h_static, sc), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_STALE, "WORLD_STALE", "static_rollback");
        sc.max_age_ns = 1000ULL;
        sc.now_monotonic_ns = kCapNs + 1001ULL;
        expect_world_reject(make_req_ctx(h_static, sc), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_STALE, "WORLD_STALE", "static_expired");
    }

    // 4. WORLD_REVISION_MISMATCH
    {
        auto c = ok_chk;
        c.expected_revision = 43ULL;
        expect_world_reject(make_req_ctx(h_sim, c), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REVISION_MISMATCH, "WORLD_REVISION_MISMATCH", "revision_mismatch");
    }

    // 5. WORLD_PROVENANCE_INVALID: belief under phase1 SIM policy, world_id mismatch, forged bad producer.
    {
        TeachingWorldRuntimeCheck p1{};
        p1.require_sim_phase1 = true;
        expect_world_reject(make_req_ctx(h_belief, p1), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "WORLD_PROVENANCE_INVALID", "phase1_rejects_belief");
        expect_world_reject(make_req_ctx(h_static, p1), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "WORLD_PROVENANCE_INVALID", "phase1_rejects_static");
        auto c = ok_chk;
        c.expected_world_id = "other_cell";
        expect_world_reject(make_req_ctx(h_sim, c), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "WORLD_PROVENANCE_INVALID", "world_id_mismatch");
        auto bad_prod = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        bad_prod->producer = "CON";
        expect_world_reject(make_req_ctx(bad_prod, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "WORLD_PROVENANCE_INVALID", "bad_producer_id");
    }

    // 6. WORLD_CLOCK_MISMATCH
    {
        auto bad_clk = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        bad_clk->clock_domain = "MONOTONIC";
        expect_world_reject(make_req_ctx(bad_clk, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_CLOCK_MISMATCH, "WORLD_CLOCK_MISMATCH", "sim_with_monotonic_clock");
        auto bad_bclk = std::make_shared<TeachingWorldSnapshot>(*h_belief);
        bad_bclk->clock_domain = "SIMULATION";
        TeachingWorldRuntimeCheck non_sim{};
        non_sim.require_sim_phase1 = false;
        expect_world_reject(make_req_ctx(bad_bclk, non_sim), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_CLOCK_MISMATCH, "WORLD_CLOCK_MISMATCH", "belief_with_sim_clock");
    }

    // 7. WORLD_GEOMETRY_MISMATCH: hash pins, conflicting optional_scene, and tampered snapshots.
    {
        const std::string other_hex(64u, 'f');
        auto c = ok_chk;
        c.expected_scene_geometry_hash = other_hex;
        expect_world_reject(make_req_ctx(h_sim, c), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "scene_geom_hash_mismatch");
        c = ok_chk;
        c.expected_snapshot_sha256 = other_hex;
        expect_world_reject(make_req_ctx(h_sim, c), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "snapshot_sha_mismatch");
        c = ok_chk;
        c.expected_world_sha256 = other_hex;
        expect_world_reject(make_req_ctx(h_sim, c), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "world_sha_mismatch");

        // Conflicting optional_scene pointer (even an identical value copy at a separate address).
        ValidatedSceneView copy_cv = h_sim->collision_view;
        auto ctx_conf = make_req_ctx(h_sim, ok_chk);
        ctx_conf.optional_scene = &copy_cv;
        expect_world_reject(ctx_conf, {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "conflicting_optional_scene_copy");

        // Tamper 1: mutate collision_view OBB center (simulating clamp-move attack).
        auto t_obb = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        t_obb->collision_view.obstacles_base[2].center_base_mm[0] += 500.0;
        expect_world_reject(make_req_ctx(t_obb, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "tampered_collision_view_obb");

        // Tamper 2: mutate obstacles vector without changing JSON/hashes.
        auto t_vec = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        t_vec->obstacles[0].center_mm[0] += 10.0;
        expect_world_reject(make_req_ctx(t_vec, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "tampered_obstacles_vec");

        // Tamper 3: mutate canonical_world_json.
        auto t_json = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        t_json->canonical_world_json.push_back(' ');
        expect_world_reject(make_req_ctx(t_json, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "tampered_canonical_world_json");

        // Tamper 4: syntactically valid forged 64-hex world_sha256 when expected_* pins are empty.
        auto t_hex = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        t_hex->world_sha256 = other_hex;
        TeachingWorldRuntimeCheck unpinned{};
        unpinned.require_sim_phase1 = true;
        expect_world_reject(make_req_ctx(t_hex, unpinned), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "forged_world_sha256_unpinned");

        // Tamper 5: spoof belief world as SIM_FIXTURE/SIMULATION without updating canonical_world_json.
        auto t_spoof = std::make_shared<TeachingWorldSnapshot>(*h_belief);
        t_spoof->world_kind = "sim";
        t_spoof->clock_domain = "SIMULATION";
        t_spoof->provenance_source = "SIM_FIXTURE";
        t_spoof->has_provenance_confidence = false;
        t_spoof->provenance_confidence = 0.0;
        t_spoof->provenance_model_sha256.clear();
        expect_world_reject(make_req_ctx(t_spoof, unpinned), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "spoofed_belief_as_sim");

        // Tamper 6: signbit-only +0.0 -> -0.0 mutation on collision_view OBB center (GoldenWorldB22Json obb_part_A y==+0.0).
        const auto h_b22 = BuildWorldOrFail(nlohmann::json::parse(GoldenWorldB22Json()), true, kCapNs);
        auto t_neg0 = std::make_shared<TeachingWorldSnapshot>(*h_b22);
        ASSERT_EQ(t_neg0->collision_view.obstacles_base[0].center_base_mm[1], 0.0);
        t_neg0->collision_view.obstacles_base[0].center_base_mm[1] = -0.0;
        expect_world_reject(make_req_ctx(t_neg0, unpinned), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "tampered_neg_zero_signbit");
    }

    // 8. WORLD_CALIBRATION_MISMATCH
    {
        auto c = ok_chk;
        c.expected_calibration_revision = 8ULL;
        expect_world_reject(make_req_ctx(h_sim, c), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_CALIBRATION_MISMATCH, "WORLD_CALIBRATION_MISMATCH", "calib_rev_mismatch");
    }

    // 9. WORLD_REQUIRED_OBJECT_MISSING
    {
        auto j_nc = CloneFarClearWorldJson();
        j_nc["clamps"] = nlohmann::json::array();
        const auto h_nc = BuildWorldOrFail(j_nc, true, kCapNs);
        TeachingWorldRuntimeCheck rc{};
        rc.require_sim_phase1 = true;
        rc.require_clamp = true;
        expect_world_reject(make_req_ctx(h_nc, rc), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING", "missing_clamp");

        auto j_nf = CloneFarClearWorldJson();
        j_nf["fixtures"] = nlohmann::json::array();
        const auto h_nf = BuildWorldOrFail(j_nf, true, kCapNs);
        TeachingWorldRuntimeCheck rf{};
        rf.require_sim_phase1 = true;
        rf.require_fixture = true;
        expect_world_reject(make_req_ctx(h_nf, rf), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING", "missing_fixture");

        auto c_named = ok_chk;
        c_named.required_object_ids.push_back("clamp_missing_Z");
        expect_world_reject(make_req_ctx(h_sim, c_named), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING", "missing_named_object");

        auto c_empty_id = ok_chk;
        c_empty_id.required_object_ids = {""};
        expect_world_reject(make_req_ctx(h_sim, c_empty_id), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING", "empty_required_id");

        // Table-only world with no workpieces/seams must also reject.
        auto table_only = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        table_only->workpieces.clear();
        table_only->seams.clear();
        expect_world_reject(make_req_ctx(table_only, ok_chk), {unreach}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING", "table_only_no_workpiece");
    }

    // 10. Policy / enum violations: unknown SceneRequirement & LEGACY_OPTIONAL with non-null verified_world.
    for (uint8_t bad_req : std::array<uint8_t, 3>{2u, 42u, 255u}) {
        auto ctx = make_req_ctx(h_sim, ok_chk);
        ctx.scene_requirement = static_cast<SceneRequirement>(bad_req);
        expect_world_reject(ctx, {unreach}, BurstPreflightStatus::INVALID_CONFIG,
                            TeachingWorldStatus::WORLD_REQUIRED, "INVALID_SCENE_REQUIREMENT", "corrupt_scene_requirement");
    }
    {
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::LEGACY_OPTIONAL;
        ctx.verified_world = h_sim;
        expect_world_reject(ctx, {unreach}, BurstPreflightStatus::INVALID_CONFIG,
                            TeachingWorldStatus::WORLD_REQUIRED, "INVALID_SCENE_REQUIREMENT", "legacy_with_verified_world");
    }

    // 11. Proof of pre-trajectory-generation precedence across P1/P2/P3 errors, and contrast when valid world is supplied.
    {
        // Unreachable target WITH valid world -> reaches P1 IK failure (proves previous rejects happened BEFORE trajectory gen).
        BurstPreflightResult res{};
        EXPECT_EQ(RunBurstPreflightPipeline(make_req_ctx(h_sim, ok_chk), {unreach}, res),
                  BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P1_IK_AND_WEAVE);
        EXPECT_EQ(res.world_status, TeachingWorldStatus::OK);
        EXPECT_TRUE(res.samples.empty());

        // T1 speed violation (500 mm/s) + missing world -> WORLD_REQUIRED, NOT T1_SPEED_LIMIT_EXCEEDED.
        MotionSegmentIr fast_seg = unreach;
        fast_seg.speed_mm_s = 500.0;
        expect_world_reject(make_req_ctx(nullptr, ok_chk), {fast_seg}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED, "WORLD_REQUIRED", "before_t1_speed_check");

        // Weave on PTP + tampered world -> WORLD_GEOMETRY_MISMATCH, NOT WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP.
        MotionSegmentIr bad_wv = rig.MakeReachableJointSeg(88u);
        bad_wv.has_weave = true;
        bad_wv.weave.pattern = welding::WeavePattern::SINUSOIDAL;
        bad_wv.weave.amplitude_mm = 1.5;
        bad_wv.weave.wavelength_mm = 10.0;
        auto t_wv = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        t_wv->collision_view.obstacles_base[0].center_base_mm[0] += 100.0;
        expect_world_reject(make_req_ctx(t_wv, ok_chk), {bad_wv}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH, "WORLD_GEOMETRY_MISMATCH", "before_weave_check");

        // Out-of-limits start_q11 + missing clamp -> WORLD_REQUIRED_OBJECT_MISSING, NOT START_Q_OUT_OF_LIMITS.
        auto ctx_q = make_req_ctx(h_sim, ok_chk);
        ctx_q.start_q11[0] = 9.5;
        ctx_q.world_check.required_object_ids.push_back("absent_obj");
        expect_world_reject(ctx_q, {rig.MakeReachableJointSeg(99u)}, BurstPreflightStatus::WORLD_REJECTED,
                            TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "WORLD_REQUIRED_OBJECT_MISSING", "before_start_q_check");

        // Empty burst returns EMPTY_BURST with zero samples.
        BurstPreflightResult empty_res = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(make_req_ctx(nullptr, ok_chk), {}, empty_res), BurstPreflightStatus::EMPTY_BURST);
        EXPECT_TRUE(empty_res.samples.empty());
    }
}

TEST(TeachingRequiredSceneUnit, ValidSimAndMonotonicWorldsEnforceCollisionNonExpiryAndCoordinatorIntegration) {
    TestRig rig;
    ASSERT_TRUE(rig.Init());
    const auto seg = rig.MakeReachableJointSeg(12u);

    // 1. Valid SIM/SIMULATION world: passes even 10 hours later (no review-time expiry), with optional_scene==nullptr or matching pointer.
    const auto h_sim_clear = BuildWorldOrFail(CloneFarClearWorldJson(), true, kCapNs);
    {
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = h_sim_clear;
        ctx.world_check = MakeMatchingSimCheck(h_sim_clear);
        ctx.world_check.now_monotonic_ns = kCapNs + 36000000000000ULL;  // +10 hours monotonic review time
        ctx.world_check.max_age_ns = 1500000000ULL;
        ctx.now_ns = 0ULL;

        BurstPreflightResult res_null_opt{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_null_opt), BurstPreflightStatus::OK)
            << res_null_opt.diagnostic_code << ":" << res_null_opt.detail;
        EXPECT_EQ(res_null_opt.failed_stage, BurstPreflightStage::NONE);
        EXPECT_EQ(res_null_opt.world_status, TeachingWorldStatus::OK);
        EXPECT_FALSE(res_null_opt.samples.empty());
        EXPECT_TRUE(res_null_opt.is_t1_compatible);

        // Passing optional_scene == &verified_world->collision_view is explicitly accepted with identical trajectory count.
        ctx.optional_scene = &h_sim_clear->collision_view;
        ctx.now_ns = kCapNs + 36000000000000ULL;
        BurstPreflightResult res_same_opt{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_same_opt), BurstPreflightStatus::OK)
            << res_same_opt.diagnostic_code << ":" << res_same_opt.detail;
        EXPECT_EQ(res_same_opt.samples.size(), res_null_opt.samples.size());

        // Invalid col_cfg still fails closed at P4 even when verified world is valid.
        ctx.optional_scene = nullptr;
        ctx.col_cfg.safety_margin_mm = -1.0;
        BurstPreflightResult res_bad_cfg = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_bad_cfg), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res_bad_cfg.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(res_bad_cfg.world_status, TeachingWorldStatus::OK);
        EXPECT_EQ(res_bad_cfg.detail, "INVALID_INPUT");
        EXPECT_TRUE(res_bad_cfg.samples.empty());
    }

    // 2. Valid SIM/SIMULATION world with clamp directly on target TCP: P4 collision MUST reject with 0 samples even when optional_scene==nullptr.
    const auto h_sim_hit = BuildWorldOrFail(MakeCollidingWorldJson(rig.xyz1), true, kCapNs);
    {
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = h_sim_hit;
        ctx.world_check = MakeMatchingSimCheck(h_sim_hit);
        BurstPreflightResult res = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(res.world_status, TeachingWorldStatus::OK);
        EXPECT_EQ(res.diagnostic_code, "COLLISION_REJECTED");
        EXPECT_EQ(res.detail, "OBB_COLLISION");
        EXPECT_TRUE(res.samples.empty());
    }

    // 3. Valid MONOTONIC belief world: exact freshness boundary passes, colliding belief fails at P4, +1 ns expires BEFORE trajectory gen.
    {
        auto jb_clear = CloneFarClearWorldJson();
        jb_clear["world_kind"] = "belief";
        jb_clear["provenance"]["source"] = "CALIBRATED_SCAN";
        jb_clear["provenance"]["clock_domain"] = "MONOTONIC";
        jb_clear["provenance"]["confidence"] = 0.95;
        jb_clear["provenance"]["model_sha256"] = std::string(64u, 'a');
        const auto h_b_clear = BuildWorldOrFail(jb_clear, false, kCapNs);

        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = h_b_clear;
        ctx.world_check = MakeMatchingSimCheck(h_b_clear);
        ctx.world_check.require_sim_phase1 = false;
        ctx.world_check.max_age_ns = 1500000000ULL;
        ctx.world_check.now_monotonic_ns = kCapNs + 1500000000ULL;  // exact fresh boundary

        BurstPreflightResult res_ok{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_ok), BurstPreflightStatus::OK)
            << res_ok.diagnostic_code << ":" << res_ok.detail;
        EXPECT_FALSE(res_ok.samples.empty());

        // +1 ns past freshness bound -> WORLD_STALE at WORLD_VALIDATION.
        ctx.world_check.now_monotonic_ns = kCapNs + 1500000001ULL;
        BurstPreflightResult res_stale = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_stale), BurstPreflightStatus::WORLD_REJECTED);
        EXPECT_EQ(res_stale.failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(res_stale.world_status, TeachingWorldStatus::WORLD_STALE);
        EXPECT_EQ(res_stale.diagnostic_code, "WORLD_STALE");
        EXPECT_TRUE(res_stale.samples.empty());

        // Fresh colliding belief world -> P4 COLLISION_REJECTED.
        auto jb_hit = MakeCollidingWorldJson(rig.xyz1);
        jb_hit["world_kind"] = "belief";
        jb_hit["provenance"]["source"] = "CALIBRATED_SCAN";
        jb_hit["provenance"]["clock_domain"] = "MONOTONIC";
        jb_hit["provenance"]["confidence"] = 0.95;
        jb_hit["provenance"]["model_sha256"] = std::string(64u, 'a');
        const auto h_b_hit = BuildWorldOrFail(jb_hit, false, kCapNs);
        ctx.verified_world = h_b_hit;
        ctx.world_check = MakeMatchingSimCheck(h_b_hit);
        ctx.world_check.require_sim_phase1 = false;
        ctx.world_check.max_age_ns = 1500000000ULL;
        ctx.world_check.now_monotonic_ns = kCapNs + 500000000ULL;
        BurstPreflightResult res_hit = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_hit), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res_hit.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(res_hit.detail, "OBB_COLLISION");
        EXPECT_TRUE(res_hit.samples.empty());
    }

    // 4. Valid MONOTONIC static (CAD) world: max_age==0 discovery passes, clock rollback fails WORLD_STALE.
    {
        auto js = CloneFarClearWorldJson();
        js["world_kind"] = "static";
        js["provenance"]["source"] = "CAD";
        js["provenance"]["clock_domain"] = "MONOTONIC";
        const auto h_st = BuildWorldOrFail(js, false, kCapNs);

        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = h_st;
        ctx.world_check = MakeMatchingSimCheck(h_st);
        ctx.world_check.require_sim_phase1 = false;
        ctx.world_check.max_age_ns = 0ULL;
        ctx.world_check.now_monotonic_ns = 0ULL;
        BurstPreflightResult res_ok{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_ok), BurstPreflightStatus::OK)
            << res_ok.diagnostic_code << ":" << res_ok.detail;
        EXPECT_FALSE(res_ok.samples.empty());

        ctx.world_check.now_monotonic_ns = kCapNs - 1ULL;
        BurstPreflightResult res_rb = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res_rb), BurstPreflightStatus::WORLD_REJECTED);
        EXPECT_EQ(res_rb.failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(res_rb.world_status, TeachingWorldStatus::WORLD_STALE);
        EXPECT_TRUE(res_rb.samples.empty());
    }

    // 5. Integration with CF02 ScanToWeldCoordinator: CaptureVerifiedWorldSnapshot -> LastVerifiedWorldSnapshot -> SH05 pipeline.
    {
        const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                             ("sh05_coord_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(scratch / "jobs");
        std::filesystem::create_directories(scratch / "tools");
        jobs::JobManager jm(rig.runner);
        ipc::IpcWorkspaceConfig ws{ROBOTCONTROLLER_FIXTURE_DIR, scratch / "jobs", scratch / "tools"};
        ipc::ScanToWeldCoordinator coord(rig.runner, jm, nullptr, ws);
        // Capture legacy scene only -> LastVerifiedWorldSnapshot() stays null -> REQUIRED_VERIFIED_WORLD rejects WORLD_REQUIRED.
        coord.CaptureSceneSnapshot(MakeLegacyScene(kSnapTsNs, {2500.0, 2500.0, 500.0}), kCapNs);
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.optional_scene = &coord.LastScene();
        ctx.verified_world = coord.LastVerifiedWorldSnapshot();
        BurstPreflightResult rej{};
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, rej), BurstPreflightStatus::WORLD_REJECTED);
        EXPECT_EQ(rej.world_status, TeachingWorldStatus::WORLD_REQUIRED);

        // Capture full verified world -> handle feeds SH05 cleanly.
        std::string det;
        ASSERT_EQ(coord.CaptureVerifiedWorldSnapshot(CloneFarClearWorldJson().dump(), kCapNs, {}, &det),
                  TeachingWorldStatus::OK) << det;
        ctx.optional_scene = nullptr;
        ctx.verified_world = coord.LastVerifiedWorldSnapshot();
        ctx.world_check = MakeMatchingSimCheck(ctx.verified_world);
        BurstPreflightResult ok_res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, ok_res), BurstPreflightStatus::OK)
            << ok_res.diagnostic_code << ":" << ok_res.detail;
        EXPECT_FALSE(ok_res.samples.empty());
    }
}

TEST(TeachingRequiredSceneUnit, LegacyOptionalParityPreserved) {
    TestRig rig;
    ASSERT_TRUE(rig.Init());
    const auto seg = rig.MakeReachableJointSeg(20u);

    // 1. LEGACY_OPTIONAL with optional_scene == nullptr -> OK.
    {
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::OK);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::NONE);
        EXPECT_EQ(res.world_status, TeachingWorldStatus::OK);
        EXPECT_FALSE(res.samples.empty());
    }
    // 2. LEGACY_OPTIONAL with valid fresh clear optional_scene -> OK.
    {
        auto sc = MakeLegacyScene(kSnapTsNs, {2500.0, 2500.0, 500.0});
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, &sc, kSnapTsNs + 500000000ULL};
        BurstPreflightResult res{};
        ASSERT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::OK);
        EXPECT_FALSE(res.samples.empty());
    }
    // 3. LEGACY_OPTIONAL with colliding optional_scene -> P4 COLLISION_REJECTED (OBB_COLLISION).
    {
        auto sc = MakeLegacyScene(kSnapTsNs, rig.xyz1);
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, &sc, kSnapTsNs + 1000ULL};
        BurstPreflightResult res = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(res.detail, "OBB_COLLISION");
        EXPECT_TRUE(res.samples.empty());
    }
    // 4. LEGACY_OPTIONAL with stale optional_scene -> P4 COLLISION_REJECTED (SCENE_STALE).
    {
        auto sc = MakeLegacyScene(kSnapTsNs, {2500.0, 2500.0, 500.0});
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, &sc, kSnapTsNs + 5000000000ULL};
        BurstPreflightResult res = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(res.detail, "SCENE_STALE");
        EXPECT_TRUE(res.samples.empty());
    }
    // 5. LEGACY_OPTIONAL with invalid optional_scene -> P4 COLLISION_REJECTED (INVALID_INPUT).
    {
        auto sc = MakeLegacyScene(kSnapTsNs, {2500.0, 2500.0, 500.0});
        sc.valid = false;
        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0, nullptr, &sc, kSnapTsNs};
        BurstPreflightResult res = MakeDirtyResult();
        EXPECT_EQ(RunBurstPreflightPipeline(ctx, {seg}, res), BurstPreflightStatus::COLLISION_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(res.detail, "INVALID_INPUT");
        EXPECT_TRUE(res.samples.empty());
    }
}

// ============================================================================
// Group 2 — Property Tests (>= 1,000 combinations against independent oracle)
// ============================================================================

TEST(TeachingRequiredSceneProperty, Over1500PolicyWorldClockAndTamperCombinationsMatchOracle) {
    TestRig rig;
    ASSERT_TRUE(rig.Init());
    const auto unreach = rig.MakeUnreachableCartSeg(55u);
    const auto reach = rig.MakeReachableJointSeg(56u);

    const auto h_sim = BuildWorldOrFail(CloneFarClearWorldJson(), true, kCapNs);
    auto jb = CloneFarClearWorldJson();
    jb["world_kind"] = "belief"; jb["provenance"]["source"] = "CALIBRATED_SCAN"; jb["provenance"]["clock_domain"] = "MONOTONIC";
    jb["provenance"]["confidence"] = 0.9; jb["provenance"]["model_sha256"] = std::string(64u, 'd');
    const auto h_belief = BuildWorldOrFail(jb, false, kCapNs);
    auto js = CloneFarClearWorldJson();
    js["world_kind"] = "static"; js["provenance"]["source"] = "CAD"; js["provenance"]["clock_domain"] = "MONOTONIC";
    const auto h_static = BuildWorldOrFail(js, false, kCapNs);
    auto jnc = CloneFarClearWorldJson(); jnc["clamps"] = nlohmann::json::array();
    const auto h_no_clamp = BuildWorldOrFail(jnc, true, kCapNs);
    auto h_tampered = std::make_shared<TeachingWorldSnapshot>(*h_sim);
    h_tampered->collision_view.obstacles_base[0].center_base_mm[0] += 123.0;
    const auto other_scene = MakeLegacyScene(kSnapTsNs, {2500.0, 2500.0, 500.0});

    struct WorldEntry { TeachingWorldHandle h; bool tampered; };
    const std::array<WorldEntry, 6> worlds = {{
        {nullptr, false}, {h_sim, false}, {h_belief, false}, {h_static, false}, {h_no_clamp, false}, {h_tampered, true}
    }};
    const std::array<SceneRequirement, 3> reqs = {
        SceneRequirement::LEGACY_OPTIONAL, SceneRequirement::REQUIRED_VERIFIED_WORLD, static_cast<SceneRequirement>(99u)
    };

    std::size_t total_cases = 0u, world_rejects = 0u, passed_world_gate = 0u;
    for (const auto req : reqs) {
        for (const auto& we : worlds) {
            for (int req_sim = 0; req_sim < 2; ++req_sim) {
                for (int age_m = 0; age_m < 4; ++age_m) {
                    for (int drift_m = 0; drift_m < 4; ++drift_m) {
                        for (int opt_m = 0; opt_m < 3; ++opt_m) {
                            BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
                            ctx.scene_requirement = req;
                            ctx.verified_world = we.h;
                            ctx.world_check.require_sim_phase1 = (req_sim != 0);
                            ctx.world_check.max_age_ns = (age_m == 0) ? 0ULL : 1000ULL;
                            ctx.world_check.now_monotonic_ns = (age_m == 0) ? 0ULL
                                                               : ((age_m == 1) ? (kCapNs + 500ULL)
                                                               : ((age_m == 2) ? (kCapNs + 1001ULL) : (kCapNs - 1ULL)));
                            if (drift_m == 1) { ctx.world_check.expected_revision = 99ULL; }
                            else if (drift_m == 2) { ctx.world_check.expected_calibration_revision = 99ULL; }
                            else if (drift_m == 3) { ctx.world_check.require_clamp = true; }
                            if (opt_m == 1 && we.h) { ctx.optional_scene = &we.h->collision_view; }
                            else if (opt_m == 2) { ctx.optional_scene = &other_scene; }

                            const auto exp = OracleEvaluateWorldGate(ctx, we.tampered);
                            BurstPreflightResult res{};
                            const auto st = RunBurstPreflightPipeline(ctx, {unreach}, res);
                            if (exp.reject_at_world_gate) {
                                ASSERT_EQ(st, exp.status) << "case=" << total_cases;
                                EXPECT_EQ(res.failed_stage, BurstPreflightStage::WORLD_VALIDATION) << "case=" << total_cases;
                                EXPECT_EQ(res.world_status, exp.world_status) << "case=" << total_cases;
                                EXPECT_EQ(res.diagnostic_code, exp.code) << "case=" << total_cases;
                                EXPECT_TRUE(res.samples.empty()) << "case=" << total_cases;
                                ++world_rejects;
                            } else {
                                // World gate accepted -> pipeline proceeded to P1 and rejected unreachable Cartesian target.
                                EXPECT_EQ(st, BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS) << "case=" << total_cases;
                                EXPECT_EQ(res.failed_stage, BurstPreflightStage::P1_IK_AND_WEAVE) << "case=" << total_cases;
                                EXPECT_EQ(res.world_status, TeachingWorldStatus::OK) << "case=" << total_cases;
                                ++passed_world_gate;
                            }
                            ++total_cases;
                        }
                    }
                }
            }
        }
    }
    EXPECT_EQ(total_cases, 1728u);
    EXPECT_GT(world_rejects, 1400u);
    EXPECT_GT(passed_world_gate, 150u);

    // Also verify reachable end-to-end OK across all valid world kinds x optional_scene modes.
    for (const auto& h : std::array<TeachingWorldHandle, 3>{h_sim, h_belief, h_static}) {
        for (int opt_m = 0; opt_m < 2; ++opt_m) {
            BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
            ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
            ctx.verified_world = h;
            ctx.world_check = MakeMatchingSimCheck(h);
            ctx.world_check.require_sim_phase1 = (h->world_kind == "sim");
            if (h->world_kind == "belief") {
                ctx.world_check.max_age_ns = 1500000000ULL;
                ctx.world_check.now_monotonic_ns = kCapNs + 500000000ULL;
            }
            if (opt_m == 1) { ctx.optional_scene = &h->collision_view; }
            BurstPreflightResult res{};
            ASSERT_EQ(RunBurstPreflightPipeline(ctx, {reach}, res), BurstPreflightStatus::OK)
                << h->world_kind << " opt=" << opt_m << " err=" << res.diagnostic_code << ":" << res.detail;
            EXPECT_FALSE(res.samples.empty());
        }
    }
}

// ============================================================================
// Group 3 — Fuzz Tests (>= 10,000 randomized mutations, zero crash / zero bypass)
// ============================================================================

TEST(TeachingRequiredSceneFuzz, TenThousandRandomizedWorldMutationsFailClosedZeroCrash) {
    TestRig rig;
    ASSERT_TRUE(rig.Init());
    const auto unreach = rig.MakeUnreachableCartSeg(303u);
    const auto h_sim = BuildWorldOrFail(CloneFarClearWorldJson(), true, kCapNs);
    auto jb = CloneFarClearWorldJson();
    jb["world_kind"] = "belief"; jb["provenance"]["source"] = "CALIBRATED_SCAN"; jb["provenance"]["clock_domain"] = "MONOTONIC";
    jb["provenance"]["confidence"] = 0.9; jb["provenance"]["model_sha256"] = std::string(64u, 'e');
    const auto h_belief = BuildWorldOrFail(jb, false, kCapNs);
    const auto other_sc = MakeLegacyScene(kSnapTsNs, {2500.0, 2500.0, 500.0});

    uint64_t rng = 0x51A7F00D5405CAFEULL;
    auto next_u64 = [&]() -> uint64_t {
        rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng;
    };

    std::array<std::size_t, 16> mode_hits{};
    std::size_t world_rejects = 0u, valid_world_passes = 0u;

    for (std::size_t i = 0u; i < 10000u; ++i) {
        const uint64_t r = next_u64();
        const std::size_t mode = static_cast<std::size_t>(r % 16u);
        ++mode_hits[mode];

        BurstPreflightContext ctx{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx.verified_world = h_sim;
        ctx.world_check = MakeMatchingSimCheck(h_sim);
        bool expect_world_rej = true;

        switch (mode) {
            case 0u:  // Corrupt SceneRequirement enum
                ctx.scene_requirement = static_cast<SceneRequirement>(2u + static_cast<uint8_t>(next_u64() % 254u));
                break;
            case 1u:  // LEGACY_OPTIONAL with non-null verified_world
                ctx.scene_requirement = SceneRequirement::LEGACY_OPTIONAL;
                break;
            case 2u:  // Null verified_world with optional_scene present or absent
                ctx.verified_world.reset();
                if ((next_u64() & 1u) != 0u) { ctx.optional_scene = &other_sc; }
                break;
            case 3u: {  // Invalid collision_view / zero revision / bad sha hex
                auto w = std::make_shared<TeachingWorldSnapshot>(*h_sim);
                const uint64_t sub = next_u64() % 4u;
                if (sub == 0u) { w->collision_view.valid = false; }
                else if (sub == 1u) { w->revision = 0ULL; }
                else if (sub == 2u) { w->captured_ns = 0ULL; }
                else { w->world_sha256 = "zzzz"; }
                ctx.verified_world = w;
                break;
            }
            case 4u: {  // Empty obstacles
                auto w = std::make_shared<TeachingWorldSnapshot>(*h_sim);
                w->obstacles.clear();
                w->collision_view.obstacles_base.clear();
                ctx.verified_world = w;
                break;
            }
            case 5u: {  // Stale / rollback belief world
                ctx.verified_world = h_belief;
                ctx.world_check = MakeMatchingSimCheck(h_belief);
                ctx.world_check.require_sim_phase1 = false;
                const uint64_t sub = next_u64() % 4u;
                if (sub == 0u) { ctx.world_check.max_age_ns = 0ULL; ctx.world_check.now_monotonic_ns = kCapNs; }
                else if (sub == 1u) { ctx.world_check.max_age_ns = 1000ULL; ctx.world_check.now_monotonic_ns = 0ULL; }
                else if (sub == 2u) { ctx.world_check.max_age_ns = 1000ULL; ctx.world_check.now_monotonic_ns = kCapNs + 1001ULL + (next_u64() % 10000ULL); }
                else { ctx.world_check.max_age_ns = 1000ULL; ctx.world_check.now_monotonic_ns = kCapNs - 1ULL - (next_u64() % 1000ULL); }
                break;
            }
            case 6u:  // Revision mismatch
                ctx.world_check.expected_revision = h_sim->revision + 1ULL + (next_u64() % 1000ULL);
                break;
            case 7u:  // Calibration revision mismatch
                ctx.world_check.expected_calibration_revision = h_sim->calibration_revision + 1ULL + (next_u64() % 1000ULL);
                break;
            case 8u:  // Provenance / phase1 SIM policy / world_id mismatch
                if ((next_u64() & 1u) != 0u) {
                    ctx.verified_world = h_belief;
                    ctx.world_check.require_sim_phase1 = true;
                } else {
                    ctx.world_check.expected_world_id = "wrong_world_id";
                }
                break;
            case 9u: {  // Clock domain mismatch
                auto w = std::make_shared<TeachingWorldSnapshot>(*h_sim);
                w->clock_domain = ((next_u64() & 1u) != 0u) ? "MONOTONIC" : "WALL";
                ctx.verified_world = w;
                break;
            }
            case 10u: {  // Geometry / snapshot / world hash pin mismatch
                static const std::string kBadHex(64u, '0');
                const uint64_t sub = next_u64() % 3u;
                if (sub == 0u) { ctx.world_check.expected_scene_geometry_hash = kBadHex; }
                else if (sub == 1u) { ctx.world_check.expected_snapshot_sha256 = kBadHex; }
                else { ctx.world_check.expected_world_sha256 = kBadHex; }
                break;
            }
            case 11u:  // Missing mandatory object
                ctx.world_check.required_object_ids = {((next_u64() & 1u) != 0u) ? std::string("") : ("missing_" + std::to_string(next_u64() % 1000u))};
                break;
            case 12u:  // Conflicting optional_scene pointer
                ctx.optional_scene = &other_sc;
                break;
            case 13u: {  // Tampered collision_view OBB geometry (passes fast handle check, caught by digest integrity)
                auto w = std::make_shared<TeachingWorldSnapshot>(*h_sim);
                const std::size_t idx = static_cast<std::size_t>(next_u64() % w->collision_view.obstacles_base.size());
                const std::size_t ax = static_cast<std::size_t>(next_u64() % 3u);
                const uint64_t sub = next_u64() % 3u;
                if (sub == 0u) { w->collision_view.obstacles_base[idx].center_base_mm[ax] += 1.0 + static_cast<double>(next_u64() % 500u); }
                else if (sub == 1u) { w->collision_view.obstacles_base[idx].center_base_mm[ax] = -0.0; }
                else { w->collision_view.obstacles_base[idx].half_extents_mm[ax] = std::numeric_limits<double>::quiet_NaN(); }
                ctx.verified_world = w;
                ctx.world_check = TeachingWorldRuntimeCheck{};
                ctx.world_check.require_sim_phase1 = true;
                break;
            }
            case 14u: {  // Tampered canonical JSON or forged 64-hex hash (unpinned)
                auto w = std::make_shared<TeachingWorldSnapshot>(*h_sim);
                if ((next_u64() & 1u) != 0u) { w->canonical_snapshot_json.push_back(' '); }
                else { w->scene_geometry_hash = std::string(64u, 'a'); }
                ctx.verified_world = w;
                ctx.world_check = TeachingWorldRuntimeCheck{};
                ctx.world_check.require_sim_phase1 = true;
                break;
            }
            default: {  // Mode 15: valid control case (sim or fresh belief) must pass world gate and hit P1 unreachable
                expect_world_rej = false;
                if ((next_u64() & 1u) != 0u) {
                    ctx.verified_world = h_belief;
                    ctx.world_check = MakeMatchingSimCheck(h_belief);
                    ctx.world_check.require_sim_phase1 = false;
                    ctx.world_check.max_age_ns = 1500000000ULL;
                    ctx.world_check.now_monotonic_ns = kCapNs + (next_u64() % 1500000000ULL);
                }
                if ((next_u64() & 1u) != 0u) { ctx.optional_scene = &ctx.verified_world->collision_view; }
                break;
            }
        }

        BurstPreflightResult res = MakeDirtyResult();
        const auto st = RunBurstPreflightPipeline(ctx, {unreach}, res);
        if (expect_world_rej) {
            EXPECT_TRUE(st == BurstPreflightStatus::WORLD_REJECTED || st == BurstPreflightStatus::INVALID_CONFIG)
                << "iter=" << i << " mode=" << mode << " st=" << ToString(st);
            EXPECT_EQ(res.failed_stage, BurstPreflightStage::WORLD_VALIDATION) << "iter=" << i << " mode=" << mode;
            EXPECT_NE(res.world_status, TeachingWorldStatus::OK) << "iter=" << i << " mode=" << mode;
            EXPECT_FALSE(res.diagnostic_code.empty()) << "iter=" << i << " mode=" << mode;
            EXPECT_FALSE(res.detail.empty()) << "iter=" << i << " mode=" << mode;
            EXPECT_TRUE(res.samples.empty()) << "iter=" << i << " mode=" << mode;
            ++world_rejects;
        } else {
            EXPECT_EQ(st, BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS) << "iter=" << i;
            EXPECT_EQ(res.failed_stage, BurstPreflightStage::P1_IK_AND_WEAVE) << "iter=" << i;
            EXPECT_EQ(res.world_status, TeachingWorldStatus::OK) << "iter=" << i;
            ++valid_world_passes;
        }
    }

    for (std::size_t m = 0u; m < mode_hits.size(); ++m) {
        EXPECT_GT(mode_hits[m], 450u) << "dead_or_starved_fuzz_mode=" << m;
    }
    EXPECT_GT(world_rejects, 9000u);
    EXPECT_GT(valid_world_passes, 450u);
    EXPECT_EQ(world_rejects + valid_world_passes, 10000u);
}

// ============================================================================
// Group 4 — Timing Tests (p50 < 10 us, p99 < 50 us on pre-trajectory-gen gates)
// ============================================================================

TEST(TeachingRequiredSceneTiming, FiftyThousandPreTrajectoryWorldRejectSamplesUnderBudget) {
    TestRig rig;
    ASSERT_TRUE(rig.Init());
    const std::vector<MotionSegmentIr> segs = {rig.MakeUnreachableCartSeg(404u)};
    const auto h_sim = BuildWorldOrFail(CloneFarClearWorldJson(), true, kCapNs);
    auto jb = CloneFarClearWorldJson();
    jb["world_kind"] = "belief"; jb["provenance"]["source"] = "CALIBRATED_SCAN"; jb["provenance"]["clock_domain"] = "MONOTONIC";
    jb["provenance"]["confidence"] = 0.9; jb["provenance"]["model_sha256"] = std::string(64u, 'f');
    const auto h_belief = BuildWorldOrFail(jb, false, kCapNs);

    BurstPreflightContext ctx_null{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
    ctx_null.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;

    BurstPreflightContext ctx_stale{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
    ctx_stale.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
    ctx_stale.verified_world = h_belief;
    ctx_stale.world_check.require_sim_phase1 = false;
    ctx_stale.world_check.max_age_ns = 1500000000ULL;
    ctx_stale.world_check.now_monotonic_ns = kCapNs + 2000000000ULL;

    BurstPreflightContext ctx_rev{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
    ctx_rev.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
    ctx_rev.verified_world = h_sim;
    ctx_rev.world_check = MakeMatchingSimCheck(h_sim);
    ctx_rev.world_check.expected_revision = 99ULL;

    BurstPreflightContext ctx_obj{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
    ctx_obj.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
    ctx_obj.verified_world = h_sim;
    ctx_obj.world_check = MakeMatchingSimCheck(h_sim);
    ctx_obj.world_check.required_object_ids.push_back("missing_clamp");

    BurstPreflightContext ctx_bad_req{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
    ctx_bad_req.scene_requirement = static_cast<SceneRequirement>(77u);
    ctx_bad_req.verified_world = h_sim;

    auto bench = [&](const char* name, const BurstPreflightContext& ctx, BurstPreflightStatus exp_st, TeachingWorldStatus exp_wst) {
        constexpr std::size_t kN = 50000u;
        std::vector<double> us;
        us.reserve(kN);
        std::size_t mismatches = 0u;
        volatile uint8_t sink = 0u;
        BurstPreflightResult res{};
        for (std::size_t i = 0u; i < 1000u; ++i) {
            const auto st = RunBurstPreflightPipeline(ctx, segs, res);
            sink = static_cast<uint8_t>(st);
            if (st != exp_st || res.world_status != exp_wst || res.failed_stage != BurstPreflightStage::WORLD_VALIDATION || !res.samples.empty()) {
                ++mismatches;
            }
        }
        for (std::size_t i = 0u; i < kN; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto st = RunBurstPreflightPipeline(ctx, segs, res);
            const auto t1 = std::chrono::steady_clock::now();
            sink = static_cast<uint8_t>(st);
            if (st != exp_st || res.world_status != exp_wst || res.failed_stage != BurstPreflightStage::WORLD_VALIDATION || !res.samples.empty()) {
                ++mismatches;
            }
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        const double p50 = us[kN / 2u];
        const double p99 = us[(kN * 99u) / 100u];
        std::printf("[SH05_TIMING] %s n=%zu p50=%.3f us p99=%.3f us\n", name, kN, p50, p99);
        EXPECT_EQ(mismatches, 0u) << name;
        EXPECT_EQ(static_cast<uint8_t>(sink), static_cast<uint8_t>(exp_st)) << name;
        EXPECT_LT(p50, 10.0) << name;
        EXPECT_LT(p99, 50.0) << name;
    };

    bench("reject_world_required_null", ctx_null, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REQUIRED);
    bench("reject_world_stale_belief", ctx_stale, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_STALE);
    bench("reject_world_revision_drift", ctx_rev, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REVISION_MISMATCH);
    bench("reject_world_missing_object", ctx_obj, BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING);
    bench("reject_invalid_scene_req", ctx_bad_req, BurstPreflightStatus::INVALID_CONFIG, TeachingWorldStatus::WORLD_REQUIRED);

    // Informational diagnostic timing for full SHA-256 + SAX deep tamper rejection (1,000 samples).
    {
        auto h_tamp = std::make_shared<TeachingWorldSnapshot>(*h_sim);
        h_tamp->collision_view.obstacles_base[0].center_base_mm[0] += 50.0;
        BurstPreflightContext ctx_tamp{rig.runner.Package(), rig.tool, rig.q_home, true, 1.0, 1.0};
        ctx_tamp.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        ctx_tamp.verified_world = h_tamp;
        ctx_tamp.world_check = MakeMatchingSimCheck(h_sim);
        constexpr std::size_t kM = 1000u;
        std::vector<double> us;
        us.reserve(kM);
        std::size_t mismatches = 0u;
        BurstPreflightResult res{};
        for (std::size_t i = 0u; i < kM; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto st = RunBurstPreflightPipeline(ctx_tamp, segs, res);
            const auto t1 = std::chrono::steady_clock::now();
            if (st != BurstPreflightStatus::WORLD_REJECTED || res.world_status != TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH ||
                res.failed_stage != BurstPreflightStage::WORLD_VALIDATION || !res.samples.empty()) {
                ++mismatches;
            }
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        std::printf("[SH05_TIMING_INFO] reject_tampered_full_digest n=%zu p50=%.3f us p99=%.3f us\n",
                    kM, us[kM / 2u], us[(kM * 99u) / 100u]);
        EXPECT_EQ(mismatches, 0u);
    }
}

}  // namespace
}  // namespace robotcontroller::exec
