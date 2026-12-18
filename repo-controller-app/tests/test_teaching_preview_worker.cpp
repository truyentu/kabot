// 4-group R3 verification suite for AI-TEACH-01-CF07B:
// Non-RT hardware-isolated async TeachingPreviewWorker & immutable TeachingPreviewArtifact.
// Locked designs: D1 (1 Non-RT thread/workcell, bounded queue PREVIEW_BUSY, cooperative cancel, no PASS after cancel),
// D2 (§4.8.1 fail-closed, dual HMI/LLM projections visual_trace_ref=null on LLM, bounded trace chunks <= 65536 B),
// D3 (Milestone M1 archive sample export on disk verified-workcell-b22.json + semantic-flow-b22.json + bit-for-bit parity vs SH07+CF07).
#include "robotcontroller/exec/TeachingPreviewWorker.hpp"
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
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace robotcontroller::exec {
namespace {

using namespace robotcontroller::planning;

// Compile-time noexcept & non-copyable/non-movable contract checks.
static_assert(!std::is_copy_constructible_v<TeachingPreviewWorker>);
static_assert(!std::is_copy_assignable_v<TeachingPreviewWorker>);
static_assert(!std::is_move_constructible_v<TeachingPreviewWorker>);
static_assert(!std::is_move_assignable_v<TeachingPreviewWorker>);
static_assert(noexcept(ToString(TeachingPreviewOutcome::PASS)));
static_assert(noexcept(ToString(TeachingWorkerJobState::NOT_FOUND)));
static_assert(noexcept(ToString(TeachingWorkerStatus::OK)));
static_assert(noexcept(ToString(TeachingTraceChunkStatus::OK)));
static_assert(noexcept(VerifyTeachingPreviewArtifactIntegrity(std::declval<const TeachingPreviewArtifact&>(), nullptr)));
static_assert(noexcept(PreviewArtifactSampleAt(std::declval<const TeachingPreviewArtifact&>(), 0u)));
static_assert(noexcept(PreviewArtifactMarkerAt(std::declval<const TeachingPreviewArtifact&>(), 0u)));
static_assert(noexcept(ReadTeachingPreviewTraceChunk(std::declval<const TeachingPreviewArtifact&>(), std::declval<std::string_view>(), 0u, 1u, 1u, std::declval<TeachingTraceChunk&>(), nullptr)));
static_assert(noexcept(VerifyTeachingTraceChunkIntegrity(std::declval<const TeachingTraceChunk&>(), std::declval<std::string_view>(), std::declval<std::string_view>(), nullptr)));
static_assert(noexcept(SerializeTeachingPreviewArtifactSummaryJson(std::declval<const TeachingPreviewArtifact&>(), std::declval<std::string&>(), nullptr)));

constexpr uint64_t kCapNs = 5000000000ULL;
constexpr const char* kRefShaFlowB22 = "14c6aff4f9ab4e5938749b9bf12f2b323010c9526bcd22fcbc0b633802414c0b";
constexpr const char* kRefShaCatalogWelding = "656da7636ea07f4efcc9679fe429313615a340afb79b2638e0e4f78d58535aec";

std::string FixturePath(const char* rel) { return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string(); }

bool ReadFileUtf8(const std::string& path, std::string& out) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) return false;
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out = oss.str();
    return !out.empty();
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

std::string ReadEnvVarSafe(const char* name) {
#if defined(_MSC_VER)
    char* buf = nullptr;
    std::size_t len = 0u;
    if (_dupenv_s(&buf, &len, name) != 0 || buf == nullptr) return {};
    std::string out(buf);
    std::free(buf);
    return out;
#else
    const char* v = std::getenv(name);
    return (v != nullptr) ? std::string(v) : std::string{};
#endif
}

struct WorkerRig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    jobs::ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets{};
    std::string raw_verified_workcell_b22_json{};
    nlohmann::json base_world_json{};
    TeachingWorldHandle world{};
    TeachingPreviewContextHandle ctx{};
    LoweredTeachingProgram lowered_b22{};
    std::string init_error{};

    bool Init() {
        const auto ls = robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg);
        if (!ls.ok) { init_error = std::string("LoadRobotPackage: ") + ls.message; return false; }
        tool.tcp_id = "torch_std";
        tool.frame_id = "base";
        tool.tcp_xyz_mm = pkg.safety.tcp_xyz_mm;
        tool.tcp_rpy_rad = pkg.safety.tcp_rpy_rad;
        tool_snap = {tool.tcp_id, tool.frame_id, tool.tcp_xyz_mm, tool.tcp_rpy_rad};
        q_home = BuildPackageHomeJoints11(pkg);
        if (!ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home)) { init_error = "FK failed"; return false; }

        // D3: Load the real golden disk fixture tests/fixtures/teaching/verified-workcell-b22.json (no synthetic world).
        if (!ReadFileUtf8(FixturePath("teaching/verified-workcell-b22.json"), raw_verified_workcell_b22_json)) {
            init_error = "Failed to read tests/fixtures/teaching/verified-workcell-b22.json";
            return false;
        }
        base_world_json = nlohmann::json::parse(raw_verified_workcell_b22_json, nullptr, false);
        if (base_world_json.is_discarded() || !base_world_json.is_object()) {
            init_error = "Invalid verified-workcell-b22.json";
            return false;
        }
        std::string det;
        TeachingWorldValidationPolicy pol{};
        pol.require_sim_phase1 = true;
        pol.require_fixture = true;
        pol.require_clamp = true;
        if (BuildVerifiedTeachingWorldSnapshot(raw_verified_workcell_b22_json, kCapNs, pol, world, &det) != TeachingWorldStatus::OK) {
            init_error = "VerifiedWorkcellB22 World: " + det;
            return false;
        }
        if (world->frames.empty() || world->frames[0].frame_id != "wp_b22") {
            init_error = "verified-workcell-b22.json missing wp_b22 frame";
            return false;
        }
        nominal_wp_tf = world->frames[0].transform_parent_to_frame;

        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) { init_error = "Catalog: " + det; return false; }

        TeachingApprovedAssetsInput ai{};
        ai.recipes.push_back(MakeValidRecipe("mig_steel"));
        ai.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.poses.push_back({"S1_exit", "wp_b22", {18.0, 0.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {12.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {18.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        if (BuildVerifiedTeachingApprovedAssets(ai, assets, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = "Assets: " + det; return false; }
        if (ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world, *catalog, *assets, SemanticLoweringOptions{}, lowered_b22, &det) != SemanticResolveStatus::OK) {
            init_error = "Lower: " + det;
            return false;
        }
        const auto cin = MakeContextInput(world);
        if (BuildVerifiedTeachingPreviewContext(cin, ctx, &det) != TeachingPreviewStatus::OK) { init_error = "Ctx: " + det; return false; }
        return true;
    }

    static bool BuildWorld(const nlohmann::json& j, TeachingWorldHandle& out_w, std::string* det = nullptr) {
        TeachingWorldValidationPolicy pol{};
        pol.require_sim_phase1 = true;
        pol.require_fixture = true;
        pol.require_clamp = true;
        return BuildVerifiedTeachingWorldSnapshot(j.dump(), kCapNs, pol, out_w, det) == TeachingWorldStatus::OK;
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
        in.pins.sensor_calibration_id = "calib_b22_v1";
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

    TeachingPreviewRequest MakeGoldenRawRequest(const std::string& op_id, TeachingPreviewContextHandle custom_ctx = nullptr) const {
        TeachingPreviewRequest req{};
        req.operation_id = op_id;
        req.raw_semantic_flow_json = GoldenFlowB22Json();
        req.context = custom_ctx ? std::move(custom_ctx) : ctx;
        return req;
    }
};

TeachingTraceChunk RehashChunkJson(const TeachingTraceChunk& base, const std::string& json_str) {
    TeachingTraceChunk c = base;
    c.canonical_json = json_str;
    c.chunk_sha256 = ComputeSha256Hex(c.canonical_json.data(), c.canonical_json.size());
    return c;
}

class TeachingPreviewWorkerTest : public ::testing::Test {
protected:
    static WorkerRig& Rig() {
        static WorkerRig rig{};
        static bool initialized = false;
        if (!initialized) {
            EXPECT_TRUE(rig.Init()) << rig.init_error;
            initialized = true;
        }
        return rig;
    }

    static TeachingPreviewArtifactHandle EnsureGoldenPassArtifact() {
        static TeachingPreviewArtifactHandle cached{};
        if (cached != nullptr) return cached;
        TeachingPreviewWorker worker;
        const auto req = Rig().MakeGoldenRawRequest("op_b22_0001");
        std::string det;
        EXPECT_EQ(worker.SubmitPreview(req, {}, &det), TeachingWorkerStatus::ACCEPTED) << det;
        EXPECT_EQ(worker.WaitForCompletion("op_b22_0001", 30000u, cached), TeachingWorkerStatus::OK);
        EXPECT_NE(cached, nullptr);
        if (cached != nullptr) {
            EXPECT_EQ(cached->outcome, TeachingPreviewOutcome::PASS) << cached->diagnostic_code << ":" << cached->detail;
        }
        worker.Stop();
        return cached;
    }
};

// ============================================================================
// GROUP 1: UNIT TESTS (D1 lifecycle/queue/cancel/contention/re-entry,
//          D2 §4.8.1 fail-closed & StrictChunkSax, D3 real verified-workcell-b22.json parity + sample export)
// ============================================================================

TEST_F(TeachingPreviewWorkerTest, Unit_GoldenPassMatchesSh07Cf07BitForBitAndExportsM1Sample) {
    const auto& rig = Rig();
    // Verify genuine disk verified-workcell-b22.json identity & exact golden contract digests.
    ASSERT_EQ(rig.world->world_id, "cell_b22_sim");
    ASSERT_EQ(rig.world->revision, 42ULL);
    ASSERT_EQ(rig.world->calibration_revision, 7ULL);
    ASSERT_EQ(rig.world->provenance_source_id, "verified_workcell_b22_v1");
    ASSERT_EQ(rig.world->obstacles.size(), 3u);
    ASSERT_EQ(rig.catalog->catalog_sha256, kRefShaCatalogWelding);
    ASSERT_EQ(rig.lowered_b22.semantic_flow.semantic_sha256, kRefShaFlowB22);

    // Run independent synchronous SH07 + CF07 reference path on verified-workcell-b22.json.
    TeachingEnvelopeReport ref_env{};
    BurstPreflightResult ref_pf{};
    ASSERT_EQ(VerifyTeachingEnvelopeOffline(rig.ctx, rig.lowered_b22.burst_ir, &rig.lowered_b22.source_map, ref_env, &ref_pf),
              TemplateGateStatus::OK) << ref_env.base.diagnostic_code << ":" << ref_env.base.detail;
    RestrictedIrReport ref_ir{};
    ASSERT_EQ(ValidateTeachingRestrictedIr(rig.lowered_b22.burst_ir, *rig.ctx, &rig.lowered_b22.source_map, ref_ir), RestrictedIrStatus::OK);
    std::vector<TeachingSimulationTimelineMarker> ref_markers = ref_ir.simulation_markers;
    {
        CollisionCheckConfig ccfg{};
        ccfg.floor_z_mm = rig.ctx->collision_policy.floor_z_mm;
        ccfg.safety_margin_mm = rig.ctx->collision_policy.safety_margin_mm;
        ccfg.workpiece_torch_clearance_mm = rig.ctx->collision_policy.workpiece_torch_clearance_mm;
        ccfg.max_scene_age_ns = rig.ctx->collision_policy.max_scene_age_ns;
        ccfg.substeps_per_segment = rig.ctx->collision_policy.substeps_per_segment;
        ccfg.max_tcp_substep_mm = rig.ctx->collision_policy.max_tcp_substep_mm;
        const TeachingWorldRuntimeCheck wchk{true, true, true, rig.ctx->now_monotonic_ns, rig.ctx->max_world_age_ns,
            rig.world->revision, rig.world->calibration_revision, rig.world->world_id,
            rig.world->world_sha256, rig.world->snapshot_sha256, rig.world->scene_geometry_hash, rig.ctx->pins.required_object_ids};
        std::array<double, 11> cur_q = rig.ctx->start_q11;
        uint64_t sc = 0ULL;
        std::size_t m_cur = 0u;
        for (std::size_t bi = 0u; bi < rig.lowered_b22.burst_ir.blocks.size(); ++bi) {
            const auto& blk = rig.lowered_b22.burst_ir.blocks[bi];
            if (blk.kind == IrBlockKind::WELD_BARRIER) {
                if (m_cur < ref_markers.size() && ref_markers[m_cur].block_index == static_cast<uint32_t>(bi)) ref_markers[m_cur++].sample_index = sc;
                continue;
            }
            BurstPreflightContext pctx{rig.ctx->package, rig.tool_snap, cur_q, true, 1.0, 1.0, nullptr, nullptr, 0ULL, ccfg, &rig.ctx->zones, nullptr, SceneRequirement::REQUIRED_VERIFIED_WORLD, rig.world, wchk};
            BurstPreflightResult pf{};
            ASSERT_EQ(RunBurstPreflightPipeline(pctx, blk.motion_segments, pf), BurstPreflightStatus::OK);
            sc += static_cast<uint64_t>(pf.samples.size());
            std::copy_n(pf.samples.back().q_rad, 11u, cur_q.begin());
        }
    }
    TeachingPreviewHashInput ref_hin{rig.ctx.get(), &rig.lowered_b22, &ref_pf, &ref_env, nullptr, {}, &ref_markers, nullptr};
    TeachingPreviewHashResult ref_hres{};
    std::string hdet;
    ASSERT_EQ(ComputeTeachingPreviewHash(ref_hin, ref_hres, nullptr, &hdet), TeachingHashStatus::OK) << hdet;

    // Run async TeachingPreviewWorker and verify bit-for-bit parity.
    const auto art = EnsureGoldenPassArtifact();
    ASSERT_NE(art, nullptr);
    ASSERT_EQ(art->outcome, TeachingPreviewOutcome::PASS);
    std::string idet;
    EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &idet)) << idet;

    EXPECT_EQ(art->operation_id, "op_b22_0001");
    EXPECT_EQ(art->world_id, "cell_b22_sim");
    EXPECT_EQ(art->world_revision, 42ULL);
    EXPECT_EQ(art->catalog_id, "welding_mvp");
    EXPECT_EQ(art->catalog_revision, 1ULL);
    EXPECT_EQ(art->calibration_revision, 7ULL);
    EXPECT_EQ(art->execution_backend, "SIM_ONLY");
    EXPECT_TRUE(art->hardware_isolated);
    EXPECT_TRUE(art->is_t1_mode);
    EXPECT_EQ(art->failed_stage, "NONE");
    EXPECT_EQ(art->diagnostic_code, "PREVIEW_PASS");
    EXPECT_EQ(art->semantic_sha256, kRefShaFlowB22);
    EXPECT_EQ(art->draft_sha256, ref_hres.draft_sha256);
    EXPECT_EQ(art->trajectory_digest_sha256, ref_hres.trajectory_digest_sha256);
    EXPECT_EQ(art->preview_hash, ref_hres.preview_hash);
    EXPECT_EQ(VerifyTeachingExecutionPinsMatch(ref_hres.pins, art->pins), TeachingHashStatus::OK);
    EXPECT_TRUE(art->envelope.nominal_checked);
    EXPECT_TRUE(art->envelope.all_clear);
    EXPECT_EQ(art->envelope.corners_checked, 64u);
    EXPECT_EQ(art->envelope.failed_corner_index, -1);
    EXPECT_GT(art->sample_count, 0u);
    EXPECT_EQ(art->sample_count, ref_pf.samples.size());
    EXPECT_EQ(art->marker_count, ref_markers.size());
    EXPECT_GE(art->marker_count, 2u);
    EXPECT_NE(PreviewArtifactSampleAt(*art, 0u), nullptr);
    EXPECT_EQ(PreviewArtifactSampleAt(*art, art->sample_count), nullptr);
    EXPECT_NE(PreviewArtifactMarkerAt(*art, 0u), nullptr);
    EXPECT_EQ(PreviewArtifactMarkerAt(*art, art->marker_count), nullptr);

    // Dual HMI vs LLM projections: HMI carries visual_trace_ref, LLM strictly sets visual_trace_ref=null.
    ASSERT_TRUE(art->has_preview_diagnostic);
    const auto hmi = nlohmann::json::parse(art->hmi_diagnostic_json);
    const auto llm = nlohmann::json::parse(art->llm_diagnostic_json);
    EXPECT_EQ(hmi["result"], "PASS");
    EXPECT_EQ(llm["result"], "PASS");
    EXPECT_EQ(hmi["preview_hash"], art->preview_hash);
    EXPECT_EQ(llm["preview_hash"], art->preview_hash);
    ASSERT_TRUE(hmi["visual_trace_ref"].is_string());
    EXPECT_EQ(hmi["visual_trace_ref"].get<std::string>(), art->visual_trace_ref);
    EXPECT_TRUE(llm["visual_trace_ref"].is_null());
    EXPECT_EQ(art->llm_diagnostic_json.find(art->visual_trace_ref), std::string::npos);

    // Serialize summary JSON and read bounded trace chunk 0.
    std::string summary_json, sdet;
    ASSERT_TRUE(SerializeTeachingPreviewArtifactSummaryJson(*art, summary_json, &sdet)) << sdet;
    TeachingTraceChunk chunk0{};
    ASSERT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, 0u, 1000u, kDefaultTeachingTraceChunkBytes, chunk0, &sdet),
              TeachingTraceChunkStatus::OK) << sdet;
    EXPECT_LE(chunk0.canonical_json.size(), kMaxTeachingTraceChunkBytes);
    EXPECT_TRUE(VerifyTeachingTraceChunkIntegrity(chunk0, art->preview_hash, art->trajectory_digest_sha256, &sdet)) << sdet;

    // Optional D3 Milestone M1 archive sample export when GRC_CF07B_EXPORT_SAMPLE_PATH is set.
    const std::string export_path = ReadEnvVarSafe("GRC_CF07B_EXPORT_SAMPLE_PATH");
    if (!export_path.empty()) {
        nlohmann::json doc = nlohmann::json::parse(summary_json);
        doc["fixture_provenance"] = {
            {"world_fixture", "tests/fixtures/teaching/verified-workcell-b22.json"},
            {"world_sha256", rig.world->world_sha256},
            {"world_provenance_source_id", rig.world->provenance_source_id},
            {"catalog_sha256", rig.catalog->catalog_sha256},
            {"semantic_flow_sha256", rig.lowered_b22.semantic_flow.semantic_sha256}
        };
        doc["sample_trace_chunk_0"] = {
            {"schema_version", chunk0.schema_version},
            {"operation_id", chunk0.operation_id},
            {"preview_hash", chunk0.preview_hash},
            {"trajectory_digest_sha256", chunk0.trajectory_digest_sha256},
            {"start_sample_index", chunk0.start_sample_index},
            {"sample_count", chunk0.sample_count},
            {"total_samples", chunk0.total_samples},
            {"is_final_chunk", chunk0.is_final_chunk},
            {"chunk_bytes", chunk0.canonical_json.size()},
            {"chunk_sha256", chunk0.chunk_sha256},
            {"canonical_json", chunk0.canonical_json}
        };
        std::ofstream ofs(export_path, std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(ofs.is_open()) << "Failed to open export path: " << export_path;
        ofs << doc.dump(2) << "\n";
        ofs.flush();
        ASSERT_TRUE(ofs.good());
    }
}

TEST_F(TeachingPreviewWorkerTest, Unit_BoundedQueueRejectsBusyAndRunsCompletionCallback) {
    const auto& rig = Rig();
    // Declare callback state BEFORE worker so ~TeachingPreviewWorker() always joins before these destruct.
    std::atomic<bool> cb_called{false};
    std::string cb_op_id;
    std::mutex cb_mu;
    TeachingPreviewWorker worker;
    EXPECT_TRUE(worker.IsRunning());
    EXPECT_FALSE(worker.IsBusy());

    const auto req1 = rig.MakeGoldenRawRequest("op_busy_0001");
    std::string det;
    ASSERT_EQ(worker.SubmitPreview(req1, [&](const TeachingPreviewArtifactHandle& h) {
        std::lock_guard<std::mutex> lk(cb_mu);
        cb_op_id = (h != nullptr) ? h->operation_id : "";
        cb_called.store(true, std::memory_order_release);
    }, &det), TeachingWorkerStatus::ACCEPTED) << det;

    // Immediately submit a second job while first is queued/running -> MUST return PREVIEW_BUSY.
    const auto req2 = rig.MakeGoldenRawRequest("op_busy_0002");
    EXPECT_EQ(worker.SubmitPreview(req2, {}, &det), TeachingWorkerStatus::PREVIEW_BUSY) << det;
    EXPECT_EQ(worker.GetJobState("op_busy_0002"), TeachingWorkerJobState::NOT_FOUND);

    TeachingPreviewArtifactHandle h1{};
    ASSERT_EQ(worker.WaitForCompletion("op_busy_0001", 30000u, h1), TeachingWorkerStatus::OK);
    ASSERT_NE(h1, nullptr);
    EXPECT_EQ(h1->outcome, TeachingPreviewOutcome::PASS);
    EXPECT_EQ(worker.GetJobState("op_busy_0001"), TeachingWorkerJobState::COMPLETED_PASS);
    EXPECT_EQ(worker.GetPreviewArtifact("op_busy_0001"), h1);

    for (int i = 0; i < 200 && !cb_called.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_TRUE(cb_called.load(std::memory_order_acquire));
    {
        std::lock_guard<std::mutex> lk(cb_mu);
        EXPECT_EQ(cb_op_id, "op_busy_0001");
    }

    EXPECT_EQ(worker.SubmitPreview(req1, {}, &det), TeachingWorkerStatus::INVALID_REQUEST);
    EXPECT_EQ(worker.CancelPreview("op_busy_0001", &det), TeachingWorkerStatus::ALREADY_TERMINAL);
    EXPECT_EQ(worker.CancelPreview("op_never_existed", &det), TeachingWorkerStatus::NOT_FOUND);

    const auto stats = worker.GetStats();
    EXPECT_EQ(stats.submitted_count, 1ULL);
    EXPECT_EQ(stats.rejected_busy_count, 1ULL);
    EXPECT_EQ(stats.completed_pass_count, 1ULL);
    EXPECT_EQ(stats.worker_thread_count, 1u);

    worker.Stop();
    EXPECT_FALSE(worker.IsRunning());
    EXPECT_EQ(worker.GetStats().worker_thread_count, 0u);
    EXPECT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest("op_after_stop"), {}, &det), TeachingWorkerStatus::WORKER_STOPPED);
}

TEST_F(TeachingPreviewWorkerTest, Unit_CooperativeCancelNeverPublishesPassAndJoinIsClean) {
    const auto& rig = Rig();
    TeachingPreviewWorker worker;

    const auto req = rig.MakeGoldenRawRequest("op_cancel_0001");
    std::string det;
    ASSERT_EQ(worker.SubmitPreview(req, {}, &det), TeachingWorkerStatus::ACCEPTED) << det;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_EQ(worker.CancelPreview("op_cancel_0001", &det), TeachingWorkerStatus::CANCELLING) << det;

    TeachingPreviewArtifactHandle art{};
    ASSERT_EQ(worker.WaitForCompletion("op_cancel_0001", 10000u, art), TeachingWorkerStatus::OK);
    ASSERT_NE(art, nullptr);
    EXPECT_EQ(art->outcome, TeachingPreviewOutcome::CANCELLED);
    EXPECT_EQ(worker.GetJobState("op_cancel_0001"), TeachingWorkerJobState::COMPLETED_CANCELLED);
    EXPECT_TRUE(art->preview_hash.empty());
    EXPECT_TRUE(art->trajectory_digest_sha256.empty());
    EXPECT_TRUE(art->visual_trace_ref.empty());
    EXPECT_EQ(art->sample_count, 0u);
    EXPECT_EQ(art->marker_count, 0u);
    EXPECT_EQ(art->trace_store, nullptr);
    EXPECT_FALSE(art->has_preview_diagnostic);
    EXPECT_TRUE(art->hmi_diagnostic_json.empty());
    EXPECT_TRUE(art->llm_diagnostic_json.empty());
    EXPECT_FALSE(art->envelope.all_clear);
    EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;

    // Verify Stop() while job is active also cancels cleanly & joins without hang/leak.
    ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest("op_stop_inflight"), {}, &det), TeachingWorkerStatus::ACCEPTED);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    worker.Stop();
    EXPECT_FALSE(worker.IsRunning());
    const auto stopped_art = worker.GetPreviewArtifact("op_stop_inflight");
    ASSERT_NE(stopped_art, nullptr);
    EXPECT_EQ(stopped_art->outcome, TeachingPreviewOutcome::CANCELLED);
    EXPECT_TRUE(stopped_art->preview_hash.empty());
    EXPECT_EQ(stopped_art->sample_count, 0u);
    EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*stopped_art, &det)) << det;

    worker.Stop();
    EXPECT_FALSE(worker.IsRunning());
}

TEST_F(TeachingPreviewWorkerTest, Unit_RapidRaceCancelQueuedCancelContentionAndReentrantCallback) {
    const auto& rig = Rig();
    // 1. Rapid race cancel across multiple delays (including 0 ms QUEUED cancel): 0 PASS ever published after CANCELLING.
    {
        TeachingPreviewWorker worker;
        const std::array<int, 7> delays_ms{0, 1, 5, 10, 25, 50, 100};
        for (std::size_t i = 0u; i < delays_ms.size(); ++i) {
            const std::string op = "op_race_canc_" + std::to_string(i);
            ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest(op)), TeachingWorkerStatus::ACCEPTED);
            if (delays_ms[i] > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delays_ms[i]));
            const auto cst = worker.CancelPreview(op);
            ASSERT_TRUE(cst == TeachingWorkerStatus::CANCELLING || cst == TeachingWorkerStatus::ALREADY_TERMINAL);
            TeachingPreviewArtifactHandle art{};
            ASSERT_EQ(worker.WaitForCompletion(op, 15000u, art), TeachingWorkerStatus::OK);
            ASSERT_NE(art, nullptr);
            if (cst == TeachingWorkerStatus::CANCELLING) {
                EXPECT_EQ(art->outcome, TeachingPreviewOutcome::CANCELLED) << "Published non-CANCELLED after CANCELLING at i=" << i;
                EXPECT_TRUE(art->preview_hash.empty());
                EXPECT_EQ(art->sample_count, 0u);
            }
            std::string det;
            EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
        }
        worker.Stop();
    }

    // 2. Multi-threaded SubmitPreview contention: 6 racing threads -> strictly 1 ACCEPTED, 5 PREVIEW_BUSY.
    {
        TeachingPreviewWorker worker;
        std::atomic<int> accepted{0}, busy{0}, ready{0};
        std::atomic<bool> go{false};
        std::string winner_op;
        std::mutex win_mu;
        std::vector<std::thread> racers;
        for (int t = 0; t < 6; ++t) {
            racers.emplace_back([&, t]() {
                const std::string op = "op_contend_" + std::to_string(t);
                const auto req = rig.MakeGoldenRawRequest(op);
                ready.fetch_add(1, std::memory_order_release);
                while (!go.load(std::memory_order_acquire)) std::this_thread::yield();
                const auto st = worker.SubmitPreview(req);
                if (st == TeachingWorkerStatus::ACCEPTED) {
                    accepted.fetch_add(1, std::memory_order_relaxed);
                    std::lock_guard<std::mutex> lk(win_mu);
                    winner_op = op;
                } else if (st == TeachingWorkerStatus::PREVIEW_BUSY) {
                    busy.fetch_add(1, std::memory_order_relaxed);
                }
            });
        }
        while (ready.load(std::memory_order_acquire) < 6) std::this_thread::yield();
        go.store(true, std::memory_order_release);
        for (auto& th : racers) th.join();
        EXPECT_EQ(accepted.load(), 1);
        EXPECT_EQ(busy.load(), 5);
        ASSERT_FALSE(winner_op.empty());
        // Cancel winner and exercise concurrent Stop() from 2 external threads.
        std::thread s1([&]() { worker.Stop(); });
        std::thread s2([&]() { worker.Stop(); });
        s1.join();
        s2.join();
        EXPECT_FALSE(worker.IsRunning());
        const auto art = worker.GetPreviewArtifact(winner_op);
        ASSERT_NE(art, nullptr);
        EXPECT_TRUE(art->outcome == TeachingPreviewOutcome::CANCELLED || art->outcome == TeachingPreviewOutcome::PASS);
    }

    // 3. Re-entrant CompletionCallback on worker thread: GetPreviewArtifact, CancelPreview, SubmitPreview, WaitForCompletion (no deadlock), Stop() (no self-join deadlock).
    {
        std::atomic<bool> cb_done{false};
        TeachingWorkerStatus cb_cancel_st = TeachingWorkerStatus::OK;
        TeachingWorkerStatus cb_submit_st = TeachingWorkerStatus::INVALID_REQUEST;
        TeachingWorkerStatus cb_wait_st = TeachingWorkerStatus::OK;
        TeachingPreviewArtifactHandle cb_self_art{};
        TeachingPreviewWorker worker;

        TeachingPreviewRequest req1 = rig.MakeGoldenRawRequest("op_reent_1");
        req1.raw_semantic_flow_json = "{bad";  // Fast pre-draft reject
        ASSERT_EQ(worker.SubmitPreview(req1, [&](const TeachingPreviewArtifactHandle& h) {
            cb_self_art = worker.GetPreviewArtifact("op_reent_1");
            cb_cancel_st = worker.CancelPreview("op_reent_1");
            TeachingPreviewRequest req2 = rig.MakeGoldenRawRequest("op_reent_2");
            req2.raw_semantic_flow_json = "{bad2";
            cb_submit_st = worker.SubmitPreview(req2);
            TeachingPreviewArtifactHandle unused{};
            cb_wait_st = worker.WaitForCompletion("op_reent_2", 5000u, unused);  // Self-thread pending -> immediate TIMEOUT, no deadlock
            worker.Stop();  // Self-thread Stop() -> sets stop_requested, no self-join deadlock
            (void)h;
            cb_done.store(true, std::memory_order_release);
        }), TeachingWorkerStatus::ACCEPTED);

        for (int i = 0; i < 400 && !cb_done.load(std::memory_order_acquire); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_TRUE(cb_done.load(std::memory_order_acquire));
        EXPECT_NE(cb_self_art, nullptr);
        EXPECT_EQ(cb_cancel_st, TeachingWorkerStatus::ALREADY_TERMINAL);
        EXPECT_EQ(cb_submit_st, TeachingWorkerStatus::ACCEPTED);
        EXPECT_EQ(cb_wait_st, TeachingWorkerStatus::TIMEOUT);
        worker.Stop();  // External thread joins cleanly after queued op_reent_2 resolves as CANCELLED.
        EXPECT_FALSE(worker.IsRunning());
        const auto art2 = worker.GetPreviewArtifact("op_reent_2");
        ASSERT_NE(art2, nullptr);
        EXPECT_EQ(art2->outcome, TeachingPreviewOutcome::CANCELLED);
    }
}

TEST_F(TeachingPreviewWorkerTest, Unit_PreDraftFailuresNeverFabricatePreviewDiagnostic) {
    const auto& rig = Rig();
    TeachingPreviewWorker worker;

    // 1. Invalid semantic flow JSON (unknown pose_ref) -> fails at SEMANTIC_VALIDATION BEFORE draft_sha256 exists.
    {
        TeachingPreviewRequest req = rig.MakeGoldenRawRequest("op_predraft_bad_flow");
        nlohmann::json bad = nlohmann::json::parse(GoldenFlowB22Json());
        bad["nodes"][1]["args"]["pose_ref"] = "HALLUCINATED_POSE";
        req.raw_semantic_flow_json = bad.dump();
        ASSERT_EQ(worker.SubmitPreview(req), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle art{};
        ASSERT_EQ(worker.WaitForCompletion("op_predraft_bad_flow", 10000u, art), TeachingWorkerStatus::OK);
        ASSERT_NE(art, nullptr);
        EXPECT_EQ(art->outcome, TeachingPreviewOutcome::REJECTED);
        EXPECT_EQ(art->failed_stage, "SEMANTIC_VALIDATION");
        EXPECT_TRUE(art->draft_sha256.empty());
        EXPECT_TRUE(art->preview_hash.empty());
        EXPECT_EQ(art->sample_count, 0u);
        EXPECT_FALSE(art->has_preview_diagnostic);
        EXPECT_TRUE(art->hmi_diagnostic_json.empty());
        EXPECT_TRUE(art->llm_diagnostic_json.empty());
        std::string det;
        EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
    }

    // 2. Tampered TeachingPreviewContext (post-seal mutation) -> fails at WORLD_VALIDATION pre-draft.
    {
        auto bad_ctx = std::make_shared<TeachingPreviewContext>(*rig.ctx);
        bad_ctx->pins.tcp_revision += 1ULL;
        std::string det;
        ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest("op_predraft_bad_ctx", bad_ctx)), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle art{};
        ASSERT_EQ(worker.WaitForCompletion("op_predraft_bad_ctx", 10000u, art), TeachingWorkerStatus::OK);
        ASSERT_NE(art, nullptr);
        EXPECT_EQ(art->outcome, TeachingPreviewOutcome::ERROR);
        EXPECT_EQ(art->failed_stage, "WORLD_VALIDATION");
        EXPECT_EQ(art->diagnostic_code, "PREVIEW_CONTEXT_INVALID");
        EXPECT_TRUE(art->draft_sha256.empty());
        EXPECT_TRUE(art->preview_hash.empty());
        EXPECT_FALSE(art->has_preview_diagnostic);
        EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
    }

    // 3. Runtime world deep-digest tamper on a sealed valid context -> WORLD_GEOMETRY_MISMATCH pre-draft.
    {
        std::string det;
        auto tampered_world = std::make_shared<TeachingWorldSnapshot>(*rig.world);
        tampered_world->obstacles[0].center_mm[0] += 5.0;
        auto tamper_ctx = std::make_shared<TeachingPreviewContext>(*rig.ctx);
        tamper_ctx->world = tampered_world;
        ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest("op_predraft_tamper_world", tamper_ctx)), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle art{};
        ASSERT_EQ(worker.WaitForCompletion("op_predraft_tamper_world", 10000u, art), TeachingWorkerStatus::OK);
        ASSERT_NE(art, nullptr);
        EXPECT_EQ(art->outcome, TeachingPreviewOutcome::REJECTED);
        EXPECT_EQ(art->failed_stage, "WORLD_VALIDATION");
        EXPECT_EQ(art->diagnostic_code, "WORLD_GEOMETRY_MISMATCH");
        EXPECT_TRUE(art->draft_sha256.empty());
        EXPECT_TRUE(art->preview_hash.empty());
        EXPECT_FALSE(art->has_preview_diagnostic);
        EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
    }

    // 4. LoweredTeachingProgram with empty draft_sha256 -> fail-fast pre-draft BEFORE 64-corner sweep.
    {
        auto no_draft_prog = std::make_shared<LoweredTeachingProgram>(rig.lowered_b22);
        no_draft_prog->draft_sha256.clear();
        TeachingPreviewRequest req{};
        req.operation_id = "op_predraft_empty_dsha";
        req.context = rig.ctx;
        req.lowered_program = no_draft_prog;
        ASSERT_EQ(worker.SubmitPreview(req), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle art{};
        ASSERT_EQ(worker.WaitForCompletion("op_predraft_empty_dsha", 5000u, art), TeachingWorkerStatus::OK);
        ASSERT_NE(art, nullptr);
        EXPECT_EQ(art->outcome, TeachingPreviewOutcome::ERROR);
        EXPECT_EQ(art->diagnostic_code, "DRAFT_INTEGRITY_MISMATCH");
        EXPECT_TRUE(art->draft_sha256.empty());
        EXPECT_FALSE(art->has_preview_diagnostic);
        std::string det;
        EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
    }

    // 5. Submit-time validation rejects bad op_id, dual input, missing input, oversized JSON.
    {
        std::string det;
        TeachingPreviewRequest bad = rig.MakeGoldenRawRequest("CON");
        EXPECT_EQ(worker.SubmitPreview(bad, {}, &det), TeachingWorkerStatus::INVALID_REQUEST);
        bad.operation_id = "../escape";
        EXPECT_EQ(worker.SubmitPreview(bad, {}, &det), TeachingWorkerStatus::INVALID_REQUEST);
        bad = rig.MakeGoldenRawRequest("op_dual_input");
        bad.lowered_program = std::make_shared<LoweredTeachingProgram>(rig.lowered_b22);
        EXPECT_EQ(worker.SubmitPreview(bad, {}, &det), TeachingWorkerStatus::INVALID_REQUEST);
        bad.raw_semantic_flow_json.clear();
        bad.lowered_program.reset();
        EXPECT_EQ(worker.SubmitPreview(bad, {}, &det), TeachingWorkerStatus::INVALID_REQUEST);
        bad.raw_semantic_flow_json.assign(kMaxSemanticFlowJsonBytes + 1u, ' ');
        EXPECT_EQ(worker.SubmitPreview(bad, {}, &det), TeachingWorkerStatus::INVALID_REQUEST);
    }

    worker.Stop();
}

TEST_F(TeachingPreviewWorkerTest, Unit_PostDraftCollisionProducesDualDiagnosticsAndZeroHash) {
    const auto& rig = Rig();
    // Place clamp_C obstacle directly overlapping seam S1 trajectory on verified-workcell-b22.json base.
    nlohmann::json col_world_json = rig.base_world_json;
    col_world_json["snapshot"]["obstacles"][2]["center_mm"] = {rig.nominal_wp_tf[3] + 10.0, rig.nominal_wp_tf[7], rig.nominal_wp_tf[11]};
    col_world_json["snapshot"]["obstacles"][2]["half_extents_mm"] = {25.0, 25.0, 25.0};
    TeachingWorldHandle col_world{};
    std::string det;
    ASSERT_TRUE(WorkerRig::BuildWorld(col_world_json, col_world, &det)) << det;
    TeachingPreviewContextHandle col_ctx{};
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(col_world), col_ctx, &det), TeachingPreviewStatus::OK) << det;

    TeachingPreviewWorker worker;
    auto req = rig.MakeGoldenRawRequest("op_postdraft_col", col_ctx);
    req.allow_repairable = true;
    ASSERT_EQ(worker.SubmitPreview(req, {}, &det), TeachingWorkerStatus::ACCEPTED) << det;

    TeachingPreviewArtifactHandle art{};
    ASSERT_EQ(worker.WaitForCompletion("op_postdraft_col", 15000u, art), TeachingWorkerStatus::OK);
    ASSERT_NE(art, nullptr);
    EXPECT_EQ(art->outcome, TeachingPreviewOutcome::REJECTED);
    EXPECT_EQ(art->failed_stage, "P4_COLLISION");
    EXPECT_EQ(art->diagnostic_code, "COLLISION_REJECTED");
    EXPECT_TRUE(IsValidTeachingSha256Hex64(art->draft_sha256));
    EXPECT_TRUE(art->preview_hash.empty());
    EXPECT_TRUE(art->trajectory_digest_sha256.empty());
    EXPECT_TRUE(art->visual_trace_ref.empty());
    EXPECT_EQ(art->sample_count, 0u);
    EXPECT_EQ(art->trace_store, nullptr);
    EXPECT_FALSE(art->envelope.all_clear);
    ASSERT_TRUE(art->has_preview_diagnostic);
    EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;

    const auto hmi = nlohmann::json::parse(art->hmi_diagnostic_json);
    const auto llm = nlohmann::json::parse(art->llm_diagnostic_json);
    EXPECT_EQ(hmi["result"], "REJECTED");
    EXPECT_EQ(llm["result"], "REJECTED");
    EXPECT_TRUE(hmi["preview_hash"].is_null());
    EXPECT_TRUE(llm["preview_hash"].is_null());
    EXPECT_TRUE(hmi["visual_trace_ref"].is_null());
    EXPECT_TRUE(llm["visual_trace_ref"].is_null());
    EXPECT_EQ(hmi["failed_stage"], "P4_COLLISION");
    EXPECT_EQ(hmi["collision"]["obstacle_id"], "obb_clamp_C");
    EXPECT_EQ(llm["collision"]["obstacle_id"], "obb_clamp_C");

    TeachingTraceChunk chunk{};
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, std::string(64u, 'a'), 0u, 10u, 8192u, chunk), TeachingTraceChunkStatus::ARTIFACT_NOT_PASS);
    worker.Stop();
}

TEST_F(TeachingPreviewWorkerTest, Unit_ZoneT1AndCornerOnlyFailuresProduceDualDiagnosticsAndZeroHash) {
    const auto& rig = Rig();
    TeachingPreviewWorker worker;
    std::string det;

    // 1. Workspace Zone reject (P5_WORKSPACE_ZONES): tighten max_xyz_mm.x so seam S1 exits permitted box.
    {
        auto cin = rig.MakeContextInput();
        cin.zones.cartesian[0].max_xyz_mm[0] = rig.nominal_wp_tf[3] + 10.0;  // S1 goes up to +18 mm in X
        TeachingPreviewContextHandle z_ctx{};
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, z_ctx, &det), TeachingPreviewStatus::OK) << det;
        ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest("op_zone_rej", z_ctx)), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle art{};
        ASSERT_EQ(worker.WaitForCompletion("op_zone_rej", 15000u, art), TeachingWorkerStatus::OK);
        ASSERT_NE(art, nullptr);
        EXPECT_EQ(art->outcome, TeachingPreviewOutcome::REJECTED);
        EXPECT_EQ(art->failed_stage, "P5_WORKSPACE_ZONES");
        EXPECT_EQ(art->diagnostic_code, "WORKSPACE_ZONE_REJECTED");
        EXPECT_TRUE(art->preview_hash.empty());
        EXPECT_EQ(art->sample_count, 0u);
        ASSERT_TRUE(art->has_preview_diagnostic);
        EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
        const auto llm = nlohmann::json::parse(art->llm_diagnostic_json);
        EXPECT_EQ(llm["checks"]["workspace_zones"], "FAIL");
        EXPECT_TRUE(llm["visual_trace_ref"].is_null());
    }

    // 2. T1 Velocity reject (P2_VELOCITY_AND_T1): lower travel_speed_max_mm_s below S1_entry speed (100 mm/s) while keeping recipe valid.
    {
        auto cin = rig.MakeContextInput();
        cin.package.safety.check_process = true;
        cin.package.safety.travel_speed_max_mm_s = 90.0;  // Recipe is 80 mm/s (valid), S1_entry pose is 100 mm/s (> 90 -> T1_SPEED_LIMIT_EXCEEDED)
        TeachingPreviewContextHandle t1_ctx{};
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, t1_ctx, &det), TeachingPreviewStatus::OK) << det;
        ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest("op_t1_rej", t1_ctx)), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle art{};
        ASSERT_EQ(worker.WaitForCompletion("op_t1_rej", 15000u, art), TeachingWorkerStatus::OK);
        ASSERT_NE(art, nullptr);
        EXPECT_EQ(art->outcome, TeachingPreviewOutcome::REJECTED);
        EXPECT_EQ(art->failed_stage, "P2_VELOCITY_AND_T1");
        EXPECT_EQ(art->diagnostic_code, "T1_SPEED_LIMIT_EXCEEDED");
        EXPECT_TRUE(art->preview_hash.empty());
        EXPECT_EQ(art->sample_count, 0u);
        ASSERT_TRUE(art->has_preview_diagnostic);
        EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
        const auto hmi = nlohmann::json::parse(art->hmi_diagnostic_json);
        const auto llm = nlohmann::json::parse(art->llm_diagnostic_json);
        EXPECT_EQ(hmi["checks"]["t1_velocity"], "FAIL");
        EXPECT_EQ(llm["checks"]["t1_velocity"], "FAIL");
        EXPECT_TRUE(llm["visual_trace_ref"].is_null());
    }

    // 3. Corner-only failure (nominal PASS, corner mask >= 0 collides with obb_clamp_C) + exact SH07 parity.
    {
        // Position clamp_C at y = -40 mm, z = nominal_wp_tf[11]: half_extent=12 -> surface at y=-28 mm.
        // Torch radius=18 + margin=8 => nominal clearance ~ +2 mm (PASS), corner dy=-4 mm => clearance ~ -2 mm (COLLISION).
        nlohmann::json c_world_json = rig.base_world_json;
        c_world_json["snapshot"]["obstacles"][2]["center_mm"] = {rig.nominal_wp_tf[3] + 10.0, rig.nominal_wp_tf[7] - 40.0, rig.nominal_wp_tf[11]};
        c_world_json["snapshot"]["obstacles"][2]["half_extents_mm"] = {12.0, 12.0, 22.0};
        TeachingWorldHandle c_world{};
        ASSERT_TRUE(WorkerRig::BuildWorld(c_world_json, c_world, &det)) << det;
        TeachingPreviewContextHandle c_ctx{};
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(c_world), c_ctx, &det), TeachingPreviewStatus::OK) << det;

        // Reference SH07 run on exact same corner-failing world.
        LoweredTeachingProgram c_prog{};
        ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *c_world, *rig.catalog, *rig.assets, SemanticLoweringOptions{}, c_prog, &det), SemanticResolveStatus::OK) << det;
        TeachingEnvelopeReport ref_rep{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(c_ctx, c_prog.burst_ir, &c_prog.source_map, ref_rep), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        ASSERT_TRUE(ref_rep.base.nominal_checked);
        ASSERT_GE(ref_rep.base.failed_corner_index, 0);

        ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest("op_corner_fail", c_ctx)), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle art{};
        ASSERT_EQ(worker.WaitForCompletion("op_corner_fail", 15000u, art), TeachingWorkerStatus::OK);
        ASSERT_NE(art, nullptr);
        EXPECT_EQ(art->outcome, TeachingPreviewOutcome::REJECTED);
        EXPECT_EQ(art->failed_stage, ToString(ref_rep.base.failed_stage));
        EXPECT_EQ(art->diagnostic_code, ref_rep.base.diagnostic_code);
        EXPECT_TRUE(art->envelope.nominal_checked);
        EXPECT_FALSE(art->envelope.all_clear);
        EXPECT_EQ(art->envelope.failed_corner_index, ref_rep.base.failed_corner_index);
        EXPECT_EQ(art->envelope.corners_checked, static_cast<uint8_t>(ref_rep.base.corners_checked));
        EXPECT_TRUE(art->preview_hash.empty());
        EXPECT_EQ(art->sample_count, 0u);
        ASSERT_TRUE(art->has_preview_diagnostic);
        EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
        const auto llm = nlohmann::json::parse(art->llm_diagnostic_json);
        EXPECT_TRUE(llm["envelope"]["nominal_checked"].get<bool>());
        EXPECT_FALSE(llm["envelope"]["all_clear"].get<bool>());
        EXPECT_EQ(llm["envelope"]["failed_corner_index"].get<int>(), ref_rep.base.failed_corner_index);
        EXPECT_TRUE(llm["visual_trace_ref"].is_null());
    }

    worker.Stop();
}

TEST_F(TeachingPreviewWorkerTest, Unit_ExpectedPinMismatchFailsClosedBeforeSweep) {
    const auto& rig = Rig();
    const auto golden = EnsureGoldenPassArtifact();
    ASSERT_NE(golden, nullptr);

    TeachingPreviewRequest req = rig.MakeGoldenRawRequest("op_pin_mismatch");
    req.has_expected_pins = true;
    req.expected_pins = golden->pins;
    req.expected_pins.scene_geometry_hash[0] = (req.expected_pins.scene_geometry_hash[0] == 'a') ? 'b' : 'a';

    TeachingPreviewWorker worker;
    ASSERT_EQ(worker.SubmitPreview(req), TeachingWorkerStatus::ACCEPTED);
    TeachingPreviewArtifactHandle art{};
    ASSERT_EQ(worker.WaitForCompletion("op_pin_mismatch", 10000u, art), TeachingWorkerStatus::OK);
    ASSERT_NE(art, nullptr);
    EXPECT_EQ(art->outcome, TeachingPreviewOutcome::REJECTED);
    EXPECT_EQ(art->failed_stage, "WORLD_VALIDATION");
    EXPECT_EQ(art->diagnostic_code, "WORLD_GEOMETRY_MISMATCH");
    EXPECT_TRUE(art->preview_hash.empty());
    EXPECT_EQ(art->sample_count, 0u);
    EXPECT_TRUE(art->has_preview_diagnostic);
    std::string det;
    EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;
    worker.Stop();
}

TEST_F(TeachingPreviewWorkerTest, Unit_BoundedTraceChunkReassemblyAndTamperRejection) {
    const auto art = EnsureGoldenPassArtifact();
    ASSERT_NE(art, nullptr);
    ASSERT_GT(art->sample_count, 0u);

    std::size_t cursor = 0u, chunk_count = 0u, total_markers_seen = 0u;
    std::vector<std::size_t> seen_indices;
    while (cursor < art->sample_count) {
        TeachingTraceChunk ch{};
        std::string det;
        const auto st = ReadTeachingPreviewTraceChunk(*art, art->preview_hash, cursor, 10000u, 4096u, ch, &det);
        ASSERT_EQ(st, TeachingTraceChunkStatus::OK) << det << " at cursor=" << cursor;
        EXPECT_LE(ch.canonical_json.size(), 4096u);
        EXPECT_LE(ch.canonical_json.size(), kMaxTeachingTraceChunkBytes);
        EXPECT_EQ(ch.start_sample_index, cursor);
        EXPECT_GT(ch.sample_count, 0u);
        EXPECT_EQ(ch.total_samples, art->sample_count);
        EXPECT_TRUE(VerifyTeachingTraceChunkIntegrity(ch, art->preview_hash, art->trajectory_digest_sha256, &det)) << det;

        const auto j = nlohmann::json::parse(ch.canonical_json);
        for (const auto& s : j["samples"]) seen_indices.push_back(s["index"].get<std::size_t>());
        total_markers_seen += j["markers"].size();

        cursor += ch.sample_count;
        ++chunk_count;
        EXPECT_EQ(ch.is_final_chunk, cursor == art->sample_count);
        ASSERT_LE(chunk_count, art->sample_count + 1u);
    }
    ASSERT_EQ(seen_indices.size(), art->sample_count);
    for (std::size_t i = 0u; i < seen_indices.size(); ++i) EXPECT_EQ(seen_indices[i], i);
    EXPECT_EQ(total_markers_seen, art->marker_count);

    TeachingTraceChunk bad{};
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, 0u, 0u, 4096u, bad), TeachingTraceChunkStatus::INVALID_ARGUMENT);
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, 0u, 10u, 0u, bad), TeachingTraceChunkStatus::INVALID_ARGUMENT);
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, 0u, 10u, kMaxTeachingTraceChunkBytes + 1u, bad), TeachingTraceChunkStatus::INVALID_ARGUMENT);
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, "not_a_hash", 0u, 10u, 4096u, bad), TeachingTraceChunkStatus::INVALID_ARGUMENT);
    std::string wrong_ph = art->preview_hash;
    wrong_ph[0] = (wrong_ph[0] == '0') ? '1' : '0';
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, wrong_ph, 0u, 10u, 4096u, bad), TeachingTraceChunkStatus::PREVIEW_HASH_MISMATCH);
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, art->sample_count, 10u, 4096u, bad), TeachingTraceChunkStatus::OUT_OF_RANGE);
    EXPECT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, 0u, 10u, 64u, bad), TeachingTraceChunkStatus::CHUNK_BUDGET_TOO_SMALL);

    TeachingTraceChunk good{};
    ASSERT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, 0u, 2u, 4096u, good), TeachingTraceChunkStatus::OK);
    TeachingTraceChunk t1 = good;
    t1.chunk_sha256[0] = (t1.chunk_sha256[0] == 'a') ? 'b' : 'a';
    EXPECT_FALSE(VerifyTeachingTraceChunkIntegrity(t1, art->preview_hash, art->trajectory_digest_sha256));
    TeachingTraceChunk t2 = good;
    t2.canonical_json.push_back(' ');
    EXPECT_FALSE(VerifyTeachingTraceChunkIntegrity(t2, art->preview_hash, art->trajectory_digest_sha256));
    EXPECT_FALSE(VerifyTeachingTraceChunkIntegrity(good, wrong_ph, art->trajectory_digest_sha256));
    std::string wrong_td = art->trajectory_digest_sha256;
    wrong_td[0] = (wrong_td[0] == '0') ? '1' : '0';
    EXPECT_FALSE(VerifyTeachingTraceChunkIntegrity(good, art->preview_hash, wrong_td));
}

TEST_F(TeachingPreviewWorkerTest, Unit_StrictChunkSaxRejectsForgedRehashedNonCanonicalPayloads) {
    const auto art = EnsureGoldenPassArtifact();
    ASSERT_NE(art, nullptr);
    TeachingTraceChunk base{};
    ASSERT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, 0u, 2u, 4096u, base), TeachingTraceChunkStatus::OK);
    ASSERT_TRUE(VerifyTeachingTraceChunkIntegrity(base, art->preview_hash, art->trajectory_digest_sha256));

    auto expect_rehashed_reject = [&](const std::string& forged_json, const char* label) {
        const auto ch = RehashChunkJson(base, forged_json);
        std::string det;
        EXPECT_FALSE(VerifyTeachingTraceChunkIntegrity(ch, art->preview_hash, art->trajectory_digest_sha256, &det))
            << "Forged rehashed chunk unexpectedly passed: " << label;
    };

    const auto base_j = nlohmann::json::parse(base.canonical_json);
    auto dump_c = [](const nlohmann::json& j) { return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict); };

    // 1. null inside samples[]
    { auto j = base_j; j["samples"][0] = nullptr; expect_rehashed_reject(dump_c(j), "null_in_samples"); }
    // 2. null / bool / arbitrary nested object inside markers[]
    { auto j = base_j; j["markers"] = nlohmann::json::array({nullptr}); expect_rehashed_reject(dump_c(j), "null_in_markers"); }
    { auto j = base_j; j["markers"] = nlohmann::json::array({nlohmann::json{{"a", nlohmann::json::array({1, 2})}}}); expect_rehashed_reject(dump_c(j), "nested_obj_in_markers"); }
    // 3. Extra unknown key in sample object
    { auto j = base_j; j["samples"][0]["zzz_extra"] = 1; expect_rehashed_reject(dump_c(j), "extra_sample_key"); }
    // 4. Missing key in sample object
    { auto j = base_j; j["samples"][0].erase("span_flags"); expect_rehashed_reject(dump_c(j), "missing_sample_key"); }
    // 5. Wrong sample index
    { auto j = base_j; j["samples"][0]["index"] = 999; expect_rehashed_reject(dump_c(j), "wrong_sample_index"); }
    // 6. q_rad array wrong length (10 and 12 instead of 11)
    { auto j = base_j; j["samples"][0]["q_rad"].erase(10); expect_rehashed_reject(dump_c(j), "q_rad_len_10"); }
    { auto j = base_j; j["samples"][0]["q_rad"].push_back(0.0); expect_rehashed_reject(dump_c(j), "q_rad_len_12"); }
    // 7. Non-canonical float representations: 1.000, 0e0, -0.0, integer 0 in q_rad
    {
        auto s = base.canonical_json;
        const auto pos = s.find("\"path_s_mm\":0.0");
        ASSERT_NE(pos, std::string::npos);
        auto s1 = s; s1.replace(pos, 15u, "\"path_s_mm\":0.00"); expect_rehashed_reject(s1, "float_0.00");
        auto s2 = s; s2.replace(pos, 15u, "\"path_s_mm\":0e0"); expect_rehashed_reject(s2, "float_0e0");
        auto s3 = s; s3.replace(pos, 15u, "\"path_s_mm\":-0.0"); expect_rehashed_reject(s3, "float_neg_zero");
        auto s4 = s; s4.replace(pos, 15u, "\"path_s_mm\":0"); expect_rehashed_reject(s4, "int_zero_for_float");
    }
    // 8. Backslash unicode escape bypass (\u006fperation_id)
    {
        auto s = base.canonical_json;
        const auto pos = s.find("\"operation_id\"");
        ASSERT_NE(pos, std::string::npos);
        s.replace(pos, 14u, "\"\\u006fperation_id\"");
        expect_rehashed_reject(s, "unicode_escape_key");
    }
    // 9. UTF-8 BOM prefix & trailing space (rehashed)
    expect_rehashed_reject(std::string("\xEF\xBB\xBF") + base.canonical_json, "utf8_bom_rehashed");
    expect_rehashed_reject(base.canonical_json + " ", "trailing_space_rehashed");
    // 10. Unsorted keys & duplicate keys (rehashed)
    {
        auto s = base.canonical_json;
        const auto pos = s.find("\"is_final_chunk\":false,\"markers\":[]");
        ASSERT_NE(pos, std::string::npos);
        auto su = s; su.replace(pos, 35u, "\"markers\":[],\"is_final_chunk\":false"); expect_rehashed_reject(su, "unsorted_keys");
        auto sd = s; sd.replace(pos, 22u, "\"is_final_chunk\":false,\"is_final_chunk\":false"); expect_rehashed_reject(sd, "duplicate_keys");
    }
    // 11. Marker out-of-range sample_index & invalid kind
    {
        auto j = base_j;
        j["markers"] = nlohmann::json::array({{
            {"block_index", 1}, {"kind", "ARC_START_MARKER"}, {"native_node_id", "s3_000"},
            {"recipe_id", "mig_steel"}, {"sample_index", 99999}, {"semantic_node_id", "s3"}
        }});
        expect_rehashed_reject(dump_c(j), "marker_sample_out_of_range");
        j["markers"][0]["sample_index"] = 0;
        j["markers"][0]["kind"] = "BOGUS_MARKER";
        expect_rehashed_reject(dump_c(j), "marker_invalid_kind");
    }
}

TEST_F(TeachingPreviewWorkerTest, Unit_ArtifactTamperDetectionRejectsEveryMutatedField) {
    const auto golden = EnsureGoldenPassArtifact();
    ASSERT_NE(golden, nullptr);
    ASSERT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*golden));

    auto expect_invalid = [](const TeachingPreviewArtifact& a, const char* label) {
        std::string det;
        EXPECT_FALSE(VerifyTeachingPreviewArtifactIntegrity(a, &det)) << "Mutation should fail: " << label;
        TeachingTraceChunk ch{};
        EXPECT_EQ(ReadTeachingPreviewTraceChunk(a, a.preview_hash.size() == 64u ? a.preview_hash : std::string(64u, 'a'), 0u, 2u, 4096u, ch),
                  (a.outcome == TeachingPreviewOutcome::PASS) ? TeachingTraceChunkStatus::INTEGRITY_MISMATCH : TeachingTraceChunkStatus::ARTIFACT_NOT_PASS)
            << "Chunk read should fail on: " << label;
    };

    { auto m = *golden; m.preview_hash[0] = (m.preview_hash[0] == 'a') ? 'b' : 'a'; expect_invalid(m, "preview_hash"); }
    { auto m = *golden; m.trajectory_digest_sha256[0] = (m.trajectory_digest_sha256[0] == 'a') ? 'b' : 'a'; expect_invalid(m, "trajectory_digest"); }
    { auto m = *golden; m.envelope.corners_checked = 63u; expect_invalid(m, "corners_checked=63"); }
    { auto m = *golden; m.envelope.all_clear = false; expect_invalid(m, "all_clear=false"); }
    { auto m = *golden; m.hardware_isolated = false; expect_invalid(m, "hardware_isolated=false"); }
    { auto m = *golden; m.is_t1_mode = false; expect_invalid(m, "is_t1_mode=false"); }
    { auto m = *golden; m.execution_backend = "REAL_ROBOT"; expect_invalid(m, "execution_backend=REAL_ROBOT"); }
    { auto m = *golden; m.llm_diagnostic_json = m.hmi_diagnostic_json; expect_invalid(m, "llm_leaked_visual_trace_ref"); }
    { auto m = *golden; m.sample_count = 0u; expect_invalid(m, "sample_count=0"); }
    { auto m = *golden; m.trace_store.reset(); expect_invalid(m, "null_trace_store"); }
    { auto m = *golden; m.pins.scene_geometry_hash[0] = (m.pins.scene_geometry_hash[0] == 'a') ? 'b' : 'a'; expect_invalid(m, "pins_scene_hash"); }
    { auto m = *golden; m.artifact_integrity_sha256[63] = (m.artifact_integrity_sha256[63] == '0') ? '1' : '0'; expect_invalid(m, "integrity_seal"); }
}

// ============================================================================
// GROUP 2: PROPERTY TESTS (Determinism across workers/runs, chunk partition invariance, ring-buffer retention)
// ============================================================================

TEST_F(TeachingPreviewWorkerTest, Property_DeterministicIdenticalArtifactsAcrossIndependentWorkersAndInputForms) {
    const auto& rig = Rig();
    const auto art1 = EnsureGoldenPassArtifact();
    ASSERT_NE(art1, nullptr);

    TeachingPreviewWorker worker2;
    TeachingPreviewRequest req2{};
    req2.operation_id = "op_b22_0001";
    req2.context = rig.ctx;
    req2.lowered_program = std::make_shared<LoweredTeachingProgram>(rig.lowered_b22);
    ASSERT_EQ(worker2.SubmitPreview(req2), TeachingWorkerStatus::ACCEPTED);
    TeachingPreviewArtifactHandle art2{};
    ASSERT_EQ(worker2.WaitForCompletion("op_b22_0001", 30000u, art2), TeachingWorkerStatus::OK);
    ASSERT_NE(art2, nullptr);
    ASSERT_EQ(art2->outcome, TeachingPreviewOutcome::PASS);

    EXPECT_EQ(art1->preview_hash, art2->preview_hash);
    EXPECT_EQ(art1->draft_sha256, art2->draft_sha256);
    EXPECT_EQ(art1->trajectory_digest_sha256, art2->trajectory_digest_sha256);
    EXPECT_EQ(art1->artifact_integrity_sha256, art2->artifact_integrity_sha256);
    EXPECT_EQ(art1->hmi_diagnostic_json, art2->hmi_diagnostic_json);
    EXPECT_EQ(art1->llm_diagnostic_json, art2->llm_diagnostic_json);
    EXPECT_EQ(art1->sample_count, art2->sample_count);
    EXPECT_EQ(art1->marker_count, art2->marker_count);

    std::string j1, j2;
    ASSERT_TRUE(SerializeTeachingPreviewArtifactSummaryJson(*art1, j1));
    ASSERT_TRUE(SerializeTeachingPreviewArtifactSummaryJson(*art2, j2));
    EXPECT_EQ(j1, j2);
    worker2.Stop();
}

TEST_F(TeachingPreviewWorkerTest, Property_TraceChunkBudgetInvarianceAndBoundedRetentionEviction) {
    const auto& rig = Rig();
    const auto art = EnsureGoldenPassArtifact();
    ASSERT_NE(art, nullptr);

    const std::array<std::size_t, 4> budgets{1536u, 4096u, 16384u, kMaxTeachingTraceChunkBytes};
    std::string ref_concat;
    for (std::size_t b : budgets) {
        std::size_t idx = 0u;
        std::ostringstream oss;
        while (idx < art->sample_count) {
            TeachingTraceChunk ch{};
            ASSERT_EQ(ReadTeachingPreviewTraceChunk(*art, art->preview_hash, idx, 100000u, b, ch), TeachingTraceChunkStatus::OK);
            EXPECT_LE(ch.canonical_json.size(), b);
            EXPECT_TRUE(VerifyTeachingTraceChunkIntegrity(ch, art->preview_hash, art->trajectory_digest_sha256));
            const auto j = nlohmann::json::parse(ch.canonical_json);
            for (const auto& s : j["samples"]) oss << s.dump() << "\n";
            idx += ch.sample_count;
        }
        if (ref_concat.empty()) ref_concat = oss.str();
        else EXPECT_EQ(oss.str(), ref_concat) << "Mismatch at budget=" << b;
    }

    TeachingPreviewWorker worker;
    const std::size_t total_ops = kMaxRetainedPreviewArtifacts + 6u;
    for (std::size_t i = 0u; i < total_ops; ++i) {
        TeachingPreviewRequest req = rig.MakeGoldenRawRequest("op_ret_" + std::to_string(i));
        req.raw_semantic_flow_json = "{bad";
        ASSERT_EQ(worker.SubmitPreview(req), TeachingWorkerStatus::ACCEPTED);
        TeachingPreviewArtifactHandle h{};
        ASSERT_EQ(worker.WaitForCompletion(req.operation_id, 5000u, h), TeachingWorkerStatus::OK);
        ASSERT_NE(h, nullptr);
        EXPECT_EQ(h->outcome, TeachingPreviewOutcome::REJECTED);
    }
    for (std::size_t i = 0u; i < 6u; ++i) {
        EXPECT_EQ(worker.GetPreviewArtifact("op_ret_" + std::to_string(i)), nullptr);
        EXPECT_EQ(worker.GetJobState("op_ret_" + std::to_string(i)), TeachingWorkerJobState::NOT_FOUND);
    }
    for (std::size_t i = 6u; i < total_ops; ++i) {
        EXPECT_NE(worker.GetPreviewArtifact("op_ret_" + std::to_string(i)), nullptr);
        EXPECT_EQ(worker.GetJobState("op_ret_" + std::to_string(i)), TeachingWorkerJobState::COMPLETED_REJECTED);
    }
    worker.Stop();
}

// ============================================================================
// GROUP 3: FUZZ TEST (15,000 >= 10,000 deterministic adversarial cases, 5 modes incl. rehashed SAX & CancelPreview)
// ============================================================================

TEST_F(TeachingPreviewWorkerTest, Fuzz_15000AdversarialArtifactChunkSaxSubmitAndCancelMutationsFailClosed) {
    const auto golden = EnsureGoldenPassArtifact();
    ASSERT_NE(golden, nullptr);
    TeachingTraceChunk valid_chunk{};
    ASSERT_EQ(ReadTeachingPreviewTraceChunk(*golden, golden->preview_hash, 0u, 2u, 4096u, valid_chunk), TeachingTraceChunkStatus::OK);

    TeachingPreviewWorker worker;
    std::mt19937_64 rng(0xCF07B5AF31234567ULL);
    constexpr int kTotalCases = 15000;
    int rejected_count = 0;

    auto rand_ascii = [&](std::size_t max_len) {
        const std::size_t n = static_cast<std::size_t>(rng() % (max_len + 1u));
        std::string s(n, '\0');
        for (std::size_t i = 0u; i < n; ++i) s[i] = static_cast<char>(rng() & 0xFFu);
        return s;
    };

    for (int i = 0; i < kTotalCases; ++i) {
        const int mode = i % 5;
        if (mode == 0) {
            // Artifact integrity tamper
            TeachingPreviewArtifact m = *golden;
            const uint64_t pick = rng() % 12u;
            switch (pick) {
                case 0u: m.operation_id = rand_ascii(32u); if (m.operation_id == golden->operation_id) m.operation_id += "x"; break;
                case 1u: m.preview_hash[static_cast<std::size_t>(rng() % 64u)] ^= 0x01; break;
                case 2u: m.draft_sha256[static_cast<std::size_t>(rng() % 64u)] ^= 0x02; break;
                case 3u: m.trajectory_digest_sha256[static_cast<std::size_t>(rng() % 64u)] ^= 0x04; break;
                case 4u: m.artifact_integrity_sha256[static_cast<std::size_t>(rng() % 64u)] ^= 0x08; break;
                case 5u: m.envelope.corners_checked = static_cast<uint8_t>(rng() % 64u); break;
                case 6u: m.envelope.min_clearance_mm = (rng() & 1u) ? -1.0 : std::numeric_limits<double>::quiet_NaN(); break;
                case 7u: m.envelope.max_tcp_speed_mm_s = 250.1 + static_cast<double>(rng() % 500u); break;
                case 8u: m.outcome = static_cast<TeachingPreviewOutcome>(1u + (rng() % 6u)); break;
                case 9u: m.llm_diagnostic_json = rand_ascii(128u); break;
                case 10u: m.hmi_diagnostic_json = rand_ascii(128u); break;
                default: m.execution_backend = (rng() & 1u) ? "REAL_ROBOT" : rand_ascii(16u); if (m.execution_backend == "SIM_ONLY") m.execution_backend = "BAD"; break;
            }
            if (!VerifyTeachingPreviewArtifactIntegrity(m)) ++rejected_count;
            else ADD_FAILURE() << "Fuzz artifact mutation unexpectedly passed at i=" << i << " pick=" << pick;
        } else if (mode == 1) {
            // Re-hashed trace chunk JSON tamper: recomputes chunk_sha256 so CheckCompactNoBom + StrictChunkSax are fuzzed directly!
            std::string s = valid_chunk.canonical_json;
            const uint64_t pick = rng() % 6u;
            if (pick == 0u) {
                const std::size_t p = static_cast<std::size_t>(rng() % s.size());
                s[p] = static_cast<char>((s[p] == ' ') ? '!' : ' ');
            } else if (pick == 1u) {
                s = rand_ascii(192u);
                if (s == valid_chunk.canonical_json) s.push_back('x');
            } else if (pick == 2u) {
                const auto p = s.find("\"samples\":[");
                if (p != std::string::npos) s.replace(p, 11u, "\"samples\":[null,");
            } else if (pick == 3u) {
                const auto p = s.find("\"markers\":[]");
                if (p != std::string::npos) s.replace(p, 12u, "\"markers\":[true]");
            } else if (pick == 4u) {
                const auto p = s.find("0.0");
                if (p != std::string::npos) s.replace(p, 3u, (rng() & 1u) ? "-0.0" : "0.00");
            } else {
                s.insert(0u, (rng() & 1u) ? "\xEF\xBB\xBF" : " ");
            }
            const auto forged = RehashChunkJson(valid_chunk, s);
            if (!VerifyTeachingTraceChunkIntegrity(forged, golden->preview_hash, golden->trajectory_digest_sha256)) ++rejected_count;
            else ADD_FAILURE() << "Fuzz rehashed chunk unexpectedly passed at i=" << i << " pick=" << pick;
        } else if (mode == 2) {
            // Adversarial ReadTeachingPreviewTraceChunk arguments
            TeachingTraceChunk out{};
            const uint64_t pick = rng() % 5u;
            TeachingTraceChunkStatus st = TeachingTraceChunkStatus::OK;
            if (pick == 0u) st = ReadTeachingPreviewTraceChunk(*golden, rand_ascii(70u), 0u, 4u, 4096u, out);
            else if (pick == 1u) st = ReadTeachingPreviewTraceChunk(*golden, golden->preview_hash, golden->sample_count + static_cast<std::size_t>(rng() % 100u), 4u, 4096u, out);
            else if (pick == 2u) st = ReadTeachingPreviewTraceChunk(*golden, golden->preview_hash, 0u, 0u, 4096u, out);
            else if (pick == 3u) st = ReadTeachingPreviewTraceChunk(*golden, golden->preview_hash, 0u, 4u, kMaxTeachingTraceChunkBytes + 1u + static_cast<std::size_t>(rng() % 1024u), out);
            else st = ReadTeachingPreviewTraceChunk(*golden, golden->preview_hash, 0u, 4u, static_cast<std::size_t>(rng() % 120u), out);
            if (st != TeachingTraceChunkStatus::OK) ++rejected_count;
            else ADD_FAILURE() << "Fuzz chunk read unexpectedly returned OK at i=" << i << " pick=" << pick;
        } else if (mode == 3) {
            // Adversarial SubmitPreview AND CancelPreview invalid/reserved/injection op_ids
            static const char* const kReserved[] = {"CON", "PRN", "AUX", "NUL", "COM1", "LPT9"};
            const uint64_t pick = rng() % 6u;
            if (pick < 4u) {
                TeachingPreviewRequest req{};
                if (pick == 0u) { req.operation_id = "bad/" + rand_ascii(12u); req.context = Rig().ctx; req.raw_semantic_flow_json = "{}"; }
                else if (pick == 1u) { req.operation_id = "op_fuzz_null_" + std::to_string(i); req.raw_semantic_flow_json = "{}"; }
                else if (pick == 2u) { req.operation_id = "op_fuzz_empty_" + std::to_string(i); req.context = Rig().ctx; }
                else { req.operation_id = kReserved[rng() % 6u]; req.context = Rig().ctx; req.raw_semantic_flow_json = "{}"; }
                if (worker.SubmitPreview(req) == TeachingWorkerStatus::INVALID_REQUEST) ++rejected_count;
                else ADD_FAILURE() << "Fuzz SubmitPreview unexpectedly accepted at i=" << i << " pick=" << pick;
            } else {
                const std::string bad_id = (pick == 4u) ? std::string(kReserved[rng() % 6u]) : ("../" + rand_ascii(16u));
                if (worker.CancelPreview(bad_id) == TeachingWorkerStatus::INVALID_REQUEST) ++rejected_count;
                else ADD_FAILURE() << "Fuzz CancelPreview unexpectedly accepted bad_id at i=" << i;
            }
        } else {
            // Standard chunk metadata/hash mismatch
            TeachingTraceChunk c = valid_chunk;
            const uint64_t pick = rng() % 6u;
            switch (pick) {
                case 0u: c.chunk_sha256[static_cast<std::size_t>(rng() % 64u)] ^= 0x01; break;
                case 1u: c.preview_hash[static_cast<std::size_t>(rng() % 64u)] ^= 0x02; break;
                case 2u: c.trajectory_digest_sha256[static_cast<std::size_t>(rng() % 64u)] ^= 0x04; break;
                case 3u: c.sample_count = (c.sample_count == 1u) ? 2u : (c.sample_count - 1u); break;
                case 4u: c.is_final_chunk = !c.is_final_chunk; break;
                default: c.schema_version = "teaching-trace-chunk/9.9"; break;
            }
            if (!VerifyTeachingTraceChunkIntegrity(c, golden->preview_hash, golden->trajectory_digest_sha256)) ++rejected_count;
            else ADD_FAILURE() << "Fuzz chunk metadata tamper unexpectedly passed at i=" << i << " pick=" << pick;
        }
    }
    EXPECT_EQ(rejected_count, kTotalCases);
    worker.Stop();
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS (All 6 Plan §3.4 metrics, unrelaxed budgets)
// ============================================================================

TEST_F(TeachingPreviewWorkerTest, Timing_AllSixPlanBudgetsMeetStrictThresholds) {
    const auto& rig = Rig();
    using Clock = std::chrono::steady_clock;
    auto percentile = [](std::vector<double>& v, double p) {
        std::sort(v.begin(), v.end());
        const std::size_t idx = std::min(v.size() - 1u, static_cast<std::size_t>(std::ceil(p * static_cast<double>(v.size()))) - 1u);
        return v[idx];
    };

    // 1. full_golden_b22_preview_ms (real disk verified-workcell-b22.json + 64 corners) <= 15000.0 ms
    TeachingPreviewArtifactHandle golden{};
    double full_golden_b22_ms = 0.0;
    {
        TeachingPreviewWorker w;
        const auto t0 = Clock::now();
        ASSERT_EQ(w.SubmitPreview(rig.MakeGoldenRawRequest("op_timing_golden")), TeachingWorkerStatus::ACCEPTED);
        ASSERT_EQ(w.WaitForCompletion("op_timing_golden", 20000u, golden), TeachingWorkerStatus::OK);
        full_golden_b22_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        ASSERT_NE(golden, nullptr);
        ASSERT_EQ(golden->outcome, TeachingPreviewOutcome::PASS);
        w.Stop();
    }

    // 2. submit_busy_fast_reject_us (N=200 while worker is busy) p99 <= 500.0 us
    std::vector<double> t_busy_us;
    t_busy_us.reserve(200u);
    {
        TeachingPreviewWorker w;
        ASSERT_EQ(w.SubmitPreview(rig.MakeGoldenRawRequest("op_timing_busy_bg")), TeachingWorkerStatus::ACCEPTED);
        const auto busy_req = rig.MakeGoldenRawRequest("op_timing_busy_rej");
        for (int i = 0; i < 200; ++i) {
            const auto t0 = Clock::now();
            const auto st = w.SubmitPreview(busy_req);
            const double us = std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
            ASSERT_EQ(st, TeachingWorkerStatus::PREVIEW_BUSY);
            t_busy_us.push_back(us);
        }
        w.CancelPreview("op_timing_busy_bg");
        w.Stop();
    }
    const double p99_busy_us = percentile(t_busy_us, 0.99);

    // 3. verify_artifact_integrity p99 <= 15.0 ms (N=100)
    std::vector<double> t_verify;
    t_verify.reserve(100u);
    for (int i = 0; i < 100; ++i) {
        const auto t0 = Clock::now();
        ASSERT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*golden));
        t_verify.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
    }
    const double p99_verify_ms = percentile(t_verify, 0.99);

    // 4. read_trace_chunk (48 KiB default budget) p99 <= 10.0 ms (N=100)
    std::vector<double> t_chunk_read;
    t_chunk_read.reserve(100u);
    TeachingTraceChunk sample_ch{};
    for (int i = 0; i < 100; ++i) {
        const auto t0 = Clock::now();
        ASSERT_EQ(ReadTeachingPreviewTraceChunk(*golden, golden->preview_hash, 0u, 1000u, kDefaultTeachingTraceChunkBytes, sample_ch),
                  TeachingTraceChunkStatus::OK);
        t_chunk_read.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
    }
    const double p99_chunk_read_ms = percentile(t_chunk_read, 0.99);

    // 5. verify_trace_chunk (strict full-depth SAX + canonical float check) p99 <= 5.0 ms (N=100)
    std::vector<double> t_chunk_verify;
    t_chunk_verify.reserve(100u);
    for (int i = 0; i < 100; ++i) {
        const auto t0 = Clock::now();
        ASSERT_TRUE(VerifyTeachingTraceChunkIntegrity(sample_ch, golden->preview_hash, golden->trajectory_digest_sha256));
        t_chunk_verify.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
    }
    const double p99_chunk_verify_ms = percentile(t_chunk_verify, 0.99);

    // 6. Cooperative CancelPreview latency from cancel call to terminal CANCELLED <= 500.0 ms (< 1000 ms, N=5)
    TeachingPreviewWorker worker;
    std::vector<double> t_cancel;
    t_cancel.reserve(5u);
    for (int i = 0; i < 5; ++i) {
        const std::string op = "op_timing_cancel_" + std::to_string(i);
        ASSERT_EQ(worker.SubmitPreview(rig.MakeGoldenRawRequest(op)), TeachingWorkerStatus::ACCEPTED);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        const auto t0 = Clock::now();
        ASSERT_EQ(worker.CancelPreview(op), TeachingWorkerStatus::CANCELLING);
        TeachingPreviewArtifactHandle h{};
        ASSERT_EQ(worker.WaitForCompletion(op, 5000u, h), TeachingWorkerStatus::OK);
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        ASSERT_NE(h, nullptr);
        EXPECT_EQ(h->outcome, TeachingPreviewOutcome::CANCELLED);
        t_cancel.push_back(ms);
    }
    const double max_cancel_ms = *std::max_element(t_cancel.begin(), t_cancel.end());
    worker.Stop();

    std::cout << "[CF07B_TIMING] full_golden_b22_ms=" << full_golden_b22_ms
              << " submit_busy_p99_us=" << p99_busy_us
              << " verify_artifact_p99_ms=" << p99_verify_ms
              << " chunk_read_p99_ms=" << p99_chunk_read_ms
              << " chunk_verify_p99_ms=" << p99_chunk_verify_ms
              << " cancel_max_ms=" << max_cancel_ms << "\n";

    EXPECT_LE(full_golden_b22_ms, 15000.0);
    EXPECT_LE(p99_busy_us, 500.0);
    EXPECT_LE(p99_verify_ms, 15.0);
    EXPECT_LE(p99_chunk_read_ms, 10.0);
    EXPECT_LE(p99_chunk_verify_ms, 5.0);
    EXPECT_LE(max_cancel_ms, 500.0);
}

}  // namespace
}  // namespace robotcontroller::exec
