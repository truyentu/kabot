// 4-group R3 verification suite for AI-TEACH-01-CF08:
// 16-State TeachingOperationManager & TeachingOperationTransitions (D1-A / D2-A / D3-A).
#include "robotcontroller/exec/TeachingOperationManager.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

namespace robotcontroller::exec {
namespace {

using namespace robotcontroller::planning;

// Compile-time non-copyable/non-movable & noexcept contracts.
static_assert(!std::is_copy_constructible_v<TeachingOperationManager>);
static_assert(!std::is_copy_assignable_v<TeachingOperationManager>);
static_assert(!std::is_move_constructible_v<TeachingOperationManager>);
static_assert(!std::is_move_assignable_v<TeachingOperationManager>);
static_assert(noexcept(ToString(TeachingOperationState::CREATED)));
static_assert(noexcept(ToString(TeachingOperationAction::CREATE)));
static_assert(noexcept(ToString(TeachingOperationStatus::OK)));
static_assert(noexcept(ToString(TeachingOperationResultKind::NONE)));
static_assert(noexcept(IsTerminalTeachingOperationState(TeachingOperationState::COMPLETED)));
static_assert(noexcept(IsActiveTeachingOperationState(TeachingOperationState::CREATED)));
static_assert(noexcept(IsMachineHmiPrincipal(TeachingHmiPrincipalKind::HMI_COBOT)));
static_assert(noexcept(IsValidTeachingOperationTransition(TeachingOperationState::CREATED, TeachingOperationState::VALIDATED)));
static_assert(noexcept(CanPrincipalPerformTeachingAction(TeachingHmiPrincipalKind::HMI_COBOT, TeachingOperationAction::CANCEL, TeachingOperationState::CREATED, true)));

// Independent spec-derived 16x16 FSM oracle (§1.d.4 / §3.6.8 / §4.18 G5-10) — does NOT call SUT!
constexpr bool OracleAllowsTransition(TeachingOperationState from, TeachingOperationState to) noexcept {
    using S = TeachingOperationState;
    const auto fi = static_cast<uint8_t>(from), ti = static_cast<uint8_t>(to);
    if (fi >= 16u || ti >= 16u) { return false; }
    const bool active = (from == S::CREATED || from == S::VALIDATED || from == S::PREVIEWING || from == S::PREVIEW_READY ||
                         from == S::REVIEW_OPEN || from == S::APPROVED_SIM || from == S::REPLAYING || from == S::CANCELLING);
    if (!active) { return false; }
    if (to == S::INVALIDATED || to == S::RECOVERY_REQUIRED || to == S::FAULTED) { return true; }
    switch (from) {
        case S::CREATED: return to == S::VALIDATED || to == S::CANCELLED || to == S::EXPIRED;
        case S::VALIDATED: return to == S::PREVIEWING || to == S::CANCELLED || to == S::EXPIRED;
        case S::PREVIEWING: return to == S::PREVIEW_READY || to == S::VERIFICATION_FAILED || to == S::CANCELLING || to == S::CANCELLED || to == S::EXPIRED;
        case S::PREVIEW_READY: return to == S::REVIEW_OPEN || to == S::CANCELLED || to == S::EXPIRED;
        case S::REVIEW_OPEN: return to == S::APPROVED_SIM || to == S::REJECTED || to == S::CANCELLED || to == S::EXPIRED;
        case S::APPROVED_SIM: return to == S::REPLAYING || to == S::CANCELLED || to == S::EXPIRED;
        case S::REPLAYING: return to == S::COMPLETED || to == S::CANCELLING;
        case S::CANCELLING: return to == S::CANCELLED;
        default: return false;
    }
}

constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kBaseNowNs = 2000000000000ULL;
std::atomic<uint64_t> g_dir_seq{1ULL};
std::atomic<uint64_t> g_req_seq{1ULL};

std::string NextReq(const char* pfx = "req") { return std::string(pfx) + "_" + std::to_string(g_req_seq.fetch_add(1ULL, std::memory_order_relaxed)); }
std::string FixturePath(const char* rel) { return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string(); }

std::filesystem::path MakeScratchDir(std::string_view tag) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "cf08_lifecycle";
    std::error_code ec; std::filesystem::create_directories(base, ec);
    const uint64_t id = g_dir_seq.fetch_add(1ULL, std::memory_order_relaxed);
    const auto now_ns = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto dir = base / (std::string(tag) + "_" + std::to_string(id) + "_" + std::to_string(now_ns));
    std::filesystem::create_directories(dir, ec);
    return dir;
}

bool ReadFileUtf8(const std::string& path, std::string& out) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) { return false; }
    std::ostringstream oss; oss << ifs.rdbuf(); out = oss.str(); return !out.empty();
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
    welding::WeldRecipe r{}; r.recipe_id = id; r.wire_feed_mm_min = 6000.0; r.voltage_v = 20.5; r.current_a = 175.0;
    r.travel_speed_mm_s = 80.0; r.preflow_ns = 50000000ULL; r.ignition_timeout_ns = 100000000ULL;
    r.crater_fill_ns = 40000000ULL; r.crater_wire_feed_mm_min = 3200.0; r.crater_voltage_v = 16.5;
    r.postflow_ns = 60000000ULL; r.arc_loss_timeout_ns = 25000000ULL; r.stale_feedback_ns = 15000000ULL;
    return r;
}

struct MockReplayBackend final : public ITeachingReplayBackend {
    mutable std::mutex mtx;
    std::vector<std::string> started_ops, stopped_ops;
    bool fail_start = false;
    bool sync_complete_ok = false;
    TeachingOperationManager* sync_mgr = nullptr;
    std::string fail_detail = "mock_replay_rejected";
    TeachingOperationStatus StartVerifiedReplay(std::string_view op_id, const TeachingPreviewArtifactHandle& art,
                                                const TeachingApprovalTransaction& tx, std::string* out_detail) noexcept override {
        try {
            TeachingOperationManager* cb_mgr = nullptr;
            bool do_sync = false;
            {
                std::lock_guard<std::mutex> lk(mtx);
                if (fail_start || !art || tx.state != TeachingApprovalState::APPROVED) {
                    if (out_detail != nullptr) { *out_detail = fail_detail; }
                    return TeachingOperationStatus::REPLAY_REJECTED;
                }
                started_ops.emplace_back(op_id);
                do_sync = sync_complete_ok;
                cb_mgr = sync_mgr;
            }
            if (do_sync && cb_mgr != nullptr) {
                (void)cb_mgr->CompleteReplay(op_id, true);
            }
            return TeachingOperationStatus::OK;
        } catch (...) { return TeachingOperationStatus::INTERNAL_ERROR; }
    }
    TeachingOperationStatus RequestStopReplay(std::string_view op_id, std::string* out_detail) noexcept override {
        try {
            std::lock_guard<std::mutex> lk(mtx);
            stopped_ops.emplace_back(op_id);
            if (out_detail != nullptr) { *out_detail = "STOP_REQUESTED"; }
            return TeachingOperationStatus::OK;
        } catch (...) { return TeachingOperationStatus::INTERNAL_ERROR; }
    }
    bool HasStopped(std::string_view op_id) const {
        std::lock_guard<std::mutex> lk(mtx);
        return std::find(stopped_ops.begin(), stopped_ops.end(), op_id) != stopped_ops.end();
    }
};

struct FailStageStorageOps final : public ITeachingJournalStorageOps {
    TeachingJournalStage fail_stage = TeachingJournalStage::NONE;
    TeachingJournalStatus fail_status = TeachingJournalStatus::DISK_FULL;
    TeachingJournalStatus AppendAndSync(TeachingJournalStage st, const std::filesystem::path& p, std::string_view bytes, std::string* out_det) noexcept override {
        if (st == fail_stage) { if (out_det) { *out_det = "injected_disk_full"; } return fail_status; }
        return TeachingTransactionJournal::DefaultOsStorageOps().AppendAndSync(st, p, bytes, out_det);
    }
    TeachingJournalStatus WriteAtomicAndSync(TeachingJournalStage st, const std::filesystem::path& p, std::string_view bytes, std::string* out_det) noexcept override {
        if (st == fail_stage) { if (out_det) { *out_det = "injected_disk_full"; } return fail_status; }
        return TeachingTransactionJournal::DefaultOsStorageOps().WriteAtomicAndSync(st, p, bytes, out_det);
    }
    TeachingJournalStatus ReadRegularFile(const std::filesystem::path& p, std::size_t max_b, std::string& out_b, std::string* out_det) noexcept override {
        return TeachingTransactionJournal::DefaultOsStorageOps().ReadRegularFile(p, max_b, out_b, out_det);
    }
    TeachingJournalStatus MoveToQuarantine(const std::filesystem::path& s, const std::filesystem::path& d, std::string* out_det) noexcept override {
        return TeachingTransactionJournal::DefaultOsStorageOps().MoveToQuarantine(s, d, out_det);
    }
};

struct Cf08Rig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    jobs::ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets{}, assets_fast{};
    std::string raw_world_json{};
    nlohmann::json base_world_j{};
    TeachingWorldHandle world{}, world_rev43{};
    TeachingPreviewContextHandle ctx{}, ctx_fast{}, ctx_rev43{}, ctx_collision{};
    std::string init_error{};

    bool Init() {
        const auto ls = robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg);
        if (!ls.ok) { init_error = ls.message; return false; }
        tool = {"torch_std", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
        tool_snap = {tool.tcp_id, tool.frame_id, tool.tcp_xyz_mm, tool.tcp_rpy_rad};
        q_home = BuildPackageHomeJoints11(pkg);
        if (!ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home)) { init_error = "FK failed"; return false; }
        if (!ReadFileUtf8(FixturePath("teaching/verified-workcell-b22.json"), raw_world_json)) { init_error = "read b22 failed"; return false; }
        base_world_j = nlohmann::json::parse(raw_world_json, nullptr, false);
        if (!base_world_j.is_object()) { init_error = "parse b22 failed"; return false; }
        std::string det;
        TeachingWorldValidationPolicy pol{}; pol.require_sim_phase1 = true; pol.require_fixture = true; pol.require_clamp = true;
        if (BuildVerifiedTeachingWorldSnapshot(raw_world_json, kCapNs, pol, world, &det) != TeachingWorldStatus::OK) { init_error = det; return false; }
        nominal_wp_tf = world->frames[0].transform_parent_to_frame;

        auto j43 = base_world_j;
        j43["revision"] = 43;
        j43["snapshot"]["scene_revision"] = 43;
        if (BuildVerifiedTeachingWorldSnapshot(j43.dump(), kCapNs, pol, world_rev43, &det) != TeachingWorldStatus::OK) { init_error = det; return false; }

        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }
        TeachingApprovedAssetsInput ai{};
        ai.recipes.push_back(MakeValidRecipe("mig_steel"));
        ai.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.poses.push_back({"S1_exit", "wp_b22", {18.0, 0.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {12.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {18.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        if (BuildVerifiedTeachingApprovedAssets(ai, assets, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }

        // Faster T1-compliant approved assets (<= 220 mm/s, short seam strictly inside golden envelope) for repetitive real 64-corner state setup.
        TeachingApprovedAssetsInput ai_fast{};
        auto r_fast = MakeValidRecipe("mig_steel");
        r_fast.travel_speed_mm_s = 220.0; r_fast.preflow_ns = 5000000ULL; r_fast.crater_fill_ns = 5000000ULL; r_fast.postflow_ns = 5000000ULL;
        ai_fast.recipes.push_back(r_fast);
        ai_fast.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 220.0});
        ai_fast.poses.push_back({"S1_exit", "wp_b22", {8.0, 0.0, 2.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 220.0});
        ai_fast.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {6.5, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {8.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        if (BuildVerifiedTeachingApprovedAssets(ai_fast, assets_fast, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }

        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(world, assets, 8u, 25.0, q_home), ctx, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }

        // Derive a verified collision-free joint seed 20ms before S1_entry so ctx_fast runs 100% real 64-corner SH07+CF07+CF07B in ~180ms.
        std::array<double, 11> q_near_entry = q_home;
        {
            LoweredTeachingProgram lo{}; SemanticLoweringOptions lopt{}; lopt.require_sim_phase1 = true;
            if (ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world, *catalog, *assets, lopt, lo, &det) == SemanticResolveStatus::OK) {
                for (const auto& blk : lo.burst_ir.blocks) {
                    if (blk.kind == IrBlockKind::MOTION_BURST && !blk.motion_segments.empty()) {
                        BurstPreflightContext pctx{pkg, tool_snap, q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL,
                            {}, &ctx->zones, nullptr, SceneRequirement::REQUIRED_VERIFIED_WORLD, world,
                            TeachingWorldRuntimeCheck{true, true, true, kCapNs + 1000000ULL, 10000000000ULL, world->revision,
                                world->calibration_revision, world->world_id, world->world_sha256, world->snapshot_sha256,
                                world->scene_geometry_hash, {"part_A", "fixture_B", "clamp_C"}}};
                        BurstPreflightResult pf{};
                        if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) == BurstPreflightStatus::OK && pf.samples.size() > 25u) {
                            std::copy_n(pf.samples[pf.samples.size() - 25u].q_rad, 11u, q_near_entry.begin());
                        }
                        break;
                    }
                }
            }
        }
        auto cin_fast = MakeCtxIn(world, assets_fast, 1u, 100.0, q_near_entry);
        cin_fast.envelope = {1.0, 1.0, 1.0, 0.5, 0.5, 0.5};
        if (BuildVerifiedTeachingPreviewContext(cin_fast, ctx_fast, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(world_rev43, assets_fast, 1u, 100.0, q_near_entry), ctx_rev43, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }

        auto cin_col = MakeCtxIn(world, assets_fast, 1u, 100.0, q_near_entry);
        cin_col.zones.cartesian[0].min_xyz_mm = {-100.0, -100.0, -100.0};
        cin_col.zones.cartesian[0].max_xyz_mm = {100.0, 100.0, 100.0};
        if (BuildVerifiedTeachingPreviewContext(cin_col, ctx_collision, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }
        return true;
    }

    TeachingPreviewContextInput MakeCtxIn(const TeachingWorldHandle& w, const TeachingApprovedAssetsHandle& a,
                                          uint32_t substeps, double max_substep_mm, const std::array<double, 11>& start_q) const {
        TeachingPreviewContextInput in{};
        in.world = w; in.catalog = catalog; in.assets = a; in.package = pkg; in.tool = tool; in.start_q11 = start_q;
        in.nominal_T_base_workpiece = nominal_wp_tf;
        in.collision_policy.floor_z_mm = -250.0; in.collision_policy.safety_margin_mm = 8.0;
        in.collision_policy.workpiece_torch_clearance_mm = 1.5; in.collision_policy.max_scene_age_ns = 10000000000ULL;
        in.collision_policy.substeps_per_segment = substeps; in.collision_policy.max_tcp_substep_mm = max_substep_mm;
        in.zones.cartesian_count = 1u; in.zones.cartesian[0].id = 1u;
        in.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_PERMITTED;
        in.zones.cartesian[0].min_xyz_mm = {-2000.0, -2000.0, -500.0};
        in.zones.cartesian[0].max_xyz_mm = {2000.0, 2000.0, 2500.0};
        in.zones.cartesian[0].check_flange_and_wrist = false;
        in.envelope = {4.0, 4.0, 3.0, 1.5, 1.5, 2.0};
        in.pins.robot_model_id = pkg.kinematics.name; in.pins.tcp_id = tool.tcp_id; in.pins.workpiece_frame_id = "wp_b22";
        in.pins.sensor_calibration_id = "calib_b22_v1"; in.pins.payload_id = "payload_torch_v1";
        in.pins.tcp_revision = 3ULL; in.pins.workpiece_frame_revision = 5ULL; in.pins.sensor_calib_revision = 7ULL;
        in.pins.workspace_zones_revision = 2ULL; in.pins.payload_revision = 4ULL;
        in.pins.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
        in.payload_verified = true; in.now_monotonic_ns = kCapNs + 1000000ULL; in.max_world_age_ns = 10000000000ULL;
        return in;
    }
};

const Cf08Rig& GetRig() {
    static Cf08Rig rig;
    static bool ok = rig.Init();
    EXPECT_TRUE(ok) << rig.init_error;
    return rig;
}

TeachingOperationCaller MakeTeachingCaller(std::string sess = "teach_sess_01", std::string cid = "teach_mcp_01") {
    return {true, TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, std::move(cid), std::move(sess)};
}
TeachingOperationCaller MakeHmiCaller(std::string sess = "hmi_sess_01", std::string cid = "hmi_cobot_01",
                                      TeachingHmiPrincipalKind k = TeachingHmiPrincipalKind::HMI_COBOT) {
    return {true, k, std::move(cid), std::move(sess)};
}

TeachingOperationBeginApprovalRequest MakeBeginReq(std::string op_id, std::string tpl_id, std::string preview_hash,
                                                   uint64_t draft_rev = 1ULL, uint64_t ttl_ns = kDefaultTeachingApprovalTtlNs) {
    TeachingOperationBeginApprovalRequest r{};
    r.operation_id = std::move(op_id); r.request_id = NextReq("req_b"); r.idempotency_key = NextReq("idem_b");
    r.template_id = std::move(tpl_id); r.expected_preview_hash = std::move(preview_hash);
    r.expected_draft_revision = draft_rev; r.requested_ttl_ns = ttl_ns;
    return r;
}

TeachingApprovalLiveSnapshot MakeLiveFromArtifact(const TeachingOperationCaller& hmi, const TeachingPreviewArtifact& art,
                                                  uint64_t now_ns = kBaseNowNs, uint64_t boot_epoch = 10ULL) {
    TeachingApprovalLiveSnapshot s{};
    s.hmi_session_authenticated = true; s.principal_kind = hmi.principal;
    s.authenticated_client_id = hmi.client_id; s.operator_session_id = hmi.session_id;
    s.has_verified_role = true; s.user_role = ipc::AuthRole::EXPERT; s.role_auth_source = ipc::RoleAuthSource::CONFIGURED;
    s.operation_mode = jobs::OperationMode::MANUAL_T1;
    s.strict_mastership_policy = true; s.mastership_active = true; s.mastership_owner_client_id = hmi.client_id;
    s.mastership_epoch = 7ULL; s.mastership_remaining_ttl_ms = 5000ULL; s.daemon_boot_epoch = boot_epoch;
    s.current_world_id = art.world_id; s.current_world_revision = art.world_revision; s.current_pins = art.pins;
    s.payload_verified = true; s.safety_fault_active = false; s.estop_active = false;
    s.active_motion = false; s.live_arc_active = false; s.audit_available = true; s.now_monotonic_ns = now_ns;
    return s;
}

bool WaitForState(const TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const std::string& op_id,
                  TeachingOperationState wanted, TeachingOperationStateView& out_view, uint32_t timeout_ms = 10000u) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (mgr.GetOperationState(caller, op_id, out_view) == TeachingOperationStatus::OK && out_view.execution_state == wanted) { return true; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    (void)mgr.GetOperationState(caller, op_id, out_view);
    return out_view.execution_state == wanted;
}

bool WaitUntilNotState(const TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const std::string& op_id,
                       TeachingOperationState avoid, TeachingOperationStateView& out_view, uint32_t timeout_ms = 10000u) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (mgr.GetOperationState(caller, op_id, out_view) == TeachingOperationStatus::OK && out_view.execution_state != avoid) { return true; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    (void)mgr.GetOperationState(caller, op_id, out_view);
    return out_view.execution_state != avoid;
}

std::string CreateOp(TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const Cf08Rig& rig,
                     const char* flow = nullptr, TeachingOperationStateView* out_v = nullptr) {
    TeachingOperationCreateRequest req{};
    req.request_id = NextReq("req_c"); req.idempotency_key = NextReq("idem_c");
    req.raw_semantic_flow_json = (flow != nullptr) ? flow : GoldenFlowB22Json();
    req.world = rig.world; req.catalog = rig.catalog; req.now_monotonic_ns = kBaseNowNs;
    TeachingOperationStateView v{}; std::string det;
    EXPECT_EQ(mgr.CreateOperation(caller, req, v, &det), TeachingOperationStatus::OK) << det;
    if (out_v != nullptr) { *out_v = v; }
    return v.operation_id;
}

void ValidateOp(TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const Cf08Rig& rig,
                const std::string& op_id, TeachingOperationStateView* out_v = nullptr, TeachingPreviewContextHandle custom_ctx = nullptr) {
    TeachingOperationValidateRequest vreq{op_id, NextReq("req_v"), NextReq("idem_v"), "teach_sim_program", "TEACH_SIM", custom_ctx ? std::move(custom_ctx) : rig.ctx_fast};
    TeachingOperationStateView v{}; std::string det;
    EXPECT_EQ(mgr.ValidateOperation(caller, vreq, v, &det), TeachingOperationStatus::OK) << det;
    if (out_v != nullptr) { *out_v = v; }
}

void PreviewToReady(TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const Cf08Rig& rig,
                    const std::string& op_id, TeachingPreviewContextHandle custom_ctx = nullptr,
                    TeachingOperationStateView* out_v = nullptr) {
    TeachingOperationPreviewRequest preq{};
    preq.operation_id = op_id; preq.request_id = NextReq("req_p"); preq.idempotency_key = NextReq("idem_p");
    preq.context = custom_ctx ? std::move(custom_ctx) : rig.ctx_fast;
    TeachingOperationPreviewAccepted acc{}; std::string det;
    ASSERT_EQ(mgr.PreviewOperation(caller, preq, acc, &det), TeachingOperationStatus::ACCEPTED) << det;
    ASSERT_TRUE(acc.accepted);
    TeachingOperationStateView v{};
    ASSERT_TRUE(WaitUntilNotState(mgr, caller, op_id, TeachingOperationState::PREVIEWING, v, 10000u));
    if (out_v != nullptr) { *out_v = v; }
}

// ============================================================================
// UNIT 1: Full 7-Action C08 Lifecycle E2E with Real CF04+CF06+CF07B+SH09+SH10
// ============================================================================
TEST(TeachingOperationLifecycleR3, Unit1_Full7ActionLifecycleEndToEndWithRealCf04Cf06Cf07bSh09Sh10) {
    const auto& rig = GetRig();
    const auto jdir = MakeScratchDir("unit1_e2e");
    TeachingTransactionJournal journal(jdir);
    TeachingJournalRecoveryReport jrep{};
    ASSERT_EQ(journal.Recover(10ULL, jrep), TeachingJournalStatus::OK);
    TeachingApprovalTransactionManager ap_mgr(&journal);
    TeachingPreviewWorker worker;
    MockReplayBackend replay;
    TeachingOperationManager mgr(&worker, &ap_mgr, &journal, &replay);

    const auto teach = MakeTeachingCaller("sess_u1", "mcp_u1");
    const auto hmi = MakeHmiCaller("hmi_sess_u1", "hmi_cobot_u1");

    // Reject client-supplied operation_id, studio-* prefix spoofing, and deep world/catalog tampering (MAJOR-1)
    {
        TeachingOperationCreateRequest bad{};
        bad.request_id = NextReq(); bad.idempotency_key = NextReq(); bad.raw_semantic_flow_json = GoldenFlowB22Json();
        bad.client_supplied_operation_id = "op_forged_1"; bad.world = rig.world; bad.catalog = rig.catalog;
        TeachingOperationStateView bv{}; std::string det;
        EXPECT_EQ(mgr.CreateOperation(teach, bad, bv, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        EXPECT_EQ(det, "client_supplied_operation_id_forbidden");

        // studio-* client spoofing Machine HMI denied (SH09 parity)
        const TeachingOperationCaller studio_spoof{true, TeachingHmiPrincipalKind::HMI_COBOT, "Studio-Fake1", "s_sp"};
        bad.client_supplied_operation_id.clear();
        EXPECT_EQ(mgr.CreateOperation(studio_spoof, bad, bv, &det), TeachingOperationStatus::AUTHORITY_DENIED);

        // Deep world digest tampering (mutated scene_geometry_hash with intact world_sha256) rejected
        auto bad_world = std::make_shared<TeachingWorldSnapshot>(*rig.world);
        bad_world->scene_geometry_hash = std::string(64u, '0');
        bad.world = bad_world; bad.catalog = rig.catalog;
        EXPECT_EQ(mgr.CreateOperation(teach, bad, bv, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        EXPECT_EQ(det, "invalid_or_unverified_sim_world");

        // Deep skill catalog tampering (mutated preview_required=false with intact catalog_sha256) rejected
        auto bad_cat = std::make_shared<TeachingSkillCatalog>(*rig.catalog);
        ASSERT_FALSE(bad_cat->skills.empty());
        bad_cat->skills[0].preview_required = false;
        bad.world = rig.world; bad.catalog = bad_cat;
        EXPECT_EQ(mgr.CreateOperation(teach, bad, bv, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        EXPECT_EQ(det, "invalid_or_unverified_skill_catalog");
    }

    // Reject invalid draft & dotted program_id at Validate without fabricating preview-diagnostic/1.0
    {
        const std::string bad_op = CreateOp(mgr, teach, rig, R"({"schema_version":"semantic-skill-flow/1.0","nodes":[]})");
        TeachingOperationStateView bv{}; std::string det;
        EXPECT_EQ(mgr.ValidateOperation(teach, {bad_op, NextReq(), NextReq(), "bad.prog", "TEACH_SIM", rig.ctx}, bv, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        TeachingOperationValidateRequest vreq{bad_op, NextReq(), NextReq(), "teach_sim_program", "TEACH_SIM", rig.ctx};
        EXPECT_EQ(mgr.ValidateOperation(teach, vreq, bv, &det), TeachingOperationStatus::VALIDATION_FAILED);
        EXPECT_EQ(bv.execution_state, TeachingOperationState::CREATED);
        EXPECT_TRUE(bv.draft_sha256.empty());
        EXPECT_FALSE(bv.restricted_ir_valid);
        std::string diag;
        EXPECT_EQ(mgr.GetDiagnosticProjection(teach, bad_op, diag, &det), TeachingOperationStatus::NOT_FOUND);
        EXPECT_TRUE(diag.empty());
    }

    // 1. CREATE (full 4-node GoldenFlowB22Json seam-weld flow!)
    TeachingOperationStateView v{};
    const std::string op_id = CreateOp(mgr, teach, rig, GoldenFlowB22Json(), &v);
    EXPECT_FALSE(op_id.empty());
    EXPECT_EQ(v.execution_state, TeachingOperationState::CREATED);
    EXPECT_EQ(v.execution_backend, "SIM_ONLY");
    EXPECT_EQ(v.draft_revision, 1ULL);
    EXPECT_TRUE(v.draft_sha256.empty());
    EXPECT_TRUE(v.preview_hash.empty());
    EXPECT_FALSE(v.terminal);
    EXPECT_FALSE(v.auto_replay_authorized);

    // 2. VALIDATE (real CF04 + CF06 + CF07 on full golden context)
    ValidateOp(mgr, teach, rig, op_id, &v, rig.ctx);
    EXPECT_EQ(v.execution_state, TeachingOperationState::VALIDATED);
    EXPECT_EQ(v.semantic_node_count, 4u);
    EXPECT_EQ(v.seam_group_count, 1u);
    EXPECT_TRUE(v.restricted_ir_valid);
    EXPECT_TRUE(IsValidTeachingSha256Hex64(v.draft_sha256));
    EXPECT_TRUE(v.preview_hash.empty());

    // 3. PREVIEW (real CF07B async worker on full golden 8-substep context)
    PreviewToReady(mgr, teach, rig, op_id, rig.ctx, &v);
    ASSERT_EQ(v.execution_state, TeachingOperationState::PREVIEW_READY);
    EXPECT_EQ(v.result, TeachingOperationResultKind::PASS);
    EXPECT_TRUE(IsValidTeachingSha256Hex64(v.preview_hash));

    // Diagnostic projection separation & GetPreviewArtifact principal parity
    std::string llm_diag, hmi_diag, det;
    ASSERT_EQ(mgr.GetDiagnosticProjection(teach, op_id, llm_diag, &det), TeachingOperationStatus::OK) << det;
    ASSERT_EQ(mgr.GetDiagnosticProjection(hmi, op_id, hmi_diag, &det), TeachingOperationStatus::OK) << det;
    const auto lj = nlohmann::json::parse(llm_diag, nullptr, false);
    ASSERT_TRUE(lj.is_object());
    EXPECT_TRUE(lj.contains("visual_trace_ref") && lj["visual_trace_ref"].is_null());

    TeachingPreviewArtifactHandle art;
    const TeachingOperationCaller unspec_c{true, TeachingHmiPrincipalKind::UNSPECIFIED_OR_UNAUTHENTICATED, "c_u", "s_u"};
    EXPECT_EQ(mgr.GetPreviewArtifact(unspec_c, op_id, art, &det), TeachingOperationStatus::UNAUTHENTICATED_PRINCIPAL);
    EXPECT_EQ(mgr.GetPreviewArtifact(teach, op_id, art, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    EXPECT_EQ(art, nullptr);
    ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_id, art, &det), TeachingOperationStatus::OK) << det;
    ASSERT_NE(art, nullptr);
    EXPECT_GT(art->sample_count, 0u);
    EXPECT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art));

    // 4. APPROVE: BeginApproval negative binding tests (§1.a.5 / §4.9.1) BEFORE valid BEGIN -> wrong challenge -> COMMIT
    const auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
    TeachingApprovalBeginResult bres{};
    TeachingOperationStateView neg_v{};
    EXPECT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_id, "tpl_cf08_b22", "", 1ULL), live, bres, &neg_v, &det), TeachingOperationStatus::INVALID_ARGUMENT);
    EXPECT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_id, "tpl_cf08_b22", v.preview_hash, 0ULL), live, bres, &neg_v, &det), TeachingOperationStatus::INVALID_ARGUMENT);
    EXPECT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_id, "tpl_cf08_b22", std::string(64u, 'f'), 1ULL), live, bres, &neg_v, &det), TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
    EXPECT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_id, "tpl_cf08_b22", v.preview_hash, 2ULL), live, bres, &neg_v, &det), TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
    EXPECT_TRUE(bres.one_time_challenge.empty());
    EXPECT_TRUE(bres.transaction.approval_id.empty());
    ASSERT_EQ(mgr.GetOperationState(hmi, op_id, neg_v), TeachingOperationStatus::OK);
    EXPECT_EQ(neg_v.execution_state, TeachingOperationState::PREVIEW_READY);

    const auto breq = MakeBeginReq(op_id, "tpl_cf08_b22", v.preview_hash, 1ULL);
    ASSERT_EQ(mgr.BeginApproval(hmi, breq, live, bres, &v, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(v.execution_state, TeachingOperationState::REVIEW_OPEN);
    EXPECT_EQ(v.approval_id, bres.transaction.approval_id);
    EXPECT_EQ(bres.one_time_challenge.size(), 64u);

    // GetState must never expose challenge or secret
    TeachingOperationStateView gv{};
    ASSERT_EQ(mgr.GetOperationState(teach, op_id, gv, &det), TeachingOperationStatus::OK);
    EXPECT_EQ(gv.execution_state, TeachingOperationState::REVIEW_OPEN);
    EXPECT_EQ(gv.fault_code.find(bres.one_time_challenge), std::string::npos);

    // Attempt 1 wrong challenge keeps REVIEW_OPEN
    TeachingOperationCommitApprovalRequest bad_c{op_id, NextReq(), NextReq(), bres.transaction.approval_id, v.preview_hash, std::string(64u, '0'), 1ULL, false, false, nullptr};
    TeachingApprovalTransaction bad_tx{};
    EXPECT_EQ(mgr.CommitApproval(hmi, bad_c, live, bad_tx, &v, &det), TeachingOperationStatus::APPROVAL_FAILED);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REVIEW_OPEN);

    // Valid commit -> APPROVED_SIM
    TeachingOperationCommitApprovalRequest creq{op_id, NextReq(), NextReq(), bres.transaction.approval_id, v.preview_hash, bres.one_time_challenge, 1ULL, false, false, nullptr};
    TeachingApprovalTransaction approved{};
    ASSERT_EQ(mgr.CommitApproval(hmi, creq, live, approved, &v, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(v.execution_state, TeachingOperationState::APPROVED_SIM);
    EXPECT_FALSE(v.audit_receipt_id.empty());
    EXPECT_EQ(v.audit_receipt_id, approved.audit_receipt_id);

    // 5. START_SIMULATION (no hardware/runner/weld; invokes ITeachingReplayBackend hook)
    TeachingOperationStartRequest sreq{op_id, NextReq(), NextReq(), approved.approval_id, v.preview_hash};
    ASSERT_EQ(mgr.StartSimulation(hmi, sreq, live, v, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(v.execution_state, TeachingOperationState::REPLAYING);
    ASSERT_EQ(replay.started_ops.size(), 1u);
    EXPECT_EQ(replay.started_ops[0], op_id);

    // 6. COMPLETE_REPLAY -> COMPLETED (terminal)
    ASSERT_EQ(mgr.CompleteReplay(op_id, true, {}, &det), TeachingOperationStatus::OK) << det;
    ASSERT_EQ(mgr.GetOperationState(hmi, op_id, v, &det), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::COMPLETED);
    EXPECT_TRUE(v.terminal);
    EXPECT_EQ(v.result, TeachingOperationResultKind::PASS);

    // 7. Cancel on terminal COMPLETED rejected with INVALID_OPERATION_STATE
    TeachingOperationCancelResult cres{};
    EXPECT_EQ(mgr.CancelOperation(hmi, {op_id, NextReq(), NextReq(), "LATE_CANCEL", kBaseNowNs + 1000ULL}, cres, &det),
              TeachingOperationStatus::INVALID_OPERATION_STATE);

    // 8. Synchronous fast-completing ITeachingReplayBackend (MAJOR-3c/4): returns OK + COMPLETED, 0 spurious RequestStopReplay
    {
        MockReplayBackend fast_rb; fast_rb.sync_complete_ok = true;
        TeachingOperationManager fast_mgr(&worker, &ap_mgr, &journal, &fast_rb);
        fast_rb.sync_mgr = &fast_mgr;
        const std::string fop = CreateOp(fast_mgr, teach, rig);
        ValidateOp(fast_mgr, teach, rig, fop);
        PreviewToReady(fast_mgr, teach, rig, fop, rig.ctx_fast, &v);
        ASSERT_EQ(fast_mgr.GetPreviewArtifact(hmi, fop, art), TeachingOperationStatus::OK);
        const auto flive = MakeLiveFromArtifact(hmi, *art, kBaseNowNs + 2000ULL, 10ULL);
        TeachingApprovalBeginResult fbr{}; TeachingApprovalTransaction ftx{};
        ASSERT_EQ(fast_mgr.BeginApproval(hmi, MakeBeginReq(fop, "tpl_fast", v.preview_hash), flive, fbr, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(fast_mgr.CommitApproval(hmi, {fop, NextReq(), NextReq(), fbr.transaction.approval_id, v.preview_hash, fbr.one_time_challenge, 1ULL}, flive, ftx, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(fast_mgr.StartSimulation(hmi, {fop, NextReq(), NextReq(), ftx.approval_id, v.preview_hash}, flive, v, &det), TeachingOperationStatus::OK) << det;
        EXPECT_EQ(v.execution_state, TeachingOperationState::COMPLETED);
        EXPECT_TRUE(v.terminal);
        EXPECT_TRUE(fast_rb.stopped_ops.empty());
    }
}

// ============================================================================
// UNIT 2: Principal Separation, Session Ownership, Illegal Transitions & Drift
// ============================================================================
TEST(TeachingOperationLifecycleR3, Unit2_PrincipalSeparationSessionOwnershipIllegalMatrixAndDrift) {
    const auto& rig = GetRig();
    // 2A. Exhaustive 16-state partition & 256/256 exact parity against independent OracleAllowsTransition
    std::size_t term_cnt = 0u, act_cnt = 0u, rec_cnt = 0u;
    for (uint8_t i = 0u; i < 16u; ++i) {
        const auto s = static_cast<TeachingOperationState>(i);
        const bool t = IsTerminalTeachingOperationState(s);
        const bool a = IsActiveTeachingOperationState(s);
        EXPECT_FALSE(t && a);
        if (t) { ++term_cnt; }
        else if (a) { ++act_cnt; }
        else { EXPECT_EQ(s, TeachingOperationState::RECOVERY_REQUIRED); ++rec_cnt; }
        for (uint8_t j = 0u; j < 16u; ++j) {
            const auto d = static_cast<TeachingOperationState>(j);
            EXPECT_EQ(IsValidTeachingOperationTransition(s, d), OracleAllowsTransition(s, d)) << int(i) << "->" << int(j);
        }
    }
    EXPECT_EQ(term_cnt, 7u); EXPECT_EQ(act_cnt, 8u); EXPECT_EQ(rec_cnt, 1u);
    for (auto ps : {TeachingOperationState::CREATED, TeachingOperationState::VALIDATED,
                    TeachingOperationState::PREVIEWING, TeachingOperationState::PREVIEW_READY}) {
        EXPECT_FALSE(IsValidTeachingOperationTransition(ps, TeachingOperationState::APPROVED_SIM));
        EXPECT_FALSE(IsValidTeachingOperationTransition(ps, TeachingOperationState::REPLAYING));
        EXPECT_FALSE(IsValidTeachingOperationTransition(ps, TeachingOperationState::COMPLETED));
    }
    for (uint8_t i = 0u; i < 16u; ++i) {
        const auto s = static_cast<TeachingOperationState>(i);
        for (auto act : {TeachingOperationAction::BEGIN_APPROVAL, TeachingOperationAction::COMMIT_APPROVAL,
                         TeachingOperationAction::REJECT_APPROVAL, TeachingOperationAction::START_SIMULATION,
                         TeachingOperationAction::CANCEL}) {
            EXPECT_FALSE(CanPrincipalPerformTeachingAction(TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, act, s, true));
        }
        EXPECT_FALSE(CanPrincipalPerformTeachingAction(TeachingHmiPrincipalKind::STUDIO_READONLY, TeachingOperationAction::CREATE, s, true));
        EXPECT_FALSE(CanPrincipalPerformTeachingAction(TeachingHmiPrincipalKind::DIAGNOSTIC_READONLY, TeachingOperationAction::GET_STATE, s, true));
    }

    TeachingApprovalTransactionManager ap_mgr;
    TeachingPreviewWorker worker;
    MockReplayBackend replay;
    TeachingOperationManager mgr(&worker, &ap_mgr, nullptr, &replay);

    const auto teach_a = MakeTeachingCaller("sess_A", "mcp_A");
    const auto teach_b = MakeTeachingCaller("sess_B", "mcp_B");
    const auto hmi = MakeHmiCaller("hmi_s2", "hmi_kuka_2", TeachingHmiPrincipalKind::HMI_KUKA);
    const auto hmi_other = MakeHmiCaller("hmi_s_other", "hmi_cobot_other", TeachingHmiPrincipalKind::HMI_COBOT);
    const TeachingOperationCaller unauth{false, TeachingHmiPrincipalKind::HMI_COBOT, "hmi_1", "s1"};
    const TeachingOperationCaller studio{true, TeachingHmiPrincipalKind::STUDIO_READONLY, "studio_1", "s_st"};

    const std::string op_id = CreateOp(mgr, teach_a, rig);
    TeachingOperationStateView v{}; std::string det;
    EXPECT_EQ(mgr.GetOperationState(unauth, op_id, v, &det), TeachingOperationStatus::UNAUTHENTICATED_PRINCIPAL);
    EXPECT_EQ(mgr.GetOperationState(studio, op_id, v, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    EXPECT_EQ(mgr.GetOperationState(teach_b, op_id, v, &det), TeachingOperationStatus::OPERATION_NOT_ACCESSIBLE);
    EXPECT_EQ(mgr.ValidateOperation(teach_b, {op_id, NextReq(), NextReq(), "p", "m", rig.ctx_fast}, v, &det), TeachingOperationStatus::OPERATION_NOT_ACCESSIBLE);

    // Anti-oracle: teaching principal calling forbidden actions on nonexistent op gets AUTHORITY_DENIED
    TeachingApprovalLiveSnapshot dummy_live{};
    TeachingApprovalBeginResult bres{}; TeachingApprovalTransaction tx{}; TeachingOperationCancelResult cres{};
    EXPECT_EQ(mgr.BeginApproval(teach_a, MakeBeginReq("op_nonexistent", "t", std::string(64u, 'a')), dummy_live, bres, nullptr, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    EXPECT_EQ(mgr.CommitApproval(teach_a, {"op_nonexistent", NextReq(), NextReq(), "ap_1", std::string(64u, 'a'), std::string(64u, 'b'), 1ULL}, dummy_live, tx, nullptr, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    EXPECT_EQ(mgr.RejectApproval(teach_a, {"op_nonexistent", NextReq(), NextReq(), "ap_1", "OP_REJ"}, dummy_live, tx, nullptr, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    EXPECT_EQ(mgr.StartSimulation(teach_a, {"op_nonexistent", NextReq(), NextReq(), "ap_1", std::string(64u, 'a')}, dummy_live, v, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    EXPECT_EQ(mgr.CancelOperation(teach_a, {"op_nonexistent", NextReq(), NextReq(), "C"}, cres, &det), TeachingOperationStatus::AUTHORITY_DENIED);

    // Illegal skip & World drift at Validate -> INVALIDATED
    TeachingOperationPreviewAccepted acc{};
    TeachingOperationPreviewRequest skip_p{}; skip_p.operation_id = op_id; skip_p.request_id = NextReq(); skip_p.idempotency_key = NextReq(); skip_p.context = rig.ctx_fast;
    EXPECT_EQ(mgr.PreviewOperation(teach_a, skip_p, acc, &det), TeachingOperationStatus::INVALID_OPERATION_STATE);
    const std::string op_drift = CreateOp(mgr, teach_a, rig);
    EXPECT_EQ(mgr.ValidateOperation(teach_a, {op_drift, NextReq(), NextReq(), "p", "m", rig.ctx_rev43}, v, &det), TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);

    // Run independent StartSimulation isolation / OOB / healthy-journal NOT_FOUND / ReplayRejected in parallel worker thread to keep CTest well under TIMEOUT 60
    std::atomic<bool> u2_par_done{false};
    std::thread u2_par([&]() {
        TeachingApprovalTransactionManager ap_p; TeachingPreviewWorker w_p; MockReplayBackend rb_p;
        TeachingOperationManager mp(&w_p, &ap_p, nullptr, &rb_p);
        TeachingOperationStateView vp{}; TeachingPreviewArtifactHandle artp;
        TeachingApprovalBeginResult bresp{}; TeachingApprovalTransaction txp{}; std::string detp;
        const uint64_t t2 = kBaseNowNs + kMinTeachingApprovalTtlNs + 500ULL;

        const std::string op_iso = CreateOp(mp, teach_a, rig); ValidateOp(mp, teach_a, rig, op_iso);
        PreviewToReady(mp, teach_a, rig, op_iso, rig.ctx_fast, &vp);
        ASSERT_EQ(mp.GetPreviewArtifact(hmi, op_iso, artp), TeachingOperationStatus::OK);
        auto lp = MakeLiveFromArtifact(hmi, *artp, t2, 10ULL);
        ASSERT_EQ(mp.BeginApproval(hmi, MakeBeginReq(op_iso, "tpl_iso", vp.preview_hash), lp, bresp, &vp), TeachingOperationStatus::OK);
        ASSERT_EQ(mp.CommitApproval(hmi, {op_iso, NextReq(), NextReq(), bresp.transaction.approval_id, vp.preview_hash, bresp.one_time_challenge, 1ULL}, lp, txp, &vp), TeachingOperationStatus::OK);
        ASSERT_EQ(vp.execution_state, TeachingOperationState::APPROVED_SIM);
        const std::string iso_hash = vp.preview_hash;

        auto other_live = lp;
        other_live.principal_kind = hmi_other.principal; other_live.authenticated_client_id = hmi_other.client_id; other_live.operator_session_id = hmi_other.session_id;
        EXPECT_EQ(mp.StartSimulation(hmi_other, {op_iso, NextReq(), NextReq(), txp.approval_id, iso_hash}, other_live, vp, &detp), TeachingOperationStatus::AUTHORITY_DENIED);
        EXPECT_EQ(vp.execution_state, TeachingOperationState::APPROVED_SIM);
        TeachingApprovalTransaction still_ok{};
        ASSERT_EQ(ap_p.GetTransaction(txp.approval_id, still_ok), TeachingApprovalStatus::OK);
        EXPECT_EQ(still_ok.state, TeachingApprovalState::APPROVED);

        auto busy_live = lp; busy_live.active_motion = true;
        EXPECT_EQ(mp.StartSimulation(hmi, {op_iso, NextReq(), NextReq(), txp.approval_id, iso_hash}, busy_live, vp, &detp), TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_EQ(vp.execution_state, TeachingOperationState::APPROVED_SIM);

        auto payload_live = lp; payload_live.payload_verified = false;
        EXPECT_EQ(mp.StartSimulation(hmi, {op_iso, NextReq(), NextReq(), txp.approval_id, iso_hash}, payload_live, vp, &detp), TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_EQ(vp.execution_state, TeachingOperationState::APPROVED_SIM);

        ASSERT_EQ(mp.StartSimulation(hmi, {op_iso, NextReq(), NextReq(), txp.approval_id, iso_hash}, lp, vp, &detp), TeachingOperationStatus::OK) << detp;
        EXPECT_EQ(vp.execution_state, TeachingOperationState::REPLAYING);
        ASSERT_EQ(mp.CompleteReplay(op_iso, true), TeachingOperationStatus::OK);

        const std::string op_oob = CreateOp(mp, teach_a, rig); ValidateOp(mp, teach_a, rig, op_oob);
        PreviewToReady(mp, teach_a, rig, op_oob, rig.ctx_fast, &vp);
        ASSERT_EQ(mp.GetPreviewArtifact(hmi, op_oob, artp), TeachingOperationStatus::OK);
        lp = MakeLiveFromArtifact(hmi, *artp, t2 + 100ULL, 10ULL);
        ASSERT_EQ(mp.BeginApproval(hmi, MakeBeginReq(op_oob, "tpl_oob", vp.preview_hash), lp, bresp, &vp), TeachingOperationStatus::OK);
        ASSERT_EQ(mp.CommitApproval(hmi, {op_oob, NextReq(), NextReq(), bresp.transaction.approval_id, vp.preview_hash, bresp.one_time_challenge, 1ULL}, lp, txp, &vp), TeachingOperationStatus::OK);
        (void)ap_p.InvalidateAllActive(TeachingInvalidationReason::LEASE_TAKEOVER, t2 + 500ULL, true);
        EXPECT_EQ(mp.StartSimulation(hmi, {op_oob, NextReq(), NextReq(), txp.approval_id, vp.preview_hash}, lp, vp, &detp), TeachingOperationStatus::INVALID_OPERATION_STATE);
        EXPECT_EQ(vp.execution_state, TeachingOperationState::INVALIDATED);

        {
            const auto jdir = MakeScratchDir("u2_healthy_notfound");
            TeachingTransactionJournal j_empty(jdir); TeachingJournalRecoveryReport jr{};
            ASSERT_EQ(j_empty.Recover(10ULL, jr), TeachingJournalStatus::OK);
            TeachingOperationManager mgr_j(&w_p, &ap_p, &j_empty, &rb_p);
            const std::string op_nf = CreateOp(mgr_j, teach_a, rig); ValidateOp(mgr_j, teach_a, rig, op_nf);
            PreviewToReady(mgr_j, teach_a, rig, op_nf, rig.ctx_fast, &vp);
            ASSERT_EQ(mgr_j.GetPreviewArtifact(hmi, op_nf, artp), TeachingOperationStatus::OK);
            lp = MakeLiveFromArtifact(hmi, *artp, t2 + 700ULL, 10ULL);
            ASSERT_EQ(mgr_j.BeginApproval(hmi, MakeBeginReq(op_nf, "tpl_nf", vp.preview_hash), lp, bresp, &vp), TeachingOperationStatus::OK);
            ASSERT_EQ(mgr_j.CommitApproval(hmi, {op_nf, NextReq(), NextReq(), bresp.transaction.approval_id, vp.preview_hash, bresp.one_time_challenge, 1ULL}, lp, txp, &vp), TeachingOperationStatus::OK);
            EXPECT_EQ(mgr_j.StartSimulation(hmi, {op_nf, NextReq(), NextReq(), txp.approval_id, vp.preview_hash}, lp, vp, &detp), TeachingOperationStatus::INVALID_OPERATION_STATE);
            EXPECT_EQ(vp.execution_state, TeachingOperationState::INVALIDATED);
            EXPECT_FALSE(mgr_j.IsRecoveryRequired());
        }

        const std::string op_rf = CreateOp(mp, teach_a, rig); ValidateOp(mp, teach_a, rig, op_rf);
        PreviewToReady(mp, teach_a, rig, op_rf, rig.ctx_fast, &vp);
        ASSERT_EQ(mp.GetPreviewArtifact(hmi, op_rf, artp), TeachingOperationStatus::OK);
        lp = MakeLiveFromArtifact(hmi, *artp, t2 + 1000ULL, 10ULL);
        ASSERT_EQ(mp.BeginApproval(hmi, MakeBeginReq(op_rf, "tpl_rf", vp.preview_hash), lp, bresp, &vp), TeachingOperationStatus::OK);
        ASSERT_EQ(mp.CommitApproval(hmi, {op_rf, NextReq(), NextReq(), bresp.transaction.approval_id, vp.preview_hash, bresp.one_time_challenge, 1ULL}, lp, txp, &vp), TeachingOperationStatus::OK);
        rb_p.fail_start = true;
        EXPECT_EQ(mp.StartSimulation(hmi, {op_rf, NextReq(), NextReq(), txp.approval_id, vp.preview_hash}, lp, vp, &detp), TeachingOperationStatus::REPLAY_REJECTED);
        EXPECT_EQ(vp.execution_state, TeachingOperationState::FAULTED);
        EXPECT_TRUE(vp.terminal);
        u2_par_done.store(true, std::memory_order_release);
    });

    // Preview VERIFICATION_FAILED path (tight collision/zone context)
    const std::string op_fail = CreateOp(mgr, teach_a, rig);
    ValidateOp(mgr, teach_a, rig, op_fail);
    PreviewToReady(mgr, teach_a, rig, op_fail, rig.ctx_collision, &v);
    EXPECT_EQ(v.execution_state, TeachingOperationState::VERIFICATION_FAILED);
    EXPECT_TRUE(v.terminal);
    EXPECT_TRUE(v.preview_hash.empty());

    // Begin -> RejectApproval -> REJECTED + stale read rejection
    ValidateOp(mgr, teach_a, rig, op_id);
    PreviewToReady(mgr, teach_a, rig, op_id, rig.ctx_fast, &v);
    ASSERT_EQ(v.execution_state, TeachingOperationState::PREVIEW_READY);
    TeachingPreviewArtifactHandle art;
    ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_id, art), TeachingOperationStatus::OK);
    auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
    const std::string op_ph = v.preview_hash;
    EXPECT_EQ(mgr.BeginApproval(hmi_other, MakeBeginReq(op_id, "tpl", op_ph), live, bres, &v, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_id, "tpl", op_ph), live, bres, &v, &det), TeachingOperationStatus::OK);
    ASSERT_EQ(mgr.RejectApproval(hmi, {op_id, NextReq(), NextReq(), bres.transaction.approval_id, "OPERATOR_DECLINED"}, live, tx, &v, &det), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REJECTED);
    EXPECT_TRUE(v.terminal);
    EXPECT_TRUE(v.preview_hash.empty());
    std::string stale_diag; TeachingPreviewArtifactHandle stale_art;
    EXPECT_EQ(mgr.GetPreviewArtifact(hmi, op_id, stale_art), TeachingOperationStatus::INVALID_OPERATION_STATE);
    EXPECT_EQ(mgr.GetDiagnosticProjection(hmi, op_id, stale_diag), TeachingOperationStatus::INVALID_OPERATION_STATE);

    // RejectApproval desync fix (Spec MAJOR-2 / Code MAJOR-5a): mode change invalidates SH09 AND syncs CF08 REVIEW_OPEN -> INVALIDATED
    const std::string op_rdesync = CreateOp(mgr, teach_a, rig);
    ValidateOp(mgr, teach_a, rig, op_rdesync);
    PreviewToReady(mgr, teach_a, rig, op_rdesync, rig.ctx_fast, &v);
    ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_rdesync, art), TeachingOperationStatus::OK);
    live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs + 50ULL, 10ULL);
    ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_rdesync, "tpl_rd", v.preview_hash), live, bres, &v), TeachingOperationStatus::OK);
    auto auto_live = live; auto_live.operation_mode = jobs::OperationMode::AUTO;
    EXPECT_EQ(mgr.RejectApproval(hmi, {op_rdesync, NextReq(), NextReq(), bres.transaction.approval_id, "DECLINE"}, auto_live, tx, &v, &det), TeachingOperationStatus::AUTHORITY_DENIED);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
    EXPECT_TRUE(v.preview_hash.empty());
    EXPECT_EQ(mgr.GetPreviewArtifact(hmi, op_rdesync, stale_art), TeachingOperationStatus::INVALID_OPERATION_STATE);

    // Begin -> ExpireStale -> EXPIRED
    const std::string op_exp = CreateOp(mgr, teach_a, rig);
    ValidateOp(mgr, teach_a, rig, op_exp);
    PreviewToReady(mgr, teach_a, rig, op_exp, rig.ctx_fast, &v);
    ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_exp, art), TeachingOperationStatus::OK);
    live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs + 100ULL, 10ULL);
    ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_exp, "tpl_exp", v.preview_hash, 1ULL, kMinTeachingApprovalTtlNs), live, bres, &v, &det), TeachingOperationStatus::OK);
    EXPECT_EQ(mgr.ExpireStale(kBaseNowNs + 100ULL + kMinTeachingApprovalTtlNs + 1ULL), 1u);
    ASSERT_EQ(mgr.GetOperationState(hmi, op_exp, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::EXPIRED);
    EXPECT_TRUE(v.preview_hash.empty());

    u2_par.join();
    EXPECT_TRUE(u2_par_done.load(std::memory_order_acquire));
}

// ============================================================================
// UNIT 3: Cancel Acknowledgment, Async Races, PREVIEW_BUSY, MT Stress & Dtor
// ============================================================================
TEST(TeachingOperationLifecycleR3, Unit3_CancelAcknowledgmentAsyncRacePreviewBusyAndDestructorSafety) {
    const auto& rig = GetRig();
    TeachingApprovalTransactionManager ap_mgr;
    TeachingPreviewWorker worker;
    MockReplayBackend replay;
    TeachingOperationManager mgr(&worker, &ap_mgr, nullptr, &replay);
    const auto teach = MakeTeachingCaller("sess_u3", "mcp_u3");
    const auto hmi = MakeHmiCaller("hmi_u3", "hmi_cobot_u3");

    // Synchronous cancel on ALL 5 non-async states (runs in parallel with async/MT block on independent manager)
    std::atomic<bool> u3_sync_done{false};
    std::thread u3_sync([&]() {
        TeachingApprovalTransactionManager ap_s; TeachingPreviewWorker w_s; MockReplayBackend rb_s;
        TeachingOperationManager ms(&w_s, &ap_s, nullptr, &rb_s);
        TeachingOperationCancelResult cr{}; TeachingOperationStateView v{};
        TeachingPreviewArtifactHandle art; TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};
        const std::string op1 = CreateOp(ms, teach, rig);
        EXPECT_EQ(ms.CancelOperation(hmi, {op1, NextReq(), NextReq(), "OP_STOP_1", kBaseNowNs}, cr), TeachingOperationStatus::OK);
        EXPECT_EQ(cr.execution_state, TeachingOperationState::CANCELLED); EXPECT_TRUE(cr.cancel_acknowledged); EXPECT_TRUE(cr.terminal);

        const std::string op2 = CreateOp(ms, teach, rig); ValidateOp(ms, teach, rig, op2);
        EXPECT_EQ(ms.CancelOperation(hmi, {op2, NextReq(), NextReq(), "OP_STOP_2", kBaseNowNs}, cr), TeachingOperationStatus::OK);
        EXPECT_EQ(cr.execution_state, TeachingOperationState::CANCELLED); EXPECT_TRUE(cr.terminal);

        const std::string op3 = CreateOp(ms, teach, rig); ValidateOp(ms, teach, rig, op3); PreviewToReady(ms, teach, rig, op3, rig.ctx_fast, &v);
        EXPECT_EQ(ms.CancelOperation(hmi, {op3, NextReq(), NextReq(), "OP_STOP_3", kBaseNowNs}, cr), TeachingOperationStatus::OK);
        EXPECT_EQ(cr.execution_state, TeachingOperationState::CANCELLED); EXPECT_TRUE(cr.terminal);
        ASSERT_EQ(ms.GetOperationState(hmi, op3, v), TeachingOperationStatus::OK); EXPECT_TRUE(v.preview_hash.empty());
        EXPECT_EQ(ms.GetPreviewArtifact(hmi, op3, art), TeachingOperationStatus::INVALID_OPERATION_STATE);

        const std::string op4 = CreateOp(ms, teach, rig); ValidateOp(ms, teach, rig, op4); PreviewToReady(ms, teach, rig, op4, rig.ctx_fast, &v);
        ASSERT_EQ(ms.GetPreviewArtifact(hmi, op4, art), TeachingOperationStatus::OK);
        auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
        ASSERT_EQ(ms.BeginApproval(hmi, MakeBeginReq(op4, "tpl_c4", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        EXPECT_EQ(ms.CancelOperation(hmi, {op4, NextReq(), NextReq(), "OP_STOP_4", kBaseNowNs + 10ULL}, cr), TeachingOperationStatus::OK);
        EXPECT_EQ(cr.execution_state, TeachingOperationState::CANCELLED);
        ASSERT_EQ(ap_s.GetTransaction(br.transaction.approval_id, tx), TeachingApprovalStatus::OK);
        EXPECT_EQ(tx.state, TeachingApprovalState::INVALIDATED);

        const std::string op5 = CreateOp(ms, teach, rig); ValidateOp(ms, teach, rig, op5); PreviewToReady(ms, teach, rig, op5, rig.ctx_fast, &v);
        ASSERT_EQ(ms.GetPreviewArtifact(hmi, op5, art), TeachingOperationStatus::OK);
        live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs + 20ULL, 10ULL);
        ASSERT_EQ(ms.BeginApproval(hmi, MakeBeginReq(op5, "tpl_c5", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(ms.CommitApproval(hmi, {op5, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &v), TeachingOperationStatus::OK);
        EXPECT_EQ(ms.CancelOperation(hmi, {op5, NextReq(), NextReq(), "OP_STOP_5", kBaseNowNs + 30ULL}, cr), TeachingOperationStatus::OK);
        EXPECT_EQ(cr.execution_state, TeachingOperationState::CANCELLED);
        ASSERT_EQ(ap_s.GetTransaction(tx.approval_id, tx), TeachingApprovalStatus::OK);
        EXPECT_EQ(tx.state, TeachingApprovalState::INVALIDATED);
        u3_sync_done.store(true, std::memory_order_release);
    });

    // Async Cancel while PREVIEWING (full golden 4-node 8-substep) + PREVIEW_BUSY + CompleteReplay cannot close preview CANCELLING (Code MAJOR-3b)
    {
        const std::string op_run = CreateOp(mgr, teach, rig, GoldenFlowB22Json());
        const std::string op_busy = CreateOp(mgr, teach, rig, GoldenFlowB22Json());
        ValidateOp(mgr, teach, rig, op_run, nullptr, rig.ctx);
        ValidateOp(mgr, teach, rig, op_busy, nullptr, rig.ctx);

        TeachingOperationPreviewRequest pr{}; pr.operation_id = op_run; pr.request_id = NextReq(); pr.idempotency_key = NextReq(); pr.context = rig.ctx;
        TeachingOperationPreviewAccepted acc{};
        ASSERT_EQ(mgr.PreviewOperation(teach, pr, acc), TeachingOperationStatus::ACCEPTED);

        TeachingOperationPreviewRequest pr2{}; pr2.operation_id = op_busy; pr2.request_id = NextReq(); pr2.idempotency_key = NextReq(); pr2.context = rig.ctx;
        TeachingOperationPreviewAccepted acc2{};
        EXPECT_EQ(mgr.PreviewOperation(teach, pr2, acc2), TeachingOperationStatus::PREVIEW_BUSY);
        TeachingOperationStateView vb{};
        ASSERT_EQ(mgr.GetOperationState(teach, op_busy, vb), TeachingOperationStatus::OK);
        EXPECT_EQ(vb.execution_state, TeachingOperationState::VALIDATED);

        TeachingOperationCancelResult cr{};
        const auto cst = mgr.CancelOperation(hmi, {op_run, NextReq(), NextReq(), "CANCEL_PREVIEW", kBaseNowNs + 100ULL}, cr);
        EXPECT_TRUE(cst == TeachingOperationStatus::ACCEPTED || cst == TeachingOperationStatus::OK);
        EXPECT_TRUE(cr.cancel_acknowledged);
        if (cr.execution_state == TeachingOperationState::CANCELLING) {
            EXPECT_EQ(mgr.CompleteReplay(op_run, true), TeachingOperationStatus::INVALID_OPERATION_STATE);
            EXPECT_EQ(mgr.AcknowledgeReplayStopped(op_run), TeachingOperationStatus::INVALID_OPERATION_STATE);
        }
        TeachingOperationStateView vr{};
        ASSERT_TRUE(WaitForState(mgr, hmi, op_run, TeachingOperationState::CANCELLED, vr, 10000u));
        EXPECT_EQ(vr.execution_state, TeachingOperationState::CANCELLED);
        EXPECT_TRUE(vr.terminal);
        EXPECT_TRUE(vr.preview_hash.empty());
    }

    // Async Cancel while REPLAYING + CompleteReplay race resolves to CANCELLED (never COMPLETED!) + AcknowledgeReplayStopped
    for (int mode = 0; mode < 2; ++mode) {
        const std::string op = CreateOp(mgr, teach, rig);
        ValidateOp(mgr, teach, rig, op);
        TeachingOperationStateView v{};
        PreviewToReady(mgr, teach, rig, op, rig.ctx_fast, &v);
        ASSERT_EQ(v.execution_state, TeachingOperationState::PREVIEW_READY);
        TeachingPreviewArtifactHandle art;
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op, art), TeachingOperationStatus::OK);
        const uint64_t t3 = kBaseNowNs + 500ULL + static_cast<uint64_t>(mode) * 1000ULL;
        const auto live = MakeLiveFromArtifact(hmi, *art, t3, 10ULL);
        TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op, "tpl_rc", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CommitApproval(hmi, {op, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.StartSimulation(hmi, {op, NextReq(), NextReq(), tx.approval_id, v.preview_hash}, live, v), TeachingOperationStatus::OK);
        ASSERT_EQ(v.execution_state, TeachingOperationState::REPLAYING);

        TeachingOperationCancelResult cr{};
        ASSERT_EQ(mgr.CancelOperation(hmi, {op, NextReq(), NextReq(), "STOP_REPLAY", t3 + 100ULL}, cr), TeachingOperationStatus::ACCEPTED);
        EXPECT_EQ(cr.execution_state, TeachingOperationState::CANCELLING);
        EXPECT_TRUE(cr.cancel_acknowledged); EXPECT_FALSE(cr.terminal);
        EXPECT_EQ(mgr.CancelOperation(hmi, {op, NextReq(), NextReq(), "DUP", t3 + 101ULL}, cr), TeachingOperationStatus::INVALID_OPERATION_STATE);

        if (mode == 0) {
            ASSERT_EQ(mgr.CompleteReplay(op, true), TeachingOperationStatus::OK);
        } else {
            ASSERT_EQ(mgr.AcknowledgeReplayStopped(op), TeachingOperationStatus::OK);
        }
        ASSERT_EQ(mgr.GetOperationState(hmi, op, v), TeachingOperationStatus::OK);
        EXPECT_EQ(v.execution_state, TeachingOperationState::CANCELLED);
        EXPECT_TRUE(v.terminal);
        EXPECT_TRUE(v.preview_hash.empty());
        TeachingPreviewArtifactHandle no_art; std::string no_diag;
        EXPECT_EQ(mgr.GetPreviewArtifact(hmi, op, no_art), TeachingOperationStatus::INVALID_OPERATION_STATE);
        EXPECT_EQ(mgr.GetDiagnosticProjection(hmi, op, no_diag), TeachingOperationStatus::INVALID_OPERATION_STATE);
        TeachingApprovalTransaction after_tx{};
        ASSERT_EQ(ap_mgr.GetTransaction(tx.approval_id, after_tx), TeachingApprovalStatus::OK);
        EXPECT_EQ(after_tx.state, TeachingApprovalState::INVALIDATED);
    }

    // Genuine multi-threaded concurrent race stress (Code MAJOR-6d): PreviewOperation vs CancelOperation vs OnSafetyInterlock
    for (int iter = 0; iter < 4; ++iter) {
        const std::string op = CreateOp(mgr, teach, rig);
        ValidateOp(mgr, teach, rig, op);
        std::atomic<bool> go{false};
        TeachingOperationStatus pv_st = TeachingOperationStatus::INTERNAL_ERROR;
        TeachingOperationPreviewAccepted pv_acc{};
        std::thread t_pv([&]() {
            while (!go.load(std::memory_order_acquire)) {}
            TeachingOperationPreviewRequest pr{}; pr.operation_id = op; pr.request_id = NextReq(); pr.idempotency_key = NextReq(); pr.context = rig.ctx_fast;
            pv_st = mgr.PreviewOperation(teach, pr, pv_acc);
        });
        std::thread t_stop([&]() {
            while (!go.load(std::memory_order_acquire)) {}
            if ((iter & 1) == 0) {
                TeachingOperationCancelResult cr{};
                (void)mgr.CancelOperation(hmi, {op, NextReq(), NextReq(), "MT_CANCEL", kBaseNowNs + 5000ULL + static_cast<uint64_t>(iter)}, cr);
            } else {
                (void)mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, kBaseNowNs + 5000ULL + static_cast<uint64_t>(iter), "MT_ESTOP");
            }
        });
        go.store(true, std::memory_order_release);
        t_pv.join(); t_stop.join();
        TeachingPreviewArtifactHandle w_art;
        (void)worker.WaitForCompletion(op, 10000u, w_art);
        TeachingOperationStateView fv{};
        ASSERT_TRUE(WaitUntilNotState(mgr, hmi, op, TeachingOperationState::PREVIEWING, fv, 10000u));
        ASSERT_TRUE(WaitUntilNotState(mgr, hmi, op, TeachingOperationState::CANCELLING, fv, 10000u));
        // If cancel/estop won, must NEVER end in PREVIEW_READY or COMPLETED, and ACCEPTED must not return CANCELLED state
        EXPECT_NE(fv.execution_state, TeachingOperationState::COMPLETED);
        if (fv.execution_state == TeachingOperationState::CANCELLED || fv.execution_state == TeachingOperationState::INVALIDATED) {
            EXPECT_TRUE(fv.preview_hash.empty());
        }
        if (pv_st == TeachingOperationStatus::ACCEPTED) {
            EXPECT_NE(pv_acc.execution_state, TeachingOperationState::CANCELLED);
            EXPECT_NE(pv_acc.execution_state, TeachingOperationState::INVALIDATED);
        }
    }

    // Destructor safety: destroy manager while worker preview is running (0 UAF / 0 deadlock)
    {
        TeachingPreviewWorker long_worker;
        {
            TeachingOperationManager temp_mgr(&long_worker, &ap_mgr, nullptr, &replay);
            const std::string op = CreateOp(temp_mgr, teach, rig, GoldenFlowB22Json());
            ValidateOp(temp_mgr, teach, rig, op);
            TeachingOperationPreviewRequest pr{}; pr.operation_id = op; pr.request_id = NextReq(); pr.idempotency_key = NextReq(); pr.context = rig.ctx;
            TeachingOperationPreviewAccepted acc{};
            ASSERT_EQ(temp_mgr.PreviewOperation(teach, pr, acc), TeachingOperationStatus::ACCEPTED);
        }
        long_worker.Stop();
    }
    u3_sync.join();
    EXPECT_TRUE(u3_sync_done.load(std::memory_order_acquire));
}

// ============================================================================
// UNIT 4: E-Stop All 16 States (G5-10), Journal Recovery & Retention-64 + Aliasing
// ============================================================================
TEST(TeachingOperationLifecycleR3, Unit4_SafetyInterlockAll16StatesJournalReconciliationAndRetention64) {
    const auto& rig = GetRig();
    const auto teach = MakeTeachingCaller("sess_u4", "mcp_u4");
    const auto hmi = MakeHmiCaller("hmi_u4", "hmi_cobot_u4");

    // Run 4A+4A2, 4B+4D, 4C-Terminal (7 terminal states) and 4C-Active (8 active states) in parallel on independent managers/workers -> true 16/16 states in ~10s!
    std::atomic<bool> done_4a{false}, done_4bd{false}, done_4ct{false};

    // 4A + 4A2 thread: clean restart, boot_epoch=0 reject, active replay stop, reverse-order multi-record journal
    std::thread th_4a([&]() {
    {
        const auto jdir = MakeScratchDir("u4_restart_clean");
        std::string committed_op, committed_ap, committed_rcpt;
        {
            TeachingTransactionJournal j1(jdir); TeachingJournalRecoveryReport r1{};
            ASSERT_EQ(j1.Recover(10ULL, r1), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager am1(&j1); TeachingPreviewWorker w1; MockReplayBackend rb1;
            TeachingOperationManager m1(&w1, &am1, &j1, &rb1);
            committed_op = CreateOp(m1, teach, rig);
            ValidateOp(m1, teach, rig, committed_op);
            TeachingOperationStateView v{}; PreviewToReady(m1, teach, rig, committed_op, rig.ctx_fast, &v);
            TeachingPreviewArtifactHandle art; ASSERT_EQ(m1.GetPreviewArtifact(hmi, committed_op, art), TeachingOperationStatus::OK);
            const auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
            TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};
            ASSERT_EQ(m1.BeginApproval(hmi, MakeBeginReq(committed_op, "tpl_r1", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
            ASSERT_EQ(m1.CommitApproval(hmi, {committed_op, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &v), TeachingOperationStatus::OK);
            committed_ap = tx.approval_id; committed_rcpt = tx.audit_receipt_id;
            // Start replay then reconcile in-place to verify ReconcileWithJournal stops active replay & invalidates SH09
            ASSERT_EQ(m1.StartSimulation(hmi, {committed_op, NextReq(), NextReq(), tx.approval_id, v.preview_hash}, live, v), TeachingOperationStatus::OK);
            EXPECT_EQ(m1.ReconcileWithJournal(0ULL), TeachingOperationStatus::INVALID_ARGUMENT);
            ASSERT_EQ(m1.ReconcileWithJournal(10ULL), TeachingOperationStatus::OK);
            EXPECT_TRUE(rb1.HasStopped(committed_op));
            TeachingApprovalTransaction post_tx{};
            ASSERT_EQ(am1.GetTransaction(committed_ap, post_tx), TeachingApprovalStatus::OK);
            EXPECT_EQ(post_tx.state, TeachingApprovalState::INVALIDATED);
        }
        // Restart daemon on boot epoch 11: reconciled record visible read-only as INVALIDATED, auto_replay_authorized=false!
        TeachingTransactionJournal j2(jdir); TeachingApprovalTransactionManager am2(&j2); TeachingPreviewWorker w2; MockReplayBackend rb2;
        TeachingOperationManager m2(&w2, &am2, &j2, &rb2);
        EXPECT_TRUE(m2.IsRecoveryRequired());
        TeachingOperationStateView bv{};
        EXPECT_EQ(m2.CreateOperation(teach, {NextReq(), NextReq(), GoldenFlowB22Json(), "", rig.world, rig.catalog, kBaseNowNs}, bv), TeachingOperationStatus::RECOVERY_REQUIRED);
        std::string det;
        EXPECT_EQ(m2.ReconcileWithJournal(0ULL, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        EXPECT_TRUE(m2.IsRecoveryRequired());
        ASSERT_EQ(m2.ReconcileWithJournal(11ULL, &det), TeachingOperationStatus::OK) << det;
        EXPECT_FALSE(m2.IsRecoveryRequired());
        TeachingOperationStateView rv{};
        ASSERT_EQ(m2.GetOperationState(hmi, committed_op, rv, &det), TeachingOperationStatus::OK) << det;
        EXPECT_EQ(rv.execution_state, TeachingOperationState::INVALIDATED);
        EXPECT_FALSE(rv.auto_replay_authorized);
        EXPECT_EQ(rv.audit_receipt_id, committed_rcpt);
        EXPECT_EQ(rv.approval_id, committed_ap);
        const std::string fresh = CreateOp(m2, teach, rig);
        EXPECT_FALSE(fresh.empty());
    }

    // 4A2. Multi-record journal for same operation_id: SyncRecoveredRecords reverse-iterates and keeps LATEST record (Code MAJOR-5b / Spec MINOR-3)
    {
        const auto jdir = MakeScratchDir("u4_multi_rec");
        std::string op_dup, ap_latest;
        {
            TeachingTransactionJournal j1(jdir); TeachingJournalRecoveryReport r1{};
            ASSERT_EQ(j1.Recover(10ULL, r1), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager am1(&j1); TeachingPreviewWorker w1;
            TeachingOperationManager m1(&w1, &am1, &j1, nullptr);
            op_dup = CreateOp(m1, teach, rig);
            ValidateOp(m1, teach, rig, op_dup);
            TeachingOperationStateView v{}; PreviewToReady(m1, teach, rig, op_dup, rig.ctx_fast, &v);
            TeachingPreviewArtifactHandle art; ASSERT_EQ(m1.GetPreviewArtifact(hmi, op_dup, art), TeachingOperationStatus::OK);
            const auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
            TeachingApprovalBeginResult br1{}, br2{}; TeachingApprovalTransaction tx1{}, tx2{};
            // Record 1: rejected in SH09 directly (writes REJECTED for op_dup)
            TeachingApprovalBeginRequest direct1{op_dup, "tpl_d1", v.draft_sha256, v.preview_hash, art->trajectory_digest_sha256, art->world_id, art->world_revision, 1ULL, kDefaultTeachingApprovalTtlNs, art->pins, TeachingApprovalState::PREVIEW_READY, true, false, false, art.get(), nullptr};
            ASSERT_EQ(am1.BeginApproval(direct1, live, br1), TeachingApprovalStatus::OK);
            ASSERT_EQ(am1.RejectApproval({br1.transaction.approval_id, op_dup, "OLD_REJECT"}, live, tx1), TeachingApprovalStatus::OK);
            // Record 2 (newer!): committed for same op_dup
            ASSERT_EQ(m1.BeginApproval(hmi, MakeBeginReq(op_dup, "tpl_d2", v.preview_hash), live, br2, &v), TeachingOperationStatus::OK);
            ASSERT_EQ(m1.CommitApproval(hmi, {op_dup, NextReq(), NextReq(), br2.transaction.approval_id, v.preview_hash, br2.one_time_challenge, 1ULL}, live, tx2, &v), TeachingOperationStatus::OK);
            ap_latest = tx2.approval_id;
        }
        TeachingTransactionJournal j2(jdir); TeachingApprovalTransactionManager am2(&j2); TeachingPreviewWorker w2;
        TeachingOperationManager m2(&w2, &am2, &j2, nullptr);
        ASSERT_EQ(m2.ReconcileWithJournal(11ULL), TeachingOperationStatus::OK);
        TeachingOperationStateView rv{};
        ASSERT_EQ(m2.GetOperationState(hmi, op_dup, rv), TeachingOperationStatus::OK);
        EXPECT_EQ(rv.approval_id, ap_latest);
        EXPECT_EQ(rv.execution_state, TeachingOperationState::INVALIDATED);
    }
    done_4a.store(true, std::memory_order_release);
    });

    // 4B + 4D thread: Quarantined RECOVERY_REQUIRED (State #16/16 OnSafetyInterlock) + Retention-64 & self-aliasing out_detail
    std::thread th_4bd([&]() {
    {
        const auto jdir = MakeScratchDir("u4_quarantine");
        FailStageStorageOps fops; fops.fail_stage = TeachingJournalStage::APPEND_COMMITTED_MARKER;
        std::string q_op;
        {
            TeachingTransactionJournal j1(jdir, &fops); TeachingJournalRecoveryReport r1{};
            ASSERT_EQ(j1.Recover(10ULL, r1), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager am1(&j1); TeachingPreviewWorker w1;
            TeachingOperationManager m1(&w1, &am1, &j1, nullptr);
            q_op = CreateOp(m1, teach, rig);
            ValidateOp(m1, teach, rig, q_op);
            TeachingOperationStateView v{}; PreviewToReady(m1, teach, rig, q_op, rig.ctx_fast, &v);
            TeachingPreviewArtifactHandle art; ASSERT_EQ(m1.GetPreviewArtifact(hmi, q_op, art), TeachingOperationStatus::OK);
            const auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
            TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};
            ASSERT_EQ(m1.BeginApproval(hmi, MakeBeginReq(q_op, "tpl_q", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
            EXPECT_EQ(m1.CommitApproval(hmi, {q_op, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &v), TeachingOperationStatus::RECOVERY_REQUIRED);
            EXPECT_EQ(v.execution_state, TeachingOperationState::RECOVERY_REQUIRED);
            EXPECT_TRUE(m1.IsRecoveryRequired());
        }
        TeachingTransactionJournal j2(jdir); TeachingApprovalTransactionManager am2(&j2); TeachingPreviewWorker w2;
        TeachingOperationManager m2(&w2, &am2, &j2, nullptr);
        std::string det;
        EXPECT_EQ(m2.ReconcileWithJournal(11ULL, &det), TeachingOperationStatus::RECOVERY_REQUIRED);
        EXPECT_TRUE(m2.IsRecoveryRequired());
        // Direct G5-10 OnSafetyInterlock on RECOVERY_REQUIRED (16th state): affected=0, stays RECOVERY_REQUIRED
        EXPECT_EQ(m2.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, kBaseNowNs + 5000ULL, "ESTOP_RECOVERY"), 0u);
        EXPECT_TRUE(m2.IsRecoveryRequired());
        TeachingOperationStateView qv{};
        ASSERT_EQ(m2.GetOperationState(hmi, q_op, qv), TeachingOperationStatus::OK);
        EXPECT_EQ(qv.execution_state, TeachingOperationState::RECOVERY_REQUIRED);
        EXPECT_TRUE(qv.recovery_required);
        TeachingPreviewArtifactHandle qart; std::string qdiag;
        EXPECT_EQ(m2.GetPreviewArtifact(hmi, q_op, qart), TeachingOperationStatus::RECOVERY_REQUIRED);
        EXPECT_EQ(m2.GetDiagnosticProjection(hmi, q_op, qdiag), TeachingOperationStatus::RECOVERY_REQUIRED);
        TeachingOperationCancelResult cr{};
        EXPECT_EQ(m2.CancelOperation(hmi, {q_op, NextReq(), NextReq(), "C"}, cr), TeachingOperationStatus::RECOVERY_REQUIRED);
        EXPECT_EQ(m2.CreateOperation(teach, {NextReq(), NextReq(), GoldenFlowB22Json(), "", rig.world, rig.catalog, kBaseNowNs}, qv), TeachingOperationStatus::RECOVERY_REQUIRED);
    }
    // 4D. Retention-64 capacity cap & self-aliasing out_detail (id, struct member, diagnostic_json, challenge)
    {
        TeachingApprovalTransactionManager ap_mgr; TeachingPreviewWorker worker;
        TeachingOperationManager mgr(&worker, &ap_mgr);
        std::vector<std::string> ids;
        for (std::size_t i = 0u; i < kMaxRetainedTeachingOperations; ++i) { ids.push_back(CreateOp(mgr, teach, rig)); }
        TeachingOperationStateView v{};
        EXPECT_EQ(mgr.CreateOperation(teach, {NextReq(), NextReq(), GoldenFlowB22Json(), "", rig.world, rig.catalog, kBaseNowNs}, v), TeachingOperationStatus::CAPACITY_EXCEEDED);
        TeachingOperationCancelResult cr{};
        ASSERT_EQ(mgr.CancelOperation(hmi, {ids[0], NextReq(), NextReq(), "FREE_SLOT"}, cr), TeachingOperationStatus::OK);
        const std::string op65 = CreateOp(mgr, teach, rig);
        EXPECT_FALSE(op65.empty());
        EXPECT_EQ(mgr.GetOperationState(hmi, ids[0], v), TeachingOperationStatus::NOT_FOUND);
        EXPECT_EQ(mgr.GetOperationState(hmi, ids[1], v), TeachingOperationStatus::OK);
        std::string alias_id = ids[1];
        EXPECT_EQ(mgr.GetOperationState(hmi, alias_id, v, &alias_id), TeachingOperationStatus::OK);
        EXPECT_EQ(alias_id, "OK"); EXPECT_EQ(v.operation_id, ids[1]);
        EXPECT_EQ(mgr.GetOperationState(hmi, ids[1], v, &v.fault_code), TeachingOperationStatus::OK);
        EXPECT_TRUE(v.fault_code.empty());
        ValidateOp(mgr, teach, rig, ids[1]);
        PreviewToReady(mgr, teach, rig, ids[1], rig.ctx_fast, &v);
        std::string diag_json;
        ASSERT_EQ(mgr.GetDiagnosticProjection(teach, ids[1], diag_json, &diag_json), TeachingOperationStatus::OK);
        EXPECT_FALSE(diag_json.empty()); EXPECT_NE(diag_json, "OK");
        TeachingPreviewArtifactHandle art; ASSERT_EQ(mgr.GetPreviewArtifact(hmi, ids[1], art), TeachingOperationStatus::OK);
        const auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
        TeachingApprovalBeginResult br{};
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(ids[1], "tpl_alias", v.preview_hash), live, br, &v, &br.one_time_challenge), TeachingOperationStatus::OK);
        EXPECT_EQ(br.one_time_challenge.size(), 64u);
    }
    done_4bd.store(true, std::memory_order_release);
    });

    // 4C-Terminal thread: ALL 7 terminal states survive OnSafetyInterlock (affected == 0u)
    std::thread th_4ct([&]() {
        TeachingApprovalTransactionManager ap_mgr; TeachingPreviewWorker worker; MockReplayBackend replay;
        TeachingOperationManager mgr(&worker, &ap_mgr, nullptr, &replay);
        TeachingOperationStateView v{}; TeachingPreviewArtifactHandle art; TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};

        const std::string op_vf = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_vf); PreviewToReady(mgr, teach, rig, op_vf, rig.ctx_collision, &v); ASSERT_EQ(v.execution_state, TeachingOperationState::VERIFICATION_FAILED);
        const std::string op_can = CreateOp(mgr, teach, rig); TeachingOperationCancelResult cr{}; ASSERT_EQ(mgr.CancelOperation(hmi, {op_can, NextReq(), NextReq(), "C"}, cr), TeachingOperationStatus::OK);
        const std::string op_inv = CreateOp(mgr, teach, rig); EXPECT_EQ(mgr.ValidateOperation(teach, {op_inv, NextReq(), NextReq(), "p", "m", rig.ctx_rev43}, v), TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);

        const std::string op_rej = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_rej); PreviewToReady(mgr, teach, rig, op_rej, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_rej, art), TeachingOperationStatus::OK);
        auto live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_rej, "t1", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.RejectApproval(hmi, {op_rej, NextReq(), NextReq(), br.transaction.approval_id, "DECLINED"}, live, tx, &v), TeachingOperationStatus::OK);

        const std::string op_exp = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_exp); PreviewToReady(mgr, teach, rig, op_exp, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_exp, art), TeachingOperationStatus::OK); live = MakeLiveFromArtifact(hmi, *art, kBaseNowNs, 10ULL);
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_exp, "t2", v.preview_hash, 1ULL, kMinTeachingApprovalTtlNs), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.ExpireStale(kBaseNowNs + kMinTeachingApprovalTtlNs + 1ULL), 1u);

        const uint64_t t4 = kBaseNowNs + kMinTeachingApprovalTtlNs + 100ULL;
        const std::string op_cmp = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_cmp); PreviewToReady(mgr, teach, rig, op_cmp, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_cmp, art), TeachingOperationStatus::OK); live = MakeLiveFromArtifact(hmi, *art, t4, 10ULL);
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_cmp, "t3", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CommitApproval(hmi, {op_cmp, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.StartSimulation(hmi, {op_cmp, NextReq(), NextReq(), tx.approval_id, v.preview_hash}, live, v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CompleteReplay(op_cmp, true), TeachingOperationStatus::OK);

        const std::string op_flt = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_flt); PreviewToReady(mgr, teach, rig, op_flt, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_flt, art), TeachingOperationStatus::OK); live = MakeLiveFromArtifact(hmi, *art, t4, 10ULL);
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_flt, "t4", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CommitApproval(hmi, {op_flt, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.StartSimulation(hmi, {op_flt, NextReq(), NextReq(), tx.approval_id, v.preview_hash}, live, v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CompleteReplay(op_flt, false, "SIM_ERR"), TeachingOperationStatus::OK);

        EXPECT_EQ(mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, t4 + 9999ULL, "ESTOP_TERM"), 0u);
        const std::array<std::pair<std::string, TeachingOperationState>, 7u> terms{{
            {op_vf, TeachingOperationState::VERIFICATION_FAILED}, {op_can, TeachingOperationState::CANCELLED},
            {op_inv, TeachingOperationState::INVALIDATED}, {op_rej, TeachingOperationState::REJECTED},
            {op_exp, TeachingOperationState::EXPIRED}, {op_cmp, TeachingOperationState::COMPLETED},
            {op_flt, TeachingOperationState::FAULTED}
        }};
        for (const auto& kv : terms) {
            ASSERT_EQ(mgr.GetOperationState(hmi, kv.first, v), TeachingOperationStatus::OK);
            EXPECT_EQ(v.execution_state, kv.second);
        }
        done_4ct.store(true, std::memory_order_release);
    });

    // 4C-Active (main thread): ALL 8 active states -> INVALIDATED (affected == 8u) + op_pv worker completion + SH09/replay/stale/0 auto-resume!
    {
        TeachingApprovalTransactionManager ap_mgr; TeachingPreviewWorker worker; MockReplayBackend replay;
        TeachingOperationManager mgr(&worker, &ap_mgr, nullptr, &replay);
        TeachingOperationStateView v{}; TeachingPreviewArtifactHandle art; TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};
        TeachingOperationCancelResult cr{};
        const uint64_t t4 = kBaseNowNs + kMinTeachingApprovalTtlNs + 100ULL;

        const std::string op_cr = CreateOp(mgr, teach, rig);
        const std::string op_vl = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_vl);
        const std::string op_pr = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_pr); PreviewToReady(mgr, teach, rig, op_pr, rig.ctx_fast, &v);

        const std::string op_ro = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_ro); PreviewToReady(mgr, teach, rig, op_ro, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_ro, art), TeachingOperationStatus::OK); auto live = MakeLiveFromArtifact(hmi, *art, t4, 10ULL);
        const std::string ro_hash = v.preview_hash;
        TeachingApprovalBeginResult br_ro{};
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_ro, "t5", ro_hash), live, br_ro, &v), TeachingOperationStatus::OK);

        const std::string op_ap = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_ap); PreviewToReady(mgr, teach, rig, op_ap, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_ap, art), TeachingOperationStatus::OK); live = MakeLiveFromArtifact(hmi, *art, t4, 10ULL);
        const std::string ap_hash = v.preview_hash;
        TeachingApprovalTransaction tx_ap{};
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_ap, "t6", ap_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CommitApproval(hmi, {op_ap, NextReq(), NextReq(), br.transaction.approval_id, ap_hash, br.one_time_challenge, 1ULL}, live, tx_ap, &v), TeachingOperationStatus::OK);

        const std::string op_rp = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_rp); PreviewToReady(mgr, teach, rig, op_rp, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_rp, art), TeachingOperationStatus::OK); live = MakeLiveFromArtifact(hmi, *art, t4, 10ULL);
        TeachingApprovalTransaction tx_rp{};
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_rp, "t7", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CommitApproval(hmi, {op_rp, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx_rp, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.StartSimulation(hmi, {op_rp, NextReq(), NextReq(), tx_rp.approval_id, v.preview_hash}, live, v), TeachingOperationStatus::OK);

        const std::string op_cg = CreateOp(mgr, teach, rig); ValidateOp(mgr, teach, rig, op_cg); PreviewToReady(mgr, teach, rig, op_cg, rig.ctx_fast, &v);
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op_cg, art), TeachingOperationStatus::OK); live = MakeLiveFromArtifact(hmi, *art, t4, 10ULL);
        ASSERT_EQ(mgr.BeginApproval(hmi, MakeBeginReq(op_cg, "t8", v.preview_hash), live, br, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CommitApproval(hmi, {op_cg, NextReq(), NextReq(), br.transaction.approval_id, v.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.StartSimulation(hmi, {op_cg, NextReq(), NextReq(), tx.approval_id, v.preview_hash}, live, v), TeachingOperationStatus::OK);
        ASSERT_EQ(mgr.CancelOperation(hmi, {op_cg, NextReq(), NextReq(), "C_CG", t4 + 10ULL}, cr), TeachingOperationStatus::ACCEPTED);

        const std::string op_pv = CreateOp(mgr, teach, rig, GoldenFlowB22Json()); ValidateOp(mgr, teach, rig, op_pv, nullptr, rig.ctx);
        TeachingOperationPreviewRequest pr{}; pr.operation_id = op_pv; pr.request_id = NextReq(); pr.idempotency_key = NextReq(); pr.context = rig.ctx;
        TeachingOperationPreviewAccepted acc{};
        ASSERT_EQ(mgr.PreviewOperation(teach, pr, acc), TeachingOperationStatus::ACCEPTED);

        const std::size_t affected = mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, t4 + 9999ULL, "ESTOP_ASSERTED");
        EXPECT_EQ(affected, 8u);
        for (const auto& a_id : {op_cr, op_vl, op_pv, op_pr, op_ro, op_ap, op_rp, op_cg}) {
            ASSERT_EQ(mgr.GetOperationState(hmi, a_id, v), TeachingOperationStatus::OK);
            EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED) << a_id;
            EXPECT_TRUE(v.preview_hash.empty());
        }
        TeachingPreviewArtifactHandle w_art;
        (void)worker.WaitForCompletion(op_pv, 10000u, w_art);
        ASSERT_EQ(mgr.GetOperationState(hmi, op_pv, v), TeachingOperationStatus::OK);
        EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
        EXPECT_TRUE(v.preview_hash.empty());

        for (const auto& ap_id : {br_ro.transaction.approval_id, tx_ap.approval_id, tx_rp.approval_id}) {
            TeachingApprovalTransaction chk_tx{};
            ASSERT_EQ(ap_mgr.GetTransaction(ap_id, chk_tx), TeachingApprovalStatus::OK);
            EXPECT_EQ(chk_tx.state, TeachingApprovalState::INVALIDATED);
        }
        EXPECT_TRUE(replay.HasStopped(op_rp));
        TeachingPreviewArtifactHandle no_art; std::string no_diag;
        EXPECT_EQ(mgr.GetPreviewArtifact(hmi, op_pr, no_art), TeachingOperationStatus::INVALID_OPERATION_STATE);
        EXPECT_EQ(mgr.GetDiagnosticProjection(hmi, op_pr, no_diag), TeachingOperationStatus::INVALID_OPERATION_STATE);
        EXPECT_EQ(mgr.GetPreviewArtifact(hmi, op_ap, no_art), TeachingOperationStatus::INVALID_OPERATION_STATE);

        auto clear_live = live; clear_live.estop_active = false; clear_live.safety_fault_active = false; clear_live.now_monotonic_ns = t4 + 20000ULL;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op_ap, NextReq(), NextReq(), tx_ap.approval_id, ap_hash}, clear_live, v), TeachingOperationStatus::INVALID_OPERATION_STATE);
        EXPECT_EQ(mgr.CommitApproval(hmi, {op_ro, NextReq(), NextReq(), br_ro.transaction.approval_id, ro_hash, br_ro.one_time_challenge, 1ULL}, clear_live, tx, &v), TeachingOperationStatus::INVALID_OPERATION_STATE);
        TeachingOperationPreviewRequest pv_again{}; pv_again.operation_id = op_vl; pv_again.request_id = NextReq(); pv_again.idempotency_key = NextReq(); pv_again.context = rig.ctx_fast;
        EXPECT_EQ(mgr.PreviewOperation(teach, pv_again, acc), TeachingOperationStatus::INVALID_OPERATION_STATE);
    }

    th_4a.join(); th_4bd.join(); th_4ct.join();
    EXPECT_TRUE(done_4a.load(std::memory_order_acquire));
    EXPECT_TRUE(done_4bd.load(std::memory_order_acquire));
    EXPECT_TRUE(done_4ct.load(std::memory_order_acquire));
}

// ============================================================================
// PROPERTY 1: 600 Fast + 8 Full-Lifecycle Sequences Against Independent Oracle
// ============================================================================
TEST(TeachingOperationLifecycleR3, Property1_600RandomizedSequencesEnforceLifecycleAndSecurityOracle) {
    const auto& rig = GetRig();
    TeachingApprovalTransactionManager ap_mgr; TeachingPreviewWorker worker; MockReplayBackend replay;
    TeachingOperationManager mgr(&worker, &ap_mgr, nullptr, &replay);
    const auto teach1 = MakeTeachingCaller("prop_s1", "mcp_p1");
    const auto teach2 = MakeTeachingCaller("prop_s2", "mcp_p2");
    const auto hmi = MakeHmiCaller("prop_hmi", "hmi_cobot_p");

    uint64_t rng = 0xCF08B22123456789ULL;
    auto next_u64 = [&]() { rng ^= rng << 13u; rng ^= rng >> 7u; rng ^= rng << 17u; return rng; };
    std::atomic<uint32_t> seen_states_mask{0u};
    std::atomic<std::size_t> transitions_checked{0u};

    auto CheckTransition = [&](TeachingOperationState from, const TeachingOperationStateView& cur, const std::string& secret) {
        seen_states_mask.fetch_or(1u << static_cast<unsigned>(cur.execution_state), std::memory_order_relaxed);
        EXPECT_EQ(cur.execution_backend, "SIM_ONLY");
        EXPECT_FALSE(cur.auto_replay_authorized);
        if (cur.execution_state == TeachingOperationState::CREATED) { EXPECT_TRUE(cur.draft_sha256.empty()); }
        if (!secret.empty()) { EXPECT_EQ(cur.fault_code.find(secret), std::string::npos); }
        if (IsTerminalTeachingOperationState(from)) {
            EXPECT_EQ(cur.execution_state, from);
        } else if (cur.execution_state != from) {
            EXPECT_TRUE(OracleAllowsTransition(from, cur.execution_state)) << ToString(from) << " -> " << ToString(cur.execution_state);
            transitions_checked.fetch_add(1u, std::memory_order_relaxed);
        }
    };

    // Part B launched in parallel across 4 independent managers/workers -> 7 full-lifecycle trajectories in ~4s!
    std::vector<std::thread> pb_threads;
    const std::array<std::vector<int>, 4u> pb_groups{{{0, 1}, {2, 3}, {4, 5}, {6}}};
    for (std::size_t gi = 0u; gi < pb_groups.size(); ++gi) {
        pb_threads.emplace_back([&, gi]() {
            TeachingApprovalTransactionManager ap_b; TeachingPreviewWorker w_b; MockReplayBackend rb_b;
            TeachingOperationManager mb(&w_b, &ap_b, nullptr, &rb_b);
            uint64_t t_full = kBaseNowNs + 1000000ULL + static_cast<uint64_t>(gi) * 50000000000ULL;
            for (int k : pb_groups[gi]) {
                TeachingOperationStateView prev{}, cur{};
                const std::string op = CreateOp(mb, teach1, rig, nullptr, &prev);
                ValidateOp(mb, teach1, rig, op, &cur); CheckTransition(prev.execution_state, cur, {}); prev = cur;
                const bool want_vf = (k == 6);
                PreviewToReady(mb, teach1, rig, op, want_vf ? rig.ctx_collision : rig.ctx_fast, &cur);
                CheckTransition(TeachingOperationState::VALIDATED, TeachingOperationStateView{kTeachingOperationSchemaV10, op, "", "", "1.0", "", "", "SIM_ONLY", 0, 0, 1, 0, "", "", "", "", "", TeachingOperationState::PREVIEWING}, {});
                CheckTransition(TeachingOperationState::PREVIEWING, cur, {}); prev = cur;
                if (want_vf) { continue; }
                TeachingPreviewArtifactHandle art; ASSERT_EQ(mb.GetPreviewArtifact(hmi, op, art), TeachingOperationStatus::OK);
                t_full += kMinTeachingApprovalTtlNs + 1000ULL;
                const auto live = MakeLiveFromArtifact(hmi, *art, t_full, 10ULL);
                TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};
                ASSERT_EQ(mb.BeginApproval(hmi, MakeBeginReq(op, "tpl_p", cur.preview_hash, 1ULL, kMinTeachingApprovalTtlNs), live, br, &cur), TeachingOperationStatus::OK);
                CheckTransition(prev.execution_state, cur, br.one_time_challenge); prev = cur;
                if (k == 0) {
                    ASSERT_EQ(mb.RejectApproval(hmi, {op, NextReq(), NextReq(), br.transaction.approval_id, "PROP_REJ"}, live, tx, &cur), TeachingOperationStatus::OK);
                    CheckTransition(prev.execution_state, cur, br.one_time_challenge);
                } else if (k == 1) {
                    EXPECT_EQ(mb.ExpireStale(t_full + kMinTeachingApprovalTtlNs + 1ULL), 1u);
                    ASSERT_EQ(mb.GetOperationState(hmi, op, cur), TeachingOperationStatus::OK);
                    CheckTransition(prev.execution_state, cur, br.one_time_challenge);
                } else {
                    ASSERT_EQ(mb.CommitApproval(hmi, {op, NextReq(), NextReq(), br.transaction.approval_id, cur.preview_hash, br.one_time_challenge, 1ULL}, live, tx, &cur), TeachingOperationStatus::OK);
                    CheckTransition(prev.execution_state, cur, br.one_time_challenge); prev = cur;
                    ASSERT_EQ(mb.StartSimulation(hmi, {op, NextReq(), NextReq(), tx.approval_id, cur.preview_hash}, live, cur), TeachingOperationStatus::OK);
                    CheckTransition(prev.execution_state, cur, br.one_time_challenge); prev = cur;
                    if (k == 2 || k == 3) {
                        ASSERT_EQ(mb.CompleteReplay(op, k == 2, "PROP_FLT"), TeachingOperationStatus::OK);
                        ASSERT_EQ(mb.GetOperationState(hmi, op, cur), TeachingOperationStatus::OK);
                        CheckTransition(prev.execution_state, cur, br.one_time_challenge);
                    } else if (k == 4) {
                        TeachingOperationCancelResult cr{};
                        ASSERT_EQ(mb.CancelOperation(hmi, {op, NextReq(), NextReq(), "PROP_CAN_R", t_full + 10ULL}, cr), TeachingOperationStatus::ACCEPTED);
                        ASSERT_EQ(mb.GetOperationState(hmi, op, cur), TeachingOperationStatus::OK);
                        CheckTransition(prev.execution_state, cur, br.one_time_challenge); prev = cur;
                        ASSERT_EQ(mb.CompleteReplay(op, true), TeachingOperationStatus::OK);
                        ASSERT_EQ(mb.GetOperationState(hmi, op, cur), TeachingOperationStatus::OK);
                        EXPECT_NE(cur.execution_state, TeachingOperationState::COMPLETED);
                        CheckTransition(prev.execution_state, cur, br.one_time_challenge);
                    } else {
                        EXPECT_GE(mb.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, t_full + 20ULL, "PROP_STOP"), 1u);
                        ASSERT_EQ(mb.GetOperationState(hmi, op, cur), TeachingOperationStatus::OK);
                        EXPECT_NE(cur.execution_state, TeachingOperationState::COMPLETED);
                        CheckTransition(prev.execution_state, cur, br.one_time_challenge);
                    }
                }
            }
        });
    }

    // Part A: 600 randomized sequences over authority/ownership/validate/cancel/interlock
    for (int seq = 0; seq < 600; ++seq) {
        TeachingOperationStateView prev{};
        const std::string op = CreateOp(mgr, teach1, rig, nullptr, &prev);
        ASSERT_EQ(prev.execution_state, TeachingOperationState::CREATED);
        seen_states_mask.fetch_or(1u << static_cast<unsigned>(prev.execution_state), std::memory_order_relaxed);

        for (int step = 0; step < 5; ++step) {
            const uint64_t r = next_u64();
            const auto& caller = ((r & 3ULL) == 0ULL) ? teach1 : (((r & 3ULL) == 1ULL) ? teach2 : hmi);
            const uint64_t act = (r >> 2u) % 8ULL;

            TeachingOperationStateView v{}; TeachingOperationCancelResult cr{};
            TeachingApprovalBeginResult br{}; TeachingApprovalTransaction tx{};
            TeachingApprovalLiveSnapshot dummy_live{};
            dummy_live.hmi_session_authenticated = true; dummy_live.principal_kind = hmi.principal;
            dummy_live.authenticated_client_id = hmi.client_id; dummy_live.operator_session_id = hmi.session_id;
            dummy_live.now_monotonic_ns = kBaseNowNs + static_cast<uint64_t>(seq * 100 + step);

            if (act == 0ULL) {
                (void)mgr.ValidateOperation(caller, {op, NextReq(), NextReq(), "p", "m", ((r & 16ULL) ? rig.ctx_rev43 : rig.ctx_fast)}, v);
            } else if (act == 1ULL) {
                const auto st = mgr.CancelOperation(caller, {op, NextReq(), NextReq(), "PROP_CAN", dummy_live.now_monotonic_ns}, cr);
                if (caller.principal == TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) { EXPECT_EQ(st, TeachingOperationStatus::AUTHORITY_DENIED); }
            } else if (act == 2ULL) {
                const auto st = mgr.BeginApproval(caller, MakeBeginReq(op, "tpl", std::string(64u, 'a')), dummy_live, br, &v);
                if (caller.principal == TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) { EXPECT_EQ(st, TeachingOperationStatus::AUTHORITY_DENIED); }
            } else if (act == 3ULL) {
                const auto st = mgr.CommitApproval(caller, {op, NextReq(), NextReq(), "ap_x", std::string(64u, 'a'), std::string(64u, 'b'), 1ULL}, dummy_live, tx, &v);
                if (caller.principal == TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) { EXPECT_EQ(st, TeachingOperationStatus::AUTHORITY_DENIED); }
            } else if (act == 4ULL) {
                const auto st = mgr.RejectApproval(caller, {op, NextReq(), NextReq(), "ap_x", "R"}, dummy_live, tx, &v);
                if (caller.principal == TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) { EXPECT_EQ(st, TeachingOperationStatus::AUTHORITY_DENIED); }
            } else if (act == 5ULL) {
                const auto st = mgr.StartSimulation(caller, {op, NextReq(), NextReq(), "ap_x", std::string(64u, 'a')}, dummy_live, v);
                if (caller.principal == TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) { EXPECT_EQ(st, TeachingOperationStatus::AUTHORITY_DENIED); }
            } else if (act == 6ULL) {
                (void)mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, dummy_live.now_monotonic_ns, "PROP_ESTOP");
            } else {
                const auto st = mgr.GetOperationState(caller, op, v);
                if (caller.session_id == teach2.session_id) { EXPECT_EQ(st, TeachingOperationStatus::OPERATION_NOT_ACCESSIBLE); }
            }
            TeachingOperationStateView cur{};
            ASSERT_EQ(mgr.GetOperationState(hmi, op, cur), TeachingOperationStatus::OK);
            CheckTransition(prev.execution_state, cur, {});
            prev = cur;
        }
        if (!IsTerminalTeachingOperationState(prev.execution_state)) {
            TeachingOperationCancelResult cr{};
            ASSERT_EQ(mgr.CancelOperation(hmi, {op, NextReq(), NextReq(), "CLEANUP"}, cr), TeachingOperationStatus::OK);
        }
    }

    for (auto& th : pb_threads) { th.join(); }
    EXPECT_GE(transitions_checked.load(std::memory_order_relaxed), 512u);
    const uint32_t final_mask = seen_states_mask.load(std::memory_order_relaxed);
    std::size_t distinct_states = 0u;
    for (uint8_t i = 0u; i < 16u; ++i) { if ((final_mask & (1u << i)) != 0u) { ++distinct_states; } }
    EXPECT_GE(distinct_states, 14u);
}

// ============================================================================
// FUZZ: 12,000 Adversarial Inputs & Mutations (0 Crash / 0 Throw / 0 Bypass)
// ============================================================================
TEST(TeachingOperationLifecycleR3, Fuzz_12000AdversarialInputsZeroCrashZeroBypass) {
    const auto& rig = GetRig();
    TeachingApprovalTransactionManager ap_mgr; TeachingPreviewWorker worker;
    TeachingOperationManager mgr(&worker, &ap_mgr);
    const auto teach = MakeTeachingCaller("fuzz_s", "fuzz_c");
    const auto hmi = MakeHmiCaller("fuzz_hmi_s", "fuzz_hmi_c");
    const std::string seed_op = CreateOp(mgr, teach, rig);

    uint64_t rng = 0xF00DC0DECF08ULL;
    auto next_u64 = [&]() { rng ^= rng << 13u; rng ^= rng >> 7u; rng ^= rng << 17u; return rng; };

    for (int i = 0; i < 12000; ++i) {
        const uint64_t r = next_u64();
        const uint64_t mode = r % 10ULL;
        TeachingOperationStateView v{}; TeachingOperationCancelResult cr{};
        TeachingOperationPreviewAccepted pa{}; TeachingApprovalBeginResult br{};
        TeachingApprovalTransaction tx{}; TeachingApprovalLiveSnapshot lv{}; std::string det;

        if (mode == 0ULL) {
            TeachingOperationCreateRequest req{}; req.request_id = "r1"; req.idempotency_key = "k1"; req.world = rig.world; req.catalog = rig.catalog;
            if ((r & 3ULL) == 0ULL) { req.raw_semantic_flow_json = "\xEF\xBB\xBF" "{}"; }
            else if ((r & 3ULL) == 1ULL) { req.raw_semantic_flow_json = std::string("{\0}", 3u); }
            else if ((r & 3ULL) == 2ULL) { req.raw_semantic_flow_json = "\xFF\xFE\x80"; }
            else { req.raw_semantic_flow_json = std::string(kMaxTeachingOperationSemanticBytes + 1u, 'a'); }
            EXPECT_EQ(mgr.CreateOperation(teach, req, v, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        } else if (mode == 1ULL) {
            const char* bad_ids[] = {"CON", "NUL", "COM1", ".hidden", "trail.", "../etc", "", "bad space"};
            const char* bid = bad_ids[(r >> 4u) % 8u];
            EXPECT_NE(mgr.GetOperationState(hmi, bid, v, &det), TeachingOperationStatus::OK);
        } else if (mode == 2ULL) {
            const auto s1 = static_cast<TeachingOperationState>((r >> 4u) & 0xFFu);
            const auto s2 = static_cast<TeachingOperationState>((r >> 12u) & 0xFFu);
            const auto act = static_cast<TeachingOperationAction>((r >> 20u) & 0xFFu);
            const auto pr = static_cast<TeachingHmiPrincipalKind>((r >> 28u) & 0xFFu);
            (void)ToString(s1); (void)ToString(act);
            if (static_cast<uint8_t>(s1) >= 16u || static_cast<uint8_t>(s2) >= 16u) { EXPECT_FALSE(IsValidTeachingOperationTransition(s1, s2)); }
            if (static_cast<uint8_t>(pr) > 6u) { EXPECT_FALSE(CanPrincipalPerformTeachingAction(pr, act, s1, true)); }
        } else if (mode == 3ULL) {
            TeachingOperationPreviewRequest prq{}; prq.operation_id = seed_op; prq.request_id = "r1"; prq.idempotency_key = "k1";
            prq.context = rig.ctx_fast; prq.poll_after_ms = (r & 1ULL) ? 49u : 1001u;
            EXPECT_EQ(mgr.PreviewOperation(teach, prq, pa, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        } else if (mode == 4ULL) {
            TeachingOperationCaller bad_c{false, TeachingHmiPrincipalKind::HMI_COBOT, "c", "s"};
            EXPECT_EQ(mgr.CreateOperation(bad_c, {"r1", "k1", GoldenFlowB22Json(), "", rig.world, rig.catalog, kBaseNowNs}, v, &det),
                      TeachingOperationStatus::UNAUTHENTICATED_PRINCIPAL);
        } else if (mode == 5ULL) {
            EXPECT_EQ(mgr.StartSimulation(teach, {seed_op, "r1", "k1", "ap1", std::string(64u, 'a')}, lv, v, &det), TeachingOperationStatus::AUTHORITY_DENIED);
            EXPECT_EQ(mgr.CancelOperation(teach, {seed_op, "r1", "k1", "C"}, cr, &det), TeachingOperationStatus::AUTHORITY_DENIED);
        } else if (mode == 6ULL) {
            EXPECT_EQ(mgr.ValidateOperation(teach, {seed_op, "r1", "k1", "p", "m", nullptr}, v, &det), TeachingOperationStatus::INVALID_ARGUMENT);
        } else if (mode == 7ULL) {
            EXPECT_EQ(mgr.CreateOperation(teach, {"r1", "k1", GoldenFlowB22Json(), "op_bad", rig.world, rig.catalog, kBaseNowNs}, v, &det),
                      TeachingOperationStatus::INVALID_ARGUMENT);
        } else if (mode == 8ULL) {
            EXPECT_NE(mgr.CompleteReplay(seed_op, (r & 1ULL) != 0ULL, "BAD_CODE", &det), TeachingOperationStatus::OK);
            EXPECT_NE(mgr.AcknowledgeReplayStopped(seed_op, &det), TeachingOperationStatus::OK);
        } else {
            lv.hmi_session_authenticated = true; lv.principal_kind = hmi.principal;
            lv.authenticated_client_id = hmi.client_id; lv.operator_session_id = hmi.session_id;
            EXPECT_EQ(mgr.BeginApproval(hmi, {seed_op, "r1", "k1", "t", std::string(64u, 'a'), 1ULL}, lv, br, &v, &det), TeachingOperationStatus::INVALID_OPERATION_STATE);
            EXPECT_EQ(mgr.CommitApproval(hmi, {seed_op, "r1", "k1", "ap1", std::string(64u, 'a'), std::string(64u, 'b'), 1ULL}, lv, tx, &v, &det),
                      TeachingOperationStatus::INVALID_OPERATION_STATE);
        }
    }
    TeachingOperationStateView sv{};
    ASSERT_EQ(mgr.GetOperationState(teach, seed_op, sv), TeachingOperationStatus::OK);
    EXPECT_EQ(sv.execution_state, TeachingOperationState::CREATED);
}

// ============================================================================
// TIMING: Fast-Path Lifecycle Operations & Safety Interlock Meet Strict Budgets
// ============================================================================
TEST(TeachingOperationLifecycleR3, Timing_LifecycleFastPathsAndSafetyInterlockMeetStrictBudgets) {
    const auto& rig = GetRig();
    TeachingApprovalTransactionManager ap_mgr; TeachingPreviewWorker worker;
    TeachingOperationManager mgr(&worker, &ap_mgr);
    const auto teach = MakeTeachingCaller("tim_s", "tim_c");
    const auto hmi = MakeHmiCaller("tim_hs", "tim_hc");

    auto pct = [](std::vector<double>& v, double q) {
        std::sort(v.begin(), v.end());
        return v[std::min<std::size_t>(v.size() - 1u, static_cast<std::size_t>(q * static_cast<double>(v.size())))];
    };

    constexpr int kWarm = 50, kN = 1000;
    std::vector<double> t_create, t_get, t_rej, t_can, t_estop;
    t_create.reserve(kN); t_get.reserve(kN); t_rej.reserve(kN); t_can.reserve(kN); t_estop.reserve(200);

    TeachingOperationCreateRequest creq{}; creq.request_id = "rq_t"; creq.idempotency_key = "ik_t";
    creq.raw_semantic_flow_json = GoldenFlowB22Json(); creq.world = rig.world; creq.catalog = rig.catalog; creq.now_monotonic_ns = kBaseNowNs;

    // Measure Create (with full cryptographic world+catalog digest integrity) + GetState + IllegalReject + CancelSync
    for (int i = -kWarm; i < kN; ++i) {
        TeachingOperationStateView v{}; TeachingOperationCancelResult cr{}; TeachingOperationPreviewAccepted pa{};
        const auto a0 = std::chrono::steady_clock::now();
        ASSERT_EQ(mgr.CreateOperation(teach, creq, v), TeachingOperationStatus::OK);
        const auto a1 = std::chrono::steady_clock::now();
        ASSERT_EQ(mgr.GetOperationState(teach, v.operation_id, v), TeachingOperationStatus::OK);
        TeachingOperationPreviewRequest preq{}; preq.operation_id = v.operation_id; preq.request_id = "rq_p"; preq.idempotency_key = "ik_p"; preq.context = rig.ctx_fast;
        const auto a2 = std::chrono::steady_clock::now();
        EXPECT_EQ(mgr.PreviewOperation(teach, preq, pa), TeachingOperationStatus::INVALID_OPERATION_STATE);
        const auto a3 = std::chrono::steady_clock::now();
        ASSERT_EQ(mgr.CancelOperation(hmi, {v.operation_id, "rq_x", "ik_x", "TIM_CAN", kBaseNowNs}, cr), TeachingOperationStatus::OK);
        const auto a4 = std::chrono::steady_clock::now();
        if (i >= 0) {
            t_create.push_back(std::chrono::duration<double, std::micro>(a1 - a0).count());
            t_get.push_back(std::chrono::duration<double, std::micro>(a2 - a1).count());
            t_rej.push_back(std::chrono::duration<double, std::micro>(a3 - a2).count());
            t_can.push_back(std::chrono::duration<double, std::micro>(a4 - a3).count());
        }
    }

    // Measure OnSafetyInterlock across 16 concurrent active operations
    for (int i = -10; i < 200; ++i) {
        for (int k = 0; k < 16; ++k) { TeachingOperationStateView v{}; ASSERT_EQ(mgr.CreateOperation(teach, creq, v), TeachingOperationStatus::OK); }
        const auto e0 = std::chrono::steady_clock::now();
        const std::size_t n = mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, kBaseNowNs, "TIM_ESTOP");
        const auto e1 = std::chrono::steady_clock::now();
        EXPECT_EQ(n, 16u);
        if (i >= 0) { t_estop.push_back(std::chrono::duration<double, std::micro>(e1 - e0).count()); }
    }

    const double cr_p50 = pct(t_create, 0.50), cr_p99 = pct(t_create, 0.99);
    const double gs_p50 = pct(t_get, 0.50), gs_p99 = pct(t_get, 0.99);
    const double rj_p50 = pct(t_rej, 0.50), rj_p99 = pct(t_rej, 0.99);
    const double cn_p50 = pct(t_can, 0.50), cn_p99 = pct(t_can, 0.99);
    const double es_p50 = pct(t_estop, 0.50), es_p99 = pct(t_estop, 0.99);
    std::cout << "[CF08_TIMING] create_p50_us=" << cr_p50 << " create_p99_us=" << cr_p99
              << " get_state_p50_us=" << gs_p50 << " get_state_p99_us=" << gs_p99
              << " illegal_rej_p50_us=" << rj_p50 << " illegal_rej_p99_us=" << rj_p99
              << " cancel_p50_us=" << cn_p50 << " cancel_p99_us=" << cn_p99
              << " estop16_p50_us=" << es_p50 << " estop16_p99_us=" << es_p99 << "\n";

    EXPECT_LT(cr_p50, 2500.0); EXPECT_LT(cr_p99, 15000.0);
    EXPECT_LT(gs_p50, 10.0);   EXPECT_LT(gs_p99, 50.0);
    EXPECT_LT(rj_p50, 10.0);   EXPECT_LT(rj_p99, 50.0);
    EXPECT_LT(cn_p50, 20.0);   EXPECT_LT(cn_p99, 100.0);
    EXPECT_LT(es_p50, 50.0);   EXPECT_LT(es_p99, 250.0);
}

}  // namespace
}  // namespace robotcontroller::exec
