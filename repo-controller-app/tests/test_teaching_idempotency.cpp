// 4-group R3 verification suite for AI-TEACH-01-CF08B:
// TeachingIdempotencyStore & Operation Deduplication Barrier (D1-A / D2-A / D3-A).
#include "robotcontroller/exec/TeachingIdempotencyStore.hpp"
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
#include <map>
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
using St = TeachingOperationState;
using Act = TeachingOperationAction;
using Res = TeachingOperationStatus;
using ISt = TeachingIdempotencyStatus;
using ESt = TeachingIdempotencyEntryState;

static_assert(!std::is_copy_constructible_v<TeachingIdempotencyStore>);
static_assert(!std::is_copy_assignable_v<TeachingIdempotencyStore>);
static_assert(!std::is_move_constructible_v<TeachingIdempotencyStore>);
static_assert(!std::is_move_assignable_v<TeachingIdempotencyStore>);
static_assert(noexcept(ToString(ISt::OK)));
static_assert(noexcept(ToString(ESt::COMMITTED)));
static_assert(noexcept(ToString(Res::IDEMPOTENCY_CONFLICT)));

constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kBaseNowNs = 2000000000000ULL;
std::atomic<uint64_t> g_dir_seq{1ULL};
std::atomic<uint64_t> g_req_seq{1ULL};

std::string NextId(const char* pfx) { return std::string(pfx) + "_" + std::to_string(g_req_seq.fetch_add(1ULL, std::memory_order_relaxed)); }
std::string FixturePath(const char* rel) { return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string(); }

std::filesystem::path MakeScratchDir(std::string_view tag) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "cf08b_idem";
    std::error_code ec; std::filesystem::create_directories(base, ec);
    const uint64_t id = g_dir_seq.fetch_add(1ULL, std::memory_order_relaxed);
    const auto now_ns = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto dir = base / (std::string(tag) + "_" + std::to_string(id) + "_" + std::to_string(now_ns));
    std::filesystem::create_directories(dir, ec);
    return dir;
}

bool ReadFileRaw(const std::filesystem::path& path, std::string& out) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) { return false; }
    std::ostringstream oss; oss << ifs.rdbuf(); out = oss.str(); return true;
}

bool WriteFileRaw(const std::filesystem::path& path, std::string_view data) {
    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open()) { return false; }
    ofs.write(data.data(), static_cast<std::streamsize>(data.size()));
    return ofs.good();
}

struct JoinGuard {
    std::vector<std::thread> threads;
    ~JoinGuard() { for (auto& t : threads) { if (t.joinable()) { t.join(); } } }
};

std::string MakeHex64(char ch, char tail = 'a') {
    std::string s(64u, ch); s[63u] = tail; return s;
}

const char* GoldenFlowJson() {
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

const char* AltFlowJson() {
    return R"({
  "schema_version": "semantic-skill-flow/1.0",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "catalog_id": "welding_mvp",
  "catalog_revision": 1,
  "nodes": [
    {"node_id": "n1", "skill_id": "SelectSeam", "version": "1.0",
     "args": {"workpiece_ref": "part_A", "seam_ref": "S1", "recipe_ref": "mig_steel"}},
    {"node_id": "n2", "skill_id": "MoveToApprovedPose", "version": "1.0",
     "args": {"pose_ref": "S1_entry"}},
    {"node_id": "n3", "skill_id": "FollowSeam", "version": "1.0",
     "args": {"seam_ref": "S1"}},
    {"node_id": "n4", "skill_id": "MoveToApprovedPose", "version": "1.0",
     "args": {"pose_ref": "S1_exit"}}
  ]
})";
}

welding::WeldRecipe MakeValidRecipe(const char* id = "mig_steel") {
    welding::WeldRecipe r{}; r.recipe_id = id; r.wire_feed_mm_min = 6000.0; r.voltage_v = 20.5; r.current_a = 175.0;
    r.travel_speed_mm_s = 220.0; r.preflow_ns = 5000000ULL; r.ignition_timeout_ns = 100000000ULL;
    r.crater_fill_ns = 5000000ULL; r.crater_wire_feed_mm_min = 3200.0; r.crater_voltage_v = 16.5;
    r.postflow_ns = 5000000ULL; r.arc_loss_timeout_ns = 25000000ULL; r.stale_feedback_ns = 15000000ULL;
    return r;
}

struct BlockingReplayBackend final : public ITeachingReplayBackend {
    mutable std::mutex mtx;
    std::condition_variable cv;
    std::vector<std::string> started_ops, stopped_ops;
    bool block_on_start = false;
    bool entered_start = false;
    bool release_start = false;
    bool fail_start = false;

    Res StartVerifiedReplay(std::string_view op_id, const TeachingPreviewArtifactHandle& art,
                            const TeachingApprovalTransaction& tx, std::string* out_detail) noexcept override {
        try {
            std::unique_lock<std::mutex> lk(mtx);
            if (fail_start || !art || tx.state != TeachingApprovalState::APPROVED) {
                if (out_detail) { *out_detail = "mock_replay_rejected"; }
                return Res::REPLAY_REJECTED;
            }
            started_ops.emplace_back(op_id);
            if (block_on_start) {
                entered_start = true;
                cv.notify_all();
                cv.wait(lk, [&] { return release_start; });
            }
            return Res::OK;
        } catch (...) { return Res::INTERNAL_ERROR; }
    }
    Res RequestStopReplay(std::string_view op_id, std::string* out_detail) noexcept override {
        try {
            std::lock_guard<std::mutex> lk(mtx);
            stopped_ops.emplace_back(op_id);
            if (out_detail) { *out_detail = "STOP_REQUESTED"; }
            return Res::OK;
        } catch (...) { return Res::INTERNAL_ERROR; }
    }
    bool WaitEnteredStart(uint32_t timeout_ms = 5000u) {
        std::unique_lock<std::mutex> lk(mtx);
        return cv.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] { return entered_start; });
    }
    void ReleaseStart() {
        { std::lock_guard<std::mutex> lk(mtx); release_start = true; }
        cv.notify_all();
    }
    std::size_t StartedCount() const { std::lock_guard<std::mutex> lk(mtx); return started_ops.size(); }
    std::size_t StoppedCount() const { std::lock_guard<std::mutex> lk(mtx); return stopped_ops.size(); }
};

struct FaultInjectStorageOps final : public ITeachingJournalStorageOps {
    mutable std::mutex mtx;
    TeachingJournalStage fail_stage = TeachingJournalStage::NONE;
    TeachingJournalStatus fail_status = TeachingJournalStatus::DISK_FULL;
    std::atomic<uint64_t> append_calls{0ULL};
    TeachingJournalStatus AppendAndSync(TeachingJournalStage st, const std::filesystem::path& p, std::string_view bytes, std::string* out_det) noexcept override {
        append_calls.fetch_add(1ULL, std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lk(mtx);
            if (fail_stage != TeachingJournalStage::NONE && (fail_stage == st || fail_stage == TeachingJournalStage::RECOVERY_ROTATE)) {
                if (out_det) { *out_det = "injected_disk_full"; }
                return fail_status;
            }
        }
        return TeachingTransactionJournal::DefaultOsStorageOps().AppendAndSync(st, p, bytes, out_det);
    }
    TeachingJournalStatus WriteAtomicAndSync(TeachingJournalStage st, const std::filesystem::path& p, std::string_view bytes, std::string* out_det) noexcept override {
        {
            std::lock_guard<std::mutex> lk(mtx);
            if (fail_stage != TeachingJournalStage::NONE && fail_stage == st) {
                if (out_det) { *out_det = "injected_disk_full"; }
                return fail_status;
            }
        }
        return TeachingTransactionJournal::DefaultOsStorageOps().WriteAtomicAndSync(st, p, bytes, out_det);
    }
    TeachingJournalStatus ReadRegularFile(const std::filesystem::path& p, std::size_t max_b, std::string& out_b, std::string* out_det) noexcept override {
        return TeachingTransactionJournal::DefaultOsStorageOps().ReadRegularFile(p, max_b, out_b, out_det);
    }
    TeachingJournalStatus MoveToQuarantine(const std::filesystem::path& s, const std::filesystem::path& d, std::string* out_det) noexcept override {
        return TeachingTransactionJournal::DefaultOsStorageOps().MoveToQuarantine(s, d, out_det);
    }
};

struct Cf08bRig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    jobs::ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{}, q_near{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets_fast{};
    TeachingWorldHandle world{}, world_rev43{};
    TeachingPreviewContextHandle ctx_fast{}, ctx_slow{}, ctx_rev43{};
    std::string init_error{};

    bool Init() {
        const auto ls = robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg);
        if (!ls.ok) { init_error = ls.message; return false; }
        tool = {"torch_std", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
        tool_snap = {tool.tcp_id, tool.frame_id, tool.tcp_xyz_mm, tool.tcp_rpy_rad};
        q_home = BuildPackageHomeJoints11(pkg);
        if (!ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home)) { init_error = "FK failed"; return false; }
        std::string raw_world;
        if (!ReadFileRaw(FixturePath("teaching/verified-workcell-b22.json"), raw_world) || raw_world.empty()) { init_error = "read b22 failed"; return false; }
        auto bj = nlohmann::json::parse(raw_world, nullptr, false);
        if (!bj.is_object()) { init_error = "parse b22 failed"; return false; }
        std::string det;
        TeachingWorldValidationPolicy pol{}; pol.require_sim_phase1 = true; pol.require_fixture = true; pol.require_clamp = true;
        if (BuildVerifiedTeachingWorldSnapshot(raw_world, kCapNs, pol, world, &det) != TeachingWorldStatus::OK) { init_error = det; return false; }
        nominal_wp_tf = world->frames[0].transform_parent_to_frame;
        auto j43 = bj; j43["revision"] = 43; j43["snapshot"]["scene_revision"] = 43;
        if (BuildVerifiedTeachingWorldSnapshot(j43.dump(), kCapNs, pol, world_rev43, &det) != TeachingWorldStatus::OK) { init_error = det; return false; }
        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }

        TeachingApprovedAssetsInput ai{};
        ai.recipes.push_back(MakeValidRecipe("mig_steel"));
        ai.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 220.0});
        ai.poses.push_back({"S1_exit", "wp_b22", {8.0, 0.0, 2.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 220.0});
        ai.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {6.5, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {8.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        if (BuildVerifiedTeachingApprovedAssets(ai, assets_fast, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(world, assets_fast, 8u, 25.0, q_home), ctx_slow, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }

        q_near = q_home;
        LoweredTeachingProgram lo{}; SemanticLoweringOptions lopt{}; lopt.require_sim_phase1 = true;
        if (ResolveAndLowerSemanticSkillFlow(GoldenFlowJson(), *world, *catalog, *assets_fast, lopt, lo, &det) == SemanticResolveStatus::OK) {
            for (const auto& blk : lo.burst_ir.blocks) {
                if (blk.kind == IrBlockKind::MOTION_BURST && !blk.motion_segments.empty()) {
                    BurstPreflightContext pctx{pkg, tool_snap, q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL,
                        {}, &ctx_slow->zones, nullptr, SceneRequirement::REQUIRED_VERIFIED_WORLD, world,
                        TeachingWorldRuntimeCheck{true, true, true, kCapNs + 1000000ULL, 10000000000ULL, world->revision,
                            world->calibration_revision, world->world_id, world->world_sha256, world->snapshot_sha256,
                            world->scene_geometry_hash, {"part_A", "fixture_B", "clamp_C"}}};
                    BurstPreflightResult pf{};
                    if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) == BurstPreflightStatus::OK && pf.samples.size() > 25u) {
                        std::copy_n(pf.samples[pf.samples.size() - 25u].q_rad, 11u, q_near.begin());
                    }
                    break;
                }
            }
        }
        auto cin_fast = MakeCtxIn(world, assets_fast, 1u, 100.0, q_near);
        cin_fast.envelope = {1.0, 1.0, 1.0, 0.5, 0.5, 0.5};
        if (BuildVerifiedTeachingPreviewContext(cin_fast, ctx_fast, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(world_rev43, assets_fast, 1u, 100.0, q_near), ctx_rev43, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }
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

const Cf08bRig& GetRig() {
    static Cf08bRig rig;
    static bool ok = rig.Init();
    EXPECT_TRUE(ok) << rig.init_error;
    return rig;
}

TeachingOperationCaller MakeTeach(std::string sess = "teach_s1", std::string cid = "teach_mcp_1") {
    return {true, TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, std::move(cid), std::move(sess)};
}
TeachingOperationCaller MakeHmi(std::string sess = "hmi_s1", std::string cid = "hmi_cobot_1",
                                TeachingHmiPrincipalKind k = TeachingHmiPrincipalKind::HMI_COBOT) {
    return {true, k, std::move(cid), std::move(sess)};
}
TeachingApprovalLiveSnapshot MakeLive(const TeachingOperationCaller& hmi, const TeachingPreviewArtifact& art,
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
                  St wanted, TeachingOperationStateView& out_view, uint32_t timeout_ms = 10000u) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (mgr.GetOperationState(caller, op_id, out_view) == Res::OK && out_view.execution_state == wanted) { return true; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    (void)mgr.GetOperationState(caller, op_id, out_view);
    return out_view.execution_state == wanted;
}

TeachingOperationPreviewRequest MakePreviewReq(std::string op_id, std::string req_id, std::string idem_key, TeachingPreviewContextHandle ctx) {
    TeachingOperationPreviewRequest r{};
    r.operation_id = std::move(op_id); r.request_id = std::move(req_id); r.idempotency_key = std::move(idem_key); r.context = std::move(ctx);
    return r;
}

std::string AdvanceToPreviewReady(const Cf08bRig& rig, TeachingOperationManager& mgr, const TeachingOperationCaller& teach,
                                  const TeachingOperationCaller& hmi, TeachingPreviewArtifactHandle& out_art,
                                  const TeachingPreviewContextHandle& ctx) {
    TeachingOperationStateView sv{}; std::string det;
    TeachingOperationCreateRequest cr{NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs};
    EXPECT_EQ(mgr.CreateOperation(teach, cr, sv, &det), Res::OK) << det;
    const std::string op_id = sv.operation_id;
    TeachingOperationValidateRequest vr{op_id, NextId("rq"), NextId("ik"), "teach_sim_program", "TEACH_SIM", ctx};
    EXPECT_EQ(mgr.ValidateOperation(teach, vr, sv, &det), Res::OK) << det;
    TeachingOperationPreviewRequest pr = MakePreviewReq(op_id, NextId("rq"), NextId("ik"), ctx);
    TeachingOperationPreviewAccepted acc{};
    EXPECT_EQ(mgr.PreviewOperation(teach, pr, acc, &det), Res::ACCEPTED) << det;
    EXPECT_TRUE(WaitForState(mgr, teach, op_id, St::PREVIEW_READY, sv));
    EXPECT_EQ(mgr.GetPreviewArtifact(hmi, op_id, out_art, &det), Res::OK) << det;
    return op_id;
}

// =============================================================================
// 1. UNIT — FULL 8-ACTION DEDUP, SIDE-EFFECT COUNTERS == 1, ZERO-SECRET REPLAY
// =============================================================================
TEST(TeachingIdempotencyTest, UnitFull8ActionLifecycleDedupAndZeroSecretReplay) {
    const auto& rig = GetRig();
    const auto dir = MakeScratchDir("unit_8actions");
    const auto jdir = dir / "approval_journal";
    const auto idir = dir / "idem_store";
    EXPECT_STREQ(ToString(Res::IDEMPOTENCY_CONFLICT), "IDEMPOTENCY_CONFLICT");

    TeachingPreviewWorker worker;
    TeachingTransactionJournal journal(jdir);
    TeachingJournalRecoveryReport jrep{};
    ASSERT_EQ(journal.Recover(10ULL, jrep), TeachingJournalStatus::OK);
    TeachingApprovalTransactionManager am(&journal);
    BlockingReplayBackend replay;
    TeachingIdempotencyStore idem(idir);
    TeachingIdempotencyRecoveryReport irep{};
    ASSERT_EQ(idem.Recover(10ULL, irep), ISt::OK);
    ASSERT_FALSE(irep.auto_replay_authorized);
    TeachingOperationManager mgr(&worker, &am, &journal, &replay, &idem);

    const auto teach = MakeTeach();
    const auto hmi = MakeHmi();
    std::string det;

    // 1) CREATE dedup (varying request_id & now_monotonic_ns)
    TeachingOperationCreateRequest cr1{"req_c1", "idem_create_1", GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs};
    TeachingOperationStateView v1{}, v2{};
    ASSERT_EQ(mgr.CreateOperation(teach, cr1, v1, &det), Res::OK) << det;
    cr1.request_id = "req_c2"; cr1.now_monotonic_ns = kBaseNowNs + 999999ULL;
    ASSERT_EQ(mgr.CreateOperation(teach, cr1, v2, &det), Res::OK) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
    EXPECT_EQ(v2.operation_id, v1.operation_id);
    EXPECT_FALSE(v2.auto_replay_authorized);
    const std::string op1 = v1.operation_id;

    // 2) VALIDATE dedup — rebuilt context with later now_monotonic_ns MUST replay (F2), mutated envelope MUST conflict!
    auto cin_t2 = rig.MakeCtxIn(rig.world, rig.assets_fast, 1u, 100.0, rig.q_near);
    cin_t2.envelope = {1.0, 1.0, 1.0, 0.5, 0.5, 0.5};
    cin_t2.now_monotonic_ns += 500000000ULL;
    TeachingPreviewContextHandle ctx_fast_t2;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_t2, ctx_fast_t2, &det), TeachingPreviewStatus::OK) << det;
    ASSERT_NE(ctx_fast_t2->context_integrity_sha256, rig.ctx_fast->context_integrity_sha256);
    auto cin_mod = cin_t2; cin_mod.envelope.dx_max_mm = 2.5;
    TeachingPreviewContextHandle ctx_fast_mod;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_mod, ctx_fast_mod, &det), TeachingPreviewStatus::OK) << det;
    auto cin_cp = cin_t2; cin_cp.collision_policy.safety_margin_mm = 20.0; cin_cp.collision_policy.floor_z_mm = -200.0; cin_cp.collision_policy.substeps_per_segment = 2u;
    TeachingPreviewContextHandle ctx_fast_cp;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_cp, ctx_fast_cp, &det), TeachingPreviewStatus::OK) << det;

    TeachingOperationValidateRequest vr1{op1, "req_v1", "idem_val_1", "teach_sim_program", "TEACH_SIM", rig.ctx_fast};
    ASSERT_EQ(mgr.ValidateOperation(teach, vr1, v1, &det), Res::OK) << det;
    vr1.request_id = "req_v2"; vr1.context = ctx_fast_t2;
    ASSERT_EQ(mgr.ValidateOperation(teach, vr1, v2, &det), Res::OK) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
    EXPECT_EQ(v2.execution_state, St::VALIDATED);
    EXPECT_EQ(v2.draft_sha256, v1.draft_sha256);
    vr1.request_id = "req_v3"; vr1.context = ctx_fast_mod;
    EXPECT_EQ(mgr.ValidateOperation(teach, vr1, v2, &det), Res::IDEMPOTENCY_CONFLICT);
    vr1.request_id = "req_v4"; vr1.context = ctx_fast_cp;
    EXPECT_EQ(mgr.ValidateOperation(teach, vr1, v2, &det), Res::IDEMPOTENCY_CONFLICT);

    // 3) PREVIEW dedup (side-effect counter: worker.submitted_count == 1; later now_monotonic_ns replays!)
    TeachingOperationPreviewRequest pr1 = MakePreviewReq(op1, "req_p1", "idem_prev_1", rig.ctx_fast);
    TeachingOperationPreviewAccepted acc1{}, acc2{};
    ASSERT_EQ(mgr.PreviewOperation(teach, pr1, acc1, &det), Res::ACCEPTED) << det;
    ASSERT_TRUE(WaitForState(mgr, teach, op1, St::PREVIEW_READY, v1));
    const auto sub_before = worker.GetStats().submitted_count;
    pr1.request_id = "req_p2"; pr1.context = ctx_fast_t2;
    ASSERT_EQ(mgr.PreviewOperation(teach, pr1, acc2, &det), Res::ACCEPTED) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
    EXPECT_EQ(acc2.operation_id, op1);
    EXPECT_EQ(worker.GetStats().submitted_count, sub_before);
    EXPECT_EQ(sub_before, 1ULL);
    pr1.request_id = "req_p3"; pr1.context = ctx_fast_mod;
    EXPECT_EQ(mgr.PreviewOperation(teach, pr1, acc2, &det), Res::IDEMPOTENCY_CONFLICT);
    pr1.request_id = "req_p4"; pr1.context = ctx_fast_cp;
    EXPECT_EQ(mgr.PreviewOperation(teach, pr1, acc2, &det), Res::IDEMPOTENCY_CONFLICT);
    EXPECT_EQ(worker.GetStats().submitted_count, 1ULL);

    TeachingPreviewArtifactHandle art1;
    ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op1, art1, &det), Res::OK) << det;
    auto live = MakeLive(hmi, *art1, kBaseNowNs + 10000ULL, 10ULL);

    // 4) BEGIN_APPROVAL dedup — ZERO-SECRET REPLAY (§3.10.2)
    TeachingOperationBeginApprovalRequest br1{op1, "req_b1", "idem_beg_1", "tpl_seam_v1", art1->preview_hash, 1ULL, kDefaultTeachingApprovalTtlNs};
    TeachingApprovalBeginResult beg1{}, beg2{};
    ASSERT_EQ(mgr.BeginApproval(hmi, br1, live, beg1, &v1, &det), Res::OK) << det;
    ASSERT_FALSE(beg1.one_time_challenge.empty());
    const std::string secret_challenge = beg1.one_time_challenge;
    br1.request_id = "req_b2";
    live.now_monotonic_ns += 5000ULL; live.mastership_remaining_ttl_ms = 4200ULL;
    ASSERT_EQ(mgr.BeginApproval(hmi, br1, live, beg2, &v2, &det), Res::OK) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY_NO_SECRET_CHALLENGE");
    EXPECT_TRUE(beg2.one_time_challenge.empty());
    EXPECT_EQ(beg2.transaction.approval_id, beg1.transaction.approval_id);
    EXPECT_EQ(v2.execution_state, St::REVIEW_OPEN);

    // 5) COMMIT_APPROVAL dedup — succeeds AFTER one_time_challenge was consumed, ZERO secret on disk!
    TeachingOperationCommitApprovalRequest cm1{op1, "req_cm1", "idem_com_1", beg1.transaction.approval_id, art1->preview_hash, secret_challenge, 1ULL};
    TeachingApprovalTransaction tx1{}, tx2{};
    ASSERT_EQ(mgr.CommitApproval(hmi, cm1, live, tx1, &v1, &det), Res::OK) << det;
    ASSERT_EQ(v1.execution_state, St::APPROVED_SIM);
    const std::size_t jframes_before = journal.ListRecords().size();
    cm1.request_id = "req_cm2"; live.now_monotonic_ns += 5000ULL;
    ASSERT_EQ(mgr.CommitApproval(hmi, cm1, live, tx2, &v2, &det), Res::OK) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
    EXPECT_EQ(tx2.approval_id, tx1.approval_id);
    EXPECT_EQ(tx2.audit_receipt_id, tx1.audit_receipt_id);
    EXPECT_EQ(journal.ListRecords().size(), jframes_before);

    // Verify ZERO plaintext challenge / secret keys anywhere in idempotency_journal.jsonl & approval_journal.jsonl
    std::string raw_idem_j, raw_app_j;
    ASSERT_TRUE(ReadFileRaw(idir / "idempotency_journal.jsonl", raw_idem_j));
    ASSERT_TRUE(ReadFileRaw(jdir / "approval_journal.jsonl", raw_app_j));
    EXPECT_EQ(raw_idem_j.find(secret_challenge), std::string::npos);
    EXPECT_EQ(raw_app_j.find(secret_challenge), std::string::npos);
    EXPECT_EQ(raw_idem_j.find("one_time_challenge"), std::string::npos);
    EXPECT_EQ(raw_idem_j.find("mastership_token"), std::string::npos);
    EXPECT_EQ(raw_idem_j.find("raw_semantic_flow_json"), std::string::npos);

    // 6) START_SIMULATION dedup (side-effect counter: replay.StartedCount() == 1)
    TeachingOperationStartRequest sr1{op1, "req_s1", "idem_sim_1", tx1.approval_id, art1->preview_hash};
    ASSERT_EQ(mgr.StartSimulation(hmi, sr1, live, v1, &det), Res::OK) << det;
    ASSERT_EQ(v1.execution_state, St::REPLAYING);
    ASSERT_EQ(replay.StartedCount(), 1u);
    sr1.request_id = "req_s2"; live.now_monotonic_ns += 5000ULL;
    ASSERT_EQ(mgr.StartSimulation(hmi, sr1, live, v2, &det), Res::OK) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
    EXPECT_EQ(replay.StartedCount(), 1u);
    EXPECT_EQ(v2.execution_state, St::REPLAYING);

    // 7) CANCEL dedup (side-effect counter: replay.StoppedCount() == 1)
    TeachingOperationCancelRequest can1{op1, "req_x1", "idem_can_1", "OPERATOR_ABORT", live.now_monotonic_ns};
    TeachingOperationCancelResult cx1{}, cx2{};
    ASSERT_EQ(mgr.CancelOperation(hmi, can1, cx1, &det), Res::ACCEPTED) << det;
    EXPECT_EQ(cx1.execution_state, St::CANCELLING);
    EXPECT_EQ(replay.StoppedCount(), 1u);
    can1.request_id = "req_x2"; can1.now_monotonic_ns += 5000ULL;
    ASSERT_EQ(mgr.CancelOperation(hmi, can1, cx2, &det), Res::ACCEPTED) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
    EXPECT_EQ(replay.StoppedCount(), 1u);
    ASSERT_EQ(mgr.AcknowledgeReplayStopped(op1, &det), Res::OK);
    ASSERT_EQ(mgr.CancelOperation(hmi, can1, cx2, &det), Res::OK);
    EXPECT_EQ(cx2.execution_state, St::CANCELLED);
    EXPECT_TRUE(cx2.terminal);
    EXPECT_EQ(replay.StoppedCount(), 1u);

    // 8) REJECT_APPROVAL dedup on op2
    TeachingPreviewArtifactHandle art2;
    const std::string op2 = AdvanceToPreviewReady(rig, mgr, teach, hmi, art2, rig.ctx_fast);
    auto live2 = MakeLive(hmi, *art2, kBaseNowNs + 50000ULL, 10ULL);
    TeachingApprovalBeginResult beg_r{};
    ASSERT_EQ(mgr.BeginApproval(hmi, {op2, NextId("rq"), NextId("ik"), "tpl_r1", art2->preview_hash, 1ULL}, live2, beg_r, &v1, &det), Res::OK) << det;
    TeachingOperationRejectApprovalRequest rj1{op2, "req_rj1", "idem_rej_1", beg_r.transaction.approval_id, "OPERATOR_DECLINED"};
    TeachingApprovalTransaction rtx1{}, rtx2{};
    ASSERT_EQ(mgr.RejectApproval(hmi, rj1, live2, rtx1, &v1, &det), Res::OK) << det;
    EXPECT_EQ(v1.execution_state, St::REJECTED);
    rj1.request_id = "req_rj2"; live2.now_monotonic_ns += 1000ULL;
    ASSERT_EQ(mgr.RejectApproval(hmi, rj1, live2, rtx2, &v2, &det), Res::OK) << det;
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
    EXPECT_EQ(rtx2.state, TeachingApprovalState::REJECTED);
    EXPECT_EQ(v2.execution_state, St::REJECTED);
    EXPECT_GE(idem.GetStats().replay_hit_count, 9ULL);
}

// =============================================================================
// 2. UNIT — CONFLICT ALL 8 ACTIONS + AUDIT + ANTI-ORACLE + NON-MUTATING ABORT
// =============================================================================
TEST(TeachingIdempotencyTest, UnitConflictAll8ActionsAntiOracleAndNonMutatingAbort) {
    const auto& rig = GetRig();
    const auto dir = MakeScratchDir("unit_conflict");
    const auto jdir = dir / "approval_journal";
    const auto idir = dir / "idem_store";

    TeachingPreviewWorker worker;
    TeachingTransactionJournal journal(jdir);
    TeachingJournalRecoveryReport jrep{};
    ASSERT_EQ(journal.Recover(10ULL, jrep), TeachingJournalStatus::OK);
    TeachingApprovalTransactionManager am(&journal);
    BlockingReplayBackend replay;
    TeachingIdempotencyStore idem(idir);
    TeachingIdempotencyRecoveryReport irep{};
    ASSERT_EQ(idem.Recover(10ULL, irep), ISt::OK);
    TeachingOperationManager mgr(&worker, &am, &journal, &replay, &idem);

    const auto teach = MakeTeach("sess_A", "teach_A");
    const auto teach_b = MakeTeach("sess_B", "teach_B");
    const auto hmi = MakeHmi("hmi_A", "hmi_cobot_A");
    std::string det;
    TeachingOperationStateView sv{};

    // Commit all 8 actions first, then mutate a business field with SAME idempotency_key -> IDEMPOTENCY_CONFLICT!
    TeachingOperationCreateRequest cr{"rq1", "k_create", GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs};
    ASSERT_EQ(mgr.CreateOperation(teach, cr, sv, &det), Res::OK);
    const std::string op1 = sv.operation_id;
    cr.request_id = "rq2"; cr.raw_semantic_flow_json = AltFlowJson();
    EXPECT_EQ(mgr.CreateOperation(teach, cr, sv, &det), Res::IDEMPOTENCY_CONFLICT);

    TeachingOperationValidateRequest vr{op1, "rq3", "k_val", "teach_sim_program", "TEACH_SIM", rig.ctx_fast};
    ASSERT_EQ(mgr.ValidateOperation(teach, vr, sv, &det), Res::OK);
    vr.request_id = "rq4"; vr.program_id = "other_program";
    EXPECT_EQ(mgr.ValidateOperation(teach, vr, sv, &det), Res::IDEMPOTENCY_CONFLICT);

    TeachingOperationPreviewRequest pr = MakePreviewReq(op1, "rq5", "k_prev", rig.ctx_fast);
    TeachingOperationPreviewAccepted acc{};
    ASSERT_EQ(mgr.PreviewOperation(teach, pr, acc, &det), Res::ACCEPTED);
    ASSERT_TRUE(WaitForState(mgr, teach, op1, St::PREVIEW_READY, sv));
    pr.request_id = "rq6"; pr.allow_repairable = true;
    EXPECT_EQ(mgr.PreviewOperation(teach, pr, acc, &det), Res::IDEMPOTENCY_CONFLICT);
    EXPECT_EQ(worker.GetStats().submitted_count, 1ULL);

    TeachingPreviewArtifactHandle art1;
    ASSERT_EQ(mgr.GetPreviewArtifact(hmi, op1, art1, &det), Res::OK);
    auto live = MakeLive(hmi, *art1, kBaseNowNs + 20000ULL, 10ULL);

    TeachingOperationBeginApprovalRequest br{op1, "rq7", "k_beg", "tpl_1", art1->preview_hash, 1ULL, kDefaultTeachingApprovalTtlNs};
    TeachingApprovalBeginResult beg{}, beg_bad{};
    ASSERT_EQ(mgr.BeginApproval(hmi, br, live, beg, &sv, &det), Res::OK);
    br.request_id = "rq8"; br.requested_ttl_ns = kMinTeachingApprovalTtlNs;
    EXPECT_EQ(mgr.BeginApproval(hmi, br, live, beg_bad, &sv, &det), Res::IDEMPOTENCY_CONFLICT);
    EXPECT_TRUE(beg_bad.one_time_challenge.empty());

    // Non-mutating CommitApproval failure (wrong challenge attempt 1) MUST abort slot so valid retry with SAME key succeeds!
    TeachingOperationCommitApprovalRequest cm{op1, "rq9", "k_com", beg.transaction.approval_id, art1->preview_hash, "wrong_challenge_1", 1ULL};
    TeachingApprovalTransaction tx{};
    EXPECT_EQ(mgr.CommitApproval(hmi, cm, live, tx, &sv, &det), Res::APPROVAL_FAILED);
    EXPECT_GE(idem.GetStats().aborted_count, 1ULL);
    // Now commit with real challenge under the exact same key k_com -> succeeds!
    TeachingApprovalBeginResult beg_ok{};
    cm.request_id = "rq10"; cm.one_time_challenge = beg.one_time_challenge;
    ASSERT_EQ(mgr.CommitApproval(hmi, cm, live, tx, &sv, &det), Res::OK) << det;
    // Now mutate challenge with SAME key k_com -> IDEMPOTENCY_CONFLICT!
    TeachingApprovalTransaction tx_bad{};
    cm.request_id = "rq11"; cm.one_time_challenge = "mutated_challenge_after_commit";
    EXPECT_EQ(mgr.CommitApproval(hmi, cm, live, tx_bad, &sv, &det), Res::IDEMPOTENCY_CONFLICT);

    TeachingOperationStartRequest sr{op1, "rq12", "k_sim", tx.approval_id, art1->preview_hash};
    ASSERT_EQ(mgr.StartSimulation(hmi, sr, live, sv, &det), Res::OK);
    sr.request_id = "rq13"; sr.expected_preview_hash = MakeHex64('b');
    EXPECT_EQ(mgr.StartSimulation(hmi, sr, live, sv, &det), Res::IDEMPOTENCY_CONFLICT);
    EXPECT_EQ(replay.StartedCount(), 1u);

    TeachingOperationCancelRequest can{op1, "rq14", "k_can", "STOP_A", live.now_monotonic_ns};
    TeachingOperationCancelResult cx{};
    ASSERT_EQ(mgr.CancelOperation(hmi, can, cx, &det), Res::ACCEPTED);
    can.request_id = "rq15"; can.reason_code = "STOP_B";
    EXPECT_EQ(mgr.CancelOperation(hmi, can, cx, &det), Res::IDEMPOTENCY_CONFLICT);
    ASSERT_EQ(mgr.AcknowledgeReplayStopped(op1, &det), Res::OK);

    // 8th conflict: REJECT_APPROVAL
    TeachingPreviewArtifactHandle art2;
    const std::string op2 = AdvanceToPreviewReady(rig, mgr, teach, hmi, art2, rig.ctx_fast);
    auto live2 = MakeLive(hmi, *art2, kBaseNowNs + 60000ULL, 10ULL);
    ASSERT_EQ(mgr.BeginApproval(hmi, {op2, NextId("rq"), NextId("ik"), "tpl_2", art2->preview_hash, 1ULL}, live2, beg_ok, &sv, &det), Res::OK);
    TeachingOperationRejectApprovalRequest rj{op2, "rq16", "k_rej", beg_ok.transaction.approval_id, "REASON_A"};
    ASSERT_EQ(mgr.RejectApproval(hmi, rj, live2, tx, &sv, &det), Res::OK);
    rj.request_id = "rq17"; rj.reason_code = "REASON_B";
    EXPECT_EQ(mgr.RejectApproval(hmi, rj, live2, tx, &sv, &det), Res::IDEMPOTENCY_CONFLICT);
    EXPECT_EQ(idem.GetStats().conflict_count, 8ULL);

    // Verify all 8 IDEM_CONFLICT frames persisted & audited on disk recovery!
    TeachingIdempotencyStore idem_check(idir);
    TeachingIdempotencyRecoveryReport rep_check{};
    ASSERT_EQ(idem_check.Recover(11ULL, rep_check), ISt::OK);
    EXPECT_EQ(rep_check.conflict_audit_count, 8u);

    // Anti-Oracle checks: unauthorized / cross-session / studio spoof MUST reject BEFORE store lookup (conflict_count unchanged = 8)
    TeachingOperationCaller unauth{false, TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "teach_A", "sess_A"};
    EXPECT_EQ(mgr.CreateOperation(unauth, cr, sv, &det), Res::UNAUTHENTICATED_PRINCIPAL);
    EXPECT_EQ(mgr.BeginApproval(teach, br, live, beg_bad, &sv, &det), Res::AUTHORITY_DENIED);
    EXPECT_EQ(mgr.ValidateOperation(teach_b, {op1, "rq_x", "k_val", "other_p", "TEACH_SIM", rig.ctx_fast}, sv, &det), Res::OPERATION_NOT_ACCESSIBLE);
    auto studio_spoof = MakeHmi("hmi_spoof", "studio-evil");
    EXPECT_EQ(mgr.BeginApproval(studio_spoof, br, live, beg_bad, &sv, &det), Res::AUTHORITY_DENIED);
    EXPECT_EQ(idem.GetStats().conflict_count, 8ULL);

    // Non-mutating PREVIEW_BUSY deterministically aborts slot so same key succeeds after worker becomes idle (MINOR-4 / F7)!
    TeachingOperationStateView va{}, vb{};
    ASSERT_EQ(mgr.CreateOperation(teach, {NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, va, &det), Res::OK);
    ASSERT_EQ(mgr.ValidateOperation(teach, {va.operation_id, NextId("rq"), NextId("ik"), "teach_sim_program", "TEACH_SIM", rig.ctx_slow}, va, &det), Res::OK);
    ASSERT_EQ(mgr.CreateOperation(teach, {NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, vb, &det), Res::OK);
    ASSERT_EQ(mgr.ValidateOperation(teach, {vb.operation_id, NextId("rq"), NextId("ik"), "teach_sim_program", "TEACH_SIM", rig.ctx_fast}, vb, &det), Res::OK);
    ASSERT_EQ(mgr.PreviewOperation(teach, MakePreviewReq(va.operation_id, NextId("rq"), NextId("ik"), rig.ctx_slow), acc, &det), Res::ACCEPTED);
    const std::string busy_key = "k_preview_busy_retry";
    const auto busy_st = mgr.PreviewOperation(teach, MakePreviewReq(vb.operation_id, "rq_b1", busy_key, rig.ctx_fast), acc, &det);
    EXPECT_EQ(busy_st, Res::PREVIEW_BUSY) << det;
    ASSERT_TRUE(WaitForState(mgr, teach, va.operation_id, St::PREVIEW_READY, va));
    ASSERT_EQ(mgr.PreviewOperation(teach, MakePreviewReq(vb.operation_id, "rq_b2", busy_key, rig.ctx_fast), acc, &det), Res::ACCEPTED);
    ASSERT_TRUE(WaitForState(mgr, teach, vb.operation_id, St::PREVIEW_READY, vb));

    // MAJOR-4 regression: RejectApproval with reason_code containing secret keyword ("bad_passcode") MUST NOT half-commit & brick durable store!
    {
        TeachingPreviewArtifactHandle art_p;
        ASSERT_EQ(mgr.GetPreviewArtifact(hmi, vb.operation_id, art_p, &det), Res::OK);
        auto lp = MakeLive(hmi, *art_p, kBaseNowNs + 75000ULL, 10ULL);
        TeachingApprovalBeginResult bp{}; TeachingApprovalTransaction rtp{};
        ASSERT_EQ(mgr.BeginApproval(hmi, {vb.operation_id, NextId("rq"), NextId("ik"), "tpl_p", art_p->preview_hash, 1ULL}, lp, bp, &sv, &det), Res::OK);
        EXPECT_EQ(mgr.RejectApproval(hmi, {vb.operation_id, NextId("rq"), "k_rej_sec_kw", bp.transaction.approval_id, "bad_passcode"}, lp, rtp, &sv, &det), Res::OK) << det;
        EXPECT_FALSE(idem.IsRecoveryRequired());
        EXPECT_FALSE(mgr.IsRecoveryRequired());
        std::string raw_ij; ASSERT_TRUE(ReadFileRaw(idir / "idempotency_journal.jsonl", raw_ij));
        EXPECT_EQ(raw_ij.find("passcode"), std::string::npos);
    }

    // WORLD_OR_CATALOG_DRIFT replay fidelity (replays WORLD_OR_CATALOG_DRIFT, not SAFETY_INTERLOCK_BLOCKED!)
    TeachingOperationStateView vd{};
    ASSERT_EQ(mgr.CreateOperation(teach, {NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, vd, &det), Res::OK);
    TeachingOperationValidateRequest vdrift{vd.operation_id, "rq_d1", "k_drift_1", "teach_sim_program", "TEACH_SIM", rig.ctx_rev43};
    EXPECT_EQ(mgr.ValidateOperation(teach, vdrift, vd, &det), Res::WORLD_OR_CATALOG_DRIFT);
    EXPECT_EQ(vd.execution_state, St::INVALIDATED);
    vdrift.request_id = "rq_d2";
    EXPECT_EQ(mgr.ValidateOperation(teach, vdrift, vd, &det), Res::WORLD_OR_CATALOG_DRIFT);
    EXPECT_EQ(det, "IDEMPOTENCY_REPLAY");
}

// =============================================================================
// 3. UNIT — CONCURRENT DUPLICATE RACE + REVOKED AUTHORITY + DISK_FULL SAFETY
// =============================================================================
TEST(TeachingIdempotencyTest, UnitConcurrentDuplicateRaceRevokedAuthorityAndDiskFullSafety) {
    const auto& rig = GetRig();
    TeachingPreviewWorker worker;
    TeachingApprovalTransactionManager am;
    BlockingReplayBackend replay;
    TeachingIdempotencyStore idem;
    TeachingOperationManager mgr(&worker, &am, nullptr, &replay, &idem);
    const auto teach = MakeTeach();
    const auto hmi = MakeHmi();
    std::string det;

    // A) 4-thread barrier race on CreateOperation with identical idempotency_key -> strictly 1 op created!
    {
        std::mutex bmtx; std::condition_variable bcv; int ready = 0; bool go = false;
        std::array<Res, 4u> statuses{}; std::array<std::string, 4u> op_ids{}; std::array<std::string, 4u> dets{};
        {
            JoinGuard jg;
            for (std::size_t i = 0u; i < 4u; ++i) {
                jg.threads.emplace_back([&, i] {
                    { std::unique_lock<std::mutex> lk(bmtx); ++ready; bcv.notify_all(); bcv.wait(lk, [&] { return go; }); }
                    TeachingOperationCreateRequest r{"rq_race_" + std::to_string(i), "k_race_create", GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs};
                    TeachingOperationStateView sv{};
                    statuses[i] = mgr.CreateOperation(teach, r, sv, &dets[i]);
                    op_ids[i] = sv.operation_id;
                });
            }
            { std::unique_lock<std::mutex> lk(bmtx); bcv.wait(lk, [&] { return ready == 4; }); go = true; }
            bcv.notify_all();
        }
        std::string canonical_op_id;
        for (std::size_t i = 0u; i < 4u; ++i) {
            EXPECT_TRUE(statuses[i] == Res::OK || statuses[i] == Res::ACCEPTED) << ToString(statuses[i]) << " " << dets[i];
            if (statuses[i] == Res::OK) {
                if (canonical_op_id.empty()) { canonical_op_id = op_ids[i]; }
                EXPECT_EQ(op_ids[i], canonical_op_id);
            }
        }
        EXPECT_FALSE(canonical_op_id.empty());
        EXPECT_EQ(idem.GetStats().acquired_count, 1ULL);
    }

    // B) Deterministic IN_PROGRESS concurrent duplicate on StartSimulation via BlockingReplayBackend!
    TeachingPreviewArtifactHandle art;
    const std::string op1 = AdvanceToPreviewReady(rig, mgr, teach, hmi, art, rig.ctx_fast);
    auto live = MakeLive(hmi, *art, kBaseNowNs + 30000ULL, 10ULL);
    TeachingApprovalBeginResult beg{}; TeachingOperationStateView sv{};
    ASSERT_EQ(mgr.BeginApproval(hmi, {op1, NextId("rq"), "k_b_race", "tpl_1", art->preview_hash, 1ULL}, live, beg, &sv, &det), Res::OK);
    const std::string saved_aid = beg.transaction.approval_id, saved_chal = beg.one_time_challenge;
    TeachingApprovalTransaction tx{};
    ASSERT_EQ(mgr.CommitApproval(hmi, {op1, NextId("rq"), "k_c_race", saved_aid, art->preview_hash, saved_chal, 1ULL}, live, tx, &sv, &det), Res::OK);

    replay.block_on_start = true;
    Res t1_res = Res::INTERNAL_ERROR; TeachingOperationStateView t1_sv{}; std::string t1_det;
    {
        JoinGuard jg;
        struct RelGuard { BlockingReplayBackend& rb; ~RelGuard() { rb.ReleaseStart(); } } rel_g{replay};
        jg.threads.emplace_back([&] {
            t1_res = mgr.StartSimulation(hmi, {op1, "rq_s1", "k_sim_race", tx.approval_id, art->preview_hash}, live, t1_sv, &t1_det);
        });
        ASSERT_TRUE(replay.WaitEnteredStart());
        TeachingOperationStateView t2_sv{}; std::string t2_det;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, "rq_s2", "k_sim_race", tx.approval_id, art->preview_hash}, live, t2_sv, &t2_det), Res::ACCEPTED);
        EXPECT_EQ(t2_det, "IDEMPOTENCY_IN_PROGRESS");
        // MAJOR-2 / F3 regression: IN_PROGRESS retry with E-stop / revoked authority MUST reject fail-closed!
        auto l_ip_estop = live; l_ip_estop.estop_active = true;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, "rq_s3", "k_sim_race", tx.approval_id, art->preview_hash}, l_ip_estop, t2_sv, &t2_det), Res::SAFETY_INTERLOCK_BLOCKED);
        auto l_ip_auto = live; l_ip_auto.operation_mode = jobs::OperationMode::AUTO;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, "rq_s4", "k_sim_race", tx.approval_id, art->preview_hash}, l_ip_auto, t2_sv, &t2_det), Res::AUTHORITY_DENIED);
        auto l_ip_ttl = live; l_ip_ttl.mastership_remaining_ttl_ms = 0ULL;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, "rq_s5", "k_sim_race", tx.approval_id, art->preview_hash}, l_ip_ttl, t2_sv, &t2_det), Res::AUTHORITY_DENIED);
        EXPECT_EQ(replay.StartedCount(), 1u);
    }
    EXPECT_EQ(t1_res, Res::OK) << t1_det;
    EXPECT_EQ(replay.StartedCount(), 1u);
    EXPECT_GE(idem.GetStats().in_progress_hit_count, 4ULL);

    // C) Retry after authority revocation / E-stop / epoch takeover -> 0 duplicate side effect & 0 false OK!
    {
        auto l_estop = live; l_estop.estop_active = true;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, NextId("rq"), "k_sim_race", tx.approval_id, art->preview_hash}, l_estop, sv, &det), Res::SAFETY_INTERLOCK_BLOCKED);
        auto l_fault = live; l_fault.safety_fault_active = true;
        TeachingApprovalTransaction tx_bad{};
        EXPECT_EQ(mgr.CommitApproval(hmi, {op1, NextId("rq"), "k_c_race", beg.transaction.approval_id, art->preview_hash, beg.one_time_challenge, 1ULL}, l_fault, tx_bad, &sv, &det), Res::SAFETY_INTERLOCK_BLOCKED);
        auto l_auto = live; l_auto.operation_mode = jobs::OperationMode::AUTO;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, NextId("rq"), "k_sim_race", tx.approval_id, art->preview_hash}, l_auto, sv, &det), Res::AUTHORITY_DENIED);
        auto l_role = live; l_role.user_role = ipc::AuthRole::ADMIN;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, NextId("rq"), "k_sim_race", tx.approval_id, art->preview_hash}, l_role, sv, &det), Res::AUTHORITY_DENIED);
        auto l_ttl = live; l_ttl.mastership_remaining_ttl_ms = 0ULL;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, NextId("rq"), "k_sim_race", tx.approval_id, art->preview_hash}, l_ttl, sv, &det), Res::AUTHORITY_DENIED);
        auto l_epoch = live; l_epoch.mastership_epoch = live.mastership_epoch + 1ULL;
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, NextId("rq"), "k_sim_race", tx.approval_id, art->preview_hash}, l_epoch, sv, &det), Res::AUTHORITY_DENIED);
        EXPECT_EQ(mgr.BeginApproval(hmi, {op1, NextId("rq"), "k_b_race", "tpl_1", art->preview_hash, 1ULL}, l_epoch, beg, &sv, &det), Res::AUTHORITY_DENIED);
        EXPECT_TRUE(beg.one_time_challenge.empty());
        EXPECT_EQ(replay.StartedCount(), 1u);
    }

    // Preempt live op via OnSafetyInterlock -> replay MUST return SAFETY_INTERLOCK_BLOCKED!
    EXPECT_GE(mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, kBaseNowNs + 90000ULL), 1u);
    EXPECT_EQ(mgr.StartSimulation(hmi, {op1, NextId("rq"), "k_sim_race", tx.approval_id, art->preview_hash}, live, sv, &det), Res::SAFETY_INTERLOCK_BLOCKED);
    EXPECT_EQ(replay.StartedCount(), 1u);

    // MAJOR-3 regression: evict op1 from manager's 64-op table -> replay of StartSimulation / CommitApproval / BeginApproval MUST STILL reject (0 false OK)!
    {
        for (int ev = 0; ev < 65; ++ev) {
            TeachingOperationStateView ev_v{}; TeachingOperationCancelResult ev_c{};
            ASSERT_EQ(mgr.CreateOperation(teach, {NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, ev_v, &det), Res::OK);
            ASSERT_EQ(mgr.CancelOperation(hmi, {ev_v.operation_id, NextId("rq"), NextId("ik"), "EVICT_FILL", kBaseNowNs}, ev_c, &det), Res::OK);
        }
        TeachingOperationStateView chk_v{};
        EXPECT_EQ(mgr.GetOperationState(hmi, op1, chk_v, &det), Res::NOT_FOUND);
        EXPECT_EQ(mgr.StartSimulation(hmi, {op1, NextId("rq"), "k_sim_race", tx.approval_id, art->preview_hash}, live, sv, &det), Res::SAFETY_INTERLOCK_BLOCKED);
        TeachingApprovalTransaction tx_ev{}; TeachingApprovalBeginResult beg_ev{};
        EXPECT_EQ(mgr.CommitApproval(hmi, {op1, NextId("rq"), "k_c_race", saved_aid, art->preview_hash, saved_chal, 1ULL}, live, tx_ev, &sv, &det), Res::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_EQ(mgr.BeginApproval(hmi, {op1, NextId("rq"), "k_b_race", "tpl_1", art->preview_hash, 1ULL}, live, beg_ev, &sv, &det), Res::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_TRUE(beg_ev.one_time_challenge.empty());
        EXPECT_EQ(replay.StartedCount(), 1u);
    }

    // D) DISK_FULL on durable idempotency store -> fail-closed mutations, BUT Cancel & OnSafetyInterlock remain 100% available,
    //    AND BLOCKER-1 regression: DISK_FULL on StartSimulation / BeginApproval CommitIdem immediately stops active replay & invalidates orphan approval!
    const auto df_dir = MakeScratchDir("disk_full_safety");
    FaultInjectStorageOps fault_ops;
    TeachingIdempotencyStore df_idem(df_dir / "idem", &fault_ops);
    TeachingIdempotencyRecoveryReport df_rep{};
    ASSERT_EQ(df_idem.Recover(1ULL, df_rep), ISt::OK);
    BlockingReplayBackend df_replay;
    TeachingOperationManager df_mgr(&worker, &am, nullptr, &df_replay, &df_idem);

    TeachingOperationStateView act_v1{}, act_v2{}, fail_v{};
    ASSERT_EQ(df_mgr.CreateOperation(teach, {NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, act_v1, &det), Res::OK);
    ASSERT_EQ(df_mgr.CreateOperation(teach, {NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, act_v2, &det), Res::OK);
    // Prepare op_sim for BLOCKER-1 StartSimulation DISK_FULL check
    TeachingPreviewArtifactHandle art_df;
    const std::string op_df = AdvanceToPreviewReady(rig, df_mgr, teach, hmi, art_df, rig.ctx_fast);
    auto live_df = MakeLive(hmi, *art_df, kBaseNowNs + 120000ULL, 1ULL);
    TeachingApprovalBeginResult beg_df{}; TeachingApprovalTransaction tx_df{};
    ASSERT_EQ(df_mgr.BeginApproval(hmi, {op_df, NextId("rq"), NextId("ik"), "tpl_df", art_df->preview_hash, 1ULL}, live_df, beg_df, &fail_v, &det), Res::OK);
    ASSERT_EQ(df_mgr.CommitApproval(hmi, {op_df, NextId("rq"), NextId("ik"), beg_df.transaction.approval_id, art_df->preview_hash, beg_df.one_time_challenge, 1ULL}, live_df, tx_df, &fail_v, &det), Res::OK);
    { std::lock_guard<std::mutex> lk(fault_ops.mtx); fault_ops.fail_stage = TeachingJournalStage::APPEND_COMMITTED_MARKER; }
    EXPECT_EQ(df_mgr.StartSimulation(hmi, {op_df, NextId("rq"), "k_sim_disk_full", tx_df.approval_id, art_df->preview_hash}, live_df, fail_v, &det), Res::RECOVERY_REQUIRED);
    EXPECT_EQ(fail_v.execution_state, St::RECOVERY_REQUIRED);
    EXPECT_TRUE(fail_v.recovery_required);
    EXPECT_GE(df_replay.StoppedCount(), 1u);
    EXPECT_TRUE(df_idem.IsRecoveryRequired());
    EXPECT_TRUE(df_mgr.IsRecoveryRequired());
    // Further non-cancel mutations are locked fail-closed
    EXPECT_EQ(df_mgr.CreateOperation(teach, {NextId("rq"), "k_after_df", GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, fail_v, &det), Res::RECOVERY_REQUIRED);
    // CancelOperation & OnSafetyInterlock MUST STILL SUCCEED despite DISK_FULL + RECOVERY_REQUIRED!
    TeachingOperationCancelResult can_r{};
    EXPECT_EQ(df_mgr.CancelOperation(hmi, {act_v1.operation_id, NextId("rq"), NextId("ik"), "SAFETY_STOP", kBaseNowNs}, can_r, &det), Res::OK) << det;
    EXPECT_EQ(can_r.execution_state, St::CANCELLED);
    EXPECT_EQ(df_mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, kBaseNowNs + 1000ULL), 1u);

    // BLOCKER-1 regression (BeginApproval CommitIdem DISK_FULL -> wipes challenge AND invalidates orphan REVIEW_OPEN tx!)
    {
        FaultInjectStorageOps fault_ops2;
        TeachingIdempotencyStore df_idem2(MakeScratchDir("disk_full_begin") / "idem", &fault_ops2);
        TeachingIdempotencyRecoveryReport rep2{}; ASSERT_EQ(df_idem2.Recover(1ULL, rep2), ISt::OK);
        TeachingApprovalTransactionManager am_b;
        TeachingOperationManager df_mgr2(&worker, &am_b, nullptr, &df_replay, &df_idem2);
        TeachingPreviewArtifactHandle art_b;
        const std::string op_b = AdvanceToPreviewReady(rig, df_mgr2, teach, hmi, art_b, rig.ctx_fast);
        auto live_b = MakeLive(hmi, *art_b, kBaseNowNs + 130000ULL, 1ULL);
        { std::lock_guard<std::mutex> lk(fault_ops2.mtx); fault_ops2.fail_stage = TeachingJournalStage::APPEND_COMMITTED_MARKER; }
        TeachingApprovalBeginResult beg_fail{}; TeachingOperationStateView sv_fail{};
        EXPECT_EQ(df_mgr2.BeginApproval(hmi, {op_b, NextId("rq"), "k_beg_df", "tpl_b", art_b->preview_hash, 1ULL}, live_b, beg_fail, &sv_fail, &det), Res::RECOVERY_REQUIRED);
        EXPECT_TRUE(beg_fail.one_time_challenge.empty());
        EXPECT_EQ(sv_fail.execution_state, St::RECOVERY_REQUIRED);
        TeachingApprovalTransaction latest_tx{};
        ASSERT_EQ(am_b.FindLatestForOperation(op_b, latest_tx), TeachingApprovalStatus::OK);
        EXPECT_EQ(latest_tx.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(latest_tx.invalidation_reason, TeachingInvalidationReason::PERSISTENCE_ERROR);
    }
    // BLOCKER-1 regression (PreviewOperation CommitIdem DISK_FULL -> immediately cancels active preview worker!)
    {
        FaultInjectStorageOps fault_ops3;
        TeachingIdempotencyStore df_idem3(MakeScratchDir("disk_full_preview") / "idem", &fault_ops3);
        TeachingIdempotencyRecoveryReport rep3{}; ASSERT_EQ(df_idem3.Recover(1ULL, rep3), ISt::OK);
        TeachingOperationManager df_mgr3(&worker, &am, nullptr, &df_replay, &df_idem3);
        TeachingOperationStateView vp{};
        ASSERT_EQ(df_mgr3.CreateOperation(teach, {NextId("rq"), NextId("ik"), GoldenFlowJson(), {}, rig.world, rig.catalog, kBaseNowNs}, vp, &det), Res::OK);
        ASSERT_EQ(df_mgr3.ValidateOperation(teach, {vp.operation_id, NextId("rq"), NextId("ik"), "teach_sim_program", "TEACH_SIM", rig.ctx_slow}, vp, &det), Res::OK);
        { std::lock_guard<std::mutex> lk(fault_ops3.mtx); fault_ops3.fail_stage = TeachingJournalStage::APPEND_COMMITTED_MARKER; }
        TeachingOperationPreviewAccepted acc_fail{};
        EXPECT_EQ(df_mgr3.PreviewOperation(teach, MakePreviewReq(vp.operation_id, NextId("rq"), "k_prev_df", rig.ctx_slow), acc_fail, &det), Res::RECOVERY_REQUIRED);
        EXPECT_FALSE(acc_fail.accepted);
        EXPECT_EQ(acc_fail.execution_state, St::RECOVERY_REQUIRED);
        TeachingOperationStateView vp_after{};
        ASSERT_EQ(df_mgr3.GetOperationState(teach, vp.operation_id, vp_after, &det), Res::OK);
        EXPECT_EQ(vp_after.execution_state, St::RECOVERY_REQUIRED);
        // Ensure worker is not stuck busy after DISK_FULL preview cancel
        for (int wait_i = 0; wait_i < 200 && worker.IsBusy(); ++wait_i) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
        EXPECT_FALSE(worker.IsBusy());
    }
}

// =============================================================================
// 4. UNIT — DURABLE RECOVERY, QUARANTINE, TAMPER, RETENTION, SELF-ALIASING
// =============================================================================
TEST(TeachingIdempotencyTest, UnitDurableCrashRecoveryQuarantineTamperRetentionAndAliasing) {
    const auto& rig = GetRig();
    const auto teach = MakeTeach();
    const auto hmi = MakeHmi();
    std::string det;

    // A) Unrecovered durable store fails closed; boot_epoch=0 rejected
    {
        const auto d = MakeScratchDir("unrecovered");
        TeachingIdempotencyStore st(d);
        EXPECT_TRUE(st.IsDurable());
        EXPECT_TRUE(st.IsRecoveryRequired());
        EXPECT_FALSE(st.IsReadyForMutation());
        TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
        const TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "ik1"};
        EXPECT_EQ(st.Reserve(k, MakeHex64('1'), {}, ex, tok, &det), ISt::NOT_RECOVERED);
        TeachingIdempotencyRecoveryReport rep{};
        EXPECT_EQ(st.Recover(0ULL, rep, &det), ISt::INVALID_ARGUMENT);
        EXPECT_TRUE(rep.recovery_required);
        // Self-aliasing out_detail & input/output aliasing (F4 / MINOR-3)
        EXPECT_EQ(st.Recover(1ULL, rep, &rep.detail), ISt::OK);
        EXPECT_EQ(st.Reserve(k, MakeHex64('1'), "op_alias_1", ex, tok, &ex.request_digest_sha256), ISt::ACQUIRED);
        TeachingIdempotencyCachedResult cr_a{}; cr_a.status = Res::OK; cr_a.execution_state = St::CREATED; cr_a.operation_id = "op_alias_1"; cr_a.detail = "OK";
        ASSERT_EQ(st.Complete(tok, cr_a), ISt::OK);
        ASSERT_EQ(st.Lookup(k, ex), ISt::OK);
        EXPECT_EQ(st.Reserve(ex.key, ex.request_digest_sha256, ex.cached.operation_id, ex, tok), ISt::REPLAY_COMMITTED);
        EXPECT_EQ(st.Lookup(ex.key, ex), ISt::OK);
        EXPECT_EQ(ex.cached.operation_id, "op_alias_1");
    }

    // B) Clean cross-boot ReconcileWithJournal (boot 10 -> boot 11): CommitApproval reconciled, StartSimulation & BeginApproval denied!
    {
        const auto d = MakeScratchDir("cross_boot");
        const auto jdir = d / "j", idir = d / "i";
        TeachingPreviewWorker worker;
        BlockingReplayBackend replay1;
        std::string op1, aid1, rcpt1, p_hash, chal1;
        TeachingPreviewArtifactHandle art1;
        {
            TeachingTransactionJournal j1(jdir); TeachingJournalRecoveryReport jr{}; ASSERT_EQ(j1.Recover(10ULL, jr), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager am1(&j1);
            TeachingIdempotencyStore i1(idir); TeachingIdempotencyRecoveryReport ir{}; ASSERT_EQ(i1.Recover(10ULL, ir), ISt::OK);
            TeachingOperationManager m1(&worker, &am1, &j1, &replay1, &i1);
            op1 = AdvanceToPreviewReady(rig, m1, teach, hmi, art1, rig.ctx_fast);
            p_hash = art1->preview_hash;
            auto live = MakeLive(hmi, *art1, kBaseNowNs + 10000ULL, 10ULL);
            TeachingApprovalBeginResult beg{}; TeachingOperationStateView sv{};
            ASSERT_EQ(m1.BeginApproval(hmi, {op1, "r1", "k_beg_b10", "tpl_1", p_hash, 1ULL}, live, beg, &sv, &det), Res::OK);
            aid1 = beg.transaction.approval_id; chal1 = beg.one_time_challenge;
            TeachingApprovalTransaction tx{};
            ASSERT_EQ(m1.CommitApproval(hmi, {op1, "r2", "k_com_b10", aid1, p_hash, chal1, 1ULL}, live, tx, &sv, &det), Res::OK);
            rcpt1 = tx.audit_receipt_id;
            ASSERT_EQ(m1.StartSimulation(hmi, {op1, "r3", "k_sim_b10", aid1, p_hash}, live, sv, &det), Res::OK);
        }
        // Boot 11: fresh managers, reconcile both journals!
        TeachingTransactionJournal j2(jdir);
        TeachingApprovalTransactionManager am2(&j2);
        TeachingIdempotencyStore i2(idir);
        BlockingReplayBackend replay2;
        TeachingOperationManager m2(&worker, &am2, &j2, &replay2, &i2);
        ASSERT_EQ(m2.ReconcileWithJournal(11ULL, &det), Res::OK) << det;
        EXPECT_FALSE(i2.LastRecoveryReport().auto_replay_authorized);
        EXPECT_GE(i2.LastRecoveryReport().recovered_committed_count, 5u);

        auto live11 = MakeLive(hmi, *art1, kBaseNowNs + 200000ULL, 11ULL);
        TeachingApprovalTransaction rec_tx{}; TeachingOperationStateView rec_sv{};
        EXPECT_EQ(m2.CommitApproval(hmi, {op1, "r4", "k_com_b10", aid1, p_hash, chal1, 1ULL}, live11, rec_tx, &rec_sv, &det), Res::OK) << det;
        EXPECT_EQ(det, "IDEMPOTENCY_RECONCILED_POST_RESTART");
        EXPECT_EQ(rec_tx.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(rec_tx.invalidation_reason, TeachingInvalidationReason::DAEMON_RESTART);
        EXPECT_EQ(rec_tx.audit_receipt_id, rcpt1);
        EXPECT_FALSE(rec_sv.auto_replay_authorized);
        // Different digest on post-restart key STILL returns IDEMPOTENCY_CONFLICT!
        EXPECT_EQ(m2.CommitApproval(hmi, {op1, "r5", "k_com_b10", aid1, p_hash, "other_chal", 1ULL}, live11, rec_tx, &rec_sv, &det), Res::IDEMPOTENCY_CONFLICT);
        // Post-restart StartSimulation & BeginApproval MUST NOT auto-replay or re-issue challenge!
        EXPECT_EQ(m2.StartSimulation(hmi, {op1, "r6", "k_sim_b10", aid1, p_hash}, live11, rec_sv, &det), Res::AUTHORITY_DENIED);
        EXPECT_FALSE(rec_sv.auto_replay_authorized);
        EXPECT_EQ(replay2.StartedCount(), 0u);
        TeachingApprovalBeginResult rec_beg{};
        EXPECT_EQ(m2.BeginApproval(hmi, {op1, "r7", "k_beg_b10", "tpl_1", p_hash, 1ULL}, live11, rec_beg, &rec_sv, &det), Res::AUTHORITY_DENIED);
        EXPECT_TRUE(rec_beg.one_time_challenge.empty());
    }

    // C) Mid-mutation crash (IDEM_BEGIN without IDEM_COMMITTED) -> RECOVERED_INCOMPLETE quarantined across boots!
    {
        const auto d = MakeScratchDir("mid_crash");
        const TeachingIdempotencyKey k{TeachingHmiPrincipalKind::HMI_COBOT, "hmi_1", "sess_1", Act::COMMIT_APPROVAL, "k_crash"};
        const std::string dig = MakeHex64('a'), dig_alt = MakeHex64('b');
        {
            TeachingIdempotencyStore s1(d); TeachingIdempotencyRecoveryReport r{}; ASSERT_EQ(s1.Recover(1ULL, r), ISt::OK);
            TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
            ASSERT_EQ(s1.Reserve(k, dig, "op_crash_1", ex, tok), ISt::ACQUIRED);
            // Crash: destroy s1 without Complete/Abort!
        }
        TeachingIdempotencyStore s2(d); TeachingIdempotencyRecoveryReport r2{};
        EXPECT_EQ(s2.Recover(2ULL, r2), ISt::RECOVERY_REQUIRED);
        EXPECT_EQ(r2.recovered_incomplete_count, 1u);
        EXPECT_FALSE(r2.auto_replay_authorized);
        EXPECT_TRUE(s2.IsRecoveryRequired());
        TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
        EXPECT_EQ(s2.Reserve(k, dig, "op_crash_1", ex, tok), ISt::RECOVERY_REQUIRED);
        EXPECT_EQ(ex.state, ESt::RECOVERED_INCOMPLETE);
        EXPECT_EQ(s2.Reserve(k, dig_alt, "op_crash_1", ex, tok), ISt::CONFLICT);
        // Boot 3 still sees RECOVERED_INCOMPLETE locked!
        TeachingIdempotencyStore s3(d); TeachingIdempotencyRecoveryReport r3{};
        EXPECT_EQ(s3.Recover(3ULL, r3), ISt::RECOVERY_REQUIRED);
        EXPECT_EQ(r3.recovered_incomplete_count, 1u);
    }

    // D) Torn tail quarantined verbatim (0 delete) + Interior tamper / BOM / NUL / Secret blocked fail-closed!
    {
        const auto d = MakeScratchDir("torn_and_tamper");
        const TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "k_ok"};
        {
            TeachingIdempotencyStore s1(d); TeachingIdempotencyRecoveryReport r{}; ASSERT_EQ(s1.Recover(1ULL, r), ISt::OK);
            TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
            ASSERT_EQ(s1.Reserve(k, MakeHex64('3'), {}, ex, tok), ISt::ACQUIRED);
            TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "op_1"; cr.detail = "OK";
            ASSERT_EQ(s1.Complete(tok, cr), ISt::OK);
        }
        // Append torn tail without newline
        std::string raw; ASSERT_TRUE(ReadFileRaw(d / "idempotency_journal.jsonl", raw));
        raw += "{\"schema\":\"teaching-idempotency-frame/1.0\",\"partial\":true";
        ASSERT_TRUE(WriteFileRaw(d / "idempotency_journal.jsonl", raw));
        TeachingIdempotencyStore s_torn(d); TeachingIdempotencyRecoveryReport rt{};
        EXPECT_EQ(s_torn.Recover(2ULL, rt), ISt::RECOVERY_REQUIRED);
        EXPECT_TRUE(rt.had_torn_tail);
        EXPECT_EQ(rt.recovered_committed_count, 1u);
        std::size_t q_files = 0u;
        for (const auto& entry : std::filesystem::directory_iterator(d / "quarantine")) {
            if (entry.is_regular_file()) { ++q_files; }
        }
        EXPECT_EQ(q_files, 1u);

        // Interior tamper (flip 1 byte inside frame 1) -> CORRUPT_JOURNAL, 0 auto-repair!
        const auto dt = MakeScratchDir("interior_tamper");
        ASSERT_TRUE(ReadFileRaw(d / "idempotency_journal.jsonl", raw));
        auto pos = raw.find("\"op_1\""); ASSERT_NE(pos, std::string::npos);
        raw[pos + 4u] = '9';
        ASSERT_TRUE(WriteFileRaw(dt / "idempotency_journal.jsonl", raw));
        TeachingIdempotencyStore s_bad(dt); TeachingIdempotencyRecoveryReport rb{};
        EXPECT_EQ(s_bad.Recover(3ULL, rb), ISt::CORRUPT_JOURNAL);
        EXPECT_TRUE(s_bad.IsJournalCorrupt());

        // UTF-8 BOM, NUL byte, Secret substring, Unicode-escaped secret (MAJOR-4), and Layout corruption (F7)
        const auto dbom = MakeScratchDir("bom_nul_secret");
        ASSERT_TRUE(WriteFileRaw(dbom / "idempotency_journal.jsonl", "\xEF\xBB\xBF{}\n"));
        TeachingIdempotencyStore s_bom(dbom); EXPECT_EQ(s_bom.Recover(1ULL, rb), ISt::CORRUPT_JOURNAL);
        ASSERT_TRUE(WriteFileRaw(dbom / "idempotency_journal.jsonl", std::string_view("{\"a\":1}\0\n", 9u)));
        TeachingIdempotencyStore s_nul(dbom); EXPECT_EQ(s_nul.Recover(1ULL, rb), ISt::CORRUPT_JOURNAL);
        ASSERT_TRUE(WriteFileRaw(dbom / "idempotency_journal.jsonl", "{\"one_time_challenge\":\"leak\"}\n"));
        TeachingIdempotencyStore s_sec(dbom); EXPECT_EQ(s_sec.Recover(1ULL, rb), ISt::SECRET_LEAK_BLOCKED);
        ASSERT_TRUE(WriteFileRaw(dbom / "idempotency_journal.jsonl", "{\"\\u006fne_time_challenge\":\"leak\"}\n"));
        TeachingIdempotencyStore s_usec(dbom); EXPECT_EQ(s_usec.Recover(1ULL, rb), ISt::SECRET_LEAK_BLOCKED);

        // Layout corruption: directory at idempotency_journal.jsonl & regular file at quarantine
        const auto dlay1 = MakeScratchDir("layout_dir_as_file");
        std::filesystem::create_directories(dlay1 / "idempotency_journal.jsonl");
        TeachingIdempotencyStore s_lay1(dlay1); EXPECT_EQ(s_lay1.Recover(1ULL, rb), ISt::CORRUPT_JOURNAL); EXPECT_TRUE(s_lay1.IsJournalCorrupt());
        const auto dlay2 = MakeScratchDir("layout_file_as_qdir");
        ASSERT_TRUE(WriteFileRaw(dlay2 / "quarantine", "not_a_dir"));
        TeachingIdempotencyStore s_lay2(dlay2); EXPECT_EQ(s_lay2.Recover(1ULL, rb), ISt::CORRUPT_JOURNAL); EXPECT_TRUE(s_lay2.IsJournalCorrupt());

        // Complete() rejects secret substring AND poll_after_ms > 60000 (MAJOR-4), and key with secret keyword rejected consistently!
        TeachingIdempotencyStore mem_s; TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
        const TeachingIdempotencyKey k_sec{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "k_passcode_1"};
        EXPECT_EQ(mem_s.Reserve(k_sec, MakeHex64('5'), {}, ex, tok), ISt::INVALID_ARGUMENT);
        ASSERT_EQ(mem_s.Reserve(k, MakeHex64('5'), {}, ex, tok), ISt::ACQUIRED);
        TeachingIdempotencyCachedResult bad_c{}; bad_c.status = Res::OK; bad_c.execution_state = St::CREATED; bad_c.detail = "leaked one_time_challenge=xyz";
        EXPECT_EQ(mem_s.Complete(tok, bad_c), ISt::SECRET_LEAK_BLOCKED);
        EXPECT_TRUE(mem_s.IsRecoveryRequired());
        TeachingIdempotencyStore mem_p;
        ASSERT_EQ(mem_p.Reserve(k, MakeHex64('6'), {}, ex, tok), ISt::ACQUIRED);
        TeachingIdempotencyCachedResult bad_poll{}; bad_poll.status = Res::OK; bad_poll.execution_state = St::CREATED; bad_poll.poll_after_ms = 60001u; bad_poll.detail = "OK";
        EXPECT_EQ(mem_p.Complete(tok, bad_poll), ISt::INVALID_ARGUMENT);
    }

    // E) Bounded retention (max=4) in-memory AND durable eviction + key reuse + max_entries shrink across restart (MAJOR-1 / F1)!
    {
        TeachingIdempotencyStore bs({}, nullptr, 4u);
        TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
        for (int i = 0; i < 5; ++i) {
            TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "kc_" + std::to_string(i)};
            ASSERT_EQ(bs.Reserve(k, MakeHex64('0', static_cast<char>('a' + i)), {}, ex, tok), ISt::ACQUIRED);
            TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "op_" + std::to_string(i); cr.detail = "OK";
            ASSERT_EQ(bs.Complete(tok, cr), ISt::OK);
        }
        EXPECT_EQ(bs.GetStats().total_entries, 4u);
        EXPECT_EQ(bs.GetStats().evicted_count, 1ULL);
        EXPECT_EQ(bs.Lookup({TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "kc_0"}, ex), ISt::NOT_FOUND);

        // Durable eviction + key reuse + restart + shrink max_entries across restart!
        const auto dev = MakeScratchDir("durable_evict_reuse");
        {
            TeachingIdempotencyStore ds(dev, nullptr, 4u); TeachingIdempotencyRecoveryReport rr{}; ASSERT_EQ(ds.Recover(1ULL, rr), ISt::OK);
            for (int i = 0; i < 5; ++i) {
                TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "kd_" + std::to_string(i)};
                ASSERT_EQ(ds.Reserve(k, MakeHex64('1', static_cast<char>('a' + i)), {}, ex, tok), ISt::ACQUIRED);
                TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "opd_" + std::to_string(i); cr.detail = "OK";
                ASSERT_EQ(ds.Complete(tok, cr), ISt::OK);
            }
            // Reuse evicted key kd_0 with new digest!
            TeachingIdempotencyKey k0{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "kd_0"};
            ASSERT_EQ(ds.Reserve(k0, MakeHex64('9', 'f'), {}, ex, tok), ISt::ACQUIRED);
            TeachingIdempotencyCachedResult cr0{}; cr0.status = Res::OK; cr0.execution_state = St::CREATED; cr0.operation_id = "opd_reused"; cr0.detail = "OK";
            ASSERT_EQ(ds.Complete(tok, cr0), ISt::OK);
        }
        {
            TeachingIdempotencyStore ds2(dev, nullptr, 4u); TeachingIdempotencyRecoveryReport rr2{};
            ASSERT_EQ(ds2.Recover(2ULL, rr2), ISt::OK) << rr2.detail;
            EXPECT_EQ(ds2.GetStats().total_entries, 4u);
        }
        {
            // Shrink max_entries to 2, recover, then reuse newly-evicted key kd_2, then recover again on boot 4!
            TeachingIdempotencyStore ds3(dev, nullptr, 2u); TeachingIdempotencyRecoveryReport rr3{};
            ASSERT_EQ(ds3.Recover(3ULL, rr3), ISt::OK) << rr3.detail;
            EXPECT_EQ(ds3.GetStats().total_entries, 2u);
            TeachingIdempotencyKey k2{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "kd_2"};
            ASSERT_EQ(ds3.Reserve(k2, MakeHex64('8', 'e'), {}, ex, tok), ISt::ACQUIRED);
            TeachingIdempotencyCachedResult cr2{}; cr2.status = Res::OK; cr2.execution_state = St::CREATED; cr2.operation_id = "opd_re2"; cr2.detail = "OK";
            ASSERT_EQ(ds3.Complete(tok, cr2), ISt::OK);
        }
        {
            TeachingIdempotencyStore ds4(dev, nullptr, 2u); TeachingIdempotencyRecoveryReport rr4{};
            ASSERT_EQ(ds4.Recover(4ULL, rr4), ISt::OK) << rr4.detail;
            EXPECT_EQ(ds4.GetStats().total_entries, 2u);
        }

        TeachingIdempotencyStore bs2({}, nullptr, 4u);
        std::array<uint64_t, 4u> toks{};
        for (std::size_t i = 0u; i < 4u; ++i) {
            TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "ki_" + std::to_string(i)};
            ASSERT_EQ(bs2.Reserve(k, MakeHex64('a', static_cast<char>('0' + i)), {}, ex, toks[i]), ISt::ACQUIRED);
        }
        EXPECT_EQ(bs2.Reserve({TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "ki_4"}, MakeHex64('e'), {}, ex, tok), ISt::CAPACITY_EXCEEDED);
        EXPECT_EQ(bs2.GetStats().in_progress_count, 4u);
        TeachingIdempotencyRecoveryReport rr{};
        EXPECT_EQ(bs2.Recover(2ULL, rr), ISt::RECOVERY_REQUIRED);
        EXPECT_EQ(rr.recovered_incomplete_count, 4u);
    }
}

// =============================================================================
// 5. PROPERTY (>= 512 RANDOMIZED MULTI-PRINCIPAL SEQUENCES)
// =============================================================================
TEST(TeachingIdempotencyTest, Property512RandomizedMultiPrincipalSequences) {
    uint64_t rng = 0xCF08B512CAFE1234ULL;
    auto next_u64 = [&]() noexcept { rng ^= rng << 13u; rng ^= rng >> 7u; rng ^= rng << 17u; return rng; };

    uint64_t total_steps = 0ULL;
    uint64_t duplicate_executions = 0ULL;
    for (int seq = 0; seq < 512; ++seq) {
        TeachingIdempotencyStore store({}, nullptr, 16u);
        struct OracleEntry { std::string digest; bool committed = false; uint64_t tok = 0ULL; int execs = 0; };
        std::map<std::string, OracleEntry> oracle;
        std::vector<std::string> fifo_order;
        auto oracle_evict_oldest_committed = [&]() {
            for (auto it = fifo_order.begin(); it != fifo_order.end(); ++it) {
                auto oit = oracle.find(*it);
                if (oit != oracle.end() && oit->second.committed) {
                    oracle.erase(oit);
                    fifo_order.erase(it);
                    return true;
                }
            }
            return false;
        };
        const int steps = 16 + static_cast<int>(next_u64() % 9u);
        for (int s = 0; s < steps; ++s) {
            ++total_steps;
            const auto princ = (next_u64() % 2u == 0u) ? TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY : TeachingHmiPrincipalKind::HMI_COBOT;
            const std::string cid = (princ == TeachingHmiPrincipalKind::HMI_COBOT) ? "hmi_1" : "teach_1";
            const std::string sid = "sess_" + std::to_string(next_u64() % 2u);
            static constexpr std::array<Act, 8u> kActs{Act::CREATE, Act::VALIDATE, Act::PREVIEW, Act::BEGIN_APPROVAL, Act::COMMIT_APPROVAL, Act::REJECT_APPROVAL, Act::START_SIMULATION, Act::CANCEL};
            const Act act = kActs[next_u64() % kActs.size()];
            const std::string ik = "k_" + std::to_string(next_u64() % 8u);
            const std::string dig = MakeHex64(static_cast<char>('a' + (next_u64() % 3u)), static_cast<char>('0' + (next_u64() % 4u)));
            const std::string okey = std::to_string(static_cast<unsigned>(princ)) + "|" + cid + "|" + sid + "|" + std::to_string(static_cast<unsigned>(act)) + "|" + ik;

            TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
            const ISt st = store.Reserve({princ, cid, sid, act, ik}, dig, "op_prop", ex, tok);
            auto it = oracle.find(okey);
            if (it != oracle.end()) {
                if (it->second.digest != dig) {
                    ASSERT_EQ(st, ISt::CONFLICT);
                } else if (!it->second.committed) {
                    ASSERT_EQ(st, ISt::IN_PROGRESS);
                } else {
                    ASSERT_EQ(st, ISt::REPLAY_COMMITTED);
                    ASSERT_FALSE(ex.cached.auto_replay_authorized);
                }
            } else {
                const bool can_fit = (oracle.size() < 16u) || oracle_evict_oldest_committed();
                if (can_fit) {
                    ASSERT_EQ(st, ISt::ACQUIRED);
                    auto& ent = oracle[okey]; ent.digest = dig; ent.tok = tok;
                    fifo_order.push_back(okey);
                    const auto mode = next_u64() % 3u;
                    if (mode == 0u) {
                        store.AbortWithoutSideEffect(tok);
                        oracle.erase(okey);
                        fifo_order.pop_back();
                    } else if (mode == 1u) {
                        ++ent.execs;
                        if (ent.execs > 1) { ++duplicate_executions; }
                        TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "op_prop"; cr.detail = "OK";
                        ASSERT_EQ(store.Complete(tok, cr), ISt::OK);
                        ent.committed = true; ent.tok = 0ULL;
                    }
                } else {
                    ASSERT_EQ(st, ISt::CAPACITY_EXCEEDED);
                }
            }
            if ((s % 4) == 3) {
                for (auto& kv : oracle) {
                    if (!kv.second.committed && kv.second.tok != 0ULL) {
                        ++kv.second.execs;
                        if (kv.second.execs > 1) { ++duplicate_executions; }
                        TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "op_prop"; cr.detail = "OK";
                        ASSERT_EQ(store.Complete(kv.second.tok, cr), ISt::OK);
                        kv.second.committed = true; kv.second.tok = 0ULL;
                        break;
                    }
                }
            }
        }
    }
    EXPECT_EQ(duplicate_executions, 0ULL);
    EXPECT_GE(total_steps, 8192ULL);
}

// =============================================================================
// 6. FUZZ (>= 12,000 ADVERSARIAL INPUTS & MALFORMED JOURNAL FRAMES)
// =============================================================================
TEST(TeachingIdempotencyTest, Fuzz12000AdversarialInputsAndMalformedFrames) {
    uint64_t rng = 0xDEADBEEFCF08B001ULL;
    auto next_u64 = [&]() noexcept { rng ^= rng << 13u; rng ^= rng >> 7u; rng ^= rng << 17u; return rng; };

    TeachingIdempotencyStore mem_store;
    // 6,000 adversarial Reserve / Complete (including valid tokens!) / Lookup calls with real embedded NUL (MINOR-4)
    static const std::array<std::string_view, 12u> kBadIds{
        std::string_view(""), std::string_view(" "), std::string_view("bad/id"), std::string_view("../escape"),
        std::string_view("has\nnewline"), std::string_view("has\tTab"), std::string_view("one_time_challenge"),
        std::string_view("PASSCODE"), std::string_view("a:b:c"), std::string_view("null\0byte", 9u),
        std::string_view("way_too_long_id_0123456789_0123456789_0123456789_0123456789_0123456789_0123456789_0123456789_0123456789"),
        std::string_view("ok_id_1")
    };
    for (int i = 0; i < 6000; ++i) {
        TeachingIdempotencyKey k{};
        k.principal = static_cast<TeachingHmiPrincipalKind>(next_u64() % 10u);
        k.action = static_cast<Act>(next_u64() % 12u);
        k.client_id = std::string(kBadIds[next_u64() % kBadIds.size()]);
        k.session_id = std::string(kBadIds[next_u64() % kBadIds.size()]);
        k.idempotency_key = std::string(kBadIds[next_u64() % kBadIds.size()]);
        std::string dig = (next_u64() % 3u == 0u) ? MakeHex64('a') : std::string("not_hex_") + std::to_string(i);
        TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL; std::string det;
        const ISt st = mem_store.Reserve(k, dig, kBadIds[next_u64() % kBadIds.size()], ex, tok, &det);
        if (st == ISt::ACQUIRED) {
            mem_store.AbortWithoutSideEffect(tok);
        }
        (void)mem_store.Lookup(k, ex);
        TeachingIdempotencyCachedResult bc{}; bc.status = static_cast<Res>(next_u64() % 24u); bc.poll_after_ms = static_cast<uint32_t>(60001u + (next_u64() % 100u)); bc.detail = std::string(kBadIds[next_u64() % kBadIds.size()]);
        if ((i % 20) == 0) {
            TeachingIdempotencyStore tmp_s; uint64_t vtok = 0ULL;
            ASSERT_EQ(tmp_s.Reserve({TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c1", "s1", Act::CREATE, "kf"}, MakeHex64('a'), {}, ex, vtok), ISt::ACQUIRED);
            EXPECT_NE(tmp_s.Complete(vtok, bc, &det), ISt::OK);
        } else {
            EXPECT_NE(mem_store.Complete(0ULL, bc, &det), ISt::OK);
        }
    }

    // 6,000 malformed NDJSON journal frames tested via in-memory FaultInjectStorageOps (zero disk churn!)
    struct MemOnlyStorage final : public ITeachingJournalStorageOps {
        std::string content;
        TeachingJournalStatus AppendAndSync(TeachingJournalStage, const std::filesystem::path&, std::string_view, std::string*) noexcept override { return TeachingJournalStatus::OK; }
        TeachingJournalStatus WriteAtomicAndSync(TeachingJournalStage, const std::filesystem::path&, std::string_view, std::string*) noexcept override { return TeachingJournalStatus::OK; }
        TeachingJournalStatus ReadRegularFile(const std::filesystem::path&, std::size_t, std::string& out_b, std::string*) noexcept override { out_b = content; return TeachingJournalStatus::OK; }
        TeachingJournalStatus MoveToQuarantine(const std::filesystem::path&, const std::filesystem::path&, std::string*) noexcept override { return TeachingJournalStatus::OK; }
    };
    const auto fdir = MakeScratchDir("fuzz_frames");
    static constexpr std::array<const char*, 10u> kBadFrames{
        "{}\n",
        "[]\n",
        "not_json_at_all\n",
        "{\"schema\":\"teaching-idempotency-frame/1.0\",\"frame_sha256\":\"0000000000000000000000000000000000000000000000000000000000000000\"}\n",
        "{\"one_time_challenge\":\"secret_xyz\"}\n",
        "{\"mastership_token\":\"tok_123\"}\n",
        "\n\n",
        "{\"seq\":1,\"seq\":1}\n",
        "{\"schema\":\"wrong/1.0\",\"seq\":1}\n",
        "{\"event_type\":\"IDEM_COMMITTED\",\"seq\":1}\n"
    };
    MemOnlyStorage mst;
    for (int i = 0; i < 6000; ++i) {
        mst.content = kBadFrames[next_u64() % kBadFrames.size()];
        if ((i % 7) == 0) { mst.content.insert(0u, 1u, static_cast<char>(' ' + (next_u64() % 90u))); }
        if ((i % 11) == 0) { mst.content.push_back('\0'); }
        TeachingIdempotencyStore fs(fdir, &mst);
        TeachingIdempotencyRecoveryReport rep{};
        const ISt st = fs.Recover(1ULL, rep);
        EXPECT_NE(st, ISt::OK);
        EXPECT_TRUE(rep.recovery_required);
        EXPECT_FALSE(rep.auto_replay_authorized);
    }
}

// =============================================================================
// 7. TIMING — STRICT UNRELAXED BUDGETS (RESERVE, REPLAY, CONFLICT, RECOVER 200)
// =============================================================================
TEST(TeachingIdempotencyTest, TimingBudgetsReserveReplayConflictAndRecover200Frames) {
    using Clock = std::chrono::steady_clock;
    TeachingIdempotencyStore store({}, nullptr, kMaxRetainedTeachingIdempotencyEntries);
    TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL;
    const std::string d1 = MakeHex64('1'), d2 = MakeHex64('2');

    // Warmup
    for (int i = 0; i < 32; ++i) {
        TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c_w", "s_w", Act::CREATE, "kw_" + std::to_string(i)};
        ASSERT_EQ(store.Reserve(k, d1, "op_w", ex, tok), ISt::ACQUIRED);
        TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "op_w"; cr.detail = "OK";
        ASSERT_EQ(store.Complete(tok, cr), ISt::OK);
    }

    // 1) reserve_new + complete (1000 ops)
    std::vector<double> new_us; new_us.reserve(1000u);
    for (int i = 0; i < 1000; ++i) {
        TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c_t", "s_t", Act::CREATE, "kt_" + std::to_string(i)};
        const auto t0 = Clock::now();
        ASSERT_EQ(store.Reserve(k, d1, "op_t", ex, tok), ISt::ACQUIRED);
        const auto t1 = Clock::now();
        new_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "op_t"; cr.detail = "OK";
        ASSERT_EQ(store.Complete(tok, cr), ISt::OK);
    }
    // 2) reserve_replay_hit (2000 ops)
    std::vector<double> hit_us; hit_us.reserve(2000u);
    for (int i = 0; i < 2000; ++i) {
        TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c_t", "s_t", Act::CREATE, "kt_" + std::to_string(i % 1000)};
        const auto t0 = Clock::now();
        ASSERT_EQ(store.Reserve(k, d1, "op_t", ex, tok), ISt::REPLAY_COMMITTED);
        const auto t1 = Clock::now();
        hit_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    // 3) conflict_reject (2000 ops)
    std::vector<double> conf_us; conf_us.reserve(2000u);
    for (int i = 0; i < 2000; ++i) {
        TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c_t", "s_t", Act::CREATE, "kt_" + std::to_string(i % 1000)};
        const auto t0 = Clock::now();
        ASSERT_EQ(store.Reserve(k, d2, "op_t", ex, tok), ISt::CONFLICT);
        const auto t1 = Clock::now();
        conf_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    auto stats_of = [](std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        double sum = 0.0; for (double x : v) { sum += x; }
        return std::make_pair(sum / static_cast<double>(v.size()), v[(v.size() * 99u) / 100u]);
    };
    const auto [new_mean, new_p99] = stats_of(new_us);
    const auto [hit_mean, hit_p99] = stats_of(hit_us);
    const auto [conf_mean, conf_p99] = stats_of(conf_us);

    // 4) recover_200_frames (100 durable begin+commit pairs = 200 hash-chained frames on disk)
    const auto rdir = MakeScratchDir("timing_recover_200");
    {
        TeachingIdempotencyStore ds(rdir); TeachingIdempotencyRecoveryReport rr{}; ASSERT_EQ(ds.Recover(1ULL, rr), ISt::OK);
        for (int i = 0; i < 100; ++i) {
            TeachingIdempotencyKey k{TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY, "c_r", "s_r", Act::CREATE, "kr_" + std::to_string(i)};
            ASSERT_EQ(ds.Reserve(k, d1, "op_r", ex, tok), ISt::ACQUIRED);
            TeachingIdempotencyCachedResult cr{}; cr.status = Res::OK; cr.execution_state = St::CREATED; cr.operation_id = "op_r"; cr.detail = "OK";
            ASSERT_EQ(ds.Complete(tok, cr), ISt::OK);
        }
    }
    TeachingIdempotencyStore ds2(rdir); TeachingIdempotencyRecoveryReport rr2{};
    const auto rt0 = Clock::now();
    ASSERT_EQ(ds2.Recover(2ULL, rr2), ISt::OK);
    const double rec_ms = std::chrono::duration<double, std::milli>(Clock::now() - rt0).count();
    EXPECT_EQ(rr2.valid_frames_count, 200u);
    EXPECT_EQ(rr2.recovered_committed_count, 100u);

    std::cout << "[CF08B_TIMING] reserve_new_mean_us=" << new_mean << " p99_us=" << new_p99
              << " replay_hit_mean_us=" << hit_mean << " p99_us=" << hit_p99
              << " conflict_mean_us=" << conf_mean << " p99_us=" << conf_p99
              << " recover_200_frames_ms=" << rec_ms << "\n";

    EXPECT_LT(new_mean, 50.0);  EXPECT_LT(new_p99, 500.0);
    EXPECT_LT(hit_mean, 20.0);  EXPECT_LT(hit_p99, 200.0);
    EXPECT_LT(conf_mean, 20.0); EXPECT_LT(conf_p99, 200.0);
    EXPECT_LT(rec_ms, 500.0);
}

}  // namespace
}  // namespace robotcontroller::exec
