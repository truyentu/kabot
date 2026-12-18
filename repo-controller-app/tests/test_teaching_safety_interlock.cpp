// 4-group R3 verification suite for AI-TEACH-01-SH11:
// TeachingSafetyInterlock + TeachingOperationManager Gates + Live ControllerDaemonHost Integration (D1-A / D2-A / D3-A).
#include "robotcontroller/exec/TeachingSafetyInterlock.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingIdempotencyStore.hpp"
#include "robotcontroller/exec/TeachingOperationManager.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/exec/TeachingTraceReplay.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#if !defined(_WIN32_WINNT) || (_WIN32_WINNT < 0x0600)
#undef _WIN32_WINNT
#define _WIN32_WINNT 0x0600
#endif
#include <windows.h>
#include <sddl.h>
#endif

namespace robotcontroller::exec {
namespace {

using namespace robotcontroller::planning;

static_assert(!std::is_copy_constructible_v<TeachingSafetyInterlock>);
static_assert(!std::is_copy_assignable_v<TeachingSafetyInterlock>);
static_assert(!std::is_move_constructible_v<TeachingSafetyInterlock>);
static_assert(!std::is_move_assignable_v<TeachingSafetyInterlock>);
static_assert(noexcept(ToString(TeachingAuthorityTransitionHint::NONE)));
static_assert(noexcept(ParseTeachingAuthorityTransitionHint("expired")));
static_assert(noexcept(std::declval<TeachingSafetyInterlock&>().EvaluateCycle(std::declval<const TeachingSafetySignalSnapshot&>())));
static_assert(noexcept(std::declval<TeachingSafetyInterlock&>().OnDaemonShutdown(0ULL)));
static_assert(noexcept(std::declval<const TeachingSafetyInterlock&>().CurrentGateSnapshot()));

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kBaseNowNs = 3000000000000ULL;
constexpr const char* kCfgExpertPass = "Sh11!Expert#2026";
constexpr const char* kCfgAdminPass = "Sh11!Admin#2026";

std::atomic<uint64_t> g_dir_seq{1ULL};
std::atomic<uint64_t> g_req_seq{1ULL};

std::string NextReq(const char* pfx = "req") {
    return std::string(pfx) + "_" + std::to_string(g_req_seq.fetch_add(1ULL, std::memory_order_relaxed));
}

std::string FixturePath(const char* rel) {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string();
}

std::filesystem::path MakeScratchDir(std::string_view tag) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "sh11_safety_interlock";
    std::error_code ec;
    std::filesystem::create_directories(base, ec);
    const uint64_t id = g_dir_seq.fetch_add(1ULL, std::memory_order_relaxed);
    const auto now_ns = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto dir = base / (std::string(tag) + "_" + std::to_string(id) + "_" + std::to_string(now_ns));
    std::filesystem::create_directories(dir, ec);
    return dir;
}

bool ReadFileUtf8(const std::string& path, std::string& out) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) { return false; }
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
    r.travel_speed_mm_s = 220.0;
    r.preflow_ns = 5000000ULL;
    r.ignition_timeout_ns = 100000000ULL;
    r.crater_fill_ns = 5000000ULL;
    r.crater_wire_feed_mm_min = 3200.0;
    r.crater_voltage_v = 16.5;
    r.postflow_ns = 5000000ULL;
    r.arc_loss_timeout_ns = 25000000ULL;
    r.stale_feedback_ns = 15000000ULL;
    return r;
}

std::array<double, 16> MakeSe3Deg(double dx_mm, double dy_mm, double dz_mm,
                                  double droll_deg, double dpitch_deg, double dyaw_deg) noexcept {
    const double rr = droll_deg * kDegToRad, pp = dpitch_deg * kDegToRad, yy = dyaw_deg * kDegToRad;
    const double cr = std::cos(rr), sr = std::sin(rr);
    const double cp = std::cos(pp), sp = std::sin(pp);
    const double cy = std::cos(yy), sy = std::sin(yy);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, dx_mm,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, dy_mm,
            -sp, cp * sr, cp * cr, dz_mm,
            0.0, 0.0, 0.0, 1.0};
}

std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r) {
        for (std::size_t k = 0u; k < 4u; ++k) {
            for (std::size_t j = 0u; j < 4u; ++j) { c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j]; }
        }
    }
    c[12] = c[13] = c[14] = 0.0;
    c[15] = 1.0;
    return c;
}

struct Sh11Rig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    jobs::ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{}, q_near_entry{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets_fast{};
    std::string raw_world_json{};
    TeachingWorldHandle world{};
    TeachingPreviewContextHandle ctx_fast{}, ctx_collision{};
    LoweredTeachingProgram lowered_fast{};
    std::string init_error{};

    TeachingPreviewContextInput MakeCtxIn(const std::array<double, 11>& start_q, bool force_zone_reject = false) const {
        TeachingPreviewContextInput in{};
        in.world = world;
        in.catalog = catalog;
        in.assets = assets_fast;
        in.package = pkg;
        in.tool = tool;
        in.start_q11 = start_q;
        in.nominal_T_base_workpiece = nominal_wp_tf;
        in.collision_policy.floor_z_mm = -250.0;
        in.collision_policy.safety_margin_mm = 8.0;
        in.collision_policy.workpiece_torch_clearance_mm = 1.5;
        in.collision_policy.max_scene_age_ns = 10000000000ULL;
        in.collision_policy.substeps_per_segment = 1u;
        in.collision_policy.max_tcp_substep_mm = 100.0;
        in.zones.cartesian_count = 1u;
        in.zones.cartesian[0].id = 1u;
        in.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_PERMITTED;
        if (force_zone_reject) {
            in.zones.cartesian[0].min_xyz_mm = {-100.0, -100.0, -100.0};
            in.zones.cartesian[0].max_xyz_mm = {100.0, 100.0, 100.0};
        } else {
            in.zones.cartesian[0].min_xyz_mm = {-2000.0, -2000.0, -500.0};
            in.zones.cartesian[0].max_xyz_mm = {2000.0, 2000.0, 2500.0};
        }
        in.zones.cartesian[0].check_flange_and_wrist = false;
        in.envelope = {1.0, 1.0, 1.0, 0.5, 0.5, 0.5};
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
        in.now_monotonic_ns = kCapNs + 1000000ULL;
        in.max_world_age_ns = 10000000000ULL;
        return in;
    }

    bool Init() {
        const auto ls = robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg);
        if (!ls.ok) { init_error = ls.message; return false; }
        tool = {"torch_std", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
        tool_snap = {tool.tcp_id, tool.frame_id, tool.tcp_xyz_mm, tool.tcp_rpy_rad};
        q_home = BuildPackageHomeJoints11(pkg);
        if (!ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home)) { init_error = "FK failed"; return false; }
        if (!ReadFileUtf8(FixturePath("teaching/verified-workcell-b22.json"), raw_world_json)) { init_error = "read b22 failed"; return false; }
        std::string det;
        TeachingWorldValidationPolicy pol{true, true, true, 0.0, {"part_A", "fixture_B", "clamp_C"}};
        if (BuildVerifiedTeachingWorldSnapshot(raw_world_json, kCapNs, pol, world, &det) != TeachingWorldStatus::OK) { init_error = det; return false; }
        nominal_wp_tf = world->frames[0].transform_parent_to_frame;
        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }

        TeachingApprovedAssetsHandle assets_seed{};
        TeachingApprovedAssetsInput ai_seed{};
        auto r_seed = MakeValidRecipe("mig_steel");
        r_seed.travel_speed_mm_s = 80.0;
        ai_seed.recipes.push_back(r_seed);
        ai_seed.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai_seed.poses.push_back({"S1_exit", "wp_b22", {18.0, 0.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai_seed.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {12.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {18.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        if (BuildVerifiedTeachingApprovedAssets(ai_seed, assets_seed, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }

        TeachingApprovedAssetsInput ai_fast{};
        ai_fast.recipes.push_back(MakeValidRecipe("mig_steel"));
        ai_fast.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 220.0});
        ai_fast.poses.push_back({"S1_exit", "wp_b22", {8.0, 0.0, 2.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 220.0});
        ai_fast.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {6.5, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {8.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        if (BuildVerifiedTeachingApprovedAssets(ai_fast, assets_fast, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }

        TeachingPreviewContextHandle ctx_seed{};
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(q_home), ctx_seed, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }
        q_near_entry = q_home;
        SemanticLoweringOptions lopt{};
        lopt.require_sim_phase1 = true;
        LoweredTeachingProgram lo_seed{};
        if (ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world, *catalog, *assets_seed, lopt, lo_seed, &det) != SemanticResolveStatus::OK) {
            init_error = det; return false;
        }
        if (ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world, *catalog, *assets_fast, lopt, lowered_fast, &det) != SemanticResolveStatus::OK) {
            init_error = det; return false;
        }
        for (const auto& blk : lo_seed.burst_ir.blocks) {
            if (blk.kind == IrBlockKind::MOTION_BURST && !blk.motion_segments.empty()) {
                BurstPreflightContext pctx{pkg, tool_snap, q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &ctx_seed->zones, nullptr,
                                           SceneRequirement::REQUIRED_VERIFIED_WORLD, world,
                                           TeachingWorldRuntimeCheck{true, true, true, kCapNs + 1000000ULL, 10000000000ULL,
                                                                     world->revision, world->calibration_revision, world->world_id,
                                                                     world->world_sha256, world->snapshot_sha256,
                                                                     world->scene_geometry_hash, {"part_A", "fixture_B", "clamp_C"}}};
                BurstPreflightResult pf{};
                if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) == BurstPreflightStatus::OK && pf.samples.size() > 25u) {
                    std::copy_n(pf.samples[pf.samples.size() - 25u].q_rad, 11u, q_near_entry.begin());
                }
                break;
            }
        }
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(q_near_entry, false), ctx_fast, &det) != TeachingPreviewStatus::OK) {
            init_error = det; return false;
        }
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(q_near_entry, true), ctx_collision, &det) != TeachingPreviewStatus::OK) {
            init_error = det; return false;
        }
        return true;
    }
};

const Sh11Rig& GetRig() {
    static Sh11Rig rig;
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

TeachingSafetySignalSnapshot MakeHealthySignals(uint64_t now_ns = kBaseNowNs, uint64_t epoch = 7ULL,
                                                std::string hmi_owner = "hmi_cobot_01",
                                                std::string hmi_sess = "hmi_sess_01",
                                                std::string teach_sess = "teach_sess_01") {
    TeachingSafetySignalSnapshot s{};
    s.now_monotonic_ns = now_ns;
    s.estop_active = false;
    s.safety_fault_active = false;
    s.live_arc_active = false;
    s.active_motion = false;
    s.audit_available = true;
    s.operation_mode_is_t1 = true;
    s.daemon_shutting_down = false;
    s.strict_mastership_enforced = true;
    s.mastership_active = true;
    s.mastership_epoch = epoch;
    s.expiry_count = 0ULL;
    s.takeover_count = 0ULL;
    s.mastership_owner_client_id = std::move(hmi_owner);
    s.hmi_session_id = std::move(hmi_sess);
    s.hmi_session_connected = true;
    s.role_is_expert = true;
    s.configured_auth_active = true;
    s.transition_hint = TeachingAuthorityTransitionHint::ACQUIRED;
    s.teaching_endpoint_online = true;
    s.teaching_endpoint_faulted = false;
    s.teaching_disconnect_seq = 0ULL;
    s.active_teaching_session_id = std::move(teach_sess);
    return s;
}

TeachingApprovalLiveSnapshot MakeLive(const TeachingOperationCaller& hmi, const TeachingPreviewArtifact& art,
                                      uint64_t epoch = 7ULL, uint64_t now_ns = kBaseNowNs, uint64_t boot_epoch = 10ULL) {
    TeachingApprovalLiveSnapshot s{};
    s.hmi_session_authenticated = true;
    s.principal_kind = hmi.principal;
    s.authenticated_client_id = hmi.client_id;
    s.operator_session_id = hmi.session_id;
    s.has_verified_role = true;
    s.user_role = ipc::AuthRole::EXPERT;
    s.role_auth_source = ipc::RoleAuthSource::CONFIGURED;
    s.operation_mode = jobs::OperationMode::MANUAL_T1;
    s.strict_mastership_policy = true;
    s.mastership_active = true;
    s.mastership_owner_client_id = hmi.client_id;
    s.mastership_epoch = epoch;
    s.mastership_remaining_ttl_ms = 5000ULL;
    s.daemon_boot_epoch = boot_epoch;
    s.current_world_id = art.world_id;
    s.current_world_revision = art.world_revision;
    s.current_pins = art.pins;
    s.payload_verified = true;
    s.safety_fault_active = false;
    s.estop_active = false;
    s.active_motion = false;
    s.live_arc_active = false;
    s.audit_available = true;
    s.now_monotonic_ns = now_ns;
    return s;
}

TeachingPoseObservation MakeSimPoseObs(const TeachingPreviewContext& ctx, const std::array<double, 16>& local_delta_tf,
                                       uint64_t obs_rev = 1ULL) {
    TeachingPoseObservation obs{};
    obs.world_id = ctx.world->world_id;
    obs.workpiece_frame_id = ctx.pins.workpiece_frame_id;
    obs.provenance_source = "SIM_FIXTURE";
    obs.clock_domain = "SIMULATION";
    obs.source_id = "sim_pose_sensor_b22";
    obs.base_world_revision = ctx.world->revision;
    obs.nominal_calibration_revision = ctx.world->calibration_revision;
    obs.observation_revision = obs_rev;
    obs.observed_ts_ns = kCapNs + 2000000ULL;
    obs.now_observation_ns = kCapNs + 3000000ULL;
    obs.max_observation_age_ns = 2000000000ULL;
    obs.t_base_workpiece_observed = MulSe3(ctx.nominal_T_base_workpiece, local_delta_tf);
    return obs;
}

struct ThreadJoiner {
    std::thread& t;
    ~ThreadJoiner() noexcept {
        if (t.joinable()) { t.join(); }
    }
};

bool WaitForOpState(const TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const std::string& op_id,
                    TeachingOperationState wanted, TeachingOperationStateView& out_view, uint32_t timeout_ms = 30000u) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (mgr.GetOperationState(caller, op_id, out_view) == TeachingOperationStatus::OK && out_view.execution_state == wanted) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
    (void)mgr.GetOperationState(caller, op_id, out_view);
    return out_view.execution_state == wanted;
}

struct InterlockStackEnv {
    ITeachingApprovalCommitSink* custom_sink = nullptr;
    TeachingApprovalTransactionManager approval_mgr;
    TeachingIdempotencyStore idem_store;
    TeachingPreviewWorker worker;
    TeachingSimTraceReplay replay;
    TeachingOperationManager mgr;
    TeachingSafetyInterlock interlock;

    explicit InterlockStackEnv(TeachingReplayClockMode mode = TeachingReplayClockMode::MANUAL_STEP,
                               ITeachingApprovalCommitSink* sink = nullptr, ITeachingReplayBackend* alt_replay = nullptr)
        : custom_sink(sink),
          approval_mgr(sink),
          idem_store(),
          worker(),
          replay(nullptr, TeachingTraceReplayConfig{mode, 16u, 500u, kDefaultSimReplayTickPeriodNs}),
          mgr(&worker, &approval_mgr, nullptr, alt_replay != nullptr ? alt_replay : static_cast<ITeachingReplayBackend*>(&replay), &idem_store),
          interlock(&mgr) {
        replay.BindOperationManager(&mgr);
    }

    ~InterlockStackEnv() {
        replay.Stop();
        worker.Stop();
    }
};

TeachingReplaySessionState ReplayStateOf(const TeachingSimTraceReplay& replay, std::string_view op_id) noexcept {
    TeachingReplaySnapshot snap{};
    return replay.GetReplaySnapshot(op_id, snap) == TeachingOperationStatus::OK
               ? snap.state
               : TeachingReplaySessionState::NOT_FOUND;
}

std::string CreateOp(TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const Sh11Rig& rig) {
    TeachingOperationCreateRequest req{};
    req.request_id = NextReq("creq");
    req.idempotency_key = NextReq("cidem");
    req.raw_semantic_flow_json = GoldenFlowB22Json();
    req.world = rig.world;
    req.catalog = rig.catalog;
    req.now_monotonic_ns = kBaseNowNs;
    TeachingOperationStateView v{};
    EXPECT_EQ(mgr.CreateOperation(caller, req, v), TeachingOperationStatus::OK);
    return v.operation_id;
}

void ValidateOp(TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const Sh11Rig& rig, const std::string& op_id) {
    TeachingOperationValidateRequest req{};
    req.operation_id = op_id;
    req.request_id = NextReq("vreq");
    req.idempotency_key = NextReq("videm");
    req.context = rig.ctx_fast;
    TeachingOperationStateView v{};
    ASSERT_EQ(mgr.ValidateOperation(caller, req, v), TeachingOperationStatus::OK);
    ASSERT_EQ(v.execution_state, TeachingOperationState::VALIDATED);
}

void PreviewToState(TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const std::string& op_id,
                    const TeachingPreviewContextHandle& ctx, TeachingOperationState wanted, TeachingOperationStateView& out_v) {
    TeachingOperationPreviewRequest req{};
    req.operation_id = op_id;
    req.request_id = NextReq("preq");
    req.idempotency_key = NextReq("pidem");
    req.context = ctx;
    TeachingOperationPreviewAccepted acc{};
    ASSERT_EQ(mgr.PreviewOperation(caller, req, acc), TeachingOperationStatus::ACCEPTED);
    ASSERT_TRUE(WaitForOpState(mgr, caller, op_id, wanted, out_v));
}

TeachingOperationBeginApprovalRequest MakeBeginReq(std::string op_id, std::string tpl_id, std::string phash,
                                                   uint64_t draft_rev = 1ULL,
                                                   uint64_t ttl_ns = kDefaultTeachingApprovalTtlNs) {
    TeachingOperationBeginApprovalRequest r{};
    r.operation_id = std::move(op_id);
    r.request_id = NextReq("breq");
    r.idempotency_key = NextReq("bidem");
    r.template_id = std::move(tpl_id);
    r.expected_preview_hash = std::move(phash);
    r.expected_draft_revision = draft_rev;
    r.requested_ttl_ns = ttl_ns;
    return r;
}

TeachingOperationCommitApprovalRequest MakeCommitReq(std::string op_id, std::string approval_id,
                                                     std::string phash, std::string challenge,
                                                     uint64_t draft_rev = 1ULL) {
    TeachingOperationCommitApprovalRequest r{};
    r.operation_id = std::move(op_id);
    r.request_id = NextReq("cmreq");
    r.idempotency_key = NextReq("cmidem");
    r.approval_id = std::move(approval_id);
    r.preview_hash = std::move(phash);
    r.one_time_challenge = std::move(challenge);
    r.expected_draft_revision = draft_rev;
    return r;
}

struct ActiveOpBundle {
    std::string op_id;
    std::string approval_id;
    std::string preview_hash;
    TeachingPreviewArtifactHandle art;
    TeachingApprovalLiveSnapshot live;
};

ActiveOpBundle AdvanceToApprovedOrReplaying(TeachingOperationManager& mgr, const TeachingOperationCaller& teach,
                                            const TeachingOperationCaller& hmi, const Sh11Rig& rig,
                                            uint64_t epoch, bool start_replay, uint64_t now_ns = kBaseNowNs) {
    ActiveOpBundle b{};
    b.op_id = CreateOp(mgr, teach, rig);
    ValidateOp(mgr, teach, rig, b.op_id);
    TeachingOperationStateView v{};
    PreviewToState(mgr, teach, b.op_id, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v);
    b.preview_hash = v.preview_hash;
    EXPECT_EQ(mgr.GetPreviewArtifact(hmi, b.op_id, b.art), TeachingOperationStatus::OK);
    if (!b.art) {
        ADD_FAILURE() << "missing preview artifact for " << b.op_id;
        return b;
    }
    b.live = MakeLive(hmi, *b.art, epoch, now_ns);

    TeachingApprovalBeginResult br{};
    TeachingOperationBeginApprovalRequest breq{};
    breq.operation_id = b.op_id;
    breq.request_id = NextReq("breq");
    breq.idempotency_key = NextReq("bidem");
    breq.template_id = "tpl_sh11";
    breq.expected_preview_hash = b.preview_hash;
    breq.expected_draft_revision = 1ULL;
    EXPECT_EQ(mgr.BeginApproval(hmi, breq, b.live, br, &v), TeachingOperationStatus::OK);
    b.approval_id = br.transaction.approval_id;

    TeachingApprovalTransaction tx{};
    TeachingOperationCommitApprovalRequest creq{};
    creq.operation_id = b.op_id;
    creq.request_id = NextReq("cmreq");
    creq.idempotency_key = NextReq("cmidem");
    creq.approval_id = b.approval_id;
    creq.preview_hash = b.preview_hash;
    creq.one_time_challenge = br.one_time_challenge;
    creq.expected_draft_revision = 1ULL;
    EXPECT_EQ(mgr.CommitApproval(hmi, creq, b.live, tx, &v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::APPROVED_SIM);

    if (start_replay) {
        TeachingOperationStartRequest sreq{};
        sreq.operation_id = b.op_id;
        sreq.request_id = NextReq("sreq");
        sreq.idempotency_key = NextReq("sidem");
        sreq.approval_id = b.approval_id;
        sreq.expected_preview_hash = b.preview_hash;
        EXPECT_EQ(mgr.StartSimulation(hmi, sreq, b.live, v), TeachingOperationStatus::OK);
        EXPECT_EQ(v.execution_state, TeachingOperationState::REPLAYING);
    }
    return b;
}

// ============================================================================
// GROUP 1: UNIT & LIVE DAEMON INTEGRATION TESTS
// ============================================================================

TEST(TeachingSafetyInterlockTest, Unit_FailClosedDefaultsAndHelperMappings) {
    const TeachingSafetySignalSnapshot def{};
    EXPECT_TRUE(def.estop_active);
    EXPECT_TRUE(def.safety_fault_active);
    EXPECT_TRUE(def.live_arc_active);
    EXPECT_TRUE(def.active_motion);
    EXPECT_FALSE(def.audit_available);
    EXPECT_FALSE(def.operation_mode_is_t1);
    EXPECT_FALSE(def.mastership_active);
    EXPECT_FALSE(def.role_is_expert);
    EXPECT_FALSE(def.configured_auth_active);

    TeachingSafetyInterlock standalone(nullptr);
    const auto g0 = standalone.CurrentGateSnapshot();
    EXPECT_TRUE(g0.is_global_safety_blocked);
    EXPECT_FALSE(g0.is_hmi_execution_ready);
    EXPECT_FALSE(g0.auto_resume_permitted);
    EXPECT_EQ(g0.active_global_block_mask, kTeachingDefaultFailClosedBlockMask);

    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("acquired"), TeachingAuthorityTransitionHint::ACQUIRED);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("renewed"), TeachingAuthorityTransitionHint::RENEWED);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("released"), TeachingAuthorityTransitionHint::RELEASED);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("expired"), TeachingAuthorityTransitionHint::EXPIRED);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("force_takeover"), TeachingAuthorityTransitionHint::FORCE_TAKEOVER);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("disconnected"), TeachingAuthorityTransitionHint::HMI_DISCONNECTED);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("hmi_disconnected"), TeachingAuthorityTransitionHint::HMI_DISCONNECTED);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("audit_failed_revoked"), TeachingAuthorityTransitionHint::AUDIT_REVOKED);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("none"), TeachingAuthorityTransitionHint::NONE);
    EXPECT_EQ(ParseTeachingAuthorityTransitionHint("unknown"), TeachingAuthorityTransitionHint::NONE);
    EXPECT_STREQ(ToString(TeachingAuthorityTransitionHint::FORCE_TAKEOVER), "FORCE_TAKEOVER");

    TeachingApprovalLiveSnapshot live{};
    live.estop_active = false;
    live.safety_fault_active = false;
    live.live_arc_active = false;
    live.active_motion = false;
    live.audit_available = true;
    live.operation_mode = jobs::OperationMode::MANUAL_T1;
    live.mastership_active = true;
    standalone.OverlayLiveApprovalGates(live);
    EXPECT_TRUE(live.estop_active);
    EXPECT_TRUE(live.safety_fault_active);
    EXPECT_TRUE(live.live_arc_active);
    EXPECT_TRUE(live.active_motion);
    EXPECT_FALSE(live.audit_available);
    EXPECT_EQ(live.operation_mode, jobs::OperationMode::AUTO);
    EXPECT_FALSE(live.mastership_active);
    EXPECT_FALSE(live.has_verified_role);
    EXPECT_FALSE(live.hmi_session_authenticated);

    // F1 regression: bound TeachingOperationManager MUST start fail-closed BEFORE the first EvaluateCycle!
    const auto& rig = GetRig();
    InterlockStackEnv fresh_env(TeachingReplayClockMode::MANUAL_STEP);
    TeachingOperationCreateRequest creq{};
    creq.request_id = NextReq("f1req");
    creq.idempotency_key = NextReq("f1idem");
    creq.raw_semantic_flow_json = GoldenFlowB22Json();
    creq.world = rig.world;
    creq.catalog = rig.catalog;
    creq.now_monotonic_ns = kBaseNowNs;
    TeachingOperationStateView fv{};
    EXPECT_EQ(fresh_env.mgr.CreateOperation(MakeTeachingCaller("teach_f1"), creq, fv),
              TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
    creq.request_id = NextReq("f1req_hmi");
    creq.idempotency_key = NextReq("f1idem_hmi");
    EXPECT_EQ(fresh_env.mgr.CreateOperation(MakeHmiCaller("hmi_f1", "hmi_cobot_01"), creq, fv),
              TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
}

TEST(TeachingSafetyInterlockTest, Unit_EstopPrecedenceAll16OperationStatesAnd7ApprovalStates_ZeroAutoResume) {
    const auto& rig = GetRig();
    const auto teach = MakeTeachingCaller("teach_g510");
    const auto hmi = MakeHmiCaller("hmi_g510", "hmi_cobot_01");

    struct ControllableSink : ITeachingApprovalCommitSink {
        std::atomic<bool> fail_next{false};
        std::atomic<bool> block_next{false};
        std::mutex m;
        std::condition_variable cv;
        bool entered = false, release = false;

        TeachingApprovalStatus PersistCommittedApproval(const TeachingApprovalTransaction& tx,
                                                        std::string& out_rcpt, std::string* out_det) noexcept override {
            if (fail_next.exchange(false, std::memory_order_acq_rel)) {
                if (out_det) { *out_det = "disk_persist_failed"; }
                return TeachingApprovalStatus::PERSISTENCE_FAILED;
            }
            if (block_next.exchange(false, std::memory_order_acq_rel)) {
                std::unique_lock<std::mutex> lk(m);
                entered = true;
                cv.notify_all();
                cv.wait(lk, [this] { return release; });
            }
            out_rcpt = "rcpt_" + tx.approval_id;
            return TeachingApprovalStatus::OK;
        }
    } sink;

    struct DeferCancelReplay final : ITeachingReplayBackend {
        TeachingSimTraceReplay* inner = nullptr;
        std::atomic<bool> fail_next_start{false};
        std::atomic<bool> virtual_start_next{false};
        std::atomic<bool> hold_cancelling{false};
        std::atomic<uint32_t> stop_calls{0u};
        std::mutex vm;
        std::string virtual_op_id;

        TeachingOperationStatus StartVerifiedReplay(std::string_view op_id, const TeachingPreviewArtifactHandle& art,
                                                    const TeachingApprovalTransaction& tx, std::string* det) noexcept override {
            if (fail_next_start.exchange(false, std::memory_order_acq_rel)) {
                if (det) { *det = "MOCK_REPLAY_START_FAIL"; }
                return TeachingOperationStatus::REPLAY_REJECTED;
            }
            if (virtual_start_next.exchange(false, std::memory_order_acq_rel)) {
                std::lock_guard<std::mutex> lk(vm);
                virtual_op_id.assign(op_id.data(), op_id.size());
                return TeachingOperationStatus::OK;
            }
            return inner->StartVerifiedReplay(op_id, art, tx, det);
        }
        TeachingOperationStatus RequestStopReplay(std::string_view op_id, std::string* det) noexcept override {
            stop_calls.fetch_add(1u, std::memory_order_relaxed);
            {
                std::lock_guard<std::mutex> lk(vm);
                if (!virtual_op_id.empty() && virtual_op_id == op_id) {
                    if (hold_cancelling.load(std::memory_order_acquire)) { return TeachingOperationStatus::ACCEPTED; }
                    virtual_op_id.clear();
                    return TeachingOperationStatus::OK;
                }
            }
            if (hold_cancelling.load(std::memory_order_acquire)) { return TeachingOperationStatus::ACCEPTED; }
            return inner->RequestStopReplay(op_id, det);
        }
        TeachingOperationStatus AuthorizePoseReverifiedReplay(std::string_view op_id, const TeachingPoseReverificationArtifact* rev,
                                                              const TeachingApprovalTransaction* tx, std::string* det) noexcept override {
            return inner->AuthorizePoseReverifiedReplay(op_id, rev, tx, det);
        }
    } proxy_rb;

    InterlockStackEnv env(TeachingReplayClockMode::MANUAL_STEP, &sink, &proxy_rb);
    proxy_rb.inner = &env.replay;

    uint64_t t_cur = kBaseNowNs;
    const auto healthy = MakeHealthySignals(t_cur, 7ULL, hmi.client_id, hmi.session_id, teach.session_id);
    const auto r0 = env.interlock.EvaluateCycle(healthy);
    EXPECT_FALSE(r0.global_safety_tripped);
    EXPECT_FALSE(r0.is_global_safety_blocked);
    EXPECT_TRUE(r0.is_hmi_execution_ready);
    EXPECT_FALSE(r0.auto_resume_permitted);

    // Run all 8 terminal/recovery operation states + terminal approval states (REJECTED, EXPIRED, INVALIDATED)
    // concurrently in term_thr while main thread builds the 8 active states + COMMITTING approval state!
    std::thread term_thr([&rig, &teach, &hmi, healthy]() {
        struct TermSink : ITeachingApprovalCommitSink {
            std::atomic<bool> fail_next{false};
            TeachingApprovalStatus PersistCommittedApproval(const TeachingApprovalTransaction& tx,
                                                            std::string& out_rcpt, std::string* out_det) noexcept override {
                if (fail_next.exchange(false, std::memory_order_acq_rel)) {
                    if (out_det) { *out_det = "disk_persist_failed"; }
                    return TeachingApprovalStatus::PERSISTENCE_FAILED;
                }
                out_rcpt = "rcpt_term_" + tx.approval_id;
                return TeachingApprovalStatus::OK;
            }
        } tsink;
        struct TermReplay final : ITeachingReplayBackend {
            TeachingSimTraceReplay* inner = nullptr;
            std::atomic<bool> fail_next_start{false};
            TeachingOperationStatus StartVerifiedReplay(std::string_view op_id, const TeachingPreviewArtifactHandle& art,
                                                        const TeachingApprovalTransaction& tx, std::string* det) noexcept override {
                if (fail_next_start.exchange(false, std::memory_order_acq_rel)) {
                    if (det) { *det = "MOCK_REPLAY_START_FAIL"; }
                    return TeachingOperationStatus::REPLAY_REJECTED;
                }
                return inner->StartVerifiedReplay(op_id, art, tx, det);
            }
            TeachingOperationStatus RequestStopReplay(std::string_view op_id, std::string* det) noexcept override {
                return inner->RequestStopReplay(op_id, det);
            }
            TeachingOperationStatus AuthorizePoseReverifiedReplay(std::string_view op_id, const TeachingPoseReverificationArtifact* rev,
                                                                  const TeachingApprovalTransaction* tx, std::string* det) noexcept override {
                return inner->AuthorizePoseReverifiedReplay(op_id, rev, tx, det);
            }
        } trb;
        InterlockStackEnv tenv(TeachingReplayClockMode::MANUAL_STEP, &tsink, &trb);
        trb.inner = &tenv.replay;
        uint64_t tt = kBaseNowNs;
        (void)tenv.interlock.EvaluateCycle(healthy);

        TeachingOperationStateView tv{};
        const std::string op_vfail = CreateOp(tenv.mgr, teach, rig);
        ValidateOp(tenv.mgr, teach, rig, op_vfail);
        PreviewToState(tenv.mgr, teach, op_vfail, rig.ctx_collision, TeachingOperationState::VERIFICATION_FAILED, tv);

        const std::string op_rej = CreateOp(tenv.mgr, teach, rig);
        ValidateOp(tenv.mgr, teach, rig, op_rej);
        PreviewToState(tenv.mgr, teach, op_rej, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, tv);
        TeachingPreviewArtifactHandle tart;
        EXPECT_EQ(tenv.mgr.GetPreviewArtifact(hmi, op_rej, tart), TeachingOperationStatus::OK);
        auto tlive = MakeLive(hmi, *tart, 7ULL, tt += 100ULL);
        TeachingApprovalBeginResult tbr{};
        EXPECT_EQ(tenv.mgr.BeginApproval(hmi, MakeBeginReq(op_rej, "tpl", tv.preview_hash), tlive, tbr, &tv), TeachingOperationStatus::OK);
        const std::string aid_rej = tbr.transaction.approval_id;
        TeachingApprovalTransaction ttx{};
        EXPECT_EQ(tenv.mgr.RejectApproval(hmi, {op_rej, NextReq(), NextReq(), aid_rej, "DECLINED"}, tlive, ttx, &tv), TeachingOperationStatus::OK);

        const std::string op_exp = CreateOp(tenv.mgr, teach, rig);
        ValidateOp(tenv.mgr, teach, rig, op_exp);
        PreviewToState(tenv.mgr, teach, op_exp, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, tv);
        EXPECT_EQ(tenv.mgr.GetPreviewArtifact(hmi, op_exp, tart), TeachingOperationStatus::OK);
        tlive = MakeLive(hmi, *tart, 7ULL, tt += 100ULL);
        EXPECT_EQ(tenv.mgr.BeginApproval(hmi, MakeBeginReq(op_exp, "tpl", tv.preview_hash, 1ULL, kMinTeachingApprovalTtlNs), tlive, tbr, &tv), TeachingOperationStatus::OK);
        const std::string aid_exp = tbr.transaction.approval_id;
        tt += kMinTeachingApprovalTtlNs + 100ULL;
        EXPECT_EQ(tenv.mgr.ExpireStale(tt), 1u);

        const std::string op_can = CreateOp(tenv.mgr, teach, rig);
        TeachingOperationCancelResult tcr{};
        EXPECT_EQ(tenv.mgr.CancelOperation(hmi, {op_can, NextReq(), NextReq(), "OP_CANCEL", tt += 100ULL}, tcr), TeachingOperationStatus::OK);

        const std::string op_pre_inv = CreateOp(tenv.mgr, teach, rig);
        ValidateOp(tenv.mgr, teach, rig, op_pre_inv);
        PreviewToState(tenv.mgr, teach, op_pre_inv, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, tv);
        EXPECT_EQ(tenv.mgr.GetPreviewArtifact(hmi, op_pre_inv, tart), TeachingOperationStatus::OK);
        tlive = MakeLive(hmi, *tart, 7ULL, tt += 100ULL);
        EXPECT_EQ(tenv.mgr.BeginApproval(hmi, MakeBeginReq(op_pre_inv, "tpl", tv.preview_hash), tlive, tbr, &tv), TeachingOperationStatus::OK);
        const std::string aid_pre_inv = tbr.transaction.approval_id;
        auto auto_live = tlive; auto_live.operation_mode = jobs::OperationMode::AUTO;
        EXPECT_EQ(tenv.mgr.RejectApproval(hmi, {op_pre_inv, NextReq(), NextReq(), aid_pre_inv, "D"}, auto_live, ttx, &tv), TeachingOperationStatus::AUTHORITY_DENIED);

        trb.fail_next_start.store(true, std::memory_order_release);
        auto b_flt = AdvanceToApprovedOrReplaying(tenv.mgr, teach, hmi, rig, 7ULL, false, tt += 100ULL);
        EXPECT_EQ(tenv.mgr.StartSimulation(hmi, {b_flt.op_id, NextReq(), NextReq(), b_flt.approval_id, b_flt.preview_hash}, b_flt.live, tv),
                  TeachingOperationStatus::REPLAY_REJECTED);

        auto b_done = AdvanceToApprovedOrReplaying(tenv.mgr, teach, hmi, rig, 7ULL, true, tt += 100ULL);
        EXPECT_EQ(tenv.replay.StepReplay(b_done.op_id, 10000u), TeachingOperationStatus::OK);

        auto testop = healthy;
        testop.now_monotonic_ns = (tt += 200ULL);
        testop.estop_active = true;
        EXPECT_TRUE(tenv.interlock.EvaluateCycle(testop).global_safety_tripped);

        auto check_term = [&](const std::string& id, TeachingOperationState expected) {
            TeachingOperationStateView x{};
            EXPECT_EQ(tenv.mgr.GetOperationState(hmi, id, x), TeachingOperationStatus::OK);
            EXPECT_EQ(x.execution_state, expected);
        };
        check_term(op_vfail, TeachingOperationState::VERIFICATION_FAILED);
        check_term(op_rej, TeachingOperationState::REJECTED);
        check_term(op_exp, TeachingOperationState::EXPIRED);
        check_term(op_can, TeachingOperationState::CANCELLED);
        check_term(op_pre_inv, TeachingOperationState::INVALIDATED);
        check_term(b_flt.op_id, TeachingOperationState::FAULTED);
        check_term(b_done.op_id, TeachingOperationState::COMPLETED);

        TeachingApprovalTransaction tx_chk{};
        EXPECT_EQ(tenv.approval_mgr.GetTransaction(aid_rej, tx_chk), TeachingApprovalStatus::OK);
        EXPECT_EQ(tx_chk.state, TeachingApprovalState::REJECTED);
        EXPECT_EQ(tenv.approval_mgr.GetTransaction(aid_exp, tx_chk), TeachingApprovalStatus::OK);
        EXPECT_EQ(tx_chk.state, TeachingApprovalState::EXPIRED);
        EXPECT_EQ(tenv.approval_mgr.GetTransaction(aid_pre_inv, tx_chk), TeachingApprovalStatus::OK);
        EXPECT_EQ(tx_chk.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(tx_chk.invalidation_reason, TeachingInvalidationReason::MODE_CHANGED);

        // 16th operation state: RECOVERY_REQUIRED stays RECOVERY_REQUIRED under E-stop interlock.
        InterlockStackEnv rec_env(TeachingReplayClockMode::MANUAL_STEP, &tsink);
        (void)rec_env.interlock.EvaluateCycle(healthy);
        const std::string op_rec = CreateOp(rec_env.mgr, teach, rig);
        ValidateOp(rec_env.mgr, teach, rig, op_rec);
        PreviewToState(rec_env.mgr, teach, op_rec, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, tv);
        EXPECT_EQ(rec_env.mgr.GetPreviewArtifact(hmi, op_rec, tart), TeachingOperationStatus::OK);
        const auto l_rec = MakeLive(hmi, *tart, 7ULL, tt += 100ULL);
        TeachingApprovalBeginResult br_rec{};
        EXPECT_EQ(rec_env.mgr.BeginApproval(hmi, MakeBeginReq(op_rec, "tpl", tv.preview_hash), l_rec, br_rec, &tv), TeachingOperationStatus::OK);
        tsink.fail_next.store(true, std::memory_order_release);
        EXPECT_EQ(rec_env.mgr.CommitApproval(hmi, MakeCommitReq(op_rec, br_rec.transaction.approval_id, tv.preview_hash, br_rec.one_time_challenge), l_rec, ttx, &tv),
                  TeachingOperationStatus::RECOVERY_REQUIRED);
        EXPECT_TRUE(rec_env.interlock.EvaluateCycle(testop).global_safety_tripped);
        EXPECT_EQ(rec_env.mgr.GetOperationState(hmi, op_rec, tv), TeachingOperationStatus::OK);
        EXPECT_EQ(tv.execution_state, TeachingOperationState::RECOVERY_REQUIRED);
        EXPECT_TRUE(rec_env.mgr.IsRecoveryRequired());
    });
    ThreadJoiner term_join{term_thr};

    TeachingOperationStateView v{};
    TeachingPreviewArtifactHandle art;
    TeachingOperationCancelResult cr{};

    // State: CANCELLING (started virtually so real replay backend stays free for b_rep, held until E-stop preempts CANCELLING -> INVALIDATED!)
    proxy_rb.virtual_start_next.store(true, std::memory_order_release);
    auto b_cing = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi, rig, 7ULL, true, t_cur += 100ULL);
    proxy_rb.hold_cancelling.store(true, std::memory_order_release);
    EXPECT_EQ(env.mgr.CancelOperation(hmi, {b_cing.op_id, NextReq(), NextReq(), "HOLD_CANCEL", t_cur += 100ULL}, cr),
              TeachingOperationStatus::ACCEPTED);
    EXPECT_EQ(cr.execution_state, TeachingOperationState::CANCELLING);
    proxy_rb.hold_cancelling.store(false, std::memory_order_release);

    // Active states: CREATED (keep committed_creq for idempotency replay under E-stop!), VALIDATED, PREVIEW_READY, REVIEW_OPEN, APPROVED_SIM (with pose grant), REPLAYING
    TeachingOperationCreateRequest committed_creq{};
    committed_creq.request_id = NextReq("creq_idem");
    committed_creq.idempotency_key = NextReq("cidem_replay");
    committed_creq.raw_semantic_flow_json = GoldenFlowB22Json();
    committed_creq.world = rig.world;
    committed_creq.catalog = rig.catalog;
    committed_creq.now_monotonic_ns = (t_cur += 50ULL);
    ASSERT_EQ(env.mgr.CreateOperation(teach, committed_creq, v), TeachingOperationStatus::OK);
    const std::string op_created = v.operation_id;
    const std::string op_validated = CreateOp(env.mgr, teach, rig);
    ValidateOp(env.mgr, teach, rig, op_validated);
    const std::string op_pready = CreateOp(env.mgr, teach, rig);
    ValidateOp(env.mgr, teach, rig, op_pready);
    PreviewToState(env.mgr, teach, op_pready, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v);

    const std::string op_revopen = CreateOp(env.mgr, teach, rig);
    ValidateOp(env.mgr, teach, rig, op_revopen);
    PreviewToState(env.mgr, teach, op_revopen, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v);
    ASSERT_EQ(env.mgr.GetPreviewArtifact(hmi, op_revopen, art), TeachingOperationStatus::OK);
    auto live = MakeLive(hmi, *art, 7ULL, t_cur += 100ULL);
    TeachingApprovalBeginResult br_open{};
    ASSERT_EQ(env.mgr.BeginApproval(hmi, MakeBeginReq(op_revopen, "tpl", v.preview_hash), live, br_open, &v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REVIEW_OPEN);

    auto b_appsim = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi, rig, 7ULL, false, t_cur += 100ULL);
    TeachingPoseReverificationArtifact pose_rev{};
    ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, b_appsim.op_id, MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.4, -0.3, 0.2, 0.0, 0.0, 0.2), 1ULL),
                                           b_appsim.live, pose_rev, &v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::APPROVED_SIM);

    auto b_rep = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi, rig, 7ULL, false, t_cur += 100ULL);
    const TeachingOperationStartRequest committed_sreq{
        b_rep.op_id, NextReq("sreq_idem"), NextReq("sidem_replay"), b_rep.approval_id, b_rep.preview_hash};
    ASSERT_EQ(env.mgr.StartSimulation(hmi, committed_sreq, b_rep.live, v), TeachingOperationStatus::OK);
    ASSERT_EQ(env.replay.StepReplay(b_rep.op_id, 3u), TeachingOperationStatus::OK);

    // Concurrent COMMITTING approval transaction (7th approval state) + PREVIEWING operation (15th op state)
    const std::string op_committing = CreateOp(env.mgr, teach, rig);
    ValidateOp(env.mgr, teach, rig, op_committing);
    PreviewToState(env.mgr, teach, op_committing, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v);
    ASSERT_EQ(env.mgr.GetPreviewArtifact(hmi, op_committing, art), TeachingOperationStatus::OK);
    const auto live_cm = MakeLive(hmi, *art, 7ULL, t_cur += 100ULL);
    TeachingApprovalBeginResult br_cm{};
    ASSERT_EQ(env.mgr.BeginApproval(hmi, MakeBeginReq(op_committing, "tpl", v.preview_hash), live_cm, br_cm, &v), TeachingOperationStatus::OK);

    sink.block_next.store(true, std::memory_order_release);
    TeachingOperationStatus cm_thread_status = TeachingOperationStatus::OK;
    std::thread cm_thr([&]() {
        TeachingApprovalTransaction tx_cm{};
        TeachingOperationStateView v_cm{};
        cm_thread_status = env.mgr.CommitApproval(
            hmi, MakeCommitReq(op_committing, br_cm.transaction.approval_id, v.preview_hash, br_cm.one_time_challenge),
            live_cm, tx_cm, &v_cm);
    });
    struct CmJoinGuard {
        ControllableSink& s;
        std::thread& t;
        ~CmJoinGuard() noexcept {
            if (t.joinable()) {
                { std::lock_guard<std::mutex> lk(s.m); s.release = true; }
                s.cv.notify_all();
                t.join();
            }
        }
    } cm_guard{sink, cm_thr};
    {
        std::unique_lock<std::mutex> lk(sink.m);
        sink.cv.wait(lk, [&] { return sink.entered; });
    }
    TeachingApprovalTransaction mid_tx{};
    ASSERT_EQ(env.approval_mgr.GetTransaction(br_cm.transaction.approval_id, mid_tx), TeachingApprovalStatus::OK);
    EXPECT_EQ(mid_tx.state, TeachingApprovalState::COMMITTING);

    // Submit PREVIEWING operation right before asserting E-stop (with simultaneous MODE_CHANGED to test E-stop supremacy!)
    const std::string op_previewing = CreateOp(env.mgr, teach, rig);
    ValidateOp(env.mgr, teach, rig, op_previewing);
    TeachingOperationPreviewAccepted pacc{};
    TeachingOperationPreviewRequest preq{};
    preq.operation_id = op_previewing;
    preq.request_id = NextReq("preq");
    preq.idempotency_key = NextReq("pidem");
    preq.context = rig.ctx_fast;
    ASSERT_EQ(env.mgr.PreviewOperation(teach, preq, pacc), TeachingOperationStatus::ACCEPTED);

    auto estop_snap = healthy;
    estop_snap.now_monotonic_ns = (t_cur += 200ULL);
    estop_snap.estop_active = true;
    estop_snap.operation_mode_is_t1 = false;  // Co-occurring lower-priority fault: E-stop MUST win!
    const auto rep_estop = env.interlock.EvaluateCycle(estop_snap);
    EXPECT_TRUE(rep_estop.global_safety_tripped);
    EXPECT_TRUE(rep_estop.is_global_safety_blocked);
    EXPECT_FALSE(rep_estop.is_hmi_execution_ready);
    EXPECT_FALSE(rep_estop.auto_resume_permitted);
    EXPECT_EQ(rep_estop.global_reason, TeachingInvalidationReason::ESTOP_ASSERTED);
    EXPECT_EQ(rep_estop.fault_code, "ESTOP_ASSERTED");

    {
        std::lock_guard<std::mutex> lk(sink.m);
        sink.release = true;
    }
    sink.cv.notify_all();
    cm_thr.join();
    EXPECT_EQ(cm_thread_status, TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);

    // Verify all active operations became INVALIDATED, replay stopped, pose grant revoked, and terminals stayed intact.
    for (const std::string& id : {op_created, op_validated, op_pready, op_revopen, b_appsim.op_id, b_rep.op_id, b_cing.op_id, op_committing}) {
        ASSERT_EQ(env.mgr.GetOperationState(hmi, id, v), TeachingOperationStatus::OK) << id;
        EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED) << id;
        EXPECT_TRUE(v.terminal) << id;
        EXPECT_FALSE(v.auto_replay_authorized) << id;
    }
    ASSERT_EQ(env.mgr.GetOperationState(hmi, op_previewing, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
    EXPECT_EQ(ReplayStateOf(env.replay, b_rep.op_id), TeachingReplaySessionState::STOPPED);
    EXPECT_FALSE(env.replay.IsReplayActive());

    // Verify all previously active approval transactions (REVIEW_OPEN, COMMITTING, APPROVED) are now INVALIDATED(ESTOP_ASSERTED).
    for (const std::string& aid : {br_open.transaction.approval_id, br_cm.transaction.approval_id, b_appsim.approval_id, b_rep.approval_id}) {
        TeachingApprovalTransaction atx{};
        ASSERT_EQ(env.approval_mgr.GetTransaction(aid, atx), TeachingApprovalStatus::OK);
        EXPECT_EQ(atx.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(atx.invalidation_reason, TeachingInvalidationReason::ESTOP_ASSERTED);
    }

    // Level-blocking while E-stop remains active: BOTH fresh CreateOperation AND idempotency replays of already-committed requests MUST fail closed!
    TeachingOperationCreateRequest blocked_creq{};
    blocked_creq.request_id = NextReq("bcreq");
    blocked_creq.idempotency_key = NextReq("bcidem");
    blocked_creq.raw_semantic_flow_json = GoldenFlowB22Json();
    blocked_creq.world = rig.world;
    blocked_creq.catalog = rig.catalog;
    blocked_creq.now_monotonic_ns = (t_cur += 100ULL);
    EXPECT_EQ(env.mgr.CreateOperation(teach, blocked_creq, v), TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
    EXPECT_EQ(env.mgr.CreateOperation(teach, committed_creq, v), TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
    EXPECT_EQ(env.mgr.StartSimulation(hmi, committed_sreq, b_rep.live, v), TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);

    term_thr.join();

    // Clear E-stop & return to healthy MANUAL_T1: ZERO auto-resume of invalidated operations, new op permitted.
    auto cleared = healthy;
    cleared.now_monotonic_ns = (t_cur += 500ULL);
    const auto rep_clr = env.interlock.EvaluateCycle(cleared);
    EXPECT_FALSE(rep_clr.global_safety_tripped);
    EXPECT_FALSE(rep_clr.is_global_safety_blocked);
    EXPECT_TRUE(rep_clr.is_hmi_execution_ready);
    EXPECT_FALSE(rep_clr.auto_resume_permitted);

    ASSERT_EQ(env.mgr.GetOperationState(hmi, b_rep.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
    EXPECT_EQ(ReplayStateOf(env.replay, b_rep.op_id), TeachingReplaySessionState::STOPPED);
    EXPECT_FALSE(env.replay.IsReplayActive());
    EXPECT_EQ(env.mgr.StartSimulation(hmi, {b_appsim.op_id, NextReq(), NextReq(), b_appsim.approval_id, pose_rev.reverified_preview_hash}, b_appsim.live, v),
              TeachingOperationStatus::INVALID_OPERATION_STATE);
    // Direct attempt to bypass manager into replay backend using revoked pose-reverified artifact MUST ALSO fail closed!
    EXPECT_EQ(env.replay.StartVerifiedReplay(b_appsim.op_id, pose_rev.execution_artifact, mid_tx, nullptr),
              TeachingOperationStatus::REPLAY_REJECTED);

    // Brand-new operation succeeds cleanly after clear.
    const std::string op_fresh = CreateOp(env.mgr, teach, rig);
    EXPECT_FALSE(op_fresh.empty());
}

TEST(TeachingSafetyInterlockTest, Unit_GlobalFaultsModeChangeLiveArcActiveMotionAuditLossAndDaemonShutdown) {
    const auto& rig = GetRig();
    const auto teach = MakeTeachingCaller("teach_glob");
    const auto hmi = MakeHmiCaller("hmi_glob", "hmi_cobot_01");

    struct CaseSpec {
        const char* label;
        void (*mutate)(TeachingSafetySignalSnapshot&);
        TeachingInvalidationReason expected_reason;
        const char* expected_code;
    };
    const std::array<CaseSpec, 6u> cases{{
        {"servo_safety_fault", +[](TeachingSafetySignalSnapshot& s) { s.safety_fault_active = true; }, TeachingInvalidationReason::SAFETY_FAULT, "SAFETY_FAULT"},
        {"live_arc_active", +[](TeachingSafetySignalSnapshot& s) { s.live_arc_active = true; }, TeachingInvalidationReason::SAFETY_FAULT, "LIVE_ARC_ACTIVE"},
        {"audit_unavailable", +[](TeachingSafetySignalSnapshot& s) { s.audit_available = false; }, TeachingInvalidationReason::SAFETY_FAULT, "AUDIT_UNAVAILABLE"},
        {"audit_revoked_hint", +[](TeachingSafetySignalSnapshot& s) { s.transition_hint = TeachingAuthorityTransitionHint::AUDIT_REVOKED; }, TeachingInvalidationReason::SAFETY_FAULT, "AUDIT_UNAVAILABLE"},
        {"active_cell_motion", +[](TeachingSafetySignalSnapshot& s) { s.active_motion = true; }, TeachingInvalidationReason::SAFETY_FAULT, "ACTIVE_CELL_MOTION"},
        {"mode_not_t1", +[](TeachingSafetySignalSnapshot& s) { s.operation_mode_is_t1 = false; }, TeachingInvalidationReason::MODE_CHANGED, "MODE_NOT_MANUAL_T1"}
    }};

    std::vector<std::thread> case_threads;
    struct VecJoinGuard {
        std::vector<std::thread>& v;
        ~VecJoinGuard() noexcept {
            for (auto& t : v) { if (t.joinable()) { t.join(); } }
        }
    } case_guard{case_threads};
    case_threads.reserve(cases.size());
    for (const auto& c : cases) {
        case_threads.emplace_back([&rig, &teach, &hmi, c]() {
            InterlockStackEnv env(TeachingReplayClockMode::MANUAL_STEP);
            auto healthy = MakeHealthySignals(kBaseNowNs, 7ULL, hmi.client_id, hmi.session_id, teach.session_id);
            (void)env.interlock.EvaluateCycle(healthy);

            auto bundle = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi, rig, 7ULL, true, kBaseNowNs + 10ULL);
            auto bad = healthy;
            bad.now_monotonic_ns = kBaseNowNs + 100ULL;
            c.mutate(bad);

            const auto rep = env.interlock.EvaluateCycle(bad);
            EXPECT_TRUE(rep.global_safety_tripped) << c.label;
            EXPECT_TRUE(rep.is_global_safety_blocked) << c.label;
            EXPECT_EQ(rep.global_reason, c.expected_reason) << c.label;
            EXPECT_EQ(rep.fault_code, c.expected_code) << c.label;
            EXPECT_GE(rep.operations_invalidated, 1u) << c.label;

            TeachingOperationStateView v{};
            EXPECT_EQ(env.mgr.GetOperationState(hmi, bundle.op_id, v), TeachingOperationStatus::OK) << c.label;
            EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED) << c.label;
            EXPECT_EQ(v.fault_code, c.expected_code) << c.label;
            EXPECT_EQ(ReplayStateOf(env.replay, bundle.op_id), TeachingReplaySessionState::STOPPED) << c.label;
            EXPECT_FALSE(env.replay.IsReplayActive()) << c.label;

            // Escalation check: pressing E-stop on top of an active non-E-stop block MUST escalate to ESTOP_ASSERTED!
            auto esc = bad;
            esc.now_monotonic_ns += 50ULL;
            esc.estop_active = true;
            const auto rep_esc = env.interlock.EvaluateCycle(esc);
            EXPECT_TRUE(rep_esc.global_safety_tripped) << c.label;
            EXPECT_EQ(rep_esc.global_reason, TeachingInvalidationReason::ESTOP_ASSERTED) << c.label;
            EXPECT_EQ(env.interlock.CurrentGateSnapshot().active_global_reason, TeachingInvalidationReason::ESTOP_ASSERTED) << c.label;
        });
    }
    for (auto& t : case_threads) { t.join(); }

    // Daemon shutdown path (OnDaemonShutdown -> DAEMON_RESTART, 0 auto-resume).
    InterlockStackEnv sd_env(TeachingReplayClockMode::MANUAL_STEP);
    auto healthy = MakeHealthySignals(kBaseNowNs, 7ULL, hmi.client_id, hmi.session_id, teach.session_id);
    (void)sd_env.interlock.EvaluateCycle(healthy);
    auto bundle = AdvanceToApprovedOrReplaying(sd_env.mgr, teach, hmi, rig, 7ULL, true, kBaseNowNs + 10ULL);
    const auto rep_sd = sd_env.interlock.OnDaemonShutdown(kBaseNowNs + 999ULL);
    EXPECT_TRUE(rep_sd.global_safety_tripped);
    EXPECT_EQ(rep_sd.global_reason, TeachingInvalidationReason::DAEMON_RESTART);
    EXPECT_EQ(rep_sd.fault_code, "DAEMON_SHUTDOWN");
    TeachingOperationStateView v{};
    ASSERT_EQ(sd_env.mgr.GetOperationState(hmi, bundle.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
    EXPECT_EQ(ReplayStateOf(sd_env.replay, bundle.op_id), TeachingReplaySessionState::STOPPED);
    EXPECT_FALSE(sd_env.replay.IsReplayActive());
}

TEST(TeachingSafetyInterlockTest, Unit_HmiMastershipExpiryReleaseTakeoverDisconnectRoleDropAndStaleEpochToctou) {
    const auto& rig = GetRig();
    const auto teach = MakeTeachingCaller("teach_auth_01");
    const auto hmi_a = MakeHmiCaller("hmi_sess_a", "hmi_cobot_a", TeachingHmiPrincipalKind::HMI_COBOT);
    const auto hmi_b = MakeHmiCaller("hmi_sess_b", "hmi_kuka_b", TeachingHmiPrincipalKind::HMI_KUKA);

    std::thread t_extra([&]() {
        InterlockStackEnv renv(TeachingReplayClockMode::MANUAL_STEP);
        auto rs = MakeHealthySignals(kBaseNowNs, 8ULL, hmi_b.client_id, hmi_b.session_id, teach.session_id);
        (void)renv.interlock.EvaluateCycle(rs);
        auto b_disc = AdvanceToApprovedOrReplaying(renv.mgr, teach, hmi_b, rig, 8ULL, true, rs.now_monotonic_ns + 10ULL);
        rs.now_monotonic_ns += 100ULL;
        rs.hmi_session_connected = false;
        rs.transition_hint = TeachingAuthorityTransitionHint::HMI_DISCONNECTED;
        auto rrep = renv.interlock.EvaluateCycle(rs);
        EXPECT_TRUE(rrep.authority_tripped);
        EXPECT_EQ(rrep.authority_reason, TeachingInvalidationReason::HMI_DISCONNECTED);
        TeachingOperationStateView rv{};
        EXPECT_EQ(renv.mgr.GetOperationState(hmi_b, b_disc.op_id, rv), TeachingOperationStatus::OK);
        EXPECT_EQ(rv.execution_state, TeachingOperationState::INVALIDATED);

        rs.now_monotonic_ns += 100ULL;
        rs.mastership_epoch = 9ULL;
        rs.hmi_session_connected = true;
        rs.role_is_expert = true;
        rs.transition_hint = TeachingAuthorityTransitionHint::ACQUIRED;
        (void)renv.interlock.EvaluateCycle(rs);
        auto b_role = AdvanceToApprovedOrReplaying(renv.mgr, teach, hmi_b, rig, 9ULL, false, rs.now_monotonic_ns + 10ULL);
        // Also stage an unapproved TEACHING_PROPOSAL_ONLY PREVIEW_READY draft + capture a stale EXPERT live snapshot before ROLE_CHANGED!
        const std::string op_rc_draft = CreateOp(renv.mgr, teach, rig);
        ValidateOp(renv.mgr, teach, rig, op_rc_draft);
        TeachingOperationStateView v_rc_draft{};
        PreviewToState(renv.mgr, teach, op_rc_draft, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v_rc_draft);
        TeachingPreviewArtifactHandle art_rc;
        EXPECT_EQ(renv.mgr.GetPreviewArtifact(hmi_b, op_rc_draft, art_rc), TeachingOperationStatus::OK);
        const auto stale_expert_e9 = MakeLive(hmi_b, *art_rc, 9ULL, rs.now_monotonic_ns + 20ULL);

        rs.now_monotonic_ns += 100ULL;
        rs.role_is_expert = false;
        rs.transition_hint = TeachingAuthorityTransitionHint::NONE;
        rrep = renv.interlock.EvaluateCycle(rs);
        EXPECT_TRUE(rrep.authority_tripped);
        EXPECT_EQ(rrep.authority_reason, TeachingInvalidationReason::ROLE_CHANGED);
        EXPECT_EQ(renv.mgr.GetOperationState(hmi_b, b_role.op_id, rv), TeachingOperationStatus::OK);
        EXPECT_EQ(rv.execution_state, TeachingOperationState::INVALIDATED);
        // F2a regression: stale EXPERT live snapshot (without OverlayLiveApprovalGates) MUST be blocked by hmi_authority_blocked while role is OPERATOR!
        TeachingApprovalBeginResult br_rc_blocked{};
        EXPECT_EQ(renv.mgr.BeginApproval(hmi_b, MakeBeginReq(op_rc_draft, "tpl", v_rc_draft.preview_hash), stale_expert_e9, br_rc_blocked, &rv),
                  TeachingOperationStatus::AUTHORITY_DENIED);
        EXPECT_EQ(rv.execution_state, TeachingOperationState::PREVIEW_READY);

        rs.now_monotonic_ns += 100ULL;
        rs.role_is_expert = true;
        (void)renv.interlock.EvaluateCycle(rs);
        EXPECT_EQ(renv.mgr.GetOperationState(hmi_b, b_role.op_id, rv), TeachingOperationStatus::OK);
        EXPECT_EQ(rv.execution_state, TeachingOperationState::INVALIDATED);

        // Reuse op_rc_draft on restored EXPERT role at epoch 9 -> StartSimulation, then LEASE_RELEASED!
        TeachingApprovalBeginResult br_rc_ok{};
        const auto restored_e9 = MakeLive(hmi_b, *art_rc, 9ULL, rs.now_monotonic_ns + 10ULL);
        EXPECT_EQ(renv.mgr.BeginApproval(hmi_b, MakeBeginReq(op_rc_draft, "tpl", v_rc_draft.preview_hash), restored_e9, br_rc_ok, &rv),
                  TeachingOperationStatus::OK);
        TeachingApprovalTransaction tx_rc_ok{};
        EXPECT_EQ(renv.mgr.CommitApproval(hmi_b, MakeCommitReq(op_rc_draft, br_rc_ok.transaction.approval_id, v_rc_draft.preview_hash, br_rc_ok.one_time_challenge),
                                          restored_e9, tx_rc_ok, &rv), TeachingOperationStatus::OK);
        EXPECT_EQ(renv.mgr.StartSimulation(hmi_b, {op_rc_draft, NextReq("sreq"), NextReq("sidem"), tx_rc_ok.approval_id, v_rc_draft.preview_hash}, restored_e9, rv),
                  TeachingOperationStatus::OK);
        rs.now_monotonic_ns += 100ULL;
        rs.mastership_active = false;
        rs.hmi_session_connected = false;
        rs.mastership_epoch = 10ULL;
        rs.transition_hint = TeachingAuthorityTransitionHint::RELEASED;
        rrep = renv.interlock.EvaluateCycle(rs);
        EXPECT_TRUE(rrep.authority_tripped);
        EXPECT_EQ(rrep.authority_reason, TeachingInvalidationReason::LEASE_RELEASED);
        EXPECT_EQ(renv.mgr.GetOperationState(hmi_b, op_rc_draft, rv), TeachingOperationStatus::OK);
        EXPECT_EQ(rv.execution_state, TeachingOperationState::INVALIDATED);

        // F2b regression: acquire (epoch 11) + expire (epoch 12, mastership_active=false) occurring BETWEEN two EvaluateCycle snapshots MUST poison epoch 11!
        const std::string op_between = CreateOp(renv.mgr, teach, rig);
        ValidateOp(renv.mgr, teach, rig, op_between);
        PreviewToState(renv.mgr, teach, op_between, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v_rc_draft);
        EXPECT_EQ(renv.mgr.GetPreviewArtifact(hmi_b, op_between, art_rc), TeachingOperationStatus::OK);
        const auto stale_e11 = MakeLive(hmi_b, *art_rc, 11ULL, rs.now_monotonic_ns + 50ULL);

        rs.now_monotonic_ns += 100ULL;
        rs.mastership_active = false;
        rs.hmi_session_connected = false;
        rs.mastership_epoch = 12ULL;
        rs.expiry_count = 1ULL;
        rs.transition_hint = TeachingAuthorityTransitionHint::EXPIRED;
        rrep = renv.interlock.EvaluateCycle(rs);
        EXPECT_TRUE(rrep.authority_tripped);
        EXPECT_EQ(rrep.authority_reason, TeachingInvalidationReason::LEASE_EXPIRED);
        EXPECT_EQ(renv.interlock.CurrentGateSnapshot().last_invalidated_hmi_epoch, 11ULL);

        rs.now_monotonic_ns += 100ULL;
        rs.mastership_active = true;
        rs.hmi_session_connected = true;
        rs.role_is_expert = true;
        rs.mastership_epoch = 13ULL;
        rs.transition_hint = TeachingAuthorityTransitionHint::ACQUIRED;
        (void)renv.interlock.EvaluateCycle(rs);
        EXPECT_EQ(renv.mgr.BeginApproval(hmi_b, MakeBeginReq(op_between, "tpl", v_rc_draft.preview_hash), stale_e11, br_rc_blocked, &rv),
                  TeachingOperationStatus::AUTHORITY_DENIED);
    });
    ThreadJoiner extra_join{t_extra};

    InterlockStackEnv env(TeachingReplayClockMode::MANUAL_STEP);
    auto s = MakeHealthySignals(kBaseNowNs, 5ULL, hmi_a.client_id, hmi_a.session_id, teach.session_id);
    (void)env.interlock.EvaluateCycle(s);

    // Keep an unapproved TEACHING_PROPOSAL_ONLY PREVIEW_READY draft alive across HMI lease expiry (D2-A separation).
    const std::string teach_draft_op = CreateOp(env.mgr, teach, rig);
    ValidateOp(env.mgr, teach, rig, teach_draft_op);
    TeachingOperationStateView v_draft{};
    PreviewToState(env.mgr, teach, teach_draft_op, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v_draft);
    // Also create an HMI-owned CREATED draft (must BE invalidated on HMI lease loss).
    const std::string hmi_draft_op = CreateOp(env.mgr, hmi_a, rig);

    // 1) LEASE_EXPIRED (even when role simultaneously resets to OPERATOR as in ControlAuthorityManager!)
    auto b_exp = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi_a, rig, 5ULL, true, kBaseNowNs + 20ULL);
    const auto stale_live_e5 = b_exp.live;
    s.now_monotonic_ns += 100ULL;
    s.mastership_active = false;
    s.hmi_session_connected = false;
    s.role_is_expert = false;
    s.mastership_epoch = 6ULL;
    s.expiry_count = 1ULL;
    s.transition_hint = TeachingAuthorityTransitionHint::EXPIRED;
    auto rep = env.interlock.EvaluateCycle(s);
    EXPECT_FALSE(rep.global_safety_tripped);
    EXPECT_TRUE(rep.authority_tripped);
    EXPECT_EQ(rep.authority_reason, TeachingInvalidationReason::LEASE_EXPIRED);
    EXPECT_GE(rep.operations_invalidated, 2u);

    TeachingOperationStateView v{};
    ASSERT_EQ(env.mgr.GetOperationState(hmi_a, b_exp.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
    ASSERT_EQ(env.mgr.GetOperationState(hmi_a, hmi_draft_op, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
    EXPECT_EQ(ReplayStateOf(env.replay, b_exp.op_id), TeachingReplaySessionState::STOPPED);
    EXPECT_FALSE(env.replay.IsReplayActive());
    // Unapproved TEACHING_PROPOSAL_ONLY PREVIEW_READY draft stays intact!
    ASSERT_EQ(env.mgr.GetOperationState(teach, teach_draft_op, v_draft), TeachingOperationStatus::OK);
    EXPECT_EQ(v_draft.execution_state, TeachingOperationState::PREVIEW_READY);

    // TOCTOU stale-epoch attempt (using pre-expiry live snapshot at epoch 5) MUST fail closed with AUTHORITY_DENIED!
    TeachingApprovalBeginResult br_stale{};
    EXPECT_EQ(env.mgr.BeginApproval(hmi_a, MakeBeginReq(teach_draft_op, "tpl", v_draft.preview_hash),
                                    stale_live_e5, br_stale, &v),
              TeachingOperationStatus::AUTHORITY_DENIED);

    // 2) Re-acquire at epoch 7 -> old op stays INVALIDATED (0 auto-resume), new review on teach_draft_op succeeds, then FORCE_TAKEOVER by hmi_b at epoch 8!
    s.now_monotonic_ns += 100ULL;
    s.mastership_active = true;
    s.hmi_session_connected = true;
    s.role_is_expert = true;
    s.mastership_epoch = 7ULL;
    s.mastership_owner_client_id = hmi_a.client_id;
    s.hmi_session_id = hmi_a.session_id;
    s.transition_hint = TeachingAuthorityTransitionHint::ACQUIRED;
    (void)env.interlock.EvaluateCycle(s);
    ASSERT_EQ(env.mgr.GetOperationState(hmi_a, b_exp.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);

    TeachingPreviewArtifactHandle art_d;
    ASSERT_EQ(env.mgr.GetPreviewArtifact(hmi_a, teach_draft_op, art_d), TeachingOperationStatus::OK);
    const auto live_e7 = MakeLive(hmi_a, *art_d, 7ULL, s.now_monotonic_ns);
    TeachingApprovalBeginResult br_e7{};
    ASSERT_EQ(env.mgr.BeginApproval(hmi_a, MakeBeginReq(teach_draft_op, "tpl", v_draft.preview_hash), live_e7, br_e7, &v),
              TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REVIEW_OPEN);

    // Force takeover by hmi_b (epoch 7 -> 8) during REVIEW_OPEN!
    s.now_monotonic_ns += 100ULL;
    s.mastership_epoch = 8ULL;
    s.takeover_count = 1ULL;
    s.mastership_owner_client_id = hmi_b.client_id;
    s.hmi_session_id = hmi_b.session_id;
    s.transition_hint = TeachingAuthorityTransitionHint::FORCE_TAKEOVER;
    rep = env.interlock.EvaluateCycle(s);
    EXPECT_TRUE(rep.authority_tripped);
    EXPECT_EQ(rep.authority_reason, TeachingInvalidationReason::LEASE_TAKEOVER);
    ASSERT_EQ(env.mgr.GetOperationState(hmi_b, teach_draft_op, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);
    // Challenge from epoch 7 cannot be committed!
    TeachingApprovalTransaction tx_fail{};
    EXPECT_EQ(env.mgr.CommitApproval(hmi_a, MakeCommitReq(teach_draft_op, br_e7.transaction.approval_id, v_draft.preview_hash, br_e7.one_time_challenge),
                                     live_e7, tx_fail, &v),
              TeachingOperationStatus::AUTHORITY_DENIED);

    t_extra.join();
}

TEST(TeachingSafetyInterlockTest, Unit_TeachingSessionDisconnectRotationAndEndpointFaultIsolation) {
    const auto& rig = GetRig();
    const auto teach1 = MakeTeachingCaller("teach_pipe_s1");
    const auto teach2 = MakeTeachingCaller("teach_pipe_s2");
    const auto teach3 = MakeTeachingCaller("teach_pipe_s3");
    const auto hmi = MakeHmiCaller("hmi_sess_iso", "hmi_cobot_iso");

    InterlockStackEnv env(TeachingReplayClockMode::MANUAL_STEP);
    auto s = MakeHealthySignals(kBaseNowNs, 4ULL, hmi.client_id, hmi.session_id, teach1.session_id);
    (void)env.interlock.EvaluateCycle(s);

    // Start an HMI-approved REPLAYING operation + an APPROVED_SIM operation with a pose-reverified grant!
    auto b_appsim = AdvanceToApprovedOrReplaying(env.mgr, teach1, hmi, rig, 4ULL, false, kBaseNowNs + 10ULL);
    TeachingPoseReverificationArtifact pose_rev{};
    TeachingOperationStateView v{};
    ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, b_appsim.op_id, MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.3, 0.2, -0.1, 0.0, 0.0, 0.1), 1ULL),
                                           b_appsim.live, pose_rev, &v), TeachingOperationStatus::OK);
    auto b_replay = AdvanceToApprovedOrReplaying(env.mgr, teach1, hmi, rig, 4ULL, true, kBaseNowNs + 20ULL);

    // Create CREATED, VALIDATED, PREVIEWING, and unreviewed PREVIEW_READY under teach1.
    const std::string op_c1 = CreateOp(env.mgr, teach1, rig);
    const std::string op_v1 = CreateOp(env.mgr, teach1, rig);
    ValidateOp(env.mgr, teach1, rig, op_v1);
    const std::string op_r1 = CreateOp(env.mgr, teach1, rig);
    ValidateOp(env.mgr, teach1, rig, op_r1);
    PreviewToState(env.mgr, teach1, op_r1, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v);

    // Submit op_p1 with a slow full-substep 64-corner context (~3.5s sweep, <20ms cooperative cancel) so op_p1 is deterministically caught in PREVIEWING!
    auto cin_slow = rig.MakeCtxIn(rig.q_home, false);
    cin_slow.collision_policy.substeps_per_segment = 8u;
    cin_slow.collision_policy.max_tcp_substep_mm = 15.0;
    TeachingPreviewContextHandle ctx_slow;
    std::string slow_det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_slow, ctx_slow, &slow_det), TeachingPreviewStatus::OK) << slow_det;

    const std::string op_p1 = CreateOp(env.mgr, teach1, rig);
    ValidateOp(env.mgr, teach1, rig, op_p1);
    TeachingOperationPreviewAccepted pacc{};
    TeachingOperationPreviewRequest preq{};
    preq.operation_id = op_p1;
    preq.request_id = NextReq("preq");
    preq.idempotency_key = NextReq("pidem");
    preq.context = ctx_slow;
    ASSERT_EQ(env.mgr.PreviewOperation(teach1, preq, pacc), TeachingOperationStatus::ACCEPTED);
    ASSERT_EQ(env.mgr.GetOperationState(hmi, op_p1, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::PREVIEWING);

    // Disconnect teach1: pending CREATED/VALIDATED/PREVIEWING of teach1 cancel; dead session rejected; PREVIEW_READY & HMI REPLAYING survive!
    s.now_monotonic_ns += 50ULL;
    s.active_teaching_session_id.clear();
    s.teaching_disconnect_seq = 1ULL;
    auto rep = env.interlock.EvaluateCycle(s);
    EXPECT_TRUE(rep.teaching_session_disconnected);
    EXPECT_FALSE(rep.global_safety_tripped);
    EXPECT_FALSE(rep.authority_tripped);
    EXPECT_EQ(rep.operations_cancelled, 3u);

    for (const std::string& id : {op_c1, op_v1, op_p1}) {
        ASSERT_EQ(env.mgr.GetOperationState(hmi, id, v), TeachingOperationStatus::OK);
        EXPECT_EQ(v.execution_state, TeachingOperationState::CANCELLED);
        EXPECT_TRUE(v.cancel_acknowledged);
    }

    // F3 regression: ephemeral teaching session disconnecting before creating any OpEntry is still blacklisted immediately!
    EXPECT_EQ(env.interlock.NotifyTeachingSessionDisconnected("teach_ephemeral_burst", s.now_monotonic_ns + 2ULL, "TEACHING_SESSION_DISCONNECTED"), 0u);
    TeachingOperationCreateRequest eph_creq{};
    eph_creq.request_id = NextReq("ecreq");
    eph_creq.idempotency_key = NextReq("ecidem");
    eph_creq.raw_semantic_flow_json = GoldenFlowB22Json();
    eph_creq.world = rig.world;
    eph_creq.catalog = rig.catalog;
    eph_creq.now_monotonic_ns = s.now_monotonic_ns + 3ULL;
    EXPECT_EQ(env.mgr.CreateOperation(MakeTeachingCaller("teach_ephemeral_burst"), eph_creq, v), TeachingOperationStatus::AUTHORITY_DENIED);

    // Dead session teach1 cannot submit any new proposals (G5-07)!
    TeachingOperationCreateRequest dead_creq{};
    dead_creq.request_id = NextReq("dcreq");
    dead_creq.idempotency_key = NextReq("dcidem");
    dead_creq.raw_semantic_flow_json = GoldenFlowB22Json();
    dead_creq.world = rig.world;
    dead_creq.catalog = rig.catalog;
    dead_creq.now_monotonic_ns = s.now_monotonic_ns + 10ULL;
    EXPECT_EQ(env.mgr.CreateOperation(teach1, dead_creq, v), TeachingOperationStatus::AUTHORITY_DENIED);

    // Unreviewed PREVIEW_READY & HMI REPLAYING + pose grant remain 100% healthy!
    ASSERT_EQ(env.mgr.GetOperationState(hmi, op_r1, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::PREVIEW_READY);
    ASSERT_EQ(env.mgr.GetOperationState(hmi, b_replay.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REPLAYING);
    ASSERT_EQ(env.replay.StepReplay(b_replay.op_id, 10000u), TeachingOperationStatus::OK);
    ASSERT_EQ(env.mgr.GetOperationState(hmi, b_replay.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::COMPLETED);
    // And b_appsim's pose-reverified grant still starts cleanly under valid HMI authority!
    EXPECT_EQ(env.mgr.StartSimulation(hmi, {b_appsim.op_id, NextReq(), NextReq(), b_appsim.approval_id, pose_rev.reverified_preview_hash}, b_appsim.live, v),
              TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REPLAYING);

    // Fast session rotation teach2 -> teach3 cancels teach2 without touching teach3!
    s.now_monotonic_ns += 50ULL;
    s.active_teaching_session_id = teach2.session_id;
    (void)env.interlock.EvaluateCycle(s);
    const std::string op_c2 = CreateOp(env.mgr, teach2, rig);
    const std::string op_c3 = CreateOp(env.mgr, teach3, rig);
    s.now_monotonic_ns += 50ULL;
    s.active_teaching_session_id = teach3.session_id;
    rep = env.interlock.EvaluateCycle(s);
    EXPECT_TRUE(rep.teaching_session_disconnected);
    ASSERT_EQ(env.mgr.GetOperationState(hmi, op_c2, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::CANCELLED);
    ASSERT_EQ(env.mgr.GetOperationState(teach3, op_c3, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::CREATED);

    // Hard endpoint fault purges even unreviewed PREVIEW_READY proposals while STILL keeping HMI REPLAYING alive!
    s.now_monotonic_ns += 50ULL;
    s.teaching_endpoint_online = false;
    s.teaching_endpoint_faulted = true;
    rep = env.interlock.EvaluateCycle(s);
    EXPECT_TRUE(rep.teaching_session_disconnected);
    ASSERT_EQ(env.mgr.GetOperationState(hmi, op_r1, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::CANCELLED);
    ASSERT_EQ(env.mgr.GetOperationState(hmi, op_c3, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::CANCELLED);
    ASSERT_EQ(env.mgr.GetOperationState(hmi, b_appsim.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REPLAYING);
}

#ifdef _WIN32
bool QueryCurrentOwnerSidAndSessionForSh11(std::wstring& out_sid, uint32_t& out_session) noexcept {
    out_sid.clear(); out_session = 0u;
    HANDLE raw_tok = nullptr;
    if (!::OpenProcessToken(::GetCurrentProcess(), TOKEN_QUERY, &raw_tok)) { return false; }
    struct HGuard { HANDLE h; ~HGuard() noexcept { if (h) ::CloseHandle(h); } } tg{raw_tok};
    DWORD len = 0u;
    (void)::GetTokenInformation(raw_tok, TokenUser, nullptr, 0u, &len);
    if (len == 0u) { return false; }
    std::vector<uint8_t> buf(len);
    if (!::GetTokenInformation(raw_tok, TokenUser, buf.data(), len, &len)) { return false; }
    LPWSTR sid_w = nullptr;
    if (!::ConvertSidToStringSidW(reinterpret_cast<const TOKEN_USER*>(buf.data())->User.Sid, &sid_w) || !sid_w) { return false; }
    out_sid.assign(sid_w);
    ::LocalFree(sid_w);
    DWORD s_len = 0u, sess = 0u;
    if (!::GetTokenInformation(raw_tok, TokenSessionId, &sess, sizeof(sess), &s_len)) { return false; }
    out_session = sess;
    return !out_sid.empty();
}

bool WriteSh11AuthRolesConfig(const std::filesystem::path& tools_root) {
    const std::array<uint8_t, 16> exp_salt{0x11u,0x22u,0x33u,0x44u,0x55u,0x66u,0x77u,0x88u,0x99u,0xaau,0xbbu,0xccu,0xddu,0xeeu,0xffu,0x10u};
    const std::array<uint8_t, 16> adm_salt{0x21u,0x32u,0x43u,0x54u,0x65u,0x76u,0x87u,0x98u,0xa9u,0xbau,0xcbu,0xdcu,0xedu,0xfeu,0x0fu,0x20u};
    std::array<uint8_t, 32> exp_dk{}, adm_dk{};
    (void)ipc::RoleAuthStore::DerivePbkdf2HmacSha256(
        reinterpret_cast<const uint8_t*>(kCfgExpertPass), std::strlen(kCfgExpertPass),
        exp_salt.data(), exp_salt.size(), ipc::RoleAuthStore::kMinIterations, exp_dk);
    (void)ipc::RoleAuthStore::DerivePbkdf2HmacSha256(
        reinterpret_cast<const uint8_t*>(kCfgAdminPass), std::strlen(kCfgAdminPass),
        adm_salt.data(), adm_salt.size(), ipc::RoleAuthStore::kMinIterations, adm_dk);
    const nlohmann::json j = {
        {"schema_version", ipc::RoleAuthStore::kConfigSchemaVersion},
        {"require_configured_auth", true},
        {"roles", {
            {"EXPERT", {{"algorithm", ipc::RoleAuthStore::kAlgorithmName}, {"iterations", ipc::RoleAuthStore::kMinIterations},
                        {"salt_hex", ipc::RoleAuthStore::HexEncode(exp_salt.data(), exp_salt.size())},
                        {"hash_hex", ipc::RoleAuthStore::HexEncode(exp_dk.data(), exp_dk.size())}}},
            {"ADMIN",  {{"algorithm", ipc::RoleAuthStore::kAlgorithmName}, {"iterations", ipc::RoleAuthStore::kMinIterations},
                        {"salt_hex", ipc::RoleAuthStore::HexEncode(adm_salt.data(), adm_salt.size())},
                        {"hash_hex", ipc::RoleAuthStore::HexEncode(adm_dk.data(), adm_dk.size())}}}
        }}
    };
    std::error_code ec;
    const auto auth_dir = tools_root / ipc::RoleAuthStore::kConfigSubdir;
    std::filesystem::create_directories(auth_dir, ec);
    std::ofstream out(auth_dir / ipc::RoleAuthStore::kConfigFileName, std::ios::binary | std::ios::trunc);
    out << j.dump(2);
    out.flush();
    return out.good();
}

nlohmann::json SendDaemonZmq(zmq::socket_t& sock, const nlohmann::json& req) {
    const std::string raw = req.dump();
    EXPECT_TRUE(sock.send(zmq::buffer(raw), zmq::send_flags::none).has_value());
    zmq::message_t rep;
    const auto rx = sock.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(rx.has_value());
    return rx.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}

TEST(TeachingSafetyInterlockTest, Unit_LiveControllerDaemonHostIntegration_EstopLeaseExpiryTakeoverDisconnectShutdown) {
    const auto& rig = GetRig();
    const auto base = MakeScratchDir("live_daemon");
    std::wstring owner_sid; uint32_t win_sess = 0u;
    ASSERT_TRUE(QueryCurrentOwnerSidAndSessionForSh11(owner_sid, win_sess));

    const auto make_base_cfg = [&](const std::filesystem::path& sub) {
        ipc::ControllerDaemonConfig c{};
        c.rep_endpoint = "tcp://127.0.0.1:0";
        c.pub_endpoint = "tcp://127.0.0.1:0";
        c.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
        c.jobs_dir = sub / "jobs";
        c.tools_dir = sub / "tools";
        c.data_root = sub / "data";
        c.sim_pin_dir = sub / "pins";
        c.initial_model_id = "robot_package_e2_valid";
        c.session_id = "sh11_daemon_sess";
        c.operator_id = "op_sh11";
        c.cycle_sleep_us = 1000u;
        c.mastership_ttl_ms = 280u;
        c.require_mastership = true;
        c.backend_desc = {ipc::ControllerBackendKind::SIMULATED, ipc::ExecutionModelKind::CYCLIC_SETPOINT, false};
        std::error_code ec;
        std::filesystem::create_directories(c.jobs_dir, ec);
        std::filesystem::create_directories(c.sim_pin_dir, ec);
        EXPECT_TRUE(WriteSh11AuthRolesConfig(c.tools_dir));
        return c;
    };

    // Run Part A1 (bad SID precheck) + Part A2 (TeardownFailedInit OnDaemonShutdown) concurrently while Part B boots live daemon!
    std::thread part_a_thr([&]() {
        auto cfg_bad_sid = make_base_cfg(base / "bad_sid");
        cfg_bad_sid.enable_ai_teaching_sim = true;
        cfg_bad_sid.teaching_endpoint.teaching_user_sid = owner_sid;
        cfg_bad_sid.teaching_endpoint.expected_windows_session_id = win_sess;
        cfg_bad_sid.teaching_endpoint.instance_suffix = L"sh11-badsid-" + std::to_wstring(::GetCurrentProcessId()) + L"-" +
                                                        std::to_wstring(g_dir_seq.fetch_add(1ULL, std::memory_order_relaxed));
        cfg_bad_sid.teaching_isolation_probe_fn = [](std::string_view, std::string_view, std::wstring_view) { return true; };
        InterlockStackEnv pre_env(TeachingReplayClockMode::MANUAL_STEP);
        TeachingOperationCreateRequest pre_creq{};
        pre_creq.request_id = NextReq("pre_creq");
        pre_creq.idempotency_key = NextReq("pre_cidem");
        pre_creq.raw_semantic_flow_json = GoldenFlowB22Json();
        pre_creq.world = rig.world;
        pre_creq.catalog = rig.catalog;
        pre_creq.now_monotonic_ns = dataplane::DefaultMonotonicNowNs();
        TeachingOperationStateView pre_v{};
        EXPECT_EQ(pre_env.mgr.CreateOperation(MakeTeachingCaller("teach_pre"), pre_creq, pre_v),
                  TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
        ipc::ControllerDaemonHost bad_daemon(cfg_bad_sid);
        EXPECT_TRUE(bad_daemon.AttachTeachingSafetyInterlock(&pre_env.interlock));
        EXPECT_EQ(bad_daemon.StartAsync(), ipc::DaemonStatus::INVALID_CONFIG);
        const auto bs = bad_daemon.TeachingBootState();
        EXPECT_TRUE(bs.requested);
        EXPECT_EQ(bs.reject_reason, ipc::TeachingBootRejectReason::INVALID_TEACHING_SID);
        EXPECT_FALSE(bs.services_ready);
        EXPECT_FALSE(bs.capability_enabled);
        EXPECT_TRUE(pre_env.interlock.CurrentGateSnapshot().is_global_safety_blocked);
        EXPECT_EQ(pre_env.interlock.CurrentGateSnapshot().active_global_reason, TeachingInvalidationReason::DAEMON_RESTART);

        auto cfg_fail_init = make_base_cfg(base / "fail_init");
        cfg_fail_init.rep_endpoint = "invalid://sh11_bad_bind";
        InterlockStackEnv fail_env(TeachingReplayClockMode::MANUAL_STEP);
        const auto teach_f = MakeTeachingCaller("teach_f");
        const auto hmi_f = MakeHmiCaller("hmi_f", "hmi_cobot_f");
        (void)fail_env.interlock.EvaluateCycle(MakeHealthySignals(dataplane::DefaultMonotonicNowNs(), 3ULL, hmi_f.client_id, hmi_f.session_id, teach_f.session_id));
        auto bf = AdvanceToApprovedOrReplaying(fail_env.mgr, teach_f, hmi_f, rig, 3ULL, true, dataplane::DefaultMonotonicNowNs());
        ipc::ControllerDaemonHost fail_daemon(cfg_fail_init);
        EXPECT_TRUE(fail_daemon.AttachTeachingSafetyInterlock(&fail_env.interlock));
        EXPECT_EQ(fail_daemon.StartAsync(), ipc::DaemonStatus::BIND_FAILED);
        TeachingOperationStateView vf{};
        EXPECT_EQ(fail_env.mgr.GetOperationState(hmi_f, bf.op_id, vf), TeachingOperationStatus::OK);
        EXPECT_EQ(vf.execution_state, TeachingOperationState::INVALIDATED);
        EXPECT_EQ(vf.fault_code, "DAEMON_SHUTDOWN");
        EXPECT_EQ(fail_env.interlock.CurrentGateSnapshot().active_global_reason, TeachingInvalidationReason::DAEMON_RESTART);
    });
    ThreadJoiner part_a_join{part_a_thr};

    // Part B: Live ControllerDaemonHost coordinator loop runtime interlocks (optional 2-account GRC_SH02_TEACHING_SID pipe if configured).
    auto cfg = make_base_cfg(base / "live_ok");
    wchar_t* env_sid_raw = nullptr;
    std::size_t env_sid_len = 0u;
    std::wstring two_acct_sid;
    if (_wdupenv_s(&env_sid_raw, &env_sid_len, L"GRC_SH02_TEACHING_SID") == 0 && env_sid_raw != nullptr) {
        two_acct_sid.assign(env_sid_raw);
        std::free(env_sid_raw);
    }
    const bool use_two_acct_pipe = !two_acct_sid.empty() && two_acct_sid != owner_sid &&
                                   ipc::TeachingRestrictedEndpoint::ValidateTeachingSid(two_acct_sid);
    if (use_two_acct_pipe) {
        cfg.enable_ai_teaching_sim = true;
        cfg.teaching_endpoint.teaching_user_sid = two_acct_sid;
        cfg.teaching_endpoint.expected_windows_session_id = win_sess;
        cfg.teaching_endpoint.instance_suffix = L"sh11-live-" + std::to_wstring(::GetCurrentProcessId()) + L"-" +
                                                std::to_wstring(g_dir_seq.fetch_add(1ULL, std::memory_order_relaxed));
        cfg.teaching_isolation_probe_fn = [](std::string_view, std::string_view, std::wstring_view) { return true; };
    }

    InterlockStackEnv env(TeachingReplayClockMode::MANUAL_STEP);
    ipc::ControllerDaemonHost daemon(cfg);
    ASSERT_TRUE(daemon.AttachTeachingSafetyInterlock(&env.interlock));
    ASSERT_EQ(daemon.StartAsync(), ipc::DaemonStatus::OK);
    // Mid-run AttachTeachingSafetyInterlock MUST reject fail-closed (0 pointer race).
    EXPECT_FALSE(daemon.AttachTeachingSafetyInterlock(nullptr));

    // Boot state MUST preserve SH04/SH13 contract: strict_mastership_enforced=true, services_ready=false, capability_enabled=false!
    const auto boot = daemon.TeachingBootState();
    EXPECT_TRUE(boot.strict_mastership_enforced);
    if (use_two_acct_pipe) {
        EXPECT_TRUE(boot.requested);
        EXPECT_TRUE(boot.restricted_endpoint_bound);
    }
    EXPECT_FALSE(boot.services_ready);
    EXPECT_FALSE(boot.capability_enabled);

    const auto wait_cycles = [&](uint64_t min_cycles) {
        const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
        while (std::chrono::steady_clock::now() < dl && daemon.CompletedCycles() < min_cycles) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return daemon.CompletedCycles() >= min_cycles;
    };
    ASSERT_TRUE(wait_cycles(3ULL));

    int64_t ts_ms = 100;
    const auto teach = MakeTeachingCaller("teach_daemon_s1");
    const auto hmi1 = MakeHmiCaller("hmi_d_s1", "hmi_cobot_01", TeachingHmiPrincipalKind::HMI_COBOT);
    const auto hmi2 = MakeHmiCaller("hmi_d_s2", "hmi_kuka_02", TeachingHmiPrincipalKind::HMI_KUKA);

    // Before mastership/EXPERT: global safety is unblocked in idle T1, but HMI execution gate + OverlayLiveApprovalGates deny BeginApproval!
    const std::string b1_op_id = CreateOp(env.mgr, teach, rig);
    ValidateOp(env.mgr, teach, rig, b1_op_id);
    TeachingOperationStateView v{};
    PreviewToState(env.mgr, teach, b1_op_id, rig.ctx_fast, TeachingOperationState::PREVIEW_READY, v);
    const std::string b1_phash = v.preview_hash;
    TeachingPreviewArtifactHandle b1_art;
    ASSERT_EQ(env.mgr.GetPreviewArtifact(hmi1, b1_op_id, b1_art), TeachingOperationStatus::OK);
    {
        const auto g_pre = env.interlock.CurrentGateSnapshot();
        EXPECT_FALSE(g_pre.is_global_safety_blocked);
        EXPECT_FALSE(g_pre.is_hmi_execution_ready);
        auto spoofed_live = MakeLive(hmi1, *b1_art, 1ULL, dataplane::DefaultMonotonicNowNs());
        env.interlock.OverlayLiveApprovalGates(spoofed_live);
        EXPECT_FALSE(spoofed_live.mastership_active);
        EXPECT_FALSE(spoofed_live.has_verified_role);
        TeachingApprovalBeginResult br_p{};
        EXPECT_EQ(env.mgr.BeginApproval(hmi1, MakeBeginReq(b1_op_id, "tpl", b1_phash), spoofed_live, br_p, &v),
                  TeachingOperationStatus::AUTHORITY_DENIED);
        EXPECT_EQ(v.execution_state, TeachingOperationState::PREVIEW_READY);
    }

    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(daemon.BoundRepEndpoint());

    // 1) Reuse PREVIEW_READY b1_op_id -> acquire lease + switch to EXPERT + renew to 280ms -> approve & start replay -> let 280ms lease expire naturally!

    auto r_acq = SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "ACQUIRE_CONTROL_MASTERSHIP"},
                                     {"correlation_id", "c-acq-1"}, {"ts_ms", ++ts_ms},
                                     {"client_id", hmi1.client_id}, {"client_kind", "HMI_COBOT"},
                                     {"payload", {{"lease_ttl_ms", 2500}}}});
    ASSERT_EQ(r_acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok1 = r_acq["payload"].value("lease_token", "");
    const uint64_t ep1 = r_acq["payload"].value("lease_epoch", 0ULL);
    ASSERT_GT(ep1, 0ULL);

    auto r_role = SendDaemonZmq(req, {{"schema_version", "ipc/1.1"}, {"type", "AUTH_SWITCH_USER_ROLE"},
                                      {"correlation_id", "c-role-1"}, {"ts_ms", ++ts_ms},
                                      {"client_id", hmi1.client_id}, {"client_kind", "HMI_COBOT"}, {"mastership_token", tok1},
                                      {"payload", {{"role", "EXPERT"}, {"passcode", kCfgExpertPass}}}});
    ASSERT_EQ(r_role.value("type", ""), "USER_ROLE_SWITCHED");

    const auto wait_gate_ready = [&]() {
        const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
        while (std::chrono::steady_clock::now() < dl) {
            const auto g = env.interlock.CurrentGateSnapshot();
            if (!g.is_global_safety_blocked && g.is_hmi_execution_ready) { return true; }
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
        return false;
    };
    ASSERT_TRUE(wait_gate_ready());

    // Tighten remaining lease TTL to 280ms via RENEW_CONTROL_MASTERSHIP right before fast (<3ms) approve+start!
    ASSERT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "RENEW_CONTROL_MASTERSHIP"},
                                  {"correlation_id", "c-ren-1"}, {"ts_ms", ++ts_ms},
                                  {"client_id", hmi1.client_id}, {"client_kind", "HMI_COBOT"}, {"mastership_token", tok1},
                                  {"payload", {{"lease_ttl_ms", 280}}}}).value("type", ""),
              "CONTROL_MASTERSHIP_RENEWED");

    const auto b1_live = MakeLive(hmi1, *b1_art, ep1, dataplane::DefaultMonotonicNowNs());
    TeachingApprovalBeginResult b1_br{};
    ASSERT_EQ(env.mgr.BeginApproval(hmi1, MakeBeginReq(b1_op_id, "tpl_sh11", b1_phash), b1_live, b1_br, &v), TeachingOperationStatus::OK);
    TeachingApprovalTransaction b1_tx{};
    ASSERT_EQ(env.mgr.CommitApproval(hmi1, MakeCommitReq(b1_op_id, b1_br.transaction.approval_id, b1_phash, b1_br.one_time_challenge), b1_live, b1_tx, &v),
              TeachingOperationStatus::OK);
    ASSERT_EQ(env.mgr.StartSimulation(hmi1, {b1_op_id, NextReq("sreq"), NextReq("sidem"), b1_br.transaction.approval_id, b1_phash}, b1_live, v),
              TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REPLAYING);

    // Wait for natural 280ms lease expiry inside ControllerDaemonHost::RunCoordinatorLoop!
    ASSERT_TRUE(WaitForOpState(env.mgr, hmi1, b1_op_id, TeachingOperationState::INVALIDATED, v, 3000u));
    EXPECT_EQ(v.fault_code, "LEASE_EXPIRED");
    EXPECT_EQ(ReplayStateOf(env.replay, b1_op_id), TeachingReplaySessionState::STOPPED);
    EXPECT_FALSE(env.replay.IsReplayActive());

    // 2) Re-acquire mastership (b1 MUST NOT auto-resume!) -> start b2 -> force takeover by hmi2!
    auto r_acq2 = SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "ACQUIRE_CONTROL_MASTERSHIP"},
                                      {"correlation_id", "c-acq-2"}, {"ts_ms", ++ts_ms},
                                      {"client_id", hmi1.client_id}, {"client_kind", "HMI_COBOT"},
                                      {"payload", {{"lease_ttl_ms", 9500}}}});
    ASSERT_EQ(r_acq2.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok2 = r_acq2["payload"].value("lease_token", "");
    const uint64_t ep2 = r_acq2["payload"].value("lease_epoch", 0ULL);
    ASSERT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.1"}, {"type", "AUTH_SWITCH_USER_ROLE"},
                                  {"correlation_id", "c-role-2"}, {"ts_ms", ++ts_ms},
                                  {"client_id", hmi1.client_id}, {"client_kind", "HMI_COBOT"}, {"mastership_token", tok2},
                                  {"payload", {{"role", "EXPERT"}, {"passcode", kCfgExpertPass}}}}).value("type", ""),
              "USER_ROLE_SWITCHED");
    ASSERT_TRUE(wait_gate_ready());
    ASSERT_EQ(env.mgr.GetOperationState(hmi1, b1_op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);

    auto b2 = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi1, rig, ep2, true, dataplane::DefaultMonotonicNowNs());
    auto r_take = SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "ACQUIRE_CONTROL_MASTERSHIP"},
                                      {"correlation_id", "c-take-1"}, {"ts_ms", ++ts_ms},
                                      {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"},
                                      {"payload", {{"lease_ttl_ms", 9500}, {"force", true}, {"admin_passcode", kCfgAdminPass}}}});
    ASSERT_EQ(r_take.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok3 = r_take["payload"].value("lease_token", "");
    const uint64_t ep3 = r_take["payload"].value("lease_epoch", 0ULL);
    ASSERT_TRUE(WaitForOpState(env.mgr, hmi2, b2.op_id, TeachingOperationState::INVALIDATED, v, 2000u));
    EXPECT_EQ(v.fault_code, "LEASE_TAKEOVER");

    const auto renew_tok3 = [&]() {
        EXPECT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "RENEW_CONTROL_MASTERSHIP"},
                                      {"correlation_id", "c-ren-tok3"}, {"ts_ms", ++ts_ms},
                                      {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok3},
                                      {"payload", {{"lease_ttl_ms", 9500}}}}).value("type", ""),
                  "CONTROL_MASTERSHIP_RENEWED");
    };

    // 3) Live ROLE_CHANGED (EXPERT -> OPERATOR over ZMQ) & live MODE_CHANGED (MANUAL_T1 -> AUTO over ZMQ)!
    ASSERT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.1"}, {"type", "AUTH_SWITCH_USER_ROLE"},
                                  {"correlation_id", "c-role-3"}, {"ts_ms", ++ts_ms},
                                  {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok3},
                                  {"payload", {{"role", "EXPERT"}, {"passcode", kCfgExpertPass}}}}).value("type", ""),
              "USER_ROLE_SWITCHED");
    ASSERT_TRUE(wait_gate_ready());
    auto b_role = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi2, rig, ep3, true, dataplane::DefaultMonotonicNowNs());
    renew_tok3();
    ASSERT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.1"}, {"type", "AUTH_SWITCH_USER_ROLE"},
                                  {"correlation_id", "c-role-drop"}, {"ts_ms", ++ts_ms},
                                  {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok3},
                                  {"payload", {{"role", "OPERATOR"}}}}).value("type", ""),
              "USER_ROLE_SWITCHED");
    ASSERT_TRUE(WaitForOpState(env.mgr, hmi2, b_role.op_id, TeachingOperationState::INVALIDATED, v, 2000u));
    EXPECT_EQ(v.fault_code, "ROLE_CHANGED");

    // Switch back to EXPERT (b_role stays INVALIDATED, 0 auto-resume) -> start b_mode -> SET_OPERATION_MODE("AUTO")!
    renew_tok3();
    ASSERT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.1"}, {"type", "AUTH_SWITCH_USER_ROLE"},
                                  {"correlation_id", "c-role-4"}, {"ts_ms", ++ts_ms},
                                  {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok3},
                                  {"payload", {{"role", "EXPERT"}, {"passcode", kCfgExpertPass}}}}).value("type", ""),
              "USER_ROLE_SWITCHED");
    ASSERT_TRUE(wait_gate_ready());
    ASSERT_EQ(env.mgr.GetOperationState(hmi2, b_role.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);

    auto b_mode = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi2, rig, ep3, true, dataplane::DefaultMonotonicNowNs());
    renew_tok3();
    ASSERT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "SET_OPERATION_MODE"},
                                  {"correlation_id", "c-mode-auto"}, {"ts_ms", ++ts_ms},
                                  {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok3},
                                  {"payload", {{"mode", "AUTO"}}}}).value("type", ""),
              "OPERATION_MODE_CHANGED");
    ASSERT_TRUE(WaitForOpState(env.mgr, hmi2, b_mode.op_id, TeachingOperationState::INVALIDATED, v, 2000u));
    EXPECT_EQ(v.fault_code, "MODE_NOT_MANUAL_T1");
    ASSERT_EQ(SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "SET_OPERATION_MODE"},
                                  {"correlation_id", "c-mode-t1"}, {"ts_ms", ++ts_ms},
                                  {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok3},
                                  {"payload", {{"mode", "MANUAL_T1"}}}}).value("type", ""),
              "OPERATION_MODE_CHANGED");
    ASSERT_TRUE(wait_gate_ready());
    ASSERT_EQ(env.mgr.GetOperationState(hmi2, b_mode.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);

    // 4) Start b3 + pending teaching draft -> teaching session disconnect cancels pending draft without interrupting b3 -> hardware E-stop pin stops b3!
    renew_tok3();
    auto b3 = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi2, rig, ep3, true, dataplane::DefaultMonotonicNowNs());
    renew_tok3();
    const std::string op_pending_teach = CreateOp(env.mgr, teach, rig);
    if (use_two_acct_pipe) {
        const std::wstring pipe_name = daemon.BoundTeachingPipeName();
        ASSERT_FALSE(pipe_name.empty());
        HANDLE hp = ::CreateFileW(pipe_name.c_str(), GENERIC_READ | GENERIC_WRITE, 0u, nullptr, OPEN_EXISTING, 0u, nullptr);
        if (hp != INVALID_HANDLE_VALUE) { ::CloseHandle(hp); }
    }
    EXPECT_GE(env.interlock.NotifyTeachingSessionDisconnected(teach.session_id, dataplane::DefaultMonotonicNowNs(), "TEACHING_PIPE_DISCONNECTED"), 1u);
    ASSERT_EQ(env.mgr.GetOperationState(hmi2, op_pending_teach, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::CANCELLED);
    ASSERT_EQ(env.mgr.GetOperationState(hmi2, b3.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::REPLAYING);

    // Assert hardware E-stop pin file!
    std::error_code ec;
    { std::ofstream f(cfg.sim_pin_dir / "estop_assert", std::ios::binary); f << "1"; }
    ASSERT_TRUE(WaitForOpState(env.mgr, hmi2, b3.op_id, TeachingOperationState::INVALIDATED, v, 2000u));
    EXPECT_EQ(v.fault_code, "ESTOP_ASSERTED");
    EXPECT_TRUE(env.interlock.CurrentGateSnapshot().is_global_safety_blocked);

    // Release hardware E-stop pin + acknowledge fault -> b3 stays INVALIDATED (0 auto-resume), then Stop() fires DAEMON_RESTART!
    std::filesystem::remove(cfg.sim_pin_dir / "estop_assert", ec);
    { std::ofstream f(cfg.sim_pin_dir / "estop_release", std::ios::binary); f << "1"; }
    const auto ack_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    while (std::chrono::steady_clock::now() < ack_dl) {
        const auto rack = SendDaemonZmq(req, {{"schema_version", "ipc/1.0"}, {"type", "ACKNOWLEDGE_SAFETY_FAULT"},
                                              {"correlation_id", "c-ack-estop"}, {"ts_ms", ++ts_ms},
                                              {"client_id", hmi2.client_id}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok3},
                                              {"payload", {{"operator_confirmed", true}}}});
        if (rack.value("type", "") == "FAULT_ACKNOWLEDGED") { break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(wait_gate_ready());
    ASSERT_EQ(env.mgr.GetOperationState(hmi2, b3.op_id, v), TeachingOperationStatus::OK);
    EXPECT_EQ(v.execution_state, TeachingOperationState::INVALIDATED);

    EXPECT_EQ(daemon.Stop(), ipc::DaemonStatus::OK);
    EXPECT_EQ(env.interlock.CurrentGateSnapshot().active_global_reason, TeachingInvalidationReason::DAEMON_RESTART);
    part_a_thr.join();
}
#endif

// ============================================================================
// GROUP 2: PROPERTY-BASED VERIFICATION (>= 512 RANDOM HISTORIES)
// ============================================================================

struct IndependentOracleState {
    bool has_prev = false;
    TeachingSafetySignalSnapshot prev{};
    uint32_t prev_mask = kTeachingDefaultFailClosedBlockMask;
    uint64_t last_inv_epoch = 0ULL;
};

struct IndependentOracleOut {
    uint32_t mask = 0u;
    bool global_trip = false, auth_trip = false, teach_disc = false;
    TeachingInvalidationReason global_reason = TeachingInvalidationReason::NONE;
    TeachingInvalidationReason auth_reason = TeachingInvalidationReason::NONE;
    bool hmi_ready = false;
};

IndependentOracleOut StepIndependentOracle(IndependentOracleState& st, const TeachingSafetySignalSnapshot& s) {
    IndependentOracleOut o{};
    if (s.estop_active) { o.mask |= kTeachingBlockEstop; }
    if (s.daemon_shutting_down) { o.mask |= kTeachingBlockDaemonShutdown; }
    if (s.safety_fault_active) { o.mask |= kTeachingBlockSafetyFault; }
    if (s.live_arc_active) { o.mask |= kTeachingBlockLiveArc; }
    if (!s.audit_available || s.transition_hint == TeachingAuthorityTransitionHint::AUDIT_REVOKED) { o.mask |= kTeachingBlockAuditUnavailable; }
    if (s.active_motion) { o.mask |= kTeachingBlockActiveCellMotion; }
    if (!s.operation_mode_is_t1) { o.mask |= kTeachingBlockNonT1Mode; }

    if (o.mask & kTeachingBlockEstop) { o.global_reason = TeachingInvalidationReason::ESTOP_ASSERTED; }
    else if (o.mask & kTeachingBlockDaemonShutdown) { o.global_reason = TeachingInvalidationReason::DAEMON_RESTART; }
    else if (o.mask & (kTeachingBlockSafetyFault | kTeachingBlockLiveArc | kTeachingBlockAuditUnavailable | kTeachingBlockActiveCellMotion)) {
        o.global_reason = TeachingInvalidationReason::SAFETY_FAULT;
    } else if (o.mask & kTeachingBlockNonT1Mode) { o.global_reason = TeachingInvalidationReason::MODE_CHANGED; }

    const uint32_t newly = st.has_prev ? (o.mask & ~st.prev_mask) : o.mask;
    o.global_trip = (newly != 0u);
    o.hmi_ready = (o.mask == 0u) && s.strict_mastership_enforced && s.mastership_active &&
                  s.role_is_expert && s.configured_auth_active && s.hmi_session_connected && !s.mastership_owner_client_id.empty();

    const bool ep_flt = s.teaching_endpoint_faulted && (!st.has_prev || !st.prev.teaching_endpoint_faulted);
    const bool ep_off = !ep_flt && st.has_prev && st.prev.teaching_endpoint_online && !s.teaching_endpoint_online;
    if (ep_flt || ep_off) { o.teach_disc = true; }
    else if (st.has_prev) {
        if ((!st.prev.active_teaching_session_id.empty() && st.prev.active_teaching_session_id != s.active_teaching_session_id) ||
            (s.teaching_disconnect_seq > st.prev.teaching_disconnect_seq)) {
            o.teach_disc = true;
        }
    }

    if (!o.global_trip) {
        if (!st.has_prev) {
            if (s.transition_hint == TeachingAuthorityTransitionHint::FORCE_TAKEOVER) { o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::LEASE_TAKEOVER; }
            else if (s.transition_hint == TeachingAuthorityTransitionHint::EXPIRED || s.expiry_count > 0ULL) { o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::LEASE_EXPIRED; }
            else if (s.transition_hint == TeachingAuthorityTransitionHint::RELEASED) { o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::LEASE_RELEASED; }
            else if (s.transition_hint == TeachingAuthorityTransitionHint::HMI_DISCONNECTED) { o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::HMI_DISCONNECTED; }
        } else {
            const bool hint_edge = (s.transition_hint != st.prev.transition_hint) || (s.mastership_epoch != st.prev.mastership_epoch);
            const bool owner_chg = st.prev.mastership_active && s.mastership_active &&
                                   !st.prev.mastership_owner_client_id.empty() && s.mastership_owner_client_id != st.prev.mastership_owner_client_id;
            const bool sess_rot = st.prev.mastership_active && !st.prev.hmi_session_id.empty() &&
                                  !s.hmi_session_id.empty() && s.hmi_session_id != st.prev.hmi_session_id;
            if (s.takeover_count > st.prev.takeover_count ||
                (s.transition_hint == TeachingAuthorityTransitionHint::FORCE_TAKEOVER && hint_edge) || owner_chg) {
                o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::LEASE_TAKEOVER;
            } else if (s.expiry_count > st.prev.expiry_count ||
                       (s.transition_hint == TeachingAuthorityTransitionHint::EXPIRED && (st.prev.mastership_active || s.mastership_epoch != st.prev.mastership_epoch))) {
                o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::LEASE_EXPIRED;
            } else if (s.transition_hint == TeachingAuthorityTransitionHint::RELEASED && (st.prev.mastership_active || s.mastership_epoch != st.prev.mastership_epoch)) {
                o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::LEASE_RELEASED;
            } else if ((s.transition_hint == TeachingAuthorityTransitionHint::HMI_DISCONNECTED && (hint_edge || st.prev.hmi_session_connected)) ||
                       (st.prev.hmi_session_connected && !s.hmi_session_connected) || sess_rot) {
                o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::HMI_DISCONNECTED;
            } else if ((st.prev.mastership_active && !s.mastership_active) ||
                       (st.prev.mastership_active && s.mastership_active && s.mastership_epoch != st.prev.mastership_epoch) ||
                       (st.prev.strict_mastership_enforced && !s.strict_mastership_enforced)) {
                o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::LEASE_RELEASED;
            } else if ((st.prev.role_is_expert && !s.role_is_expert) || (st.prev.configured_auth_active && !s.configured_auth_active)) {
                o.auth_trip = true; o.auth_reason = TeachingInvalidationReason::ROLE_CHANGED;
            }
        }
    }
    st.prev = s;
    st.prev_mask = o.mask;
    st.has_prev = true;
    return o;
}

TEST(TeachingSafetyInterlockTest, Property_512RandomInterlockHistoriesMatchIndependentOracle) {
    const auto& rig = GetRig();
    std::mt19937_64 rng(0x511A7E2026ULL);
    constexpr std::size_t kHistories = 600u;  // >= 512

    for (std::size_t h = 0u; h < kHistories; ++h) {
        TeachingApprovalTransactionManager am;
        TeachingOperationManager mgr(nullptr, &am, nullptr, nullptr, nullptr);
        TeachingSafetyInterlock interlock(&mgr);
        IndependentOracleState oracle{};

        uint64_t now_ns = kBaseNowNs + h * 10000ULL;
        uint64_t epoch = 1ULL, exp_cnt = 0ULL, tak_cnt = 0ULL, disc_seq = 0ULL;
        std::string cur_owner = "hmi_cobot_01", cur_hsess = "hsess_1", cur_tsess = "tsess_" + std::to_string(h) + "_0";

        auto s = MakeHealthySignals(now_ns, epoch, cur_owner, cur_hsess, cur_tsess);
        auto rep0 = interlock.EvaluateCycle(s);
        auto orc0 = StepIndependentOracle(oracle, s);
        ASSERT_EQ(rep0.global_safety_tripped, orc0.global_trip);
        ASSERT_EQ(rep0.is_hmi_execution_ready, orc0.hmi_ready);
        ASSERT_FALSE(rep0.auto_resume_permitted);

        const auto teach = MakeTeachingCaller(cur_tsess);
        const auto hmi = MakeHmiCaller(cur_hsess, cur_owner);
        const std::string teach_op = CreateOp(mgr, teach, rig);
        const std::string hmi_op = CreateOp(mgr, hmi, rig);
        bool teach_terminal = false, hmi_terminal = false;
        uint64_t prev_inv_epoch = 0ULL;

        for (int step = 0; step < 8; ++step) {
            now_ns += 1000ULL;
            s.now_monotonic_ns = now_ns;
            const uint32_t roll = static_cast<uint32_t>(rng() % 100u);
            s.transition_hint = TeachingAuthorityTransitionHint::NONE;
            s.estop_active = (rng() % 11u == 0u);
            s.safety_fault_active = (rng() % 13u == 0u);
            s.live_arc_active = (rng() % 17u == 0u);
            s.active_motion = (rng() % 19u == 0u);
            s.audit_available = (rng() % 23u != 0u);
            s.operation_mode_is_t1 = (rng() % 9u != 0u);
            s.daemon_shutting_down = (step == 7 && (rng() % 5u == 0u));

            if (roll < 15u) {
                s.mastership_active = false; s.hmi_session_connected = false; ++epoch; ++exp_cnt;
                s.mastership_epoch = epoch; s.expiry_count = exp_cnt;
                s.transition_hint = TeachingAuthorityTransitionHint::EXPIRED;
            } else if (roll < 28u && s.mastership_active) {
                ++epoch; ++tak_cnt; cur_owner = (cur_owner == "hmi_cobot_01") ? "hmi_kuka_02" : "hmi_cobot_01";
                s.mastership_epoch = epoch; s.takeover_count = tak_cnt; s.mastership_owner_client_id = cur_owner;
                s.transition_hint = TeachingAuthorityTransitionHint::FORCE_TAKEOVER;
            } else if (roll < 38u) {
                s.mastership_active = false; s.hmi_session_connected = false; ++epoch; s.mastership_epoch = epoch;
                s.transition_hint = TeachingAuthorityTransitionHint::RELEASED;
            } else if (roll < 48u) {
                s.hmi_session_connected = false;
                s.transition_hint = TeachingAuthorityTransitionHint::HMI_DISCONNECTED;
            } else if (roll < 58u) {
                s.role_is_expert = false;
            } else if (!s.mastership_active && roll >= 70u) {
                ++epoch; s.mastership_active = true; s.hmi_session_connected = true; s.role_is_expert = true;
                s.mastership_epoch = epoch; s.transition_hint = TeachingAuthorityTransitionHint::ACQUIRED;
            }

            if (rng() % 7u == 0u) {
                ++disc_seq; s.teaching_disconnect_seq = disc_seq; s.active_teaching_session_id.clear();
            } else if (rng() % 13u == 0u) {
                cur_tsess = "tsess_" + std::to_string(h) + "_" + std::to_string(step + 1);
                s.active_teaching_session_id = cur_tsess;
            }

            const auto rep = interlock.EvaluateCycle(s);
            const auto orc = StepIndependentOracle(oracle, s);

            ASSERT_FALSE(rep.auto_resume_permitted);
            ASSERT_EQ(rep.active_global_block_mask, orc.mask);
            ASSERT_EQ(rep.global_safety_tripped, orc.global_trip);
            ASSERT_EQ(rep.is_hmi_execution_ready, orc.hmi_ready);
            ASSERT_EQ(rep.teaching_session_disconnected, orc.teach_disc);
            if (orc.global_trip) { ASSERT_EQ(rep.global_reason, orc.global_reason); }
            if (orc.auth_trip) {
                ASSERT_TRUE(rep.authority_tripped);
                ASSERT_EQ(rep.authority_reason, orc.auth_reason);
            }

            const auto gate = interlock.CurrentGateSnapshot();
            ASSERT_GE(gate.last_invalidated_hmi_epoch, prev_inv_epoch);
            prev_inv_epoch = gate.last_invalidated_hmi_epoch;

            TeachingOperationStateView vt{}, vh{};
            ASSERT_EQ(mgr.GetOperationState(hmi, teach_op, vt), TeachingOperationStatus::OK);
            ASSERT_EQ(mgr.GetOperationState(hmi, hmi_op, vh), TeachingOperationStatus::OK);
            // Monotonic terminal absorption (0 auto-resume)!
            if (teach_terminal) { ASSERT_TRUE(vt.terminal); }
            if (hmi_terminal) { ASSERT_TRUE(vh.terminal); }
            teach_terminal = vt.terminal;
            hmi_terminal = vh.terminal;
            if (rep.global_safety_tripped) {
                ASSERT_TRUE(vt.terminal);
                ASSERT_TRUE(vh.terminal);
            }
        }
    }
}

// ============================================================================
// GROUP 3: ADVERSARIAL & CONCURRENT FUZZING (>= 10,000 MUTATIONS + MT RACE)
// ============================================================================

TEST(TeachingSafetyInterlockTest, Fuzz_12000AdversarialSignalMutationsAndConcurrentMultiThreadStress) {
    const auto& rig = GetRig();

    // Part A: 12,000 (>= 10,000) adversarial signal mutations (extreme u64s, malformed strings, all bitmasks/hints).
    {
        TeachingApprovalTransactionManager am;
        TeachingOperationManager mgr(nullptr, &am, nullptr, nullptr, nullptr);
        TeachingSafetyInterlock interlock(&mgr);
        std::mt19937_64 rng(0xF022511B00ULL);
        const std::array<std::string, 8u> weird_ids{
            "", "hmi_ok_01", "../traversal_attempt", "studio-spoof-client",
            std::string("nul\0embedded", 12u), std::string(300u, 'X'), ".leading_dot", "CON"
        };
        const std::array<uint64_t, 6u> weird_u64{
            0ULL, 1ULL, 2ULL, 0x7FFFFFFFFFFFFFFFULL, std::numeric_limits<uint64_t>::max() - 1ULL,
            std::numeric_limits<uint64_t>::max()
        };

        for (std::size_t i = 0u; i < 12000u; ++i) {
            TeachingSafetySignalSnapshot s{};
            const uint64_t bits = rng();
            s.now_monotonic_ns = weird_u64[bits % weird_u64.size()];
            s.estop_active = ((bits >> 3u) & 1ULL) != 0ULL;
            s.safety_fault_active = ((bits >> 4u) & 1ULL) != 0ULL;
            s.live_arc_active = ((bits >> 5u) & 1ULL) != 0ULL;
            s.active_motion = ((bits >> 6u) & 1ULL) != 0ULL;
            s.audit_available = ((bits >> 7u) & 1ULL) != 0ULL;
            s.operation_mode_is_t1 = ((bits >> 8u) & 1ULL) != 0ULL;
            s.daemon_shutting_down = ((bits >> 9u) & 1ULL) != 0ULL;
            s.strict_mastership_enforced = ((bits >> 10u) & 1ULL) != 0ULL;
            s.mastership_active = ((bits >> 11u) & 1ULL) != 0ULL;
            s.mastership_epoch = weird_u64[(bits >> 12u) % weird_u64.size()];
            s.expiry_count = weird_u64[(bits >> 15u) % weird_u64.size()];
            s.takeover_count = weird_u64[(bits >> 18u) % weird_u64.size()];
            s.mastership_owner_client_id = weird_ids[(bits >> 21u) % weird_ids.size()];
            s.hmi_session_id = weird_ids[(bits >> 24u) % weird_ids.size()];
            s.hmi_session_connected = ((bits >> 27u) & 1ULL) != 0ULL;
            s.role_is_expert = ((bits >> 28u) & 1ULL) != 0ULL;
            s.configured_auth_active = ((bits >> 29u) & 1ULL) != 0ULL;
            s.transition_hint = static_cast<TeachingAuthorityTransitionHint>((bits >> 30u) % 11ULL);
            s.teaching_endpoint_online = ((bits >> 34u) & 1ULL) != 0ULL;
            s.teaching_endpoint_faulted = ((bits >> 35u) & 1ULL) != 0ULL;
            s.teaching_disconnect_seq = weird_u64[(bits >> 36u) % weird_u64.size()];
            s.active_teaching_session_id = weird_ids[(bits >> 39u) % weird_ids.size()];

            const auto rep = ((i % 97u) == 96u) ? interlock.OnDaemonShutdown(s.now_monotonic_ns)
                                                : interlock.EvaluateCycle(s);
            EXPECT_FALSE(rep.auto_resume_permitted);
            if ((i % 53u) == 0u) {
                (void)interlock.NotifyTeachingSessionDisconnected(s.active_teaching_session_id, s.now_monotonic_ns,
                                                                  s.mastership_owner_client_id, (bits & 1ULL) != 0ULL);
            }
            const auto g = interlock.CurrentGateSnapshot();
            EXPECT_FALSE(g.auto_resume_permitted);
            if (g.is_global_safety_blocked) { EXPECT_FALSE(g.is_hmi_execution_ready); }
        }
    }

    // Part B: 4-thread concurrent race stress (Proposals + HMI Approvals/Replays + Interlock Trips + State/Overlay Readers).
    {
        InterlockStackEnv env(TeachingReplayClockMode::ASYNC_SIM_CLOCK);
        std::atomic<bool> stop{false};
        std::atomic<uint64_t> active_epoch{1ULL};
        std::mutex op_mtx;
        std::vector<std::string> latest_ops;

        std::thread t_interlock([&]() {
            std::mt19937_64 r(0x11112222ULL);
            uint64_t now_ns = kBaseNowNs, exp_c = 0ULL, tak_c = 0ULL, disc_c = 0ULL;
            while (!stop.load(std::memory_order_acquire)) {
                now_ns += 500ULL;
                const uint64_t ep = active_epoch.load(std::memory_order_acquire);
                auto s = MakeHealthySignals(now_ns, ep, "hmi_mt_01", "hsess_mt", "tsess_mt_1");
                const uint32_t k = static_cast<uint32_t>(r() % 20u);
                if (k == 0u) { s.estop_active = true; }
                else if (k == 1u) { s.safety_fault_active = true; }
                else if (k == 2u) { s.operation_mode_is_t1 = false; }
                else if (k == 3u) {
                    s.mastership_active = false; s.hmi_session_connected = false; ++exp_c; s.expiry_count = exp_c;
                    s.transition_hint = TeachingAuthorityTransitionHint::EXPIRED;
                    active_epoch.fetch_add(1ULL, std::memory_order_acq_rel);
                } else if (k == 4u) {
                    const uint64_t nep = active_epoch.fetch_add(1ULL, std::memory_order_acq_rel) + 1ULL;
                    ++tak_c; s.takeover_count = tak_c; s.mastership_epoch = nep;
                    s.transition_hint = TeachingAuthorityTransitionHint::FORCE_TAKEOVER;
                } else if (k == 5u) {
                    ++disc_c; s.teaching_disconnect_seq = disc_c; s.active_teaching_session_id.clear();
                }
                s.expiry_count = exp_c;
                s.takeover_count = tak_c;
                s.teaching_disconnect_seq = disc_c;
                const auto rep = env.interlock.EvaluateCycle(s);
                EXPECT_FALSE(rep.auto_resume_permitted);
                std::this_thread::yield();
            }
        });

        std::thread t_propose([&]() {
            for (int i = 0; i < 60; ++i) {
                const auto teach = MakeTeachingCaller("tsess_p_" + std::to_string(i));
                TeachingOperationCreateRequest creq{};
                creq.request_id = NextReq("mtc");
                creq.idempotency_key = NextReq("mtci");
                creq.raw_semantic_flow_json = GoldenFlowB22Json();
                creq.world = rig.world;
                creq.catalog = rig.catalog;
                creq.now_monotonic_ns = kBaseNowNs + static_cast<uint64_t>(i);
                TeachingOperationStateView v{};
                if (env.mgr.CreateOperation(teach, creq, v) == TeachingOperationStatus::OK) {
                    { std::lock_guard<std::mutex> lk(op_mtx); latest_ops.push_back(v.operation_id); }
                    TeachingOperationValidateRequest vreq{v.operation_id, NextReq("mtv"), NextReq("mtvi"), "p", "M", rig.ctx_fast};
                    if (env.mgr.ValidateOperation(teach, vreq, v) == TeachingOperationStatus::OK) {
                        TeachingOperationPreviewRequest preq{};
                        preq.operation_id = v.operation_id;
                        preq.request_id = NextReq("mtp");
                        preq.idempotency_key = NextReq("mtpi");
                        preq.context = rig.ctx_fast;
                        TeachingOperationPreviewAccepted acc{};
                        (void)env.mgr.PreviewOperation(teach, preq, acc);
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });

        std::thread t_hmi([&]() {
            const auto hmi = MakeHmiCaller("hsess_mt", "hmi_mt_01");
            for (int i = 0; i < 60; ++i) {
                std::string op_id;
                { std::lock_guard<std::mutex> lk(op_mtx); if (!latest_ops.empty()) { op_id = latest_ops.back(); } }
                if (!op_id.empty()) {
                    TeachingPreviewArtifactHandle art;
                    if (env.mgr.GetPreviewArtifact(hmi, op_id, art) == TeachingOperationStatus::OK && art) {
                        const uint64_t ep = active_epoch.load(std::memory_order_acquire);
                        auto live = MakeLive(hmi, *art, ep, kBaseNowNs + 10000ULL + static_cast<uint64_t>(i));
                        env.interlock.OverlayLiveApprovalGates(live);
                        TeachingOperationStateView v{};
                        (void)env.mgr.GetOperationState(hmi, op_id, v);
                        TeachingApprovalBeginResult br{};
                        if (env.mgr.BeginApproval(hmi, MakeBeginReq(op_id, "tpl", art->preview_hash), live, br, &v) == TeachingOperationStatus::OK) {
                            TeachingApprovalTransaction tx{};
                            if (env.mgr.CommitApproval(hmi, MakeCommitReq(op_id, br.transaction.approval_id, art->preview_hash, br.one_time_challenge), live, tx, &v) == TeachingOperationStatus::OK) {
                                (void)env.mgr.StartSimulation(hmi, {op_id, NextReq("mts"), NextReq("mtsi"), tx.approval_id, art->preview_hash}, live, v);
                            }
                        }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });

        t_propose.join();
        t_hmi.join();
        stop.store(true, std::memory_order_release);
        t_interlock.join();

        // Final global E-stop MUST leave zero active operations, zero active approvals, and STOPPED/IDLE replay!
        auto final_estop = MakeHealthySignals(kBaseNowNs + 9999999ULL, active_epoch.load() + 1ULL);
        final_estop.estop_active = true;
        (void)env.interlock.EvaluateCycle(final_estop);
        const auto hmi = MakeHmiCaller("hsess_mt", "hmi_mt_01");
        for (const auto& id : latest_ops) {
            TeachingOperationStateView v{};
            if (env.mgr.GetOperationState(hmi, id, v) == TeachingOperationStatus::OK) {
                EXPECT_TRUE(v.terminal) << id;
            }
        }
        for (const auto& tx : env.approval_mgr.ListTransactions()) {
            EXPECT_NE(tx.state, TeachingApprovalState::REVIEW_OPEN);
            EXPECT_NE(tx.state, TeachingApprovalState::COMMITTING);
            EXPECT_NE(tx.state, TeachingApprovalState::APPROVED);
        }
        EXPECT_FALSE(env.replay.IsReplayActive());
    }
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS (STEADY-STATE p99 <= 250 us & STOP LATENCY)
// ============================================================================

TEST(TeachingSafetyInterlockTest, Timing_EvaluateCycleAndInterlockStopBudgets) {
    const auto& rig = GetRig();
    const auto teach = MakeTeachingCaller("teach_tim");
    const auto hmi = MakeHmiCaller("hmi_tim", "hmi_cobot_01");

    InterlockStackEnv env(TeachingReplayClockMode::ASYNC_SIM_CLOCK);
    auto s = MakeHealthySignals(kBaseNowNs, 3ULL, hmi.client_id, hmi.session_id, teach.session_id);
    for (int w = 0; w < 100; ++w) {
        s.now_monotonic_ns += 1000ULL;
        (void)env.interlock.EvaluateCycle(s);
    }

    constexpr std::size_t kSamples = 2000u;
    std::vector<double> us_samples;
    us_samples.reserve(kSamples);
    for (std::size_t i = 0u; i < kSamples; ++i) {
        s.now_monotonic_ns += 1000ULL;
        const auto t0 = std::chrono::steady_clock::now();
        const auto rep = env.interlock.EvaluateCycle(s);
        const auto t1 = std::chrono::steady_clock::now();
        EXPECT_FALSE(rep.global_safety_tripped);
        us_samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us_samples.begin(), us_samples.end());
    const double p50_us = us_samples[kSamples / 2u];
    const double p99_us = us_samples[(kSamples * 99u) / 100u];
    EXPECT_LE(p99_us, 250.0) << "EvaluateCycle steady-state p50=" << p50_us << " us, p99=" << p99_us << " us";

    // Measure full async SIM replay stop + invalidation latency on E-stop trip (<= 15 ms).
    auto bundle = AdvanceToApprovedOrReplaying(env.mgr, teach, hmi, rig, 3ULL, true, s.now_monotonic_ns + 1000ULL);
    auto estop = s;
    estop.now_monotonic_ns += 10000ULL;
    estop.estop_active = true;
    const auto st0 = std::chrono::steady_clock::now();
    const auto trip = env.interlock.EvaluateCycle(estop);
    const auto st1 = std::chrono::steady_clock::now();
    const double trip_ms = std::chrono::duration<double, std::milli>(st1 - st0).count();
    EXPECT_TRUE(trip.global_safety_tripped);
    EXPECT_EQ(ReplayStateOf(env.replay, bundle.op_id), TeachingReplaySessionState::STOPPED);
    EXPECT_FALSE(env.replay.IsReplayActive());
    EXPECT_LE(trip_ms, 15.0) << "Async replay E-stop stop+invalidate took " << trip_ms << " ms";
}

}  // namespace
}  // namespace robotcontroller::exec
