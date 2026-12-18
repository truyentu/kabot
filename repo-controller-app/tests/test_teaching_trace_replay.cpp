// 4-group R3 verification suite for AI-TEACH-01-CF08C:
// TeachingSimTraceReplay & TeachingPoseReverification (D1-A / D2-A / D3-A).
#include "robotcontroller/exec/TeachingTraceReplay.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingIdempotencyStore.hpp"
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
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

namespace robotcontroller::exec {
namespace detail {
TeachingPreviewArtifactHandle BuildPassPreviewArtifact(
    std::string_view op_id, const TeachingPreviewContext& ctx, const LoweredTeachingProgram& prog,
    const BurstPreflightResult& agg, const planning::TeachingEnvelopeReport& env_rep,
    const std::vector<TeachingSimulationTimelineMarker>& markers,
    const planning::TeachingCalibrationHashInput* opt_calib, const planning::TeachingVerificationPolicyExtras& pex,
    const planning::TeachingExecutionPins& pre_pins, const planning::TeachingExecutionPins* opt_exp_pins) noexcept;
}  // namespace detail
namespace {

using namespace robotcontroller::planning;

static_assert(std::is_base_of_v<ITeachingReplayBackend, TeachingSimTraceReplay>);
static_assert(!std::is_copy_constructible_v<TeachingSimTraceReplay>);
static_assert(!std::is_copy_assignable_v<TeachingSimTraceReplay>);
static_assert(!std::is_move_constructible_v<TeachingSimTraceReplay>);
static_assert(!std::is_move_assignable_v<TeachingSimTraceReplay>);
static_assert(noexcept(ToString(TeachingReplayClockMode::MANUAL_STEP)));
static_assert(noexcept(ToString(TeachingReplaySessionState::REPLAYING)));
static_assert(noexcept(ToString(TeachingPoseReverifyStatus::OK)));
static_assert(noexcept(ReverifyTeachingApprovedPose(std::declval<const TeachingPoseReverifyInput&>(),
                                                    std::declval<TeachingPoseReverificationArtifact&>(), nullptr)));
static_assert(noexcept(VerifyTeachingPoseReverificationArtifact(
    std::declval<const TeachingPoseReverificationArtifact&>(),
    std::declval<const TeachingApprovalTransaction&>(), nullptr)));

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kBaseNowNs = 2000000000000ULL;
constexpr const char* kApprovedScanModelSha =
    "4f8a2b1c9d0e7f6a5b4c3d2e1f0a9b8c7d6e5f4a3b2c1d0e9f8a7b6c5d4e3f2a";

std::atomic<uint64_t> g_dir_seq{1ULL};
std::atomic<uint64_t> g_req_seq{1ULL};

std::string NextReq(const char* pfx = "req") {
    return std::string(pfx) + "_" + std::to_string(g_req_seq.fetch_add(1ULL, std::memory_order_relaxed));
}
std::string FixturePath(const char* rel) { return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string(); }

std::filesystem::path MakeScratchDir(std::string_view tag) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "cf08c_trace_replay";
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

struct Cf08cRig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    jobs::ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{}, q_near_entry{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets_fast{};
    std::string raw_world_json{};
    nlohmann::json base_world_j{};
    TeachingWorldHandle world{}, world_rot{};
    TeachingPreviewContextHandle ctx_fast{}, ctx_rot{};
    LoweredTeachingProgram lowered_fast{}, lowered_rot{};
    std::string init_error{};

    TeachingPreviewContextInput MakeCtxIn(const TeachingWorldHandle& w, const std::array<double, 16>& wp_tf,
                                          const std::array<double, 11>& start_q) const {
        TeachingPreviewContextInput in{};
        in.world = w;
        in.catalog = catalog;
        in.assets = assets_fast;
        in.package = pkg;
        in.tool = tool;
        in.start_q11 = start_q;
        in.nominal_T_base_workpiece = wp_tf;
        in.collision_policy.floor_z_mm = -250.0;
        in.collision_policy.safety_margin_mm = 8.0;
        in.collision_policy.workpiece_torch_clearance_mm = 1.5;
        in.collision_policy.max_scene_age_ns = 10000000000ULL;
        in.collision_policy.substeps_per_segment = 1u;
        in.collision_policy.max_tcp_substep_mm = 100.0;
        in.zones.cartesian_count = 1u;
        in.zones.cartesian[0].id = 1u;
        in.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_PERMITTED;
        in.zones.cartesian[0].min_xyz_mm = {-2000.0, -2000.0, -500.0};
        in.zones.cartesian[0].max_xyz_mm = {2000.0, 2000.0, 2500.0};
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
        base_world_j = nlohmann::json::parse(raw_world_json, nullptr, false);
        if (!base_world_j.is_object()) { init_error = "parse b22 failed"; return false; }
        std::string det;
        TeachingWorldValidationPolicy pol{true, true, true, 0.0, {"part_A", "fixture_B", "clamp_C"}};
        if (BuildVerifiedTeachingWorldSnapshot(raw_world_json, kCapNs, pol, world, &det) != TeachingWorldStatus::OK) { init_error = det; return false; }
        nominal_wp_tf = world->frames[0].transform_parent_to_frame;
        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) { init_error = det; return false; }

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
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(world, nominal_wp_tf, q_home), ctx_seed, &det) != TeachingPreviewStatus::OK) { init_error = det; return false; }
        q_near_entry = q_home;
        SemanticLoweringOptions lopt{};
        lopt.require_sim_phase1 = true;
        if (ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world, *catalog, *assets_fast, lopt, lowered_fast, &det) != SemanticResolveStatus::OK) {
            init_error = det;
            return false;
        }
        for (const auto& blk : lowered_fast.burst_ir.blocks) {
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
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(world, nominal_wp_tf, q_near_entry), ctx_fast, &det) != TeachingPreviewStatus::OK) {
            init_error = det;
            return false;
        }

        // Build rotated nominal workpiece world (yaw = +35 deg) to verify local SE(3) envelope delta T_nom^{-1} * T_obs.
        const auto rot_wp_tf = MulSe3(nominal_wp_tf, MakeSe3Deg(0.0, 0.0, 0.0, 0.0, 0.0, 35.0));
        auto j_rot = base_world_j;
        j_rot["snapshot"]["frames"][0]["transform_parent_to_frame"] = rot_wp_tf;
        if (BuildVerifiedTeachingWorldSnapshot(j_rot.dump(), kCapNs, pol, world_rot, &det) != TeachingWorldStatus::OK) { init_error = det; return false; }
        if (ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world_rot, *catalog, *assets_fast, lopt, lowered_rot, &det) != SemanticResolveStatus::OK) {
            init_error = det;
            return false;
        }
        std::array<double, 11> q_rot_entry = q_home;
        for (const auto& blk : lowered_rot.burst_ir.blocks) {
            if (blk.kind == IrBlockKind::MOTION_BURST && !blk.motion_segments.empty()) {
                BurstPreflightContext pctx{pkg, tool_snap, q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, &ctx_fast->zones, nullptr,
                                           SceneRequirement::REQUIRED_VERIFIED_WORLD, world_rot,
                                           TeachingWorldRuntimeCheck{true, true, true, kCapNs + 1000000ULL, 10000000000ULL,
                                                                     world_rot->revision, world_rot->calibration_revision, world_rot->world_id,
                                                                     world_rot->world_sha256, world_rot->snapshot_sha256,
                                                                     world_rot->scene_geometry_hash, {"part_A", "fixture_B", "clamp_C"}}};
                BurstPreflightResult pf{};
                if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) == BurstPreflightStatus::OK && pf.samples.size() > 25u) {
                    std::copy_n(pf.samples[pf.samples.size() - 25u].q_rad, 11u, q_rot_entry.begin());
                }
                break;
            }
        }
        if (BuildVerifiedTeachingPreviewContext(MakeCtxIn(world_rot, rot_wp_tf, q_rot_entry), ctx_rot, &det) != TeachingPreviewStatus::OK) {
            init_error = det;
            return false;
        }
        return true;
    }
};

const Cf08cRig& GetRig() {
    static Cf08cRig rig;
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

TeachingApprovalLiveSnapshot MakeLive(const TeachingOperationCaller& hmi, const TeachingPreviewArtifact& art,
                                      uint64_t now_ns = kBaseNowNs, uint64_t boot_epoch = 10ULL) {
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
    s.mastership_epoch = 7ULL;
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

TeachingPoseObservation MakeCalibratedScanObs(const TeachingPreviewContext& ctx, const std::array<double, 16>& local_delta_tf,
                                              uint64_t obs_rev = 2ULL) {
    TeachingPoseObservation obs = MakeSimPoseObs(ctx, local_delta_tf, obs_rev);
    obs.provenance_source = "CALIBRATED_SCAN";
    obs.clock_domain = "MONOTONIC";
    obs.source_id = "structured_light_cam_01";
    obs.perception_model_sha256 = kApprovedScanModelSha;
    obs.approved_perception_model_hashes = {kApprovedScanModelSha};
    obs.confidence = 0.96;
    obs.rms_residual_mm = 0.21;
    obs.min_required_confidence = kDefaultMinPoseScanConfidence;
    obs.max_allowed_rms_mm = kDefaultMaxPoseIcpRmsMm;
    obs.observed_ts_ns = kBaseNowNs + 10000000ULL;
    obs.now_observation_ns = kBaseNowNs + 50000000ULL;
    obs.max_observation_age_ns = 1000000000ULL;
    return obs;
}

bool WaitForOpState(const TeachingOperationManager& mgr, const TeachingOperationCaller& caller, const std::string& op_id,
                    TeachingOperationState wanted, TeachingOperationStateView& out_view, uint32_t timeout_ms = 10000u) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (mgr.GetOperationState(caller, op_id, out_view) == TeachingOperationStatus::OK && out_view.execution_state == wanted) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    (void)mgr.GetOperationState(caller, op_id, out_view);
    return out_view.execution_state == wanted;
}

struct FullStackEnv {
    std::filesystem::path dir;
    TeachingTransactionJournal journal;
    TeachingApprovalTransactionManager approval_mgr;
    TeachingIdempotencyStore idem_store;
    TeachingPreviewWorker worker;
    TeachingSimTraceReplay replay;
    TeachingOperationManager mgr;
    std::atomic<uint64_t> clock_ns{kBaseNowNs};

    uint64_t NextNowNs(uint64_t step_ns = 1000000ULL) noexcept {
        return clock_ns.fetch_add(step_ns, std::memory_order_relaxed) + step_ns;
    }

    explicit FullStackEnv(std::string_view tag, TeachingReplayClockMode mode = TeachingReplayClockMode::MANUAL_STEP,
                          uint64_t boot_epoch = 10ULL, bool durable_disk = false)
        : dir(durable_disk ? MakeScratchDir(tag) : std::filesystem::path{}),
          journal(durable_disk ? (dir / "approval_journal") : (MakeScratchDir(tag) / "unused_journal")),
          approval_mgr(durable_disk ? &journal : nullptr),
          idem_store(durable_disk ? (dir / "idem_journal") : std::filesystem::path{}),
          worker(),
          replay(nullptr, TeachingTraceReplayConfig{mode, 16u, 500u, kDefaultSimReplayTickPeriodNs}),
          mgr(&worker, &approval_mgr, durable_disk ? &journal : nullptr, &replay, durable_disk ? &idem_store : nullptr) {
        replay.BindOperationManager(&mgr);
        if (durable_disk) {
            TeachingJournalRecoveryReport jrep{};
            EXPECT_EQ(journal.Recover(boot_epoch, jrep), TeachingJournalStatus::OK);
            TeachingIdempotencyRecoveryReport irep{};
            EXPECT_EQ(idem_store.Recover(boot_epoch, irep), TeachingIdempotencyStatus::OK);
        }
    }

    ~FullStackEnv() {
        replay.Stop();
        worker.Stop();
    }
};

struct ApprovedOpBundle {
    std::string operation_id;
    TeachingPreviewArtifactHandle nominal_artifact;
    TeachingApprovalTransaction approved_tx;
    TeachingApprovalLiveSnapshot live;
    TeachingOperationStateView view;
};

ApprovedOpBundle DriveToApprovedSim(FullStackEnv& env, const Cf08cRig& rig, const TeachingOperationCaller& teach,
                                    const TeachingOperationCaller& hmi,
                                    const TeachingPreviewContextHandle& custom_ctx = nullptr,
                                    const TeachingWorldHandle& custom_world = nullptr) {
    ApprovedOpBundle b{};
    const auto& use_ctx = custom_ctx ? custom_ctx : rig.ctx_fast;
    const auto& use_world = custom_world ? custom_world : rig.world;

    TeachingOperationCreateRequest creq{};
    creq.request_id = NextReq("req_c");
    creq.idempotency_key = NextReq("idem_c");
    creq.raw_semantic_flow_json = GoldenFlowB22Json();
    creq.world = use_world;
    creq.catalog = rig.catalog;
    creq.now_monotonic_ns = env.NextNowNs();
    std::string det;
    EXPECT_EQ(env.mgr.CreateOperation(teach, creq, b.view, &det), TeachingOperationStatus::OK) << det;
    b.operation_id = b.view.operation_id;

    TeachingOperationValidateRequest vreq{b.operation_id, NextReq("req_v"), NextReq("idem_v"),
                                          "teach_sim_program", "TEACH_SIM", use_ctx};
    EXPECT_EQ(env.mgr.ValidateOperation(teach, vreq, b.view, &det), TeachingOperationStatus::OK) << det;

    TeachingOperationPreviewRequest preq{};
    preq.operation_id = b.operation_id;
    preq.request_id = NextReq("req_p");
    preq.idempotency_key = NextReq("idem_p");
    preq.context = use_ctx;
    TeachingOperationPreviewAccepted acc{};
    EXPECT_EQ(env.mgr.PreviewOperation(teach, preq, acc, &det), TeachingOperationStatus::ACCEPTED) << det;
    EXPECT_TRUE(WaitForOpState(env.mgr, teach, b.operation_id, TeachingOperationState::PREVIEW_READY, b.view))
        << b.view.fault_code;

    EXPECT_EQ(env.mgr.GetPreviewArtifact(hmi, b.operation_id, b.nominal_artifact, &det), TeachingOperationStatus::OK) << det;
    EXPECT_NE(b.nominal_artifact, nullptr);
    if (!b.nominal_artifact) { return b; }

    b.live = MakeLive(hmi, *b.nominal_artifact, env.NextNowNs());
    TeachingOperationBeginApprovalRequest breq{};
    breq.operation_id = b.operation_id;
    breq.request_id = NextReq("req_b");
    breq.idempotency_key = NextReq("idem_b");
    breq.template_id = "tpl_cf08c";
    breq.expected_preview_hash = b.nominal_artifact->preview_hash;
    breq.expected_draft_revision = b.view.draft_revision;
    TeachingApprovalBeginResult bres{};
    EXPECT_EQ(env.mgr.BeginApproval(hmi, breq, b.live, bres, &b.view, &det), TeachingOperationStatus::OK) << det;

    b.live.now_monotonic_ns = env.NextNowNs();
    TeachingOperationCommitApprovalRequest cmreq{};
    cmreq.operation_id = b.operation_id;
    cmreq.request_id = NextReq("req_cm");
    cmreq.idempotency_key = NextReq("idem_cm");
    cmreq.approval_id = bres.transaction.approval_id;
    cmreq.preview_hash = b.nominal_artifact->preview_hash;
    cmreq.one_time_challenge = bres.one_time_challenge;
    cmreq.expected_draft_revision = b.view.draft_revision;
    EXPECT_EQ(env.mgr.CommitApproval(hmi, cmreq, b.live, b.approved_tx, &b.view, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(b.view.execution_state, TeachingOperationState::APPROVED_SIM);
    return b;
}

const ApprovedOpBundle& GetGoldenApproved() {
    static ApprovedOpBundle golden = []() {
        const auto& rig = GetRig();
        FullStackEnv env("golden_ro_fixture");
        return DriveToApprovedSim(env, rig, MakeTeachingCaller(), MakeHmiCaller());
    }();
    return golden;
}

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(TeachingTraceReplayUnit, EnumStringsAndWorkerLifecycle) {
    EXPECT_STREQ(ToString(TeachingReplayClockMode::MANUAL_STEP), "MANUAL_STEP");
    EXPECT_STREQ(ToString(TeachingReplayClockMode::ASYNC_SIM_CLOCK), "ASYNC_SIM_CLOCK");
    EXPECT_STREQ(ToString(TeachingReplaySessionState::NOT_FOUND), "NOT_FOUND");
    EXPECT_STREQ(ToString(TeachingReplaySessionState::REPLAYING), "REPLAYING");
    EXPECT_STREQ(ToString(TeachingReplaySessionState::COMPLETED), "COMPLETED");
    EXPECT_STREQ(ToString(TeachingReplaySessionState::STOPPED), "STOPPED");
    EXPECT_STREQ(ToString(TeachingReplaySessionState::FAULTED), "FAULTED");
    EXPECT_STREQ(ToString(static_cast<TeachingReplaySessionState>(99u)), "FAULTED");

    EXPECT_STREQ(ToString(TeachingPoseReverifyStatus::OK), "OK");
    EXPECT_STREQ(ToString(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT), "STRUCTURAL_OR_CALIBRATION_DRIFT");
    EXPECT_STREQ(ToString(TeachingPoseReverifyStatus::POSE_OUTSIDE_ENVELOPE), "POSE_OUTSIDE_ENVELOPE");
    EXPECT_STREQ(ToString(static_cast<TeachingPoseReverifyStatus>(99u)), "ARTIFACT_SEAL_FAILED");

    {
        TeachingSimTraceReplay manual(nullptr, TeachingTraceReplayConfig{TeachingReplayClockMode::MANUAL_STEP});
        EXPECT_EQ(manual.GetStats().worker_thread_count, 0u);
        EXPECT_FALSE(manual.IsReplayActive());
    }
    {
        TeachingSimTraceReplay async_replay(nullptr, TeachingTraceReplayConfig{TeachingReplayClockMode::ASYNC_SIM_CLOCK, 8u, 500u});
        EXPECT_EQ(async_replay.GetStats().worker_thread_count, 1u);
        async_replay.Stop();
        EXPECT_EQ(async_replay.GetStats().worker_thread_count, 0u);
    }
    // Concurrent multi-threaded Stop() race safety (0 data race on std::thread, worker guaranteed exited before Stop() returns).
    for (int round = 0; round < 16; ++round) {
        TeachingSimTraceReplay async_race(nullptr, TeachingTraceReplayConfig{TeachingReplayClockMode::ASYNC_SIM_CLOCK, 4u, 300u});
        std::vector<std::thread> stoppers;
        for (int k = 0; k < 4; ++k) {
            stoppers.emplace_back([&]() {
                async_race.Stop();
                EXPECT_EQ(async_race.GetStats().worker_thread_count, 0u);
            });
        }
        for (auto& th : stoppers) { th.join(); }
    }
}

TEST(TeachingTraceReplayUnit, NominalLifecycleSampleParityChunksVisualArcMarkersAndSingleWorkcellLock) {
    const auto& rig = GetRig();
    FullStackEnv env("nominal_replay", TeachingReplayClockMode::MANUAL_STEP, 10ULL, true);
    const auto teach = MakeTeachingCaller();
    const auto hmi = MakeHmiCaller();

    auto op1 = DriveToApprovedSim(env, rig, teach, hmi);
    auto op2 = DriveToApprovedSim(env, rig, teach, hmi);

    op1.live.now_monotonic_ns = env.NextNowNs();
    TeachingOperationStartRequest sreq1{op1.operation_id, NextReq("req_s"), NextReq("idem_s"),
                                        op1.approved_tx.approval_id, op1.nominal_artifact->preview_hash};
    TeachingOperationStateView sv1{};
    std::string det;
    ASSERT_EQ(env.mgr.StartSimulation(hmi, sreq1, op1.live, sv1, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(sv1.execution_state, TeachingOperationState::REPLAYING);
    EXPECT_TRUE(env.replay.IsReplayActive());

    // Single active replay per workcell enforced: op2 must be rejected while op1 is REPLAYING.
    op2.live.now_monotonic_ns = env.NextNowNs();
    TeachingOperationStartRequest sreq2{op2.operation_id, NextReq("req_s2"), NextReq("idem_s2"),
                                        op2.approved_tx.approval_id, op2.nominal_artifact->preview_hash};
    TeachingOperationStateView sv2{};
    EXPECT_EQ(env.mgr.StartSimulation(hmi, sreq2, op2.live, sv2, &det), TeachingOperationStatus::REPLAY_REJECTED);
    EXPECT_EQ(sv2.execution_state, TeachingOperationState::FAULTED);

    // Self-aliasing out_detail safety on GetReplaySnapshot.
    TeachingReplaySnapshot snap{};
    ASSERT_EQ(env.replay.GetReplaySnapshot(op1.operation_id, snap, &snap.stop_or_fault_reason), TeachingOperationStatus::OK);
    EXPECT_EQ(snap.state, TeachingReplaySessionState::REPLAYING);
    EXPECT_EQ(snap.total_samples, op1.nominal_artifact->sample_count);
    EXPECT_EQ(snap.total_markers, op1.nominal_artifact->marker_count);
    EXPECT_FALSE(snap.pose_reverified);
    EXPECT_TRUE(snap.hardware_isolated);
    EXPECT_EQ(snap.hardware_motion_commands_sent, 0ULL);
    EXPECT_EQ(snap.welding_commands_sent, 0ULL);

    // Multi-chunk verified trace read across full trajectory.
    std::size_t chunk_cursor = 0u, chunks_read = 0u;
    while (chunk_cursor < op1.nominal_artifact->sample_count) {
        TeachingTraceChunk chunk{};
        ASSERT_EQ(env.replay.ReadVerifiedReplayChunk(op1.operation_id, chunk_cursor, 19u, 16384u, chunk, &chunk.canonical_json),
                  TeachingTraceChunkStatus::OK);
        EXPECT_TRUE(VerifyTeachingTraceChunkIntegrity(chunk, op1.nominal_artifact->preview_hash,
                                                      op1.nominal_artifact->trajectory_digest_sha256));
        chunk_cursor += chunk.sample_count;
        ++chunks_read;
        if (chunk_cursor == op1.nominal_artifact->sample_count) { EXPECT_TRUE(chunk.is_final_chunk); }
    }
    EXPECT_GE(chunks_read, 2u);

    // Step sample-by-sample and verify 100% bit-exact parity + visual WELD_BARRIER marker transitions.
    bool saw_visual_arc_active = false, saw_visual_arc_cleared_after = false;
    for (std::size_t i = 0u; i < op1.nominal_artifact->sample_count; ++i) {
        TeachingReplaySnapshot step_snap{};
        ASSERT_EQ(env.replay.StepReplay(op1.operation_id, 1u, &step_snap, &step_snap.active_sim_recipe_id),
                  TeachingOperationStatus::OK);
        const auto* ref = PreviewArtifactSampleAt(*op1.nominal_artifact, i);
        ASSERT_NE(ref, nullptr);
        EXPECT_EQ(step_snap.current_sample_index, i);
        EXPECT_EQ(step_snap.samples_emitted, i + 1u);
        for (std::size_t j = 0u; j < 11u; ++j) {
            EXPECT_DOUBLE_EQ(step_snap.current_sample.q_rad[j], (ref->q_rad[j] == 0.0 ? 0.0 : ref->q_rad[j]));
            EXPECT_DOUBLE_EQ(step_snap.current_sample.qd_rad_s[j], (ref->qd_rad_s[j] == 0.0 ? 0.0 : ref->qd_rad_s[j]));
            EXPECT_DOUBLE_EQ(step_snap.current_sample.qdd_rad_s2[j], (ref->qdd_rad_s2[j] == 0.0 ? 0.0 : ref->qdd_rad_s2[j]));
        }
        EXPECT_DOUBLE_EQ(step_snap.current_sample.path_s_mm, (ref->path_s_mm == 0.0 ? 0.0 : ref->path_s_mm));
        EXPECT_EQ(step_snap.hardware_motion_commands_sent, 0ULL);
        EXPECT_EQ(step_snap.welding_commands_sent, 0ULL);
        if (step_snap.sim_arc_visual_active) {
            saw_visual_arc_active = true;
            EXPECT_EQ(step_snap.active_sim_recipe_id, "mig_steel");
        } else if (saw_visual_arc_active) {
            saw_visual_arc_cleared_after = true;
            EXPECT_TRUE(step_snap.active_sim_recipe_id.empty());
        }
    }
    EXPECT_TRUE(saw_visual_arc_active);
    EXPECT_TRUE(saw_visual_arc_cleared_after);
    EXPECT_FALSE(env.replay.IsReplayActive());

    std::vector<TeachingReplayMarkerEvent> emitted_markers;
    ASSERT_EQ(env.replay.GetEmittedTimelineMarkers(op1.operation_id, emitted_markers), TeachingOperationStatus::OK);
    ASSERT_EQ(emitted_markers.size(), 2u);
    EXPECT_TRUE(emitted_markers[0].is_arc_start);
    EXPECT_FALSE(emitted_markers[1].is_arc_start);
    EXPECT_EQ(emitted_markers[0].recipe_id, "mig_steel");

    TeachingOperationStateView done_view{};
    ASSERT_EQ(env.mgr.GetOperationState(hmi, op1.operation_id, done_view), TeachingOperationStatus::OK);
    EXPECT_EQ(done_view.execution_state, TeachingOperationState::COMPLETED);
    EXPECT_EQ(done_view.result, TeachingOperationResultKind::PASS);
}

TEST(TeachingTraceReplayUnit, TamperedArtifactAndUnapprovedReplayRejected) {
    const auto& op = GetGoldenApproved();

    TeachingSimTraceReplay direct_replay(nullptr);
    std::string det;

    // 1. Null artifact rejected.
    EXPECT_EQ(direct_replay.StartVerifiedReplay(op.operation_id, nullptr, op.approved_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    // 2. Tampered artifact seal rejected.
    auto bad_art = std::make_shared<TeachingPreviewArtifact>(*op.nominal_artifact);
    bad_art->artifact_integrity_sha256[0] = (bad_art->artifact_integrity_sha256[0] == 'a') ? 'b' : 'a';
    EXPECT_EQ(direct_replay.StartVerifiedReplay(op.operation_id, bad_art, op.approved_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    // 3. Non-SIM backend rejected.
    auto non_sim_art = std::make_shared<TeachingPreviewArtifact>(*op.nominal_artifact);
    non_sim_art->execution_backend = "LIVE_CELL";
    EXPECT_EQ(direct_replay.StartVerifiedReplay(op.operation_id, non_sim_art, op.approved_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    // 4. Uncommitted / invalidated approval transaction rejected.
    auto bad_tx = op.approved_tx;
    bad_tx.state = TeachingApprovalState::REVIEW_OPEN;
    EXPECT_EQ(direct_replay.StartVerifiedReplay(op.operation_id, op.nominal_artifact, bad_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    auto inv_tx = op.approved_tx;
    inv_tx.invalidation_reason = TeachingInvalidationReason::ESTOP_ASSERTED;
    EXPECT_EQ(direct_replay.StartVerifiedReplay(op.operation_id, op.nominal_artifact, inv_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    // 5. Mismatched trajectory digest rejected even when artifact itself is intact.
    auto mismatch_tx = op.approved_tx;
    mismatch_tx.trajectory_digest_sha256[0] = (mismatch_tx.trajectory_digest_sha256[0] == 'a') ? 'b' : 'a';
    EXPECT_EQ(direct_replay.StartVerifiedReplay(op.operation_id, op.nominal_artifact, mismatch_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    EXPECT_EQ(direct_replay.GetStats().started_count, 0ULL);
    EXPECT_EQ(direct_replay.GetStats().rejected_count, 6ULL);
}

TEST(TeachingTraceReplayUnit, PostApprovalPoseDriftWithinEnvelope_SimAndCalibratedScan_BlocksStaleTrajectory) {
    const auto& rig = GetRig();
    FullStackEnv env("pose_reverify_pass", TeachingReplayClockMode::MANUAL_STEP, 10ULL, true);
    const auto teach = MakeTeachingCaller();
    const auto hmi = MakeHmiCaller();
    auto op = DriveToApprovedSim(env, rig, teach, hmi);

    // Build optional observed world via BuildShiftedTeachingCornerWorld to verify workpiece OBB shifts while fixture/clamp stay fixed.
    const auto delta1 = MakeSe3Deg(0.65, -0.55, 0.45, 0.20, -0.15, 0.30);
    auto obs1 = MakeSimPoseObs(*rig.ctx_fast, delta1, 1ULL);
    TeachingWorldValidationPolicy wpol{true, true, true, 0.0, {"part_A", "fixture_B", "clamp_C"}};
    TeachingWorldHandle shifted_world1{};
    std::string det;
    ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", rig.nominal_wp_tf, obs1.t_base_workpiece_observed,
                                                wpol, shifted_world1, &det)) << det;
    obs1.optional_observed_world = shifted_world1;

    // Verify fixture & clamp OBBs stayed fixed within 1e-12 while workpiece OBB shifted.
    ASSERT_EQ(rig.world->collision_view.obstacles_base.size(), 3u);
    ASSERT_EQ(shifted_world1->collision_view.obstacles_base.size(), 3u);
    double wp_shift_norm = 0.0;
    for (std::size_t k = 0u; k < 3u; ++k) {
        const double d_wp = shifted_world1->collision_view.obstacles_base[0].center_base_mm[k] -
                            rig.world->collision_view.obstacles_base[0].center_base_mm[k];
        wp_shift_norm += d_wp * d_wp;
        EXPECT_NEAR(shifted_world1->collision_view.obstacles_base[1].center_base_mm[k],
                    rig.world->collision_view.obstacles_base[1].center_base_mm[k], 1.0e-12);
        EXPECT_NEAR(shifted_world1->collision_view.obstacles_base[2].center_base_mm[k],
                    rig.world->collision_view.obstacles_base[2].center_base_mm[k], 1.0e-12);
    }
    EXPECT_GT(std::sqrt(wp_shift_norm), 0.70);

    // Step 1: ReverifyApprovedPose (observation_revision = 1, SIM_FIXTURE).
    op.live.now_monotonic_ns = env.NextNowNs();
    TeachingPoseReverificationArtifact rev1{};
    TeachingOperationStateView sv1{};
    ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, op.operation_id, obs1, op.live, rev1, &sv1, &det),
              TeachingOperationStatus::OK) << det;
    EXPECT_TRUE(VerifyTeachingPoseReverificationArtifact(rev1, op.approved_tx, &rev1.grant_integrity_sha256));
    // Restore grant_integrity_sha256 check (self-aliasing guard protected rev1.grant_integrity_sha256!).
    EXPECT_TRUE(VerifyTeachingPoseReverificationArtifact(rev1, op.approved_tx, &det)) << det;
    {
        auto bad_se3_rev = rev1;
        bad_se3_rev.observed_T_base_workpiece[0] = 2.0;
        EXPECT_FALSE(VerifyTeachingPoseReverificationArtifact(bad_se3_rev, op.approved_tx, &det));
        EXPECT_EQ(det, "invalid_pose_grant_kinematic_or_se3_fields");
        auto bad_t1_rev = rev1;
        bad_t1_rev.max_tcp_speed_mm_s = 260.0;
        EXPECT_FALSE(VerifyTeachingPoseReverificationArtifact(bad_t1_rev, op.approved_tx, &det));
        EXPECT_EQ(det, "invalid_pose_grant_kinematic_or_se3_fields");
    }
    EXPECT_EQ(sv1.execution_state, TeachingOperationState::APPROVED_SIM);
    EXPECT_EQ(sv1.approval_id, op.approved_tx.approval_id);
    EXPECT_EQ(sv1.audit_receipt_id, op.approved_tx.audit_receipt_id);
    EXPECT_EQ(sv1.preview_hash, rev1.reverified_preview_hash);
    EXPECT_NE(rev1.reverified_preview_hash, op.nominal_artifact->preview_hash);
    EXPECT_NE(rev1.reverified_trajectory_digest_sha256, op.nominal_artifact->trajectory_digest_sha256);

    // Stale pre-drift preview hash MUST be rejected by both Manager and Replay Backend!
    TeachingOperationStartRequest stale_nom_req{op.operation_id, NextReq("req_sn"), NextReq("idem_sn"),
                                                op.approved_tx.approval_id, op.nominal_artifact->preview_hash};
    TeachingOperationStateView stale_sv{};
    EXPECT_EQ(env.mgr.StartSimulation(hmi, stale_nom_req, op.live, stale_sv, &det),
              TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
    EXPECT_EQ(det, "stale_pre_drift_preview_hash_rejected");
    EXPECT_EQ(env.replay.StartVerifiedReplay(op.operation_id, op.nominal_artifact, op.approved_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    // Step 2: Second pose shift (observation_revision = 2, CALIBRATED_SCAN / MONOTONIC).
    const auto delta2 = MakeSe3Deg(-0.70, 0.60, -0.50, -0.25, 0.20, -0.35);
    auto obs2 = MakeCalibratedScanObs(*rig.ctx_fast, delta2, 2ULL);
    op.live.now_monotonic_ns = env.NextNowNs();
    TeachingPoseReverificationArtifact rev2{};
    TeachingOperationStateView sv2{};
    ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, op.operation_id, obs2, op.live, rev2, &sv2, &det),
              TeachingOperationStatus::OK) << det;
    EXPECT_NE(rev2.reverified_preview_hash, rev1.reverified_preview_hash);
    EXPECT_NE(rev2.reverified_preview_hash, op.nominal_artifact->preview_hash);

    // Both H_nom AND H_rev1 are now stale and MUST be rejected!
    TeachingOperationStartRequest stale_rev1_req{op.operation_id, NextReq("req_sr1"), NextReq("idem_sr1"),
                                                 op.approved_tx.approval_id, rev1.reverified_preview_hash};
    EXPECT_EQ(env.mgr.StartSimulation(hmi, stale_rev1_req, op.live, stale_sv, &det),
              TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
    EXPECT_EQ(env.replay.StartVerifiedReplay(op.operation_id, rev1.execution_artifact, op.approved_tx, &det),
              TeachingOperationStatus::REPLAY_REJECTED);

    // GetPreviewArtifact and GetDiagnosticProjection reflect latest reverified artifact (with LLM trace ref stripped).
    TeachingPreviewArtifactHandle cur_art{};
    ASSERT_EQ(env.mgr.GetPreviewArtifact(hmi, op.operation_id, cur_art), TeachingOperationStatus::OK);
    ASSERT_NE(cur_art, nullptr);
    EXPECT_EQ(cur_art->preview_hash, rev2.reverified_preview_hash);
    std::string hmi_diag, llm_diag;
    ASSERT_EQ(env.mgr.GetDiagnosticProjection(hmi, op.operation_id, hmi_diag), TeachingOperationStatus::OK);
    ASSERT_EQ(env.mgr.GetDiagnosticProjection(teach, op.operation_id, llm_diag), TeachingOperationStatus::OK);
    EXPECT_NE(hmi_diag.find(rev2.reverified_preview_hash), std::string::npos);
    EXPECT_NE(llm_diag.find("\"visual_trace_ref\":null"), std::string::npos);

    // StartSimulation with H_rev2 SUCCEEDS and streams ONLY the newly verified shifted trajectory!
    op.live.now_monotonic_ns = env.NextNowNs();
    TeachingOperationStartRequest ok_req{op.operation_id, NextReq("req_sok"), "idem_reverified_start",
                                         op.approved_tx.approval_id, rev2.reverified_preview_hash};
    TeachingOperationStateView run_sv{};
    ASSERT_EQ(env.mgr.StartSimulation(hmi, ok_req, op.live, run_sv, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(run_sv.execution_state, TeachingOperationState::REPLAYING);

    // CF08B idempotency deduplication on duplicate StartSimulation after pose reverify: 0 second replay start!
    TeachingOperationStateView dup_sv{};
    ASSERT_EQ(env.mgr.StartSimulation(hmi, ok_req, op.live, dup_sv, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(env.replay.GetStats().started_count, 1ULL);
    EXPECT_EQ(env.replay.GetStats().reverified_start_count, 1ULL);

    TeachingReplaySnapshot rsnap{};
    ASSERT_EQ(env.replay.StepReplay(op.operation_id, rev2.sample_count, &rsnap, &det), TeachingOperationStatus::OK) << det;
    EXPECT_EQ(rsnap.state, TeachingReplaySessionState::COMPLETED);
    EXPECT_TRUE(rsnap.pose_reverified);
    EXPECT_EQ(rsnap.observation_revision, 2ULL);
    EXPECT_EQ(rsnap.preview_hash, rev2.reverified_preview_hash);

    // Confirm shifted joint angles actually differ from nominal artifact while matching rev2.execution_artifact.
    bool found_joint_diff = false;
    for (std::size_t i = 0u; i < std::min(rev2.sample_count, op.nominal_artifact->sample_count); ++i) {
        const auto* s_nom = PreviewArtifactSampleAt(*op.nominal_artifact, i);
        const auto* s_rev = PreviewArtifactSampleAt(*rev2.execution_artifact, i);
        ASSERT_NE(s_nom, nullptr);
        ASSERT_NE(s_rev, nullptr);
        for (std::size_t j = 0u; j < 6u; ++j) {
            if (std::fabs(s_nom->q_rad[j] - s_rev->q_rad[j]) > 1.0e-5) { found_joint_diff = true; }
        }
    }
    EXPECT_TRUE(found_joint_diff);

    // Rotated nominal workpiece frame (+35 deg yaw): exact local envelope corner (+0.95, -0.95, +0.90 mm, +0.45 deg yaw)
    // has base-frame |dx_base| > 1.30 mm (> dx_max_mm = 1.0), proving local T_nom^{-1} * T_obs extraction is used!
    auto op_rot = DriveToApprovedSim(env, rig, teach, hmi, rig.ctx_rot, rig.world_rot);
    const auto local_corner = MakeSe3Deg(0.95, -0.95, 0.90, 0.0, 0.0, 0.45);
    auto obs_rot = MakeSimPoseObs(*rig.ctx_rot, local_corner, 1ULL);
    EXPECT_GT(std::fabs(obs_rot.t_base_workpiece_observed[3] - rig.ctx_rot->nominal_T_base_workpiece[3]), 1.30);
    op_rot.live.now_monotonic_ns = env.NextNowNs();
    TeachingPoseReverificationArtifact rev_rot{};
    ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, op_rot.operation_id, obs_rot, op_rot.live, rev_rot, nullptr, &det),
              TeachingOperationStatus::OK) << det;
}

TEST(TeachingTraceReplayUnit, PostApprovalNegativeDriftProvenanceCollisionAndAuthorityMatrix) {
    const auto& rig = GetRig();
    FullStackEnv env("negative_matrix");
    const auto teach = MakeTeachingCaller();
    const auto hmi = MakeHmiCaller();

    // 1. Out-of-envelope on all 6 axes (12 signed bounds) rejected; manager-level translational & rotational drift
    // invalidates operation + approval (WORLD_OR_PIN_DRIFT) and blocks replay.
    const std::array<std::array<double, 6>, 2> mgr_oob_cases{{
        {1.05, 0.0, 0.0, 0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0, 0.0, 0.0, -0.55},
    }};
    for (const auto& c : mgr_oob_cases) {
        auto op = DriveToApprovedSim(env, rig, teach, hmi);
        auto obs = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(c[0], c[1], c[2], c[3], c[4], c[5]), 1ULL);
        op.live.now_monotonic_ns = env.NextNowNs();
        TeachingPoseReverificationArtifact rev{};
        TeachingOperationStateView sv{};
        std::string det;
        EXPECT_EQ(env.mgr.ReverifyApprovedPose(hmi, op.operation_id, obs, op.live, rev, &sv, &det),
                  TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
        EXPECT_EQ(sv.execution_state, TeachingOperationState::INVALIDATED);
        TeachingApprovalTransaction tx_after{};
        ASSERT_EQ(env.approval_mgr.GetTransaction(op.approved_tx.approval_id, tx_after), TeachingApprovalStatus::OK);
        EXPECT_EQ(tx_after.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(tx_after.invalidation_reason, TeachingInvalidationReason::WORLD_OR_PIN_DRIFT);

        TeachingOperationStartRequest sreq{op.operation_id, NextReq("rs"), NextReq("is"),
                                           op.approved_tx.approval_id, op.nominal_artifact->preview_hash};
        TeachingOperationStateView ssv{};
        EXPECT_NE(env.mgr.StartSimulation(hmi, sreq, op.live, ssv, &det), TeachingOperationStatus::OK);
    }

    // 2. Authority & anti-DoS isolation (non-mutating) followed by reflection SE(3) (det R = -1) invalidation.
    {
        auto op = DriveToApprovedSim(env, rig, teach, hmi);
        TeachingPoseReverificationArtifact rev{};
        TeachingOperationStateView sv{};
        std::string det;

        // Anti-oracle: TEACHING_PROPOSAL_ONLY rejected with AUTHORITY_DENIED even on unknown operation_id.
        EXPECT_EQ(env.mgr.ReverifyApprovedPose(teach, "nonexistent_op_999",
                                               MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(99.0, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL),
                                               op.live, rev, &sv, &det),
                  TeachingOperationStatus::AUTHORITY_DENIED);

        // Secondary Machine HMI B while HMI A still holds mastership: rejected with AUTHORITY_DENIED WITHOUT invalidating op!
        const auto hmi_b = MakeHmiCaller("hmi_sess_02", "hmi_cobot_02");
        auto live_b = op.live;
        live_b.authenticated_client_id = hmi_b.client_id;
        live_b.operator_session_id = hmi_b.session_id;
        EXPECT_EQ(env.mgr.ReverifyApprovedPose(hmi_b, op.operation_id,
                                               MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(50.0, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL),
                                               live_b, rev, &sv, &det),
                  TeachingOperationStatus::AUTHORITY_DENIED);
        ASSERT_EQ(env.mgr.GetOperationState(hmi, op.operation_id, sv), TeachingOperationStatus::OK);
        EXPECT_EQ(sv.execution_state, TeachingOperationState::APPROVED_SIM);

        auto obs = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        obs.t_base_workpiece_observed[0] = -obs.t_base_workpiece_observed[0];
        obs.t_base_workpiece_observed[4] = -obs.t_base_workpiece_observed[4];
        obs.t_base_workpiece_observed[8] = -obs.t_base_workpiece_observed[8];
        op.live.now_monotonic_ns = env.NextNowNs();
        EXPECT_EQ(env.mgr.ReverifyApprovedPose(hmi, op.operation_id, obs, op.live, rev, &sv),
                  TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
        EXPECT_EQ(sv.execution_state, TeachingOperationState::INVALIDATED);
    }

    // 3. Untrusted / stale scan provenance (low confidence, high RMS, unapproved model, stale age) & non-monotonic obs_rev.
    {
        auto op = DriveToApprovedSim(env, rig, teach, hmi);
        TeachingPoseReverificationArtifact rev1{};
        op.live.now_monotonic_ns = env.NextNowNs();
        ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, op.operation_id,
                                               MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.2, 0.0, 0.0, 0.0, 0.0, 0.0), 2ULL),
                                               op.live, rev1),
                  TeachingOperationStatus::OK);
        // Non-monotonic observation_revision (2 -> 2) MUST fail closed, invalidate operation, AND revoke prior pose grant!
        TeachingPoseReverificationArtifact rev_dup{};
        TeachingOperationStateView sv{};
        op.live.now_monotonic_ns = env.NextNowNs();
        EXPECT_EQ(env.mgr.ReverifyApprovedPose(hmi, op.operation_id,
                                               MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.3, 0.0, 0.0, 0.0, 0.0, 0.0), 2ULL),
                                               op.live, rev_dup, &sv),
                  TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
        EXPECT_EQ(sv.execution_state, TeachingOperationState::INVALIDATED);
        // Direct replay with BOTH rev1.execution_artifact AND stale op.nominal_artifact MUST be rejected after revocation!
        std::string det;
        EXPECT_EQ(env.replay.StartVerifiedReplay(op.operation_id, rev1.execution_artifact, op.approved_tx, &det),
                  TeachingOperationStatus::REPLAY_REJECTED);
        EXPECT_EQ(env.replay.StartVerifiedReplay(op.operation_id, op.nominal_artifact, op.approved_tx, &det),
                  TeachingOperationStatus::REPLAY_REJECTED);
    }
    {
        const auto& op = GetGoldenApproved();
        TeachingPoseReverifyInput rin{
            op.operation_id, rig.ctx_fast,
            std::make_shared<const LoweredTeachingProgram>(rig.lowered_fast),
            op.nominal_artifact, op.approved_tx, {}, 0ULL, nullptr, {}};

        TeachingPoseReverificationArtifact out{};
        const std::array<std::array<double, 6>, 12> signed_6axis_oob{{
            {1.02, 0, 0, 0, 0, 0}, {-1.02, 0, 0, 0, 0, 0},
            {0, 1.02, 0, 0, 0, 0}, {0, -1.02, 0, 0, 0, 0},
            {0, 0, 1.02, 0, 0, 0}, {0, 0, -1.02, 0, 0, 0},
            {0, 0, 0, 0.52, 0, 0}, {0, 0, 0, -0.52, 0, 0},
            {0, 0, 0, 0, 0.52, 0}, {0, 0, 0, 0, -0.52, 0},
            {0, 0, 0, 0, 0, 0.52}, {0, 0, 0, 0, 0, -0.52},
        }};
        for (const auto& ax : signed_6axis_oob) {
            auto oob = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(ax[0], ax[1], ax[2], ax[3], ax[4], ax[5]), 1ULL);
            EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                          rin.lowered_program, rin.approved_artifact, rin.approval, oob, 0ULL, nullptr, {}}, out),
                      TeachingPoseReverifyStatus::POSE_OUTSIDE_ENVELOPE);
        }

        auto low_conf = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        low_conf.confidence = 0.72;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, low_conf, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);

        auto high_rms = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        high_rms.rms_residual_mm = 0.85;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, high_rms, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);

        auto bad_model = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        bad_model.approved_perception_model_hashes = {std::string(64u, '1')};
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, bad_model, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);

        // Empty allowlist on CALIBRATED_SCAN MUST fail closed (OBSERVATION_PROVENANCE_INVALID).
        auto empty_allow = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        empty_allow.approved_perception_model_hashes.clear();
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, empty_allow, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);

        // Caller-weakened min_required_confidence (< 0.88) or max_allowed_rms_mm (> 0.60) MUST fail closed.
        auto weak_conf = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        weak_conf.min_required_confidence = 0.70;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, weak_conf, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);
        auto weak_rms = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        weak_rms.max_allowed_rms_mm = 1.20;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, weak_rms, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);

        // SIM_FIXTURE with now_observation_ns == 0 or future/stale timestamp MUST fail closed (OBSERVATION_STALE).
        auto zero_now_sim = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        zero_now_sim.now_observation_ns = 0ULL;
        zero_now_sim.max_observation_age_ns = 0ULL;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, zero_now_sim, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_STALE);

        auto stale_scan = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        stale_scan.now_observation_ns = stale_scan.observed_ts_ns + 5000000000ULL;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, stale_scan, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_STALE);

        // Structural drift: nominal calibration revision mismatch or mutated fixed clamp OBB in observed world.
        auto calib_drift = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        calib_drift.nominal_calibration_revision = 8ULL;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, calib_drift, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT);

        auto j_clamp_moved = rig.base_world_j;
        j_clamp_moved["snapshot"]["obstacles"][2]["center_mm"][1] = -68.0;
        TeachingWorldHandle w_clamp_moved{};
        TeachingWorldValidationPolicy pol{true, true, true, 0.0, {"part_A", "fixture_B", "clamp_C"}};
        ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(j_clamp_moved.dump(), kCapNs, pol, w_clamp_moved), TeachingWorldStatus::OK);
        auto clamp_drift = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        clamp_drift.optional_observed_world = w_clamp_moved;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, clamp_drift, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT);

        // Observed world revision mismatch (43 vs 42) -> STRUCTURAL_OR_CALIBRATION_DRIFT.
        auto j_rev43 = rig.base_world_j;
        j_rev43["revision"] = 43;
        j_rev43["snapshot"]["scene_revision"] = 43;
        TeachingWorldHandle w_rev43{};
        ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(j_rev43.dump(), kCapNs, pol, w_rev43), TeachingWorldStatus::OK);
        auto rev_drift = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        rev_drift.optional_observed_world = w_rev43;
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, rev_drift, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT);

        // All 12/12 mutable value fields of WeldRecipe -> STRUCTURAL_OR_CALIBRATION_DRIFT even when pose is inside envelope.
        auto ok_obs = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        for (int field_idx = 0; field_idx < 12; ++field_idx) {
            TeachingApprovedAssetsInput ai_mut{};
            auto r_mut = MakeValidRecipe("mig_steel");
            switch (field_idx) {
                case 0: r_mut.wire_feed_mm_min += 50.0; break;
                case 1: r_mut.voltage_v += 0.5; break;
                case 2: r_mut.current_a += 2.0; break;
                case 3: r_mut.travel_speed_mm_s -= 10.0; break;
                case 4: r_mut.preflow_ns += 1000000ULL; break;
                case 5: r_mut.ignition_timeout_ns += 1000000ULL; break;
                case 6: r_mut.crater_fill_ns += 1000000ULL; break;
                case 7: r_mut.crater_wire_feed_mm_min += 50.0; break;
                case 8: r_mut.crater_voltage_v += 0.5; break;
                case 9: r_mut.postflow_ns += 1000000ULL; break;
                case 10: r_mut.arc_loss_timeout_ns += 1000000ULL; break;
                default: r_mut.stale_feedback_ns += 1000000ULL; break;
            }
            ai_mut.recipes.push_back(r_mut);
            ai_mut.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}, 220.0});
            ai_mut.poses.push_back({"S1_exit", "wp_b22", {8.0, 0.0, 2.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}, 220.0});
            ai_mut.paths.push_back({"path_S1_v1", "wp_b22", {
                {5.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]},
                {6.5, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]},
                {8.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}
            }});
            TeachingApprovedAssetsHandle assets_mut{};
            ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(ai_mut, assets_mut, &rig.pkg.safety), TeachingCatalogStatus::OK);
            auto cin_mut = rig.MakeCtxIn(rig.world, rig.nominal_wp_tf, rig.q_near_entry);
            cin_mut.assets = assets_mut;
            TeachingPreviewContextHandle ctx_mut{};
            ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin_mut, ctx_mut), TeachingPreviewStatus::OK);
            EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, ctx_mut,
                          rin.lowered_program, rin.approved_artifact, rin.approval, ok_obs, 0ULL, nullptr, {}}, out),
                      TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT) << "field_idx=" << field_idx;
        }

        // Pinned skill-template/1.1 SkillTemplateRecord enforces template model allowlist, autonomy_limits, & envelope.
        SkillTemplateRecord tpl_v11{};
        tpl_v11.status = SkillTemplateStatus::DRAFT_PROPOSAL;
        tpl_v11.saved_revision = 1ULL;
        tpl_v11.manifest.schema_version = kSkillTemplateSchemaV11;
        tpl_v11.manifest.template_id = "tpl_cf08c_v11";
        tpl_v11.manifest.skill_flow_json = rig.lowered_fast.native_skill_flow_json;
        tpl_v11.manifest.skill_flow_canonical_sha256 = rin.approved_artifact->native_skill_flow_sha256;
        tpl_v11.manifest.robot_model_id = rig.pkg.kinematics.name;
        tpl_v11.manifest.tcp_id = rig.tool.tcp_id;
        tpl_v11.manifest.tcp_revision = 3ULL;
        tpl_v11.manifest.workpiece_frame_id = "wp_b22";
        tpl_v11.manifest.workpiece_frame_revision = 5ULL;
        tpl_v11.manifest.sensor_calibration_id = "calib_b22_v1";
        tpl_v11.manifest.sensor_calib_revision = 7ULL;
        tpl_v11.manifest.workspace_zones_revision = 2ULL;
        tpl_v11.manifest.payload_id = "payload_torch_v1";
        tpl_v11.manifest.payload_revision = 4ULL;
        tpl_v11.manifest.approved_perception_model_hashes = {std::string(64u, 'a')};
        tpl_v11.manifest.allowed_pose_envelope = {0.40, 1.0, 1.0, 0.5, 0.5, 0.5};
        tpl_v11.manifest.autonomy_limits.min_confidence = 0.95;
        tpl_v11.manifest.autonomy_limits.max_icp_rms_mm = 0.25;
        tpl_v11.manifest.autonomy_limits.max_scene_age_ms = 200u;
        tpl_v11.manifest.teaching_pins = rin.approved_artifact->pins;

        auto scan_unpinned_model = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, scan_unpinned_model, 0ULL, nullptr, {}, &tpl_v11}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);

        auto scan_pinned_model = scan_unpinned_model;
        scan_pinned_model.perception_model_sha256 = std::string(64u, 'a');
        scan_pinned_model.approved_perception_model_hashes = {std::string(64u, 'a')};
        scan_pinned_model.confidence = 0.92;  // >= 0.88 default, but < 0.95 template limit!
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, scan_pinned_model, 0ULL, nullptr, {}, &tpl_v11}, out),
                  TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID);

        auto scan_env_tight = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.65, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);  // <= 1.0 ctx, > 0.40 tpl!
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, rin.approved_artifact, rin.approval, scan_env_tight, 0ULL, nullptr, {}, &tpl_v11}, out),
                  TeachingPoseReverifyStatus::POSE_OUTSIDE_ENVELOPE);

        // Manager-level retention of BeginApproval/CommitApproval template_record into ReverifyApprovedPose:
        {
            std::string canon_sf, sf_sha, det_tpl;
            ASSERT_EQ(ComputeTeachingNativeSkillFlowHash(rig.lowered_fast.native_skill_flow_json, canon_sf, sf_sha, &det_tpl),
                      TeachingHashStatus::OK) << det_tpl;
            auto tpl_mgr = tpl_v11;
            tpl_mgr.manifest.template_id = "tpl_cf08c";
            tpl_mgr.manifest.skill_flow_json = canon_sf;
            tpl_mgr.manifest.skill_flow_canonical_sha256 = sf_sha;

            TeachingOperationCreateRequest creq{NextReq("rc"), NextReq("ic"), GoldenFlowB22Json(), {}, rig.world, rig.catalog, env.NextNowNs()};
            TeachingOperationStateView v_tpl{};
            ASSERT_EQ(env.mgr.CreateOperation(teach, creq, v_tpl, &det_tpl), TeachingOperationStatus::OK) << det_tpl;
            ASSERT_EQ(env.mgr.ValidateOperation(teach, {v_tpl.operation_id, NextReq("rv"), NextReq("iv"), "teach_sim_program", "TEACH_SIM", rig.ctx_fast},
                                                v_tpl, &det_tpl),
                      TeachingOperationStatus::OK) << det_tpl;
            TeachingOperationPreviewRequest preq_tpl{};
            preq_tpl.operation_id = v_tpl.operation_id;
            preq_tpl.request_id = NextReq("rp");
            preq_tpl.idempotency_key = NextReq("ip");
            preq_tpl.context = rig.ctx_fast;
            TeachingOperationPreviewAccepted pacc{};
            ASSERT_EQ(env.mgr.PreviewOperation(teach, preq_tpl, pacc, &det_tpl),
                      TeachingOperationStatus::ACCEPTED) << det_tpl;
            ASSERT_TRUE(WaitForOpState(env.mgr, teach, v_tpl.operation_id, TeachingOperationState::PREVIEW_READY, v_tpl));
            TeachingPreviewArtifactHandle art_tpl{};
            ASSERT_EQ(env.mgr.GetPreviewArtifact(hmi, v_tpl.operation_id, art_tpl, &det_tpl), TeachingOperationStatus::OK);
            tpl_mgr.manifest.teaching_pins = art_tpl->pins;
            auto live_tpl = MakeLive(hmi, *art_tpl, env.NextNowNs());
            TeachingApprovalBeginResult bres_tpl{};
            TeachingOperationBeginApprovalRequest breq_tpl{v_tpl.operation_id, NextReq("rb"), NextReq("ib"), "tpl_cf08c",
                                                           art_tpl->preview_hash, v_tpl.draft_revision, kDefaultTeachingApprovalTtlNs,
                                                           false, false, &tpl_mgr};
            ASSERT_EQ(env.mgr.BeginApproval(hmi, breq_tpl, live_tpl, bres_tpl, &v_tpl, &det_tpl), TeachingOperationStatus::OK) << det_tpl;
            live_tpl.now_monotonic_ns = env.NextNowNs();
            TeachingApprovalTransaction tx_tpl{};
            TeachingOperationCommitApprovalRequest cmreq_tpl{v_tpl.operation_id, NextReq("rcm"), NextReq("icm"),
                                                             bres_tpl.transaction.approval_id, art_tpl->preview_hash,
                                                             bres_tpl.one_time_challenge, v_tpl.draft_revision, false, false, nullptr};
            ASSERT_EQ(env.mgr.CommitApproval(hmi, cmreq_tpl, live_tpl, tx_tpl, &v_tpl, &det_tpl), TeachingOperationStatus::OK) << det_tpl;
            live_tpl.now_monotonic_ns = env.NextNowNs();
            TeachingPoseReverificationArtifact rev_tpl{};
            // Even though CommitApproval passed template_record = nullptr, OpEntry retained tpl_mgr from BeginApproval
            // and rejects scan_unpinned_model (model hash != 'aaa...a') with WORLD_OR_CATALOG_DRIFT!
            EXPECT_EQ(env.mgr.ReverifyApprovedPose(hmi, v_tpl.operation_id, scan_unpinned_model, live_tpl, rev_tpl, &v_tpl, &det_tpl),
                      TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT);
            EXPECT_EQ(v_tpl.execution_state, TeachingOperationState::INVALIDATED);
        }

        // Tampered approved_artifact seal -> INVALID_ARGUMENT even when pose is inside envelope.
        auto bad_nom_art = std::make_shared<TeachingPreviewArtifact>(*rin.approved_artifact);
        bad_nom_art->hmi_diagnostic_json.push_back(' ');
        EXPECT_EQ(ReverifyTeachingApprovedPose(TeachingPoseReverifyInput{rin.operation_id, rin.approved_context,
                      rin.lowered_program, bad_nom_art, rin.approval, ok_obs, 0ULL, nullptr, {}}, out),
                  TeachingPoseReverifyStatus::INVALID_ARGUMENT);
    }

    // 5. Real 6-stage shifted preflight collision catch INSIDE approved 64-corner envelope:
    // Narrow fixed clamp post in -X (away from robot base) at (-475.5, 0.0, 1810.521966) clears nominal (0,0,0) and all
    // 64 corners (every corner has |dy| = 36 mm >> 28 mm clearance shell), but collides at interior shift (dx = -10.0 mm, dy = 0)!
    {
        auto j_interior = rig.base_world_j;
        j_interior["snapshot"]["obstacles"][2]["center_mm"] = {-475.5, 0.0, 1810.521966};
        j_interior["snapshot"]["obstacles"][2]["half_extents_mm"] = {2.0, 2.0, 8.0};
        TeachingWorldHandle w_interior{};
        TeachingWorldValidationPolicy pol{true, true, true, 0.0, {"part_A", "fixture_B", "clamp_C"}};
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(j_interior.dump(), kCapNs, pol, w_interior, &det), TeachingWorldStatus::OK) << det;
        auto cin = rig.MakeCtxIn(w_interior, rig.nominal_wp_tf, rig.q_near_entry);
        cin.envelope = {11.0, 36.0, 1.0, 0.2, 0.2, 0.2};
        TeachingPreviewContextHandle ctx_interior{};
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, ctx_interior, &det), TeachingPreviewStatus::OK) << det;

        auto op_int = DriveToApprovedSim(env, rig, teach, hmi, ctx_interior, w_interior);
        ASSERT_EQ(op_int.view.execution_state, TeachingOperationState::APPROVED_SIM);

        auto obs_hit = MakeSimPoseObs(*ctx_interior, MakeSe3Deg(-10.0, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
        op_int.live.now_monotonic_ns = env.NextNowNs();
        TeachingPoseReverificationArtifact rev_hit{};
        TeachingOperationStateView sv_hit{};
        EXPECT_EQ(env.mgr.ReverifyApprovedPose(hmi, op_int.operation_id, obs_hit, op_int.live, rev_hit, &sv_hit, &det),
                  TeachingOperationStatus::REPLAY_REJECTED) << det;
        EXPECT_EQ(sv_hit.execution_state, TeachingOperationState::INVALIDATED);
    }
}

TEST(TeachingTraceReplayUnit, AsyncClockCancelSafetyInterlockAndRestartReconcile) {
    const auto& rig = GetRig();

    // 1. ASYNC_SIM_CLOCK automatic replay completion.
    {
        FullStackEnv env("async_complete", TeachingReplayClockMode::ASYNC_SIM_CLOCK);
        const auto teach = MakeTeachingCaller();
        const auto hmi = MakeHmiCaller();
        auto op = DriveToApprovedSim(env, rig, teach, hmi);
        op.live.now_monotonic_ns = env.NextNowNs();
        TeachingOperationStartRequest sreq{op.operation_id, NextReq("rs"), NextReq("is"),
                                           op.approved_tx.approval_id, op.nominal_artifact->preview_hash};
        TeachingOperationStateView sv{};
        ASSERT_EQ(env.mgr.StartSimulation(hmi, sreq, op.live, sv), TeachingOperationStatus::OK);

        TeachingReplaySnapshot term_snap{};
        ASSERT_EQ(env.replay.WaitForReplayTerminal(op.operation_id, 5000u, term_snap), TeachingOperationStatus::OK);
        EXPECT_EQ(term_snap.state, TeachingReplaySessionState::COMPLETED);
        EXPECT_EQ(term_snap.samples_emitted, op.nominal_artifact->sample_count);
        EXPECT_TRUE(WaitForOpState(env.mgr, hmi, op.operation_id, TeachingOperationState::COMPLETED, sv));
    }

    // 2. Cooperative CancelOperation during REPLAYING stops replay immediately and blocks stale chunk reads.
    {
        FullStackEnv env("cancel_replay", TeachingReplayClockMode::MANUAL_STEP);
        const auto teach = MakeTeachingCaller();
        const auto hmi = MakeHmiCaller();
        auto op = DriveToApprovedSim(env, rig, teach, hmi);
        op.live.now_monotonic_ns = env.NextNowNs();
        TeachingOperationStartRequest sreq{op.operation_id, NextReq("rs"), NextReq("is"),
                                           op.approved_tx.approval_id, op.nominal_artifact->preview_hash};
        TeachingOperationStateView sv{};
        ASSERT_EQ(env.mgr.StartSimulation(hmi, sreq, op.live, sv), TeachingOperationStatus::OK);
        ASSERT_EQ(env.replay.StepReplay(op.operation_id, 3u), TeachingOperationStatus::OK);

        TeachingOperationCancelRequest creq{op.operation_id, NextReq("rc"), NextReq("ic"), "OPERATOR_STOP", env.NextNowNs()};
        TeachingOperationCancelResult cres{};
        ASSERT_EQ(env.mgr.CancelOperation(hmi, creq, cres), TeachingOperationStatus::OK);
        EXPECT_TRUE(cres.cancel_acknowledged);
        EXPECT_TRUE(cres.terminal);
        EXPECT_EQ(cres.execution_state, TeachingOperationState::CANCELLED);
        EXPECT_FALSE(env.replay.IsReplayActive());

        // 0 further samples emitted and chunk reads blocked after stop!
        TeachingReplaySnapshot after_stop{};
        EXPECT_EQ(env.replay.StepReplay(op.operation_id, 1u, &after_stop), TeachingOperationStatus::INVALID_OPERATION_STATE);
        EXPECT_EQ(after_stop.state, TeachingReplaySessionState::STOPPED);
        EXPECT_EQ(after_stop.samples_emitted, 3u);
        EXPECT_FALSE(after_stop.sim_arc_visual_active);
        TeachingTraceChunk chunk{};
        EXPECT_EQ(env.replay.ReadVerifiedReplayChunk(op.operation_id, 0u, 8u, 8192u, chunk),
                  TeachingTraceChunkStatus::ARTIFACT_NOT_PASS);
    }

    // 3. E-stop OnSafetyInterlock during REPLAYING + APPROVED_SIM (with pose grant) -> INVALIDATED, 0 auto-resume, grants revoked.
    {
        FullStackEnv env("estop_replay", TeachingReplayClockMode::MANUAL_STEP);
        const auto teach = MakeTeachingCaller();
        const auto hmi = MakeHmiCaller();
        auto op_run = DriveToApprovedSim(env, rig, teach, hmi);
        auto op_rev = DriveToApprovedSim(env, rig, teach, hmi);

        TeachingPoseReverificationArtifact rev{};
        op_rev.live.now_monotonic_ns = env.NextNowNs();
        ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, op_rev.operation_id,
                                               MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.3, -0.2, 0.1, 0.0, 0.0, 0.1), 1ULL),
                                               op_rev.live, rev),
                  TeachingOperationStatus::OK);

        op_run.live.now_monotonic_ns = env.NextNowNs();
        TeachingOperationStateView sv{};
        ASSERT_EQ(env.mgr.StartSimulation(hmi, {op_run.operation_id, NextReq("rs"), NextReq("is"),
                                                op_run.approved_tx.approval_id, op_run.nominal_artifact->preview_hash},
                                          op_run.live, sv),
                  TeachingOperationStatus::OK);
        ASSERT_EQ(env.replay.StepReplay(op_run.operation_id, 5u), TeachingOperationStatus::OK);

        EXPECT_EQ(env.mgr.OnSafetyInterlock(TeachingInvalidationReason::ESTOP_ASSERTED, env.NextNowNs(), "ESTOP"), 2u);
        EXPECT_FALSE(env.replay.IsReplayActive());
        ASSERT_EQ(env.mgr.GetOperationState(hmi, op_run.operation_id, sv), TeachingOperationStatus::OK);
        EXPECT_EQ(sv.execution_state, TeachingOperationState::INVALIDATED);
        EXPECT_FALSE(sv.auto_replay_authorized);
        // Pose grant on op_rev was revoked by OnSafetyInterlock: BOTH rev.execution_artifact AND stale op_rev.nominal_artifact fail!
        EXPECT_EQ(env.replay.StartVerifiedReplay(op_rev.operation_id, rev.execution_artifact, op_rev.approved_tx, nullptr),
                  TeachingOperationStatus::REPLAY_REJECTED);
        EXPECT_EQ(env.replay.StartVerifiedReplay(op_rev.operation_id, op_rev.nominal_artifact, op_rev.approved_tx, nullptr),
                  TeachingOperationStatus::REPLAY_REJECTED);
    }

    // 4. Daemon restart ReconcileWithJournal & StartSimulation invalidation & unrecovered IdempotencyStore fail-closed.
    {
        FullStackEnv env("restart_reconcile", TeachingReplayClockMode::MANUAL_STEP, 10ULL, true);
        const auto teach = MakeTeachingCaller();
        const auto hmi = MakeHmiCaller();
        auto op = DriveToApprovedSim(env, rig, teach, hmi);
        TeachingPoseReverificationArtifact rev{};
        op.live.now_monotonic_ns = env.NextNowNs();
        ASSERT_EQ(env.mgr.ReverifyApprovedPose(hmi, op.operation_id,
                                               MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.2, 0.2, 0.0, 0.0, 0.0, 0.0), 1ULL),
                                               op.live, rev),
                  TeachingOperationStatus::OK);

        // StartSimulation invalidation when live.estop_active == true MUST revoke pose grant AND tombstone H_nom!
        auto estop_live = op.live;
        estop_live.now_monotonic_ns = env.NextNowNs();
        estop_live.estop_active = true;
        TeachingOperationStateView esv{};
        EXPECT_EQ(env.mgr.StartSimulation(hmi, {op.operation_id, NextReq("rs"), NextReq("is"),
                                                op.approved_tx.approval_id, rev.reverified_preview_hash},
                                          estop_live, esv),
                  TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_EQ(esv.execution_state, TeachingOperationState::INVALIDATED);
        EXPECT_EQ(env.replay.StartVerifiedReplay(op.operation_id, rev.execution_artifact, op.approved_tx, nullptr),
                  TeachingOperationStatus::REPLAY_REJECTED);
        EXPECT_EQ(env.replay.StartVerifiedReplay(op.operation_id, op.nominal_artifact, op.approved_tx, nullptr),
                  TeachingOperationStatus::REPLAY_REJECTED);

        ASSERT_EQ(env.mgr.ReconcileWithJournal(11ULL), TeachingOperationStatus::OK);
        TeachingOperationStateView sv{};
        ASSERT_EQ(env.mgr.GetOperationState(hmi, op.operation_id, sv), TeachingOperationStatus::OK);
        EXPECT_EQ(sv.execution_state, TeachingOperationState::INVALIDATED);
        EXPECT_FALSE(sv.auto_replay_authorized);

        // Unrecovered TeachingIdempotencyStore (IsRecoveryRequired() == true) MUST block ReverifyApprovedPose fail-closed!
        TeachingIdempotencyStore unrecovered_idem(MakeScratchDir("unrec_idem") / "idem_dir");
        ASSERT_TRUE(unrecovered_idem.IsRecoveryRequired());
        TeachingApprovalTransactionManager am(nullptr);
        TeachingOperationManager locked_mgr(&env.worker, &am, nullptr, &env.replay, &unrecovered_idem);
        TeachingPoseReverificationArtifact lrev{};
        EXPECT_EQ(locked_mgr.ReverifyApprovedPose(hmi, op.operation_id,
                                                  MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL),
                                                  op.live, lrev),
                  TeachingOperationStatus::RECOVERY_REQUIRED);
    }

    // 4b. Capacity-64 active unstarted pose-grant protection: 65th active grant returns CAPACITY_EXCEEDED without evicting op_cap_0;
    // completing op_cap_0 frees an inactive slot while preserving op_cap_0's H_nom tombstone!
    {
        const auto& base_op = GetGoldenApproved();
        const auto lowered_ptr = std::make_shared<const LoweredTeachingProgram>(rig.lowered_fast);
        BurstPreflightResult synth_agg{};
        synth_agg.status = BurstPreflightStatus::OK;
        synth_agg.failed_stage = BurstPreflightStage::NONE;
        synth_agg.diagnostic_code = "OK";
        synth_agg.max_tcp_speed_mm_s = base_op.nominal_artifact->envelope.max_tcp_speed_mm_s;
        synth_agg.is_t1_compatible = true;
        for (std::size_t si = 0u; si < base_op.nominal_artifact->sample_count; ++si) {
            synth_agg.samples.push_back(*PreviewArtifactSampleAt(*base_op.nominal_artifact, si));
        }
        synth_agg.evidence.has_collision_report = synth_agg.evidence.has_clearance = synth_agg.evidence.clearance_complete =
            synth_agg.evidence.zones_configured = synth_agg.evidence.has_zone_report = synth_agg.evidence.has_shield_run =
            synth_agg.evidence.singularity_check_enabled = synth_agg.evidence.has_observed_tcp_speed = true;
        synth_agg.evidence.min_clearance_mm = base_op.nominal_artifact->envelope.min_clearance_mm;
        synth_agg.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, synth_agg.evidence.min_clearance_mm};
        synth_agg.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        synth_agg.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
        synth_agg.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
        synth_agg.evidence.total_samples_checked = static_cast<uint64_t>(synth_agg.samples.size());
        std::vector<TeachingSimulationTimelineMarker> synth_markers;
        for (std::size_t mi = 0u; mi < base_op.nominal_artifact->marker_count; ++mi) {
            synth_markers.push_back(*PreviewArtifactMarkerAt(*base_op.nominal_artifact, mi));
        }
        TeachingEnvelopeReport synth_env{{TemplateGateStatus::OK, true, true, 64u, -1, BurstPreflightStage::NONE, "OK", ""},
                                         {}, true, true, synth_agg.evidence.min_clearance_mm, synth_agg.max_tcp_speed_mm_s,
                                         base_op.nominal_artifact->envelope.nominal_bursts, synth_agg.samples.size(),
                                         rig.lowered_fast.resolved_recipe_ids};

        TeachingSimTraceReplay cap_replay(nullptr);
        std::vector<TeachingPreviewArtifactHandle> cap_nom(65u);
        std::vector<TeachingApprovalTransaction> cap_tx(65u);
        std::vector<TeachingPoseReverificationArtifact> cap_rev(65u);
        const auto obs_shift = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.25, -0.20, 0.10, 0.0, 0.0, 0.05), 1ULL);
        for (std::size_t i = 0u; i < 65u; ++i) {
            const std::string cid = "op_cap_" + std::to_string(i);
            cap_nom[i] = detail::BuildPassPreviewArtifact(cid, *rig.ctx_fast, rig.lowered_fast, synth_agg, synth_env,
                                                          synth_markers, nullptr, {}, base_op.nominal_artifact->pins, nullptr);
            ASSERT_NE(cap_nom[i], nullptr);
            cap_tx[i] = base_op.approved_tx;
            cap_tx[i].operation_id = cid;
            cap_tx[i].approval_id = "appr_cap_" + std::to_string(i);
            cap_tx[i].preview_hash = cap_nom[i]->preview_hash;
            cap_tx[i].trajectory_digest_sha256 = cap_nom[i]->trajectory_digest_sha256;
            ASSERT_EQ(ReverifyTeachingApprovedPose({cid, rig.ctx_fast, lowered_ptr, cap_nom[i], cap_tx[i], obs_shift, 0ULL, nullptr, {}},
                                                   cap_rev[i]),
                      TeachingPoseReverifyStatus::OK);
            if (i < 64u) {
                ASSERT_EQ(cap_replay.AuthorizePoseReverifiedReplay(cid, &cap_rev[i], &cap_tx[i]), TeachingOperationStatus::OK);
            }
        }
        // All 64 slots hold active unstarted grants -> 65th MUST fail with CAPACITY_EXCEEDED without evicting op_cap_0!
        EXPECT_EQ(cap_replay.AuthorizePoseReverifiedReplay("op_cap_64", &cap_rev[64], &cap_tx[64]),
                  TeachingOperationStatus::CAPACITY_EXCEEDED);
        EXPECT_EQ(cap_replay.StartVerifiedReplay("op_cap_0", cap_nom[0], cap_tx[0], nullptr),
                  TeachingOperationStatus::REPLAY_REJECTED);
        ASSERT_EQ(cap_replay.StartVerifiedReplay("op_cap_0", cap_rev[0].execution_artifact, cap_tx[0], nullptr),
                  TeachingOperationStatus::OK);
        ASSERT_EQ(cap_replay.StepReplay("op_cap_0", cap_rev[0].sample_count), TeachingOperationStatus::OK);

        // Now op_cap_0 is COMPLETED (inactive), so op_cap_64 can evict op_cap_0's grant while preserving op_cap_0's tombstone!
        EXPECT_EQ(cap_replay.AuthorizePoseReverifiedReplay("op_cap_64", &cap_rev[64], &cap_tx[64]), TeachingOperationStatus::OK);
        EXPECT_EQ(cap_replay.StartVerifiedReplay("op_cap_0", cap_nom[0], cap_tx[0], nullptr),
                  TeachingOperationStatus::REPLAY_REJECTED);
    }

    // 5. Multi-threaded ASYNC_SIM_CLOCK vs CancelOperation race: 0 deadlock, 0 COMPLETED after cancel_acknowledged.
    {
        FullStackEnv env("cancel_race", TeachingReplayClockMode::ASYNC_SIM_CLOCK, 10ULL);
        const auto teach = MakeTeachingCaller();
        const auto hmi = MakeHmiCaller();
        for (int round = 0; round < 2; ++round) {
            auto op = DriveToApprovedSim(env, rig, teach, hmi);
            op.live.now_monotonic_ns = env.NextNowNs();
            TeachingOperationStateView sv{};
            ASSERT_EQ(env.mgr.StartSimulation(hmi, {op.operation_id, NextReq("rs"), NextReq("is"),
                                                    op.approved_tx.approval_id, op.nominal_artifact->preview_hash},
                                              op.live, sv),
                      TeachingOperationStatus::OK);
            TeachingOperationCancelResult cres{};
            std::thread cancel_thr([&]() {
                if (round % 2 != 0) { std::this_thread::sleep_for(std::chrono::microseconds(250)); }
                (void)env.mgr.CancelOperation(hmi, {op.operation_id, NextReq("rc"), NextReq("ic"),
                                                    "RACE_CANCEL", env.NextNowNs()}, cres);
            });
            cancel_thr.join();
            TeachingReplaySnapshot rsnap{};
            (void)env.replay.WaitForReplayTerminal(op.operation_id, 5000u, rsnap);
            TeachingOperationStateView fsv{};
            ASSERT_EQ(env.mgr.GetOperationState(hmi, op.operation_id, fsv), TeachingOperationStatus::OK);
            if (cres.cancel_acknowledged) {
                EXPECT_EQ(fsv.execution_state, TeachingOperationState::CANCELLED);
            } else {
                EXPECT_TRUE(fsv.execution_state == TeachingOperationState::COMPLETED ||
                            fsv.execution_state == TeachingOperationState::CANCELLED);
            }
        }
        // Plus 32 high-contention direct ASYNC_SIM_CLOCK Start/Stop/Chunk race rounds reusing verified artifact (<0.5s).
        const auto& race_op = GetGoldenApproved();
        TeachingSimTraceReplay fast_async(nullptr, TeachingTraceReplayConfig{TeachingReplayClockMode::ASYNC_SIM_CLOCK, 4u, 200u});
        for (int r = 0; r < 32; ++r) {
            ASSERT_EQ(fast_async.StartVerifiedReplay(race_op.operation_id, race_op.nominal_artifact, race_op.approved_tx, nullptr),
                      TeachingOperationStatus::OK);
            std::thread stopper([&]() {
                if (r % 3 != 0) { std::this_thread::sleep_for(std::chrono::microseconds(80 * (r % 5))); }
                (void)fast_async.RequestStopReplay(race_op.operation_id, nullptr);
            });
            TeachingTraceChunk chk{};
            (void)fast_async.ReadVerifiedReplayChunk(race_op.operation_id, 0u, 8u, 8192u, chk);
            stopper.join();
            TeachingReplaySnapshot rsnap{};
            ASSERT_EQ(fast_async.WaitForReplayTerminal(race_op.operation_id, 5000u, rsnap), TeachingOperationStatus::OK);
            EXPECT_TRUE(rsnap.state == TeachingReplaySessionState::STOPPED || rsnap.state == TeachingReplaySessionState::COMPLETED);
            EXPECT_FALSE(rsnap.sim_arc_visual_active);
            EXPECT_EQ(rsnap.hardware_motion_commands_sent, 0ULL);
            EXPECT_EQ(rsnap.welding_commands_sent, 0ULL);
        }
    }
}

// ============================================================================
// GROUP 2: PROPERTY TESTS (>= 512 randomized trials)
// ============================================================================

TEST(TeachingTraceReplayProperty, EnvelopeOracleEquivalenceStaleBlockAndStepChunkInvariance) {
    const auto& rig = GetRig();
    const auto& base_op = GetGoldenApproved();
    const auto lowered_ptr = std::make_shared<const LoweredTeachingProgram>(rig.lowered_fast);

    std::mt19937_64 rng(0xCF08C20261218ULL);
    std::uniform_real_distribution<double> u_unit(-1.35, 1.35);
    std::uniform_int_distribution<std::size_t> u_step(1u, 31u);

    std::size_t inside_full_pass_count = 0u, inside_monotonic_reject_count = 0u, outside_reject_count = 0u;
    constexpr std::size_t kTrials = 520u;

    for (std::size_t t = 0u; t < kTrials; ++t) {
        const bool force_inside = (t % 5u == 0u);
        const double scale = force_inside ? 0.68 : 1.0;
        const double dx = u_unit(rng) * rig.ctx_fast->envelope.dx_max_mm * scale;
        const double dy = u_unit(rng) * rig.ctx_fast->envelope.dy_max_mm * scale;
        const double dz = u_unit(rng) * rig.ctx_fast->envelope.dz_max_mm * scale;
        const double droll = u_unit(rng) * rig.ctx_fast->envelope.droll_max_deg * scale;
        const double dpitch = u_unit(rng) * rig.ctx_fast->envelope.dpitch_max_deg * scale;
        const double dyaw = u_unit(rng) * rig.ctx_fast->envelope.dyaw_max_deg * scale;

        const bool oracle_in_env =
            (std::fabs(dx) <= rig.ctx_fast->envelope.dx_max_mm) &&
            (std::fabs(dy) <= rig.ctx_fast->envelope.dy_max_mm) &&
            (std::fabs(dz) <= rig.ctx_fast->envelope.dz_max_mm) &&
            (std::fabs(droll) <= rig.ctx_fast->envelope.droll_max_deg) &&
            (std::fabs(dpitch) <= rig.ctx_fast->envelope.dpitch_max_deg) &&
            (std::fabs(dyaw) <= rig.ctx_fast->envelope.dyaw_max_deg);

        // Keep strict envelope boundary buffer away from 1e-7 numerical tie zone.
        if (!oracle_in_env &&
            std::fabs(dx) <= rig.ctx_fast->envelope.dx_max_mm + 1.0e-5 &&
            std::fabs(dy) <= rig.ctx_fast->envelope.dy_max_mm + 1.0e-5 &&
            std::fabs(dz) <= rig.ctx_fast->envelope.dz_max_mm + 1.0e-5 &&
            std::fabs(droll) <= rig.ctx_fast->envelope.droll_max_deg + 1.0e-5 &&
            std::fabs(dpitch) <= rig.ctx_fast->envelope.dpitch_max_deg + 1.0e-5 &&
            std::fabs(dyaw) <= rig.ctx_fast->envelope.dyaw_max_deg + 1.0e-5) {
            continue;
        }

        const auto delta = MakeSe3Deg(dx, dy, dz, droll, dpitch, dyaw);
        auto obs = (t % 2u == 0u) ? MakeSimPoseObs(*rig.ctx_fast, delta, t + 1ULL)
                                  : MakeCalibratedScanObs(*rig.ctx_fast, delta, t + 1ULL);
        TeachingPoseReverifyInput rin{base_op.operation_id, rig.ctx_fast, lowered_ptr,
                                      base_op.nominal_artifact, base_op.approved_tx, obs, t, nullptr, {}};

        if (!oracle_in_env) {
            TeachingPoseReverificationArtifact out{};
            EXPECT_EQ(ReverifyTeachingApprovedPose(rin, out), TeachingPoseReverifyStatus::POSE_OUTSIDE_ENVELOPE);
            ++outside_reject_count;
        } else if (inside_full_pass_count < 36u) {
            // Execute full 6-stage shifted preflight + replay chunking equivalence on 36 randomized interior poses,
            // and fast envelope acceptance check on remaining interior trials to keep total test runtime fast (<5s).
            TeachingPoseReverificationArtifact out{};
            std::string det;
            ASSERT_EQ(ReverifyTeachingApprovedPose(rin, out, &det), TeachingPoseReverifyStatus::OK) << det;
            ASSERT_TRUE(VerifyTeachingPoseReverificationArtifact(out, base_op.approved_tx));

            TeachingSimTraceReplay sim_replay(nullptr);
            ASSERT_EQ(sim_replay.AuthorizePoseReverifiedReplay(base_op.operation_id, &out, &base_op.approved_tx),
                      TeachingOperationStatus::OK);
            // Stale nominal artifact MUST be rejected!
            EXPECT_EQ(sim_replay.StartVerifiedReplay(base_op.operation_id, base_op.nominal_artifact, base_op.approved_tx, nullptr),
                      TeachingOperationStatus::REPLAY_REJECTED);
            ASSERT_EQ(sim_replay.StartVerifiedReplay(base_op.operation_id, out.execution_artifact, base_op.approved_tx, nullptr),
                      TeachingOperationStatus::OK);

            TeachingReplaySnapshot snap{};
            while (true) {
                ASSERT_EQ(sim_replay.StepReplay(base_op.operation_id, u_step(rng), &snap), TeachingOperationStatus::OK);
                EXPECT_EQ(snap.hardware_motion_commands_sent, 0ULL);
                EXPECT_EQ(snap.welding_commands_sent, 0ULL);
                if (snap.state == TeachingReplaySessionState::COMPLETED) { break; }
            }
            EXPECT_EQ(snap.samples_emitted, out.sample_count);
            EXPECT_EQ(snap.emitted_marker_count, out.marker_count);
            EXPECT_FALSE(snap.sim_arc_visual_active);
            ++inside_full_pass_count;
        } else {
            // Fast provenance/monotonicity negative property check on remaining interior poses.
            rin.previous_observation_revision = obs.observation_revision;
            TeachingPoseReverificationArtifact out{};
            EXPECT_EQ(ReverifyTeachingApprovedPose(rin, out), TeachingPoseReverifyStatus::INVALID_ARGUMENT);
            ++inside_monotonic_reject_count;
        }
    }
    EXPECT_EQ(inside_full_pass_count, 36u);
    EXPECT_GE(inside_monotonic_reject_count, 64u);
    EXPECT_GE(outside_reject_count, 250u);
}

// ============================================================================
// GROUP 3: FUZZ TESTS (>= 12,000 adversarial mutations)
// ============================================================================

TEST(TeachingTraceReplayFuzz, AdversarialSe3ProvenanceTamperedGrantsAndReplayApiSequences) {
    const auto& rig = GetRig();
    const auto& base_op = GetGoldenApproved();
    const auto lowered_ptr = std::make_shared<const LoweredTeachingProgram>(rig.lowered_fast);

    TeachingPoseReverificationArtifact valid_rev{};
    {
        TeachingPoseReverifyInput ok_in{base_op.operation_id, rig.ctx_fast, lowered_ptr, base_op.nominal_artifact,
                                        base_op.approved_tx,
                                        MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.25, -0.25, 0.15, 0.1, -0.1, 0.1), 1ULL),
                                        0ULL, nullptr, {}};
        ASSERT_EQ(ReverifyTeachingApprovedPose(ok_in, valid_rev), TeachingPoseReverifyStatus::OK);
    }

    std::mt19937_64 rng(0xF022CF08C9911ULL);
    constexpr std::size_t kFuzzIters = 12500u;
    TeachingSimTraceReplay fuzz_replay(nullptr);

    for (std::size_t i = 0u; i < kFuzzIters; ++i) {
        const uint64_t mode = rng() % 10ULL;
        std::string det;

        if (mode < 5ULL) {
            auto obs = MakeCalibratedScanObs(*rig.ctx_fast, MakeSe3Deg(0.2, 0.1, -0.1, 0.05, 0.05, 0.05), 1ULL);
            switch (mode) {
                case 0ULL: {
                    const std::size_t cell = static_cast<std::size_t>(rng() % 16ULL);
                    const uint64_t kind = rng() % 4ULL;
                    obs.t_base_workpiece_observed[cell] =
                        (kind == 0ULL) ? std::numeric_limits<double>::quiet_NaN()
                        : (kind == 1ULL) ? std::numeric_limits<double>::infinity()
                        : (kind == 2ULL) ? -1.0e9
                                         : (obs.t_base_workpiece_observed[cell] + 2.5);
                    break;
                }
                case 1ULL:
                    obs.t_base_workpiece_observed[12 + static_cast<std::size_t>(rng() % 4ULL)] += 0.25;
                    break;
                case 2ULL:
                    obs.confidence = (rng() % 2ULL == 0ULL) ? std::numeric_limits<double>::quiet_NaN() : 0.12;
                    obs.rms_residual_mm = (rng() % 2ULL == 0ULL) ? -1.0 : 4.9;
                    break;
                case 3ULL:
                    obs.provenance_source = (rng() % 2ULL == 0ULL) ? "UNTRUSTED_RGB" : "SIM_FIXTURE";
                    obs.clock_domain = (rng() % 2ULL == 0ULL) ? "WALL_CLOCK" : "MONOTONIC";
                    obs.source_id = (rng() % 2ULL == 0ULL) ? "bad/../id" : "";
                    break;
                default:
                    obs.observed_ts_ns = (rng() % 2ULL == 0ULL) ? 0ULL : (obs.now_observation_ns + 9999ULL);
                    obs.perception_model_sha256 = "not_a_sha256";
                    break;
            }
            TeachingPoseReverifyInput fin{base_op.operation_id, rig.ctx_fast, lowered_ptr, base_op.nominal_artifact,
                                          base_op.approved_tx, obs, 0ULL, nullptr, {}};
            TeachingPoseReverificationArtifact fout{};
            const auto st = ReverifyTeachingApprovedPose(fin, fout, &det);
            EXPECT_NE(st, TeachingPoseReverifyStatus::OK);
        } else if (mode < 8ULL) {
            TeachingPoseReverificationArtifact tampered = valid_rev;
            if (mode == 5ULL && !tampered.grant_integrity_sha256.empty()) {
                const std::size_t pos = static_cast<std::size_t>(rng() % tampered.grant_integrity_sha256.size());
                tampered.grant_integrity_sha256[pos] = (tampered.grant_integrity_sha256[pos] == '0') ? '1' : '0';
            } else if (mode == 6ULL) {
                tampered.reverified_preview_hash = base_op.nominal_artifact->preview_hash;
            } else {
                tampered.observation_revision = 0ULL;
            }
            EXPECT_FALSE(VerifyTeachingPoseReverificationArtifact(tampered, base_op.approved_tx, &det));
            EXPECT_NE(fuzz_replay.AuthorizePoseReverifiedReplay(base_op.operation_id, &tampered, &base_op.approved_tx, &det),
                      TeachingOperationStatus::OK);
        } else {
            const std::string bad_id = (rng() % 2ULL == 0ULL) ? "bad.id/../../x" : "";
            TeachingReplaySnapshot snap{};
            TeachingTraceChunk chunk{};
            (void)fuzz_replay.StepReplay(bad_id, static_cast<std::size_t>(rng() % 5ULL), &snap, &det);
            (void)fuzz_replay.RequestStopReplay(bad_id, &det);
            (void)fuzz_replay.GetReplaySnapshot(bad_id, snap, &det);
            (void)fuzz_replay.ReadVerifiedReplayChunk(bad_id, 0u, 4u, 512u, chunk, &det);
            EXPECT_EQ(snap.hardware_motion_commands_sent, 0ULL);
            EXPECT_EQ(snap.welding_commands_sent, 0ULL);
        }
    }
    EXPECT_EQ(fuzz_replay.GetStats().started_count, 0ULL);
}

// ============================================================================
// GROUP 4: TIMING / DETERMINISM TESTS
// ============================================================================

double PercentileMs(std::vector<double> v, double p) {
    if (v.empty()) { return 0.0; }
    std::sort(v.begin(), v.end());
    const double clamped = std::max(0.0, std::min(1.0, p));
    const std::size_t rank = std::max<std::size_t>(1u, static_cast<std::size_t>(std::ceil(clamped * static_cast<double>(v.size()))));
    return v[std::min<std::size_t>(v.size() - 1u, rank - 1u)];
}

TEST(TeachingTraceReplayTiming, ReplayStartStepChunkAndPoseReverifyWithinDeterministicBudgets) {
    const auto& rig = GetRig();
    const auto& op = GetGoldenApproved();
    const auto lowered_ptr = std::make_shared<const LoweredTeachingProgram>(rig.lowered_fast);

    TeachingSimTraceReplay bench_replay(nullptr);
    std::vector<double> start_ms, step_ms, chunk_ms, fast_reject_ms, valid_reverify_ms;
    start_ms.reserve(40u);
    step_ms.reserve(40u);
    chunk_ms.reserve(40u);
    fast_reject_ms.reserve(100u);
    valid_reverify_ms.reserve(12u);

    for (std::size_t i = 0u; i < 40u; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(bench_replay.StartVerifiedReplay(op.operation_id, op.nominal_artifact, op.approved_tx, nullptr),
                  TeachingOperationStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        start_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());

        TeachingTraceChunk chunk{};
        const auto tc0 = std::chrono::steady_clock::now();
        ASSERT_EQ(bench_replay.ReadVerifiedReplayChunk(op.operation_id, 0u, 32u, 32768u, chunk),
                  TeachingTraceChunkStatus::OK);
        const auto tc1 = std::chrono::steady_clock::now();
        chunk_ms.push_back(std::chrono::duration<double, std::milli>(tc1 - tc0).count());

        TeachingReplaySnapshot snap{};
        const auto ts0 = std::chrono::steady_clock::now();
        ASSERT_EQ(bench_replay.StepReplay(op.operation_id, op.nominal_artifact->sample_count, &snap),
                  TeachingOperationStatus::OK);
        const auto ts1 = std::chrono::steady_clock::now();
        step_ms.push_back(std::chrono::duration<double, std::milli>(ts1 - ts0).count());
        ASSERT_EQ(snap.state, TeachingReplaySessionState::COMPLETED);
    }

    const auto oob_obs = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(2.5, 0.0, 0.0, 0.0, 0.0, 0.0), 1ULL);
    for (std::size_t i = 0u; i < 100u; ++i) {
        TeachingPoseReverifyInput rin{op.operation_id, rig.ctx_fast, lowered_ptr, op.nominal_artifact,
                                      op.approved_tx, oob_obs, 0ULL, nullptr, {}};
        TeachingPoseReverificationArtifact out{};
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(ReverifyTeachingApprovedPose(rin, out), TeachingPoseReverifyStatus::POSE_OUTSIDE_ENVELOPE);
        const auto t1 = std::chrono::steady_clock::now();
        fast_reject_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    }

    const auto ok_obs = MakeSimPoseObs(*rig.ctx_fast, MakeSe3Deg(0.35, -0.25, 0.20, 0.10, -0.10, 0.15), 1ULL);
    for (std::size_t i = 0u; i < 12u; ++i) {
        TeachingPoseReverifyInput rin{op.operation_id, rig.ctx_fast, lowered_ptr, op.nominal_artifact,
                                      op.approved_tx, ok_obs, 0ULL, nullptr, {}};
        TeachingPoseReverificationArtifact out{};
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(ReverifyTeachingApprovedPose(rin, out), TeachingPoseReverifyStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        valid_reverify_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    }

    EXPECT_LT(PercentileMs(start_ms, 0.99), 15.0);
    EXPECT_LT(PercentileMs(step_ms, 0.99), 2.0);
    EXPECT_LT(PercentileMs(chunk_ms, 0.99), 10.0);
    EXPECT_LT(PercentileMs(fast_reject_ms, 0.99), 2.0);
    EXPECT_LT(PercentileMs(valid_reverify_ms, 0.99), 250.0);
}

}  // namespace
}  // namespace robotcontroller::exec
