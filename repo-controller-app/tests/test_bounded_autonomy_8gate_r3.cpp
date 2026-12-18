#include "robotcontroller/exec/BoundedAutonomyGateEngine.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::dataplane;
using namespace robotcontroller::exec;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;
using namespace robotcontroller::welding;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

std::array<double, 16> MakeSe3Deg(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_deg) {
    const double r = rpy_deg[0] * kDegToRad, p = rpy_deg[1] * kDegToRad, y = rpy_deg[2] * kDegToRad;
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp, cp * sr, cp * cr, xyz[2], 0.0, 0.0, 0.0, 1.0};
}

double MaxJointDiff(const std::array<double, 11>& a, const std::array<double, 11>& b) {
    double m = 0.0;
    for (std::size_t i = 0; i < 11u; ++i) m = std::max(m, std::fabs(a[i] - b[i]));
    return m;
}

std::string MakeSkillFlow(const std::array<double, 3>& p0, const std::array<double, 3>& rpy, bool with_wait = false) {
    nlohmann::json nodes = nlohmann::json::array({
        {{"type", "lin"}, {"node_id", "n_app"}, {"target_xyz_rpy_mm_rad", {p0[0] + 5.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 120.0}},
        {{"type", "arc_start"}, {"node_id", "n_as"}, {"recipe_id", "mig_steel"}},
        {{"type", "lin"}, {"node_id", "n_w1"}, {"target_xyz_rpy_mm_rad", {p0[0] + 15.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 90.0}},
        {{"type", "arc_end"}, {"node_id", "n_ae"}}
    });
    if (with_wait) {
        nodes.push_back({{"type", "wait_in"}, {"node_id", "n_wi"}, {"pin", 4}, {"val", true}, {"timeout_sec", 0.05}});
    }
    return nlohmann::json{{"schema_version", "skill-flow/1.0"}, {"program_id", "b22_u3_prog"}, {"module_name", "CELL_B22"}, {"nodes", nodes}}.dump();
}

std::string ReadVerifiedWorkcellB22Json() {
#ifdef ROBOTCONTROLLER_FIXTURE_DIR
    const auto p = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "teaching" / "verified-workcell-b22.json";
#else
    const auto p = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "teaching" / "verified-workcell-b22.json";
#endif
    std::ifstream ifs(p, std::ios::binary);
    EXPECT_TRUE(ifs.is_open()) << p.string();
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

TeachingWorldHandle LoadVerifiedWorkcellForPackage(const std::string& pkg_name, const std::array<double, 3>& home_xyz) {
    std::string raw = ReadVerifiedWorkcellB22Json();
    if (pkg_name != "robot_package_e2_valid.yaml") {
        // Re-anchor the identical verified workpiece/fixture/clamp assembly onto the 9-DOF rig's nominal frame (upright below seam).
        auto j = nlohmann::json::parse(raw, nullptr, false);
        EXPECT_TRUE(j.is_object());
        if (!j.is_object() || !j.contains("snapshot") || !j["snapshot"].is_object()) return nullptr;
        j["snapshot"]["frames"][0]["transform_parent_to_frame"] = {
            1.0, 0.0, 0.0, home_xyz[0],
            0.0, -1.0, 0.0, home_xyz[1],
            0.0, 0.0, -1.0, home_xyz[2],
            0.0, 0.0, 0.0, 1.0};
        for (auto& obs : j["snapshot"]["obstacles"]) {
            const std::string oid = obs.value("obstacle_id", "");
            if (oid == "obb_fixture_B") obs["center_mm"] = {home_xyz[0] + 10.0, home_xyz[1], home_xyz[2] - 95.0};
            else if (oid == "obb_clamp_C") obs["center_mm"] = {home_xyz[0] + 10.0, home_xyz[1] + 70.0, home_xyz[2] - 62.0};
        }
        raw = j.dump();
    }
    TeachingWorldHandle handle{};
    std::string det;
    TeachingWorldValidationPolicy pol{};
    pol.require_sim_phase1 = true;
    pol.require_fixture = true;
    pol.require_clamp = true;
    pol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    EXPECT_EQ(BuildVerifiedTeachingWorldSnapshot(raw, 5000000000ULL, pol, handle, &det), TeachingWorldStatus::OK) << det;
    EXPECT_NE(handle, nullptr);
    if (handle != nullptr) {
        EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*handle));
        EXPECT_EQ(handle->collision_view.obstacles_base.size(), 3u);
    }
    return handle;
}

AutonomyExecutionContext MakeEmptyExecCtx(MotionSimRunner& r, HybridBurstOrchestrator& o, const SkillTemplateRecord& rec) {
    return AutonomyExecutionContext{
        r, o, rec, {}, {}, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1},
        1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, {}, nullptr, nullptr, {}, {}, 0, 25000ULL, {}, {}, {}, {}};
}

struct TestRig {
    std::filesystem::path scratch;
    SimulatedFeedbackPort fb;
    SessionEventLogger ev_log;
    MotionSimRunner runner;
    SimulatedWeldProcessPort weld_port;
    WeldProcessController weld_ctrl;
    HybridBurstOrchestrator orch;
    StructuredLogbookEngine logbook;
    ToolFrameSnapshot tool;
    std::array<double, 3> home_xyz{}, home_rpy{};
    std::array<double, 16> nom_wp{};
    std::string model_sha;
    TeachingWorldHandle verified_world;
    ApprovedSkillTemplateRegistry reg;
    SkillTemplateRecord frozen;
    SkillTemplateContextPin live_pin;

    TestRig(const std::string& tag, bool with_wait = false, const std::string& pkg_name = "robot_package_e2_valid.yaml")
        : scratch(std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                  (tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))),
          ev_log(scratch / "dp"),
          runner(fb, &ev_log),
          weld_ctrl(weld_port),
          orch(runner, &weld_ctrl, &weld_port),
          logbook(512u),
          reg(scratch / "templates") {
        const auto pkg_fp = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / pkg_name;
        EXPECT_EQ(runner.LoadRobotPackageFromFile(pkg_fp.string()), MotionStatus::OK);
        SessionConfig sc{"sess_" + tag, "robot_package_e2_valid", "welding_torch", "op1", "job1", 0, false};
        EXPECT_EQ(ev_log.OpenSession(sc), LogStatus::OK);
        EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        EXPECT_EQ(runner.StartHoming(), MotionStatus::OK);
        EXPECT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        EXPECT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

        tool = ToolFrameSnapshot{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
        EXPECT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), tool, runner.CurrentAllJointPositions(), home_xyz, home_rpy));
        nom_wp = MakeSe3Deg(home_xyz, {0.0, 0.0, 0.0});
        model_sha = ComputeSha256Hex("vision_model_b22_u3", 19u);
        verified_world = LoadVerifiedWorkcellForPackage(pkg_name, home_xyz);

        SkillTemplateManifest m{};
        m.schema_version = kSkillTemplateSchemaV10;
        m.template_id = "b22_bracket_u3";
        m.skill_flow_json = MakeSkillFlow(home_xyz, home_rpy, with_wait);
        m.robot_model_id = "robot_package_e2_valid";
        m.tcp_id = "welding_torch"; m.tcp_revision = 2;
        m.workpiece_frame_id = "fixture_a"; m.workpiece_frame_revision = 3;
        m.sensor_calibration_id = "handeye_01"; m.sensor_calib_revision = 4;
        m.workspace_zones_revision = 5;
        m.payload_id = "torch_payload"; m.payload_revision = 6;
        m.approved_perception_model_hashes = {model_sha};
        m.allowed_pose_envelope = {6.0, 6.0, 4.0, 2.0, 2.0, 3.0};
        m.autonomy_limits.max_online_trim_ratio = 0.20;
        m.autonomy_limits.max_autonomous_rework_passes = 1;
        m.autonomy_limits.max_perception_retries = 2;

        SkillTemplateRecord draft{};
        EXPECT_EQ(reg.RegisterDraft(m, draft), TemplateGateStatus::OK);
        const ValidatedSceneView* v_scene = (verified_world != nullptr) ? &verified_world->collision_view : nullptr;
        const uint64_t v_ts = (v_scene != nullptr) ? v_scene->ts_ns : 1000ULL;
        EnvelopeVerificationContext vctx{runner.Package(), tool, runner.CurrentAllJointPositions(), nom_wp, true, 1.0, 1.0, nullptr, v_scene, v_ts, {}, nullptr};
        EnvelopeVerificationReport vrep{};
        EXPECT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, true, 10000, frozen, vrep), TemplateGateStatus::OK);
        EXPECT_TRUE(vrep.all_clear);

        live_pin.robot_model_id = m.robot_model_id;
        live_pin.tcp_id = m.tcp_id; live_pin.tcp_revision = m.tcp_revision;
        live_pin.workpiece_frame_id = m.workpiece_frame_id; live_pin.workpiece_frame_revision = m.workpiece_frame_revision;
        live_pin.sensor_calibration_id = m.sensor_calibration_id; live_pin.sensor_calib_revision = m.sensor_calib_revision;
        live_pin.workspace_zones_revision = m.workspace_zones_revision;
        live_pin.payload_id = m.payload_id; live_pin.payload_revision = m.payload_revision;
        live_pin.payload_verified = true;
        live_pin.active_perception_model_sha256 = model_sha;
    }

    PerceptionObservation GoodObs(const std::array<double, 3>& dxyz, const std::array<double, 3>& drpy_deg) const {
        PerceptionObservation o{};
        o.ok = true;
        o.measured_T_base_workpiece = MakeSe3Deg({home_xyz[0] + dxyz[0], home_xyz[1] + dxyz[1], home_xyz[2] + dxyz[2]}, drpy_deg);
        o.confidence = 0.96; o.inlier_ratio = 0.91; o.icp_rms_mm = 0.22; o.ipc_latency_ms = 18.0; o.scene_age_ms = 65ULL;
        o.model_sha256 = model_sha; o.detail = "OK";
        return o;
    }

    const ValidatedSceneView* SceneViewPtr() const noexcept { return (verified_world != nullptr) ? &verified_world->collision_view : nullptr; }
    uint64_t SceneTsNs() const noexcept { return (verified_world != nullptr) ? verified_world->collision_view.ts_ns : 1000ULL; }
    ValidatedSceneView CopySceneView() const { return (verified_world != nullptr) ? verified_world->collision_view : ValidatedSceneView{}; }

    AutonomyExecutionContext MakeCtx() {
        auto c = MakeEmptyExecCtx(runner, orch, frozen);
        c.live_pin = live_pin;
        c.active_tool = tool;
        c.nominal_T_base_workpiece = nom_wp;
        c.optional_scene = SceneViewPtr();
        c.scene_now_ns = SceneTsNs();
        c.logbook = &logbook;
        c.event_logger = &ev_log;
        c.optional_d9_path = scratch / "ai_predictions.jsonl";
        c.now_epoch_ms = 1700000000000LL;
        c.perception_cb = [&](uint32_t) { return GoodObs({2.0, -1.5, 1.0}, {0.5, -0.5, 1.0}); };
        c.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"}; };
        c.recipe_resolver = [](const std::string& rid, WeldRecipe& out) {
            if (rid != "mig_steel" && rid != "mig_switch") return false;
            out = {}; out.recipe_id = rid;
            out.wire_feed_mm_min = (rid == "mig_switch") ? 7000.0 : 5000.0;
            out.voltage_v = (rid == "mig_switch") ? 22.0 : 20.0;
            out.current_a = (rid == "mig_switch") ? 190.0 : 170.0;
            out.travel_speed_mm_s = 50.0; out.preflow_ns = 2000000ULL; out.postflow_ns = 2000000ULL;
            return true;
        };
        return c;
    }
};
}  // namespace

TEST(BoundedAutonomy8GateR3Test, UnitMultiPartAutonomousAndAllEightAdversarialGates) {
    TestRig rig("b22u3_unit");
    BoundedAutonomyGateEngine eng;

    // 1. Multi-part consecutive AUTO cycles (3 distinct shifted workpieces, 0 manual ACCEPT clicks!)
    const std::array<std::array<double, 3>, 3> shifts = {{{1.5, -1.0, 0.5}, {-2.0, 2.0, -1.0}, {3.0, 0.5, 1.5}}};
    for (std::size_t p = 0; p < shifts.size(); ++p) {
        auto ctx = rig.MakeCtx();
        ctx.correlation_id = "part_" + std::to_string(p);
        ctx.perception_cb = [&](uint32_t) { return rig.GoodObs(shifts[p], {0.5, -0.3, 0.8}); };
        ctx.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"}; };
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
        for (int g = 0; g < 8; ++g) EXPECT_EQ(rep.gates[static_cast<std::size_t>(g)], GateCheckVerdict::PASS) << "G" << (g + 1);
        EXPECT_TRUE(rep.motion_started);
        EXPECT_FALSE(rep.bead_reject_latched);
        EXPECT_EQ(rep.rework_passes_used, 0u);
    }
    EXPECT_EQ(eng.AutonomousPassesCompleted(), 3u);

    // 2. Adversarial G1: Revision drift / payload_verified=false / unapproved model hash -> 0 motion!
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx(); ctx.live_pin.tcp_revision += 1ULL;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_EQ(rep.gates[0], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx(); ctx.live_pin.payload_verified = false;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx(); ctx.live_pin.active_perception_model_sha256 = ComputeSha256Hex("rogue_vla", 9u);
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // 3. Adversarial G2: Workpiece shifted outside AllowedPoseEnvelope (+8.5mm > 6mm) & det(R)=-1 -> 0 motion!
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({8.5, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::POSE_OUTSIDE_APPROVED_ENVELOPE);
        EXPECT_EQ(rep.gates[1], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) {
            auto o = rig.GoodObs({0, 0, 0}, {0, 0, 0});
            o.measured_T_base_workpiece[0] = -1.0;  // det(R) = -1 improper reflection!
            return o;
        };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::POSE_OUTSIDE_APPROVED_ENVELOPE);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // 4. Adversarial G3: Vision daemon down/timeout (>= 500ms F068) exhausts retries -> 0 motion; retry recovery works!
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) {
            auto o = rig.GoodObs({0, 0, 0}, {0, 0, 0});
            o.ipc_latency_ms = 515.0;  // >= 500ms F068 fail!
            return o;
        };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::PERCEPTION_QUALITY_OR_TIMEOUT);
        EXPECT_EQ(rep.gates[2], GateCheckVerdict::FAIL);
        EXPECT_EQ(rep.perception_attempts, 3u);  // 1 + 2 retries
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }
    {
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t att) {
            auto o = rig.GoodObs({1.0, 0.5, 0.0}, {0.0, 0.0, 0.0});
            if (att == 0u) { o.ok = false; o.detail = "transient_drop"; }
            return o;
        };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK);
        EXPECT_EQ(rep.perception_attempts, 2u);
    }

    // 5. Adversarial G4: Trim > +-20% clamped with trim_clamped=true + D10 audit; seam offset > 5mm rejected with 0 motion!
    {
        auto ctx = rig.MakeCtx();
        ctx.trim_req.wire_feed_trim = 0.45;
        ctx.trim_req.voltage_trim = -0.38;
        ctx.trim_req.travel_speed_trim = 0.25;
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK);
        EXPECT_TRUE(rep.trim_clamped);
        EXPECT_NEAR(rep.applied_wire_feed_trim, 0.20, 1e-9);
        EXPECT_NEAR(rep.applied_voltage_trim, -0.20, 1e-9);
        EXPECT_NEAR(rep.applied_travel_speed_trim, 0.20, 1e-9);
    }
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.trim_req.seam_offset_xyz_mm = {5.2, 0.0, 0.0};
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TRIM_OR_OFFSET_EXCEEDED);
        EXPECT_EQ(rep.gates[3], GateCheckVerdict::FAIL);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.trim_req.joint_correction_delta[0] = 0.36;  // > 0.35 rad
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TRIM_OR_OFFSET_EXCEEDED);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // 6. Adversarial G5: Live obstacle blocking shifted path (overlaid on verified workcell) -> LIVE_PREFLIGHT_BLOCKED + exact 0 joint displacement!
    {
        ASSERT_NE(rig.verified_world, nullptr);
        const auto q0 = rig.runner.CurrentAllJointPositions();
        ValidatedSceneView obs_scene = rig.CopySceneView();
        obs_scene.obstacles_base.push_back({"live_clamp", "keepout",
            {rig.home_xyz[0] + 15.0, rig.home_xyz[1], rig.home_xyz[2]}, {8.0, 8.0, 8.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
        auto ctx = rig.MakeCtx();
        ctx.optional_scene = &obs_scene; ctx.scene_now_ns = obs_scene.ts_ns;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED);
        EXPECT_EQ(rep.gates[4], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // 7. Adversarial G6: Single-shot rework PASS (1 pass), then 2nd failure HARD LATCHES until 2-step MANUAL_T1 ack!
    {
        auto ctx = rig.MakeCtx();
        ctx.bead_qa_cb = [](uint32_t pass_idx) {
            return (pass_idx == 0u) ? BeadInspectionResult{BeadQaVerdict::REWORK_ELIGIBLE, 0.7, 2.2, "D", "undercut"}
                                    : BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.6, "B", "repaired"};
        };
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK);
        EXPECT_EQ(rep.rework_passes_used, 1u);
        EXPECT_FALSE(eng.IsBeadRejectLatched());
    }
    {
        auto ctx = rig.MakeCtx();
        ctx.bead_qa_cb = [](uint32_t) {
            return BeadInspectionResult{BeadQaVerdict::REWORK_ELIGIBLE, 0.9, 1.8, "D", "persistent_defect"};
        };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::REWORK_BUDGET_EXHAUSTED_T1_REQUIRED);
        EXPECT_EQ(rep.gates[5], GateCheckVerdict::FAIL);
        EXPECT_EQ(rep.rework_passes_used, 1u);
        EXPECT_TRUE(eng.IsBeadRejectLatched());
    }
    {
        // Subsequent AUTO cycle MUST be blocked with 0 joint displacement!
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);

        // Ack forbidden in AUTO; requires BOTH flags in MANUAL_T1!
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::AUTO, true, true, 20000, &rig.logbook, &rig.ev_log, "a1"), AutonomyCycleStatus::MODE_FORBIDDEN);
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, false, 20001, &rig.logbook, &rig.ev_log, "a2"), AutonomyCycleStatus::HUMAN_APPROVAL_REQUIRED);
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, false, true, 20002, &rig.logbook, &rig.ev_log, "a3"), AutonomyCycleStatus::HUMAN_APPROVAL_REQUIRED);
        EXPECT_TRUE(eng.IsBeadRejectLatched());
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, true, 20003, &rig.logbook, &rig.ev_log, "a4"), AutonomyCycleStatus::OK);
        EXPECT_FALSE(eng.IsBeadRejectLatched());
    }

    // 8. Adversarial G7: WAIT_FOR_IN timeout cuts arc cleanly & reports EXECUTION_BUDGET_EXCEEDED!
    {
        TestRig wrig("b22u3_g7", true);
        wrig.orch.SetDigitalInMask64(0ULL);  // pin 4 stays false -> wait timeout!
        auto ctx = wrig.MakeCtx();
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::EXECUTION_BUDGET_EXCEEDED);
        EXPECT_EQ(rep.gates[6], GateCheckVerdict::FAIL);
        EXPECT_TRUE(rep.arc_cut_safe);
        EXPECT_FALSE(wrig.orch.Snapshot().arc_enable_cmd);
    }

    // 9. Adversarial G8: Active Hardware E-stop -> SAFETY_SHIELD_VETO, 0 motion, 0 bypass!
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        rig.fb.SetHardwareEstop(true);
        auto ctx = rig.MakeCtx();
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::SAFETY_SHIELD_VETO);
        EXPECT_EQ(rep.gates[7], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
        rig.fb.SetHardwareEstop(false);
    }

    // Verify audit records written cleanly to StructuredLogbook, D10, and monotonic D9
    EXPECT_GE(rig.logbook.Size(), 10u);
    EXPECT_GE(rig.logbook.ProtectedCount(), 5u);
    std::vector<SafetyEventRecord> d10_rows;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(rig.ev_log.CriticalSafetyLogPath(), d10_rows), LogStatus::OK);
    EXPECT_GE(d10_rows.size(), 5u);
}

TEST(BoundedAutonomy8GateR3Test, PropertyFuzz10kAndAuditTimingUnder1Ms) {
    // Property & Fuzz >= 10,500 adversarial trials over G2/G3/G4 fail-closed evaluators
    std::mt19937_64 rng(0xB2200003ULL);
    std::uniform_real_distribution<double> u_mm(-40.0, 40.0);
    std::uniform_real_distribution<double> u_deg(-15.0, 15.0);
    std::uniform_real_distribution<double> u_unit(-0.5, 1.5);
    const AllowedPoseEnvelope env{15.0, 15.0, 8.0, 3.0, 3.0, 5.0};
    const AutonomyLimits lim{};
    const auto t_nom = MakeSe3Deg({500.0, 0.0, 400.0}, {0.0, 0.0, 0.0});
    const uint16_t pris_mask = (1u << 6u);  // J7 prismatic rail

    for (int i = 0; i < 10500; ++i) {
        // Fuzz G2 SE(3) + Envelope
        auto t_m = MakeSe3Deg({500.0 + u_mm(rng), u_mm(rng), 400.0 + u_mm(rng)}, {u_deg(rng), u_deg(rng), u_deg(rng)});
        if ((i % 7) == 0) t_m[0] = std::numeric_limits<double>::quiet_NaN();
        if ((i % 11) == 0) t_m[0] *= -1.0;  // reflection det=-1
        if ((i % 13) == 0) t_m[1] += 0.05;  // non-orthogonal
        PoseDelta6D delta{};
        const bool ok_se3 = ComputeRelativePoseDeltaSe3(t_nom, t_m, delta);
        if ((i % 7) == 0 || (i % 11) == 0 || (i % 13) == 0) {
            EXPECT_FALSE(ok_se3);
        } else if (ok_se3) {
            const bool in_env = IsPoseDeltaWithinEnvelope(delta, env);
            const bool exp_in = std::fabs(delta.dx_mm) <= 15.0 + 1e-9 && std::fabs(delta.dy_mm) <= 15.0 + 1e-9 &&
                                std::fabs(delta.dz_mm) <= 8.0 + 1e-9 && std::fabs(delta.droll_deg) <= 3.0 + 1e-9 &&
                                std::fabs(delta.dpitch_deg) <= 3.0 + 1e-9 && std::fabs(delta.dyaw_deg) <= 5.0 + 1e-9;
            EXPECT_EQ(in_env, exp_in);
        }

        // Fuzz G3 quality & latency < 500ms
        PerceptionObservation obs{};
        obs.ok = (i % 5) != 0;
        obs.confidence = u_unit(rng);
        obs.inlier_ratio = u_unit(rng);
        obs.icp_rms_mm = u_unit(rng) * 2.0;
        obs.ipc_latency_ms = u_unit(rng) * 700.0;
        obs.scene_age_ms = static_cast<uint64_t>(std::max(0.0, u_unit(rng) * 3000.0));
        if ((i % 17) == 0) obs.ipc_latency_ms = std::numeric_limits<double>::infinity();
        const bool g3 = EvaluateGateG3Observation(obs, lim);
        if (!obs.ok || !std::isfinite(obs.ipc_latency_ms) || obs.ipc_latency_ms >= 500.0 || obs.scene_age_ms > lim.max_scene_age_ms) {
            EXPECT_FALSE(g3);
        }

        // Fuzz G4 bounded trim [-0.20, +0.20] & offset caps
        OnlineTrimAndOffsetRequest req{};
        req.wire_feed_trim = u_unit(rng);
        req.voltage_trim = -u_unit(rng);
        req.travel_speed_trim = (i % 19 == 0) ? std::numeric_limits<double>::quiet_NaN() : (u_unit(rng) - 0.5);
        req.seam_offset_xyz_mm = {u_mm(rng) * 0.25, 0.0, 0.0};
        req.joint_correction_delta[0] = u_unit(rng) * 0.5;   // revolute
        req.joint_correction_delta[6] = u_unit(rng) * 0.02;  // prismatic
        double wf = 0, v = 0, trv = 0; bool clamped = false;
        const bool g4 = EvaluateGateG4TrimAndOffset(req, lim, pris_mask, 7, wf, v, trv, clamped);
        if (g4) {
            EXPECT_LE(std::fabs(wf), 0.20 + 1e-9);
            EXPECT_LE(std::fabs(v), 0.20 + 1e-9);
            EXPECT_LE(std::fabs(trv), 0.20 + 1e-9);
            EXPECT_LE(std::fabs(req.seam_offset_xyz_mm[0]), 5.0 + 1e-9);
            EXPECT_LE(std::fabs(req.joint_correction_delta[0]), 0.35 + 1e-9);
            EXPECT_LE(std::fabs(req.joint_correction_delta[6]), 0.010 + 1e-9);
        }
    }

    // Timing: Synchronous Logbook audit latency < 1 ms (p50 & p95) + unified D9/D10 clock sync skew < 1 ms!
    TestRig trig("b22u3_timing");
    BoundedAutonomyGateEngine eng;
    std::vector<double> logbook_us;
    logbook_us.reserve(64);
    uint64_t max_d9_d10_skew_ns = 0;
    for (int k = 0; k < 64; ++k) {
        auto ctx = trig.MakeCtx();
        ctx.live_pin.tcp_revision += 1ULL;  // Fast G1 fail-closed path isolating audit write & clock sync
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        logbook_us.push_back(rep.logbook_audit_us);
    }
    std::vector<SafetyEventRecord> d10_rows;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(trig.ev_log.CriticalSafetyLogPath(), d10_rows), LogStatus::OK);
    ASSERT_EQ(d10_rows.size(), 64u);
    std::ifstream d9_in(trig.scratch / "ai_predictions.jsonl");
    std::size_t d9_idx = 0;
    for (std::string line; std::getline(d9_in, line);) {
        if (line.empty()) continue;
        const auto j = nlohmann::json::parse(line);
        const uint64_t d9_ts = j.at("ts_ns").get<uint64_t>();
        const uint64_t d10_ts = d10_rows[d9_idx++].ts_ns;
        const uint64_t skew = (d9_ts > d10_ts) ? (d9_ts - d10_ts) : (d10_ts - d9_ts);
        max_d9_d10_skew_ns = std::max(max_d9_d10_skew_ns, skew);
    }
    ASSERT_EQ(d9_idx, 64u);
    std::sort(logbook_us.begin(), logbook_us.end());
    const double p50 = logbook_us[logbook_us.size() / 2u];
    const double p95 = logbook_us[(logbook_us.size() * 95u) / 100u];
    std::cout << "[B22U3_AUDIT_US] logbook_p50=" << p50 << " logbook_p95=" << p95 << " max_d9_d10_skew_ns=" << max_d9_d10_skew_ns << "\n";
    EXPECT_LT(p50, 1000.0);
    EXPECT_LT(p95, 1000.0);
    EXPECT_LT(max_d9_d10_skew_ns, 1000000ULL);
}

TEST(BoundedAutonomy8GateR3Test, RegressionEmptyHashTrimApplicationSeamOffsetG5StepModeAndSessionClock) {
    TestRig rig("b22u3_reg");
    BoundedAutonomyGateEngine eng;

    // C2a: Empty obs.model_sha256 MUST fail G1 fail-closed (no bypass!)
    {
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) { auto o = rig.GoodObs({0, 0, 0}, {0, 0, 0}); o.model_sha256.clear(); return o; };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_EQ(rep.gates[0], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // C2b (Part 1): Wire feed & voltage trim MUST actually scale ActiveRecipe (+20% / -20%)
    {
        auto ctx = rig.MakeCtx();
        ctx.recipe_resolver = [](const std::string& rid, WeldRecipe& out) {
            out = {}; out.recipe_id = rid; out.wire_feed_mm_min = 5000.0; out.voltage_v = 20.0;
            out.current_a = 175.0; out.travel_speed_mm_s = 50.0; out.preflow_ns = 2000000ULL; out.postflow_ns = 2000000ULL;
            return true;
        };
        ctx.trim_req.wire_feed_trim = 0.50;    // clamped to +0.20 -> 6000.0
        ctx.trim_req.voltage_trim = -0.40;     // clamped to -0.20 -> 16.0
        ctx.trim_req.travel_speed_trim = 0.10; // +0.10 -> 55.0
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
        EXPECT_TRUE(rep.trim_clamped);
        EXPECT_NEAR(rig.orch.ActiveRecipe().wire_feed_mm_min, 6000.0, 1e-6);
        EXPECT_NEAR(rig.orch.ActiveRecipe().voltage_v, 16.0, 1e-6);
        EXPECT_NEAR(rig.orch.ActiveRecipe().travel_speed_mm_s, 55.0, 1e-6);
    }

    // C2b (Part 2): Seam offset +-5mm pushing path into obstacle (overlaid on verified workcell) MUST be blocked at G5 with 0 joint motion!
    {
        ASSERT_NE(rig.verified_world, nullptr);
        const auto q0 = rig.runner.CurrentAllJointPositions();
        ValidatedSceneView obs_scene = rig.CopySceneView();
        // Torch capsule radius 18 + margin 8 = 26mm; box -y face at +28mm -> CLEAR at Y=0, COLLISION at seam_offset +4.5mm (+23.5mm < 26mm)!
        obs_scene.obstacles_base.push_back({"seam_off_clash", "keepout",
            {rig.home_xyz[0] + 15.0, rig.home_xyz[1] + 32.0, rig.home_xyz[2]}, {4.0, 4.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
        ctx.optional_scene = &obs_scene; ctx.scene_now_ns = obs_scene.ts_ns;
        ctx.trim_req.seam_offset_xyz_mm = {0.0, 4.5, 0.0};
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED) << rep.detail;
        EXPECT_EQ(rep.gates[4], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // C2d: Prior MSTEP mode on orchestrator does not break autonomous GO execution, and exception in bead_qa_cb hard-latches
    {
        ASSERT_EQ(rig.orch.SetStepMode(StepExecMode::MSTEP), OrchestratorStatus::OK);
        auto ctx = rig.MakeCtx();
        ctx.bead_qa_cb = [](uint32_t) -> BeadInspectionResult { throw std::runtime_error("qa_crash"); };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED);
        EXPECT_TRUE(eng.IsBeadRejectLatched());
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, true, 999, &rig.logbook, &rig.ev_log, "reg_ack"), AutonomyCycleStatus::OK);
    }

    // C2c: Rapid consecutive fail-closed cycles MUST NOT poison SessionEventLogger clock (LogUiEvent & CloseSession succeed!)
    {
        for (int k = 0; k < 25; ++k) {
            auto ctx = rig.MakeCtx();
            ctx.live_pin.tcp_revision += 1ULL;
            AutonomyCycleReport rep{};
            EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        }
        EXPECT_EQ(rig.ev_log.LogUiEvent({0, "ui_cmd", "GET_STATUS", "reg_ui", "ok", "after_rapid_autonomy"}), LogStatus::OK);
        SessionSummary sum{};
        EXPECT_EQ(rig.ev_log.CloseSession(&sum), LogStatus::OK);
    }
}

TEST(BoundedAutonomy8GateR3Test, RegressionFix2SeamOffsetTcpIsrG5MissingRecipeArcSwitchDryRunAudit) {
    // 1. Positive TCP position test: seam_offset_xyz_mm MUST shift final TCP by pose_delta + seam_offset_xyz_mm (< 1e-2 mm)
    //    on BOTH standard 6-DOF arm AND 9-DOF external-axis workcell (where SetActiveSeamOffset previously failed INVALID_CONFIG)!
    {
        TestRig rig("b22u3_off_6r", false, "robot_package_e2_valid.yaml");
        BoundedAutonomyGateEngine eng;
        auto ctx = rig.MakeCtx();
        const std::array<double, 3> pose_delta{2.0, -1.5, 1.0};
        const std::array<double, 3> seam_off{1.5, 2.5, -1.0};
        ctx.perception_cb = [&](uint32_t) { return rig.GoodObs(pose_delta, {0.0, 0.0, 0.0}); };
        ctx.trim_req.seam_offset_xyz_mm = seam_off;
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
        std::array<double, 3> end_xyz{}, end_rpy{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), end_xyz, end_rpy));
        EXPECT_NEAR(end_xyz[0], rig.home_xyz[0] + 15.0 + pose_delta[0] + seam_off[0], 1.0e-2);
        EXPECT_NEAR(end_xyz[1], rig.home_xyz[1] + pose_delta[1] + seam_off[1], 1.0e-2);
        EXPECT_NEAR(end_xyz[2], rig.home_xyz[2] + pose_delta[2] + seam_off[2], 1.0e-2);
    }
    {
        TestRig rig("b22u3_off_9dof", false, "ndof_workcell_6r_track_pos_9dof.yaml");
        ASSERT_GT(rig.runner.Package().safety.num_external_axes, 0);
        BoundedAutonomyGateEngine eng;
        const std::array<double, 3> pose_delta{2.0, -1.5, 1.0};
        const std::array<double, 3> seam_off{1.5, 2.5, -1.0};
        auto ctx0 = rig.MakeCtx();
        ctx0.perception_cb = [&](uint32_t) { return rig.GoodObs(pose_delta, {0.0, 0.0, 0.0}); };
        AutonomyCycleReport rep0{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx0, rep0), AutonomyCycleStatus::OK) << rep0.detail;
        std::array<double, 3> end0{}, rpy0{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), end0, rpy0));

        auto ctx1 = rig.MakeCtx();
        ctx1.perception_cb = [&](uint32_t) { return rig.GoodObs(pose_delta, {0.0, 0.0, 0.0}); };
        ctx1.trim_req.seam_offset_xyz_mm = seam_off;
        AutonomyCycleReport rep1{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx1, rep1), AutonomyCycleStatus::OK) << rep1.detail;
        std::array<double, 3> end1{}, rpy1{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), end1, rpy1));
        EXPECT_NEAR(end1[0] - end0[0], seam_off[0], 1.0e-2);
        EXPECT_NEAR(end1[1] - end0[1], seam_off[1], 1.0e-2);
        EXPECT_NEAR(end1[2] - end0[2], seam_off[2], 1.0e-2);
    }

    // 2. Live G5 obstacle collision inside isr_subroutines -> LIVE_PREFLIGHT_BLOCKED with exact 0 joint motion!
    {
        TestRig rig("b22u3_isr_g5");
        const std::string sf_isr = nlohmann::json{
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_isr_g5"}, {"module_name", "ISR_G5"},
            {"nodes", {
                {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {rig.home_xyz[0] + 5.0, rig.home_xyz[1], rig.home_xyz[2], rig.home_rpy[0], rig.home_rpy[1], rig.home_rpy[2]}}, {"speed_mm_s", 100.0}}
            }},
            {"isr_subroutines", {
                {{"name", "isr_move"}, {"nodes", {
                    {{"type", "lin"}, {"node_id", "isr1"}, {"target_xyz_rpy_mm_rad", {rig.home_xyz[0] + 18.0, rig.home_xyz[1], rig.home_xyz[2], rig.home_rpy[0], rig.home_rpy[1], rig.home_rpy[2]}}, {"speed_mm_s", 100.0}}
                }}}
            }}}.dump();
        SkillTemplateManifest m = rig.frozen.manifest;
        m.template_id = "isr_g5_tpl"; m.skill_flow_json = sf_isr; m.skill_flow_canonical_sha256.clear(); m.template_sha256.clear();
        SkillTemplateRecord d{}, fr{};
        ASSERT_EQ(rig.reg.RegisterDraft(m, d), TemplateGateStatus::OK);
        ASSERT_NE(rig.verified_world, nullptr);
        EnvelopeVerificationContext vctx{rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), rig.nom_wp, true, 1.0, 1.0, nullptr, rig.SceneViewPtr(), rig.SceneTsNs()};
        EnvelopeVerificationReport vrep{};
        ASSERT_EQ(rig.reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, true, 11000, fr, vrep), TemplateGateStatus::OK);

        ValidatedSceneView obs_scene = rig.CopySceneView();
        obs_scene.obstacles_base.push_back({"isr_live_clash", "keepout",
            {rig.home_xyz[0] + 18.0, rig.home_xyz[1] + 22.0, rig.home_xyz[2]}, {4.0, 4.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = MakeEmptyExecCtx(rig.runner, rig.orch, fr);
        ctx.live_pin = rig.live_pin; ctx.active_tool = rig.tool; ctx.nominal_T_base_workpiece = rig.nom_wp;
        ctx.optional_scene = &obs_scene; ctx.scene_now_ns = obs_scene.ts_ns; ctx.logbook = &rig.logbook; ctx.event_logger = &rig.ev_log;
        ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
        BoundedAutonomyGateEngine eng;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED) << rep.detail;
        EXPECT_EQ(rep.gates[4], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // 3. Missing/unknown recipe_id with bounded trim -> fail-closed (never fabricated default recipe!), plus ARC_SWITCH trim scaling & validation
    {
        TestRig rig("b22u3_recipe_fc");
        BoundedAutonomyGateEngine eng;
        const auto q0 = rig.runner.CurrentAllJointPositions();
        {
            auto ctx = rig.MakeCtx();
            ctx.recipe_resolver = nullptr;
            ctx.trim_req.wire_feed_trim = 0.10;
            AutonomyCycleReport rep{};
            EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TRIM_OR_OFFSET_EXCEEDED);
            EXPECT_EQ(rep.gates[3], GateCheckVerdict::FAIL);
            EXPECT_FALSE(rep.motion_started);
            EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
        }
        {
            auto ctx = rig.MakeCtx();
            ctx.recipe_resolver = [](const std::string&, WeldRecipe&) { return false; };
            ctx.trim_req.wire_feed_trim = 0.15;
            AutonomyCycleReport rep{};
            EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TRIM_OR_OFFSET_EXCEEDED);
            EXPECT_FALSE(rep.motion_started);
            EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
        }

        // ARC_SWITCH SkillFlow: positive trimmed switch & fail-closed on unknown ARC_SWITCH recipe
        const std::string sf_sw = nlohmann::json{
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_arcsw"}, {"module_name", "ARCSW"},
            {"nodes", {
                {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {rig.home_xyz[0] + 5.0, rig.home_xyz[1], rig.home_xyz[2], rig.home_rpy[0], rig.home_rpy[1], rig.home_rpy[2]}}, {"speed_mm_s", 100.0}},
                {{"type", "arc_start"}, {"node_id", "n2"}, {"recipe_id", "mig_steel"}},
                {{"type", "lin"}, {"node_id", "n3"}, {"target_xyz_rpy_mm_rad", {rig.home_xyz[0] + 10.0, rig.home_xyz[1], rig.home_xyz[2], rig.home_rpy[0], rig.home_rpy[1], rig.home_rpy[2]}}, {"speed_mm_s", 80.0}},
                {{"type", "arc_switch"}, {"node_id", "n4"}, {"recipe_id", "mig_switch"}},
                {{"type", "lin"}, {"node_id", "n5"}, {"target_xyz_rpy_mm_rad", {rig.home_xyz[0] + 16.0, rig.home_xyz[1], rig.home_xyz[2], rig.home_rpy[0], rig.home_rpy[1], rig.home_rpy[2]}}, {"speed_mm_s", 80.0}},
                {{"type", "arc_end"}, {"node_id", "n6"}}
            }}}.dump();
        SkillTemplateManifest msw = rig.frozen.manifest;
        msw.template_id = "arc_sw_tpl"; msw.skill_flow_json = sf_sw; msw.skill_flow_canonical_sha256.clear(); msw.template_sha256.clear();
        SkillTemplateRecord dsw{}, frsw{};
        ASSERT_EQ(rig.reg.RegisterDraft(msw, dsw), TemplateGateStatus::OK);
        ASSERT_NE(rig.verified_world, nullptr);
        EnvelopeVerificationContext vctx{rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), rig.nom_wp, true, 1.0, 1.0, nullptr, rig.SceneViewPtr(), rig.SceneTsNs()};
        EnvelopeVerificationReport vrep{};
        ASSERT_EQ(rig.reg.VerifyAndFreezeTemplate(msw.template_id, vctx, true, true, 12000, frsw, vrep), TemplateGateStatus::OK);

        // Fail-closed when mig_switch is unresolved
        {
            auto ctx = MakeEmptyExecCtx(rig.runner, rig.orch, frsw);
            ctx.live_pin = rig.live_pin; ctx.active_tool = rig.tool; ctx.nominal_T_base_workpiece = rig.nom_wp;
            ctx.optional_scene = rig.SceneViewPtr(); ctx.scene_now_ns = rig.SceneTsNs();
            ctx.logbook = &rig.logbook; ctx.event_logger = &rig.ev_log;
            ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
            ctx.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"}; };
            ctx.recipe_resolver = [](const std::string& rid, WeldRecipe& out) {
                if (rid != "mig_steel") return false;
                out = {}; out.recipe_id = rid; out.wire_feed_mm_min = 5000.0; out.voltage_v = 20.0; out.current_a = 170.0; out.travel_speed_mm_s = 50.0; out.preflow_ns = 2000000ULL; out.postflow_ns = 2000000ULL; return true;
            };
            ctx.trim_req.wire_feed_trim = 0.15;
            AutonomyCycleReport rep{};
            EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TRIM_OR_OFFSET_EXCEEDED);
            EXPECT_FALSE(rep.motion_started);
        }
        // Positive ARC_SWITCH trim: mig_switch (7000 mm/min, 22V) scaled by (+20%, -10%) -> 8400 mm/min, 19.8V!
        {
            auto ctx = MakeEmptyExecCtx(rig.runner, rig.orch, frsw);
            ctx.live_pin = rig.live_pin; ctx.active_tool = rig.tool; ctx.nominal_T_base_workpiece = rig.nom_wp;
            ctx.optional_scene = rig.SceneViewPtr(); ctx.scene_now_ns = rig.SceneTsNs();
            ctx.logbook = &rig.logbook; ctx.event_logger = &rig.ev_log;
            ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
            ctx.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"}; };
            ctx.recipe_resolver = rig.MakeCtx().recipe_resolver;
            ctx.trim_req.wire_feed_trim = 0.25;  // clamped to +0.20 -> 7000 * 1.2 = 8400
            ctx.trim_req.voltage_trim = -0.10;   // 22 * 0.9 = 19.8
            AutonomyCycleReport rep{};
            ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
            EXPECT_EQ(rig.orch.ActiveRecipe().recipe_id, "mig_switch");
            EXPECT_NEAR(rig.orch.ActiveRecipe().wire_feed_mm_min, 8400.0, 1.0e-6);
            EXPECT_NEAR(rig.orch.ActiveRecipe().voltage_v, 19.8, 1.0e-6);
        }
    }

    // 4. Residual WELD_SET_DRY_RUN(true) MUST fail-closed (never silently weld with power_source_locked_off=true & OK), then pass once disabled!
    {
        TestRig rig("b22u3_dryrun");
        BoundedAutonomyGateEngine eng;
        const auto q0 = rig.runner.CurrentAllJointPositions();
        rig.orch.SetDryRun(true);
        {
            auto ctx = rig.MakeCtx();
            AutonomyCycleReport rep{};
            EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::MODE_FORBIDDEN);
            EXPECT_EQ(rep.detail, "dry_run_active_must_disable_before_autonomy");
            EXPECT_FALSE(rep.motion_started);
            EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
        }
        rig.orch.SetDryRun(false);
        {
            auto ctx = rig.MakeCtx();
            AutonomyCycleReport rep{};
            ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
        }
    }

    // 5. Audit log failure (unwritable D9 path & closed SessionEventLogger) MUST fail-closed LOG_ERROR (never return OK)!
    {
        TestRig rig("b22u3_audit_fc");
        BoundedAutonomyGateEngine eng;
        // 5a. Unwritable D9 path (existing directory)
        const auto bad_d9 = rig.scratch / "d9_is_a_dir";
        std::filesystem::create_directories(bad_d9);
        {
            auto ctx = rig.MakeCtx();
            ctx.optional_d9_path = bad_d9;
            AutonomyCycleReport rep{};
            EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LOG_ERROR);
            EXPECT_EQ(rep.status, AutonomyCycleStatus::LOG_ERROR);
            EXPECT_EQ(eng.AutonomousPassesCompleted(), 0ULL);
        }
        // 5b. Closed SessionEventLogger -> fail-closed LOG_ERROR with 0 joint motion
        SessionSummary sum{};
        ASSERT_EQ(rig.ev_log.CloseSession(&sum), LogStatus::OK);
        const auto q0 = rig.runner.CurrentAllJointPositions();
        {
            auto ctx = rig.MakeCtx();
            AutonomyCycleReport rep{};
            EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LOG_ERROR);
            EXPECT_FALSE(rep.motion_started);
            EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
        }
    }

    // 6. Timeout expiring during postflow_gas_active -> EXECUTION_BUDGET_EXCEEDED (not LIVE_PREFLIGHT_BLOCKED)
    {
        TestRig rig("b22u3_postflow_tmo");
        BoundedAutonomyGateEngine eng;
        auto ctx = rig.MakeCtx();
        ctx.recipe_resolver = [](const std::string& rid, WeldRecipe& out) {
            out = {}; out.recipe_id = rid; out.wire_feed_mm_min = 5000.0; out.voltage_v = 20.0;
            out.current_a = 170.0; out.travel_speed_mm_s = 50.0;
            out.preflow_ns = 2000000ULL; out.postflow_ns = 5000000000ULL;  // 5s postflow (> 2000 ticks)
            return true;
        };
        ctx.max_cycle_ticks = 2000ULL;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::EXECUTION_BUDGET_EXCEEDED) << rep.detail;
        EXPECT_EQ(rep.gates[6], GateCheckVerdict::FAIL);
        EXPECT_TRUE(rep.arc_cut_safe);
    }
}

TEST(BoundedAutonomy8GateR3Test, RegressionFix3LogbookOverflowAndFailureWeldNullBeadQaAndStartClassify) {
    // 1. Realistic 17-digit ICP float deltas + rework exhaustion MUST stay <= 512 bytes & write EVERY logbook entry (0 silent drops!)
    {
        TestRig rig("b22u3_lb512");
        BoundedAutonomyGateEngine eng;
        const std::size_t before_sz = rig.logbook.Size();
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) {
            return rig.GoodObs({1.4999999999999822, -1.2345678912345678, 0.8765432198765432},
                               {0.4567891234567891, -0.3456789123456789, 1.1234567891234567});
        };
        ctx.bead_qa_cb = [](uint32_t) {
            return BeadInspectionResult{BeadQaVerdict::REWORK_ELIGIBLE, 0.9, 1.8, "D", "persistent_underfill_rework_failure_long_diagnostic_message_for_overflow_check"};
        };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::REWORK_BUDGET_EXHAUSTED_T1_REQUIRED);
        EXPECT_EQ(rig.logbook.Size(), before_sz + 1u);
        const auto rows = rig.logbook.Query(nullptr, 1u);
        ASSERT_EQ(rows.size(), 1u);
        EXPECT_LE(rows[0].message.size(), 512u);
        const auto j = nlohmann::json::parse(rows[0].message, nullptr, false);
        ASSERT_TRUE(j.is_object());
        EXPECT_EQ(j.value("sha", ""), rig.frozen.manifest.template_sha256);
        EXPECT_EQ(j.value("code", ""), "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED");
    }

    // 2. Full protected StructuredLogbook (BUFFER_FULL_PROTECTED) MUST fail-closed LOG_ERROR on BOTH ExecuteApprovedCycle & AcknowledgeBeadRejectInT1!
    {
        TestRig rig("b22u3_lbfull");
        StructuredLogbookEngine full_lb(4u);
        for (int i = 0; i < 4; ++i) {
            ASSERT_EQ(full_lb.Append(1000 + i, LogbookMessageType::ERROR_MSG, LogbookUserClass::USER, "E_PROT", "TEST", "protected_fill", true), LogbookStatus::OK);
        }
        BoundedAutonomyGateEngine eng;
        auto ctx = rig.MakeCtx();
        ctx.logbook = &full_lb;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LOG_ERROR);
        EXPECT_EQ(eng.AutonomousPassesCompleted(), 0ULL);

        // Latch bead reject using normal logbook, then attempt T1 ack with full logbook -> MUST fail LOG_ERROR & keep latch!
        auto ctx_lat = rig.MakeCtx();
        ctx_lat.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::REJECT_DEFECT, 1.2, 0.0, "D", "undercut"}; };
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx_lat, rep), AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED);
        ASSERT_TRUE(eng.IsBeadRejectLatched());
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, true, 5000, &full_lb, &rig.ev_log, "ack_full"), AutonomyCycleStatus::LOG_ERROR);
        EXPECT_TRUE(eng.IsBeadRejectLatched());
    }

    // 3. Welding template with null bead_qa_cb MUST fail closed BEFORE motion (0 joint motion!), while non-weld template succeeds with null bead_qa_cb!
    {
        TestRig rig("b22u3_nullqa");
        BoundedAutonomyGateEngine eng;
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.bead_qa_cb = nullptr;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::INVALID_ARGUMENT);
        EXPECT_EQ(rep.gates[5], GateCheckVerdict::FAIL);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);

        // Non-welding SkillFlow succeeds with null bead_qa_cb
        const std::string sf_noweld = nlohmann::json{
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_noweld"}, {"module_name", "NOWELD"},
            {"nodes", {
                {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {rig.home_xyz[0] + 6.0, rig.home_xyz[1], rig.home_xyz[2], rig.home_rpy[0], rig.home_rpy[1], rig.home_rpy[2]}}, {"speed_mm_s", 100.0}}
            }}}.dump();
        SkillTemplateManifest mnw = rig.frozen.manifest;
        mnw.template_id = "noweld_tpl"; mnw.skill_flow_json = sf_noweld; mnw.skill_flow_canonical_sha256.clear(); mnw.template_sha256.clear();
        SkillTemplateRecord dnw{}, frnw{};
        ASSERT_EQ(rig.reg.RegisterDraft(mnw, dnw), TemplateGateStatus::OK);
        ASSERT_NE(rig.verified_world, nullptr);
        EnvelopeVerificationContext vctx{rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), rig.nom_wp, true, 1.0, 1.0, nullptr, rig.SceneViewPtr(), rig.SceneTsNs()};
        EnvelopeVerificationReport vrep{};
        ASSERT_EQ(rig.reg.VerifyAndFreezeTemplate(mnw.template_id, vctx, true, true, 13000, frnw, vrep), TemplateGateStatus::OK);
        auto nw_ctx = MakeEmptyExecCtx(rig.runner, rig.orch, frnw);
        nw_ctx.live_pin = rig.live_pin; nw_ctx.active_tool = rig.tool; nw_ctx.nominal_T_base_workpiece = rig.nom_wp;
        nw_ctx.optional_scene = rig.SceneViewPtr(); nw_ctx.scene_now_ns = rig.SceneTsNs();
        nw_ctx.logbook = &rig.logbook; nw_ctx.event_logger = &rig.ev_log;
        nw_ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
        nw_ctx.bead_qa_cb = nullptr;
        EXPECT_EQ(eng.ExecuteApprovedCycle(nw_ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
    }

    // 4. Weld gas-pressure fault on StartProgram() MUST classify as SAFETY_SHIELD_VETO (G8), not LIVE_PREFLIGHT_BLOCKED!
    {
        TestRig rig("b22u3_gasfault");
        BoundedAutonomyGateEngine eng;
        const std::string sf_arc0 = nlohmann::json{
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_arc0"}, {"module_name", "ARC0"},
            {"nodes", {
                {{"type", "arc_start"}, {"node_id", "n1"}, {"recipe_id", "mig_steel"}},
                {{"type", "lin"}, {"node_id", "n2"}, {"target_xyz_rpy_mm_rad", {rig.home_xyz[0] + 8.0, rig.home_xyz[1], rig.home_xyz[2], rig.home_rpy[0], rig.home_rpy[1], rig.home_rpy[2]}}, {"speed_mm_s", 80.0}},
                {{"type", "arc_end"}, {"node_id", "n3"}}
            }}}.dump();
        SkillTemplateManifest m0 = rig.frozen.manifest;
        m0.template_id = "arc0_tpl"; m0.skill_flow_json = sf_arc0; m0.skill_flow_canonical_sha256.clear(); m0.template_sha256.clear();
        SkillTemplateRecord d0{}, fr0{};
        ASSERT_EQ(rig.reg.RegisterDraft(m0, d0), TemplateGateStatus::OK);
        ASSERT_NE(rig.verified_world, nullptr);
        EnvelopeVerificationContext vctx{rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), rig.nom_wp, true, 1.0, 1.0, nullptr, rig.SceneViewPtr(), rig.SceneTsNs()};
        EnvelopeVerificationReport vrep{};
        ASSERT_EQ(rig.reg.VerifyAndFreezeTemplate(m0.template_id, vctx, true, true, 14000, fr0, vrep), TemplateGateStatus::OK);
        rig.weld_port.SetGasPressureOk(false);
        auto ctx = MakeEmptyExecCtx(rig.runner, rig.orch, fr0);
        ctx.live_pin = rig.live_pin; ctx.active_tool = rig.tool; ctx.nominal_T_base_workpiece = rig.nom_wp;
        ctx.optional_scene = rig.SceneViewPtr(); ctx.scene_now_ns = rig.SceneTsNs();
        ctx.logbook = &rig.logbook; ctx.event_logger = &rig.ev_log;
        ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
        ctx.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"}; };
        ctx.recipe_resolver = rig.MakeCtx().recipe_resolver;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::SAFETY_SHIELD_VETO);
        EXPECT_EQ(rep.gates[7], GateCheckVerdict::FAIL);
        EXPECT_TRUE(rep.arc_cut_safe);
        rig.weld_port.SetGasPressureOk(true);
    }
}

TEST(BoundedAutonomy8GateR3Test, RegressionFix4AtomicLogbookPersistBeforeAckAndRunPassPlusSanitizedJson) {
    // 1. Trigger A (Core): Unwritable logbook_v1.json (directory) or throwing save_logbook_cb -> LOG_ERROR, latch REMAINS true, logbook UNCHANGED!
    {
        TestRig rig("b22u3_fix4_ack");
        BoundedAutonomyGateEngine eng;
        auto ctx_lat = rig.MakeCtx();
        ctx_lat.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::REJECT_DEFECT, 1.2, 0.0, "D", "undercut"}; };
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx_lat, rep), AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED);
        ASSERT_TRUE(eng.IsBeadRejectLatched());

        const auto bad_lb_dir = rig.scratch / "unwritable_lb_dir";
        std::filesystem::create_directories(bad_lb_dir);
        const std::size_t lb_sz_before = rig.logbook.Size();
        auto bad_save = [&](const StructuredLogbookEngine& st) { return st.SaveToDisk(bad_lb_dir) == LogbookStatus::OK; };
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, true, 6000, &rig.logbook, &rig.ev_log, "ack_dir", bad_save),
                  AutonomyCycleStatus::LOG_ERROR);
        EXPECT_TRUE(eng.IsBeadRejectLatched());
        EXPECT_EQ(rig.logbook.Size(), lb_sz_before);

        auto throwing_save = [](const StructuredLogbookEngine&) -> bool { throw std::runtime_error("disk_io_exc"); };
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, true, 6001, &rig.logbook, &rig.ev_log, "ack_exc", throwing_save),
                  AutonomyCycleStatus::LOG_ERROR);
        EXPECT_TRUE(eng.IsBeadRejectLatched());
        EXPECT_EQ(rig.logbook.Size(), lb_sz_before);

        // Subsequent AUTO cycle MUST STILL be blocked with 0 joint displacement!
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx_blk = rig.MakeCtx();
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx_blk, rep), AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED);
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);

        // Once writable path is used, ack succeeds, persists to disk, updates in-memory logbook, and clears latch!
        const auto good_lb_fp = rig.scratch / "good_logbook_v1.json";
        auto good_save = [&](const StructuredLogbookEngine& st) { return st.SaveToDisk(good_lb_fp) == LogbookStatus::OK; };
        EXPECT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, true, 6002, &rig.logbook, &rig.ev_log, "ack_ok", good_save),
                  AutonomyCycleStatus::OK);
        EXPECT_FALSE(eng.IsBeadRejectLatched());
        EXPECT_EQ(rig.logbook.Size(), lb_sz_before + 2u);  // +1 from blocked cycle, +1 from ack
        StructuredLogbookEngine reloaded(512u);
        ASSERT_EQ(reloaded.LoadFromDisk(good_lb_fp), LogbookStatus::OK);
        const auto rows = reloaded.Query(nullptr, 1u);
        ASSERT_EQ(rows.size(), 1u);
        EXPECT_EQ(rows[0].code, "BEAD_REJECT_ACKED_T1");
    }

    // 2. Trigger D (Core): save_logbook_cb failure in ExecuteApprovedCycle -> LOG_ERROR without incrementing autonomous_passes_,
    //    and appends |logbook_save_failed when cycle already failed!
    {
        TestRig rig("b22u3_fix4_run");
        BoundedAutonomyGateEngine eng;
        const auto bad_lb_dir = rig.scratch / "run_bad_lb";
        std::filesystem::create_directories(bad_lb_dir);
        const std::size_t lb_sz0 = rig.logbook.Size();
        auto ctx = rig.MakeCtx();
        ctx.save_logbook_cb = [&](const StructuredLogbookEngine& st) { return st.SaveToDisk(bad_lb_dir) == LogbookStatus::OK; };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LOG_ERROR);
        EXPECT_EQ(rep.status, AutonomyCycleStatus::LOG_ERROR);
        EXPECT_EQ(rep.detail, "logbook_save_failed");
        EXPECT_EQ(eng.AutonomousPassesCompleted(), 0ULL);
        EXPECT_EQ(rig.logbook.Size(), lb_sz0);

        // On non-OK cycle + failed save_logbook_cb, detail appends |logbook_save_failed
        auto ctx_fail = rig.MakeCtx();
        ctx_fail.live_pin.tcp_revision += 1ULL;
        ctx_fail.save_logbook_cb = [&](const StructuredLogbookEngine& st) { return st.SaveToDisk(bad_lb_dir) == LogbookStatus::OK; };
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx_fail, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_NE(rep.detail.find("|logbook_save_failed"), std::string::npos);
        EXPECT_EQ(rig.logbook.Size(), lb_sz0);
    }

    // 3. Code MINOR-2: Non-UTF-8 / oversized template_sha256 & extreme pose delta do not throw or overflow 512B logbook!
    {
        TestRig rig("b22u3_fix4_utf8");
        BoundedAutonomyGateEngine eng;
        SkillTemplateRecord bad_rec = rig.frozen;
        bad_rec.manifest.template_sha256 = std::string("\xFF\xFE\x80", 3u) + std::string(120u, 'x');
        auto ctx = MakeEmptyExecCtx(rig.runner, rig.orch, bad_rec);
        ctx.live_pin = rig.live_pin; ctx.active_tool = rig.tool; ctx.nominal_T_base_workpiece = rig.nom_wp;
        ctx.optional_scene = rig.SceneViewPtr(); ctx.scene_now_ns = rig.SceneTsNs();
        ctx.logbook = &rig.logbook; ctx.event_logger = &rig.ev_log;
        ctx.optional_d9_path = rig.scratch / "utf8_d9.jsonl";
        ctx.now_epoch_ms = 1700000000000LL;
        ctx.perception_cb = [&](uint32_t) { return rig.GoodObs({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}); };
        ctx.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"}; };
        AutonomyCycleReport rep{};
        const std::size_t lb_sz0 = rig.logbook.Size();
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT);
        EXPECT_EQ(rig.logbook.Size(), lb_sz0 + 1u);
        const auto rows = rig.logbook.Query(nullptr, 1u);
        ASSERT_EQ(rows.size(), 1u);
        EXPECT_LE(rows[0].message.size(), 512u);
        const auto j = nlohmann::json::parse(rows[0].message, nullptr, false);
        ASSERT_TRUE(j.is_object());
        EXPECT_LE(j.value("sha", "").size(), 64u);
        std::ifstream d9in(ctx.optional_d9_path);
        std::string line;
        ASSERT_TRUE(static_cast<bool>(std::getline(d9in, line)));
        EXPECT_TRUE(nlohmann::json::parse(line, nullptr, false).is_object());
    }
}

TEST(BoundedAutonomy8GateR3Test, RegressionFix5JsonEscapeCapAndConsistentLogErrorAudit) {
    // 1. Finding 2: JSON-escapable quotes/backslashes in template_id + template_sha256 + bead_reject_reason detail MUST NOT expand > 512B and drop the logbook entry!
    {
        TestRig rig("b22u3_fix5_esc512");
        BoundedAutonomyGateEngine eng;
        // First latch bead_reject with a 64-char quoted/backslash detail string (valid bead_qa_cb diagnostic)
        auto ctx_lat = rig.MakeCtx();
        ctx_lat.bead_qa_cb = [](uint32_t) {
            return BeadInspectionResult{BeadQaVerdict::REJECT_DEFECT, 1.2, 0.0, "D",
                std::string(32u, '\\') + std::string(32u, '"')};
        };
        AutonomyCycleReport rep0{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx_lat, rep0), AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED);
        // Now invoke with quoted/backslash template_id (48B) + template_sha256 (64B) while latched (64B quoted detail) -> unescaped JSON would exceed 512B!
        SkillTemplateRecord bad_rec = rig.frozen;
        bad_rec.manifest.template_id = std::string(48u, '"');
        bad_rec.manifest.template_sha256 = std::string(64u, '\\');
        auto ctx = MakeEmptyExecCtx(rig.runner, rig.orch, bad_rec);
        ctx.live_pin = rig.live_pin; ctx.active_tool = rig.tool; ctx.nominal_T_base_workpiece = rig.nom_wp;
        ctx.optional_scene = rig.SceneViewPtr(); ctx.scene_now_ns = rig.SceneTsNs();
        ctx.logbook = &rig.logbook; ctx.event_logger = &rig.ev_log;
        ctx.optional_d9_path = rig.scratch / "esc512_d9.jsonl";
        ctx.now_epoch_ms = 1700000000000LL;
        AutonomyCycleReport rep{};
        const std::size_t lb_sz0 = rig.logbook.Size();
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED);
        EXPECT_EQ(rep.detail.find("|audit_log_write_failed"), std::string::npos) << rep.detail;
        EXPECT_EQ(rig.logbook.Size(), lb_sz0 + 1u) << "Quoted/backslash metadata MUST NOT overflow 512B and drop logbook entry!";
        const auto rows = rig.logbook.Query(nullptr, 1u);
        ASSERT_EQ(rows.size(), 1u);
        EXPECT_LE(rows[0].message.size(), 512u);
        EXPECT_TRUE(nlohmann::json::parse(rows[0].message, nullptr, false).is_object());
    }

    // 2. Finding 3: On OK cycle where save_logbook_cb fails (Trigger D), D10 safety_events & D9 ai_predictions MUST record LOG_ERROR (never contradict with OK) and D7 MUST NOT claim OK!
    {
        TestRig rig("b22u3_fix5_audit_sync");
        BoundedAutonomyGateEngine eng;
        auto ctx = rig.MakeCtx();
        ctx.optional_d9_path = rig.scratch / "fix5_trigger_d_d9.jsonl";
        ctx.save_logbook_cb = [](const StructuredLogbookEngine&) { return false; };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LOG_ERROR);
        EXPECT_EQ(rep.status, AutonomyCycleStatus::LOG_ERROR);
        EXPECT_EQ(rep.detail, "logbook_save_failed");
        EXPECT_EQ(eng.AutonomousPassesCompleted(), 0ULL);
        std::vector<SafetyEventRecord> d10_rows;
        ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(rig.ev_log.CriticalSafetyLogPath(), d10_rows), LogStatus::OK);
        ASSERT_FALSE(d10_rows.empty()) << "D10 MUST record LOG_ERROR when logbook persistence fails on OK cycle!";
        EXPECT_EQ(d10_rows.back().violation, "LOG_ERROR");
        EXPECT_EQ(d10_rows.back().recovery_hint, "logbook_save_failed");
        std::vector<OperatorEvent> d7_rows;
        ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(rig.ev_log.SessionDir() / "operator_events.jsonl", d7_rows), LogStatus::OK);
        for (const auto& ev : d7_rows) EXPECT_NE(ev.event, "AUTONOMY_CYCLE_COMPLETED") << "D7 MUST NOT falsely log AUTONOMY_CYCLE_COMPLETED OK when logbook save failed!";
        std::ifstream d9in(ctx.optional_d9_path);
        std::string line;
        ASSERT_TRUE(static_cast<bool>(std::getline(d9in, line)));
        const auto d9j = nlohmann::json::parse(line, nullptr, false);
        ASSERT_TRUE(d9j.is_object());
        EXPECT_EQ(d9j.value("status", ""), "LOG_ERROR");
        EXPECT_EQ(d9j.value("intervention_code", ""), "LOG_ERROR");
    }
}

TEST(BoundedAutonomy8GateR3Test, Sh06bVerifiedWorkcellRequiredSceneAndLegacyCompat) {
    TestRig rig("b22u3_sh06b");
    ASSERT_NE(rig.verified_world, nullptr);
    EXPECT_EQ(rig.verified_world->world_id, "cell_b22_sim");
    EXPECT_EQ(rig.verified_world->world_kind, "sim");
    EXPECT_EQ(rig.verified_world->clock_domain, "SIMULATION");
    EXPECT_FALSE(rig.verified_world->workpieces.empty());
    EXPECT_FALSE(rig.verified_world->fixtures.empty());
    EXPECT_FALSE(rig.verified_world->clamps.empty());
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*rig.verified_world));

    // Verify verified-workcell-b22.json passes BurstPreflightPipeline under REQUIRED_VERIFIED_WORLD across ALL MOTION_BURST blocks (approach + weld).
    BurstProgramIr ir{};
    ASSERT_EQ(CompileSkillFlowToBurstIr(rig.frozen.manifest.skill_flow_json, ir), CompileStatus::OK);
    ASSERT_GE(ir.blocks.size(), 3u);
    BurstPreflightContext req_ctx{rig.runner.Package(), rig.tool, rig.runner.CurrentAllJointPositions(), false, 1.0, 1.0};
    req_ctx.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
    req_ctx.verified_world = rig.verified_world;
    req_ctx.world_check.expected_world_id = "cell_b22_sim";
    req_ctx.world_check.expected_revision = 42ULL;
    req_ctx.world_check.expected_calibration_revision = 7ULL;
    req_ctx.world_check.expected_world_sha256 = rig.verified_world->world_sha256;
    req_ctx.world_check.expected_snapshot_sha256 = rig.verified_world->snapshot_sha256;
    req_ctx.world_check.expected_scene_geometry_hash = rig.verified_world->scene_geometry_hash;
    req_ctx.world_check.require_sim_phase1 = true;
    req_ctx.world_check.require_fixture = true;
    req_ctx.world_check.require_clamp = true;
    req_ctx.world_check.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    std::size_t burst_blocks_checked = 0u;
    for (const auto& blk : ir.blocks) {
        if (blk.kind != IrBlockKind::MOTION_BURST) continue;
        BurstPreflightResult req_res{};
        ASSERT_EQ(RunBurstPreflightPipeline(req_ctx, blk.motion_segments, req_res), BurstPreflightStatus::OK)
            << req_res.diagnostic_code << ":" << req_res.detail;
        EXPECT_EQ(req_res.world_status, TeachingWorldStatus::OK);
        ASSERT_FALSE(req_res.samples.empty());
        for (int j = 0; j < rig.runner.Package().safety.num_joints; ++j) {
            req_ctx.start_q11[static_cast<std::size_t>(j)] = req_res.samples.back().q_rad[j];
        }
        ++burst_blocks_checked;
    }
    EXPECT_EQ(burst_blocks_checked, 2u);

    // Negative control: REQUIRED_VERIFIED_WORLD rejects null world BEFORE trajectory generation.
    BurstPreflightContext null_ctx = req_ctx;
    null_ctx.verified_world = nullptr;
    BurstPreflightResult null_res{};
    EXPECT_EQ(RunBurstPreflightPipeline(null_ctx, ir.blocks[0].motion_segments, null_res), BurstPreflightStatus::WORLD_REJECTED);
    EXPECT_EQ(null_res.world_status, TeachingWorldStatus::WORLD_REQUIRED);
    EXPECT_TRUE(null_res.samples.empty());

    // Legacy compatibility profile: optional_scene == nullptr still works under LEGACY_OPTIONAL prior to SH06.
    BoundedAutonomyGateEngine eng;
    auto legacy_ctx = rig.MakeCtx();
    legacy_ctx.optional_scene = nullptr;
    legacy_ctx.scene_now_ns = 0ULL;
    AutonomyCycleReport rep{};
    ASSERT_EQ(eng.ExecuteApprovedCycle(legacy_ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
    for (int g = 0; g < 8; ++g) EXPECT_EQ(rep.gates[static_cast<std::size_t>(g)], GateCheckVerdict::PASS) << "G" << (g + 1);
}
