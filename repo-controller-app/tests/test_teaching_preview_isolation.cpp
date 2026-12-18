// 4-group R3 verification suite for AI-TEACH-01-CF06:
// Hardware-isolated TeachingPreviewContext & Phase-1 TeachingRestrictedIrValidator.
// NOTE: Intentionally instantiates ZERO MotionSimRunner, JobManager, HybridBurstOrchestrator,
// CellSharedContext, IWeldProcessPort, hardware ports, or mutable frame registries.
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::exec {
namespace {

using namespace robotcontroller::planning;

static_assert(noexcept(ToString(TeachingPreviewStatus::OK)));
static_assert(noexcept(ToString(RestrictedIrStatus::OK)));
static_assert(noexcept(ToString(SimulationMarkerKind::ARC_START_MARKER)));
static_assert(noexcept(BuildVerifiedTeachingPreviewContext(
    std::declval<const TeachingPreviewContextInput&>(), std::declval<TeachingPreviewContextHandle&>(), nullptr)));
static_assert(noexcept(VerifyTeachingPreviewContextIntegrity(std::declval<const TeachingPreviewContext&>(), nullptr)));
static_assert(noexcept(ValidateTeachingRestrictedIr(
    std::declval<const BurstProgramIr&>(), std::declval<const TeachingPreviewContext&>(), nullptr, std::declval<RestrictedIrReport&>())));
static_assert(noexcept(RunIsolatedPreviewPreflight(
    std::declval<const TeachingPreviewContextHandle&>(), std::declval<const BurstProgramIr&>(), nullptr,
    std::declval<IsolatedPreviewBurstOutcome&>(), nullptr, nullptr, nullptr, nullptr)));

constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kSnapTsNs = 1000000000ULL;
constexpr const char* kPreviewSha = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";

std::string FixturePath(const char* rel) {
    return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + rel;
}

struct IsolatedRig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    std::array<double, 11> q_home{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingWorldHandle world{};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets{};
    LoweredTeachingProgram lowered{};
    nlohmann::json world_json{};
    std::string init_error{};

    bool Init() {
        const auto ls = robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg);
        if (!ls.ok) { init_error = std::string("LoadRobotPackage: ") + ls.message; return false; }
        tool.tcp_id = "torch_std"; tool.frame_id = "base";
        tool.tcp_xyz_mm = pkg.safety.tcp_xyz_mm;
        tool.tcp_rpy_rad = pkg.safety.tcp_rpy_rad;
        q_home = BuildPackageHomeJoints11(pkg);
        jobs::ToolFrameSnapshot tsnap{};
        tsnap.tcp_id = tool.tcp_id; tsnap.frame_id = tool.frame_id;
        tsnap.tcp_xyz_mm = tool.tcp_xyz_mm; tsnap.tcp_rpy_rad = tool.tcp_rpy_rad;
        if (!ComputeAuthoritativeTcpPose11(pkg, tsnap, q_home, xyz_home, rpy_home)) { init_error = "FK failed"; return false; }
        nominal_wp_tf = {1.0, 0.0, 0.0, xyz_home[0], 0.0, 1.0, 0.0, xyz_home[1], 0.0, 0.0, 1.0, xyz_home[2], 0.0, 0.0, 0.0, 1.0};

        world_json = nlohmann::json{
            {"schema_version", "semantic-world/1.0"}, {"world_id", "cell_b22_sim"}, {"world_kind", "sim"},
            {"revision", 42}, {"calibration_revision", 7},
            {"provenance", {{"source", "SIM_FIXTURE"}, {"clock_domain", "SIMULATION"}, {"source_id", "cf06_sim_v1"}}},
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
                {"approved_recipe_ids", nlohmann::json::array({"mig_steel", "mig_steel_alt"})}}})}
        };

        TeachingWorldValidationPolicy wpol{}; wpol.require_sim_phase1 = true;
        std::string det;
        if (BuildVerifiedTeachingWorldSnapshot(world_json.dump(), kCapNs, wpol, world, &det) != TeachingWorldStatus::OK) {
            init_error = "World: " + det; return false;
        }
        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) {
            init_error = "Catalog: " + det; return false;
        }

        TeachingApprovedAssetsInput ai{};
        welding::WeldRecipe rec{};
        rec.recipe_id = "mig_steel"; rec.wire_feed_mm_min = 6000.0; rec.voltage_v = 20.5; rec.current_a = 175.0;
        rec.travel_speed_mm_s = 12.0; rec.preflow_ns = 50000000ULL; rec.ignition_timeout_ns = 100000000ULL;
        rec.postflow_ns = 60000000ULL; rec.stale_feedback_ns = 15000000ULL;
        ai.recipes.push_back(rec);
        auto rec2 = rec; rec2.recipe_id = "mig_steel_alt";
        ai.recipes.push_back(rec2);
        ai.poses.push_back({"S1_entry", "wp_b22", {0.0, 10.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 80.0});
        ai.poses.push_back({"S1_exit", "wp_b22", {0.0, 80.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 80.0});
        ai.paths.push_back({"path_S1_v1", "wp_b22", {
            {0.0, 10.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {0.0, 45.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {0.0, 80.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        if (BuildVerifiedTeachingApprovedAssets(ai, assets, &pkg.safety, &det) != TeachingCatalogStatus::OK) {
            init_error = "Assets: " + det; return false;
        }

        const nlohmann::json sflow{
            {"schema_version", "semantic-skill-flow/1.0"}, {"world_id", "cell_b22_sim"}, {"world_revision", 42},
            {"catalog_id", catalog->catalog_id}, {"catalog_revision", catalog->revision},
            {"nodes", nlohmann::json::array({
                {{"node_id", "s1"}, {"skill_id", "SelectSeam"}, {"version", "1.0"},
                 {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", "S1"}, {"recipe_ref", "mig_steel"}}}},
                {{"node_id", "s2"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"},
                 {"args", {{"pose_ref", "S1_entry"}}}},
                {{"node_id", "s3"}, {"skill_id", "FollowSeam"}, {"version", "1.0"},
                 {"args", {{"seam_ref", "S1"}}}},
                {{"node_id", "s4"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"},
                 {"args", {{"pose_ref", "S1_exit"}}}}
            })}
        };
        if (ResolveAndLowerSemanticSkillFlow(sflow.dump(), *world, *catalog, *assets, SemanticLoweringOptions{}, lowered, &det) != SemanticResolveStatus::OK) {
            init_error = "Resolve: " + det; return false;
        }
        return true;
    }

    TeachingPreviewContextInput MakeValidContextInput(TeachingWorldHandle w = nullptr) const {
        TeachingPreviewContextInput in{};
        in.world = w ? w : world;
        in.catalog = catalog;
        in.assets = assets;
        in.package = pkg;
        in.tool = tool;
        in.start_q11 = q_home;
        in.nominal_T_base_workpiece = nominal_wp_tf;
        in.payload_velocity_scale = 1.0;
        in.payload_accel_jerk_scale = 1.0;
        in.payload_verified = true;
        in.pins.robot_model_id = pkg.kinematics.name;
        in.pins.tcp_id = tool.tcp_id;
        in.pins.workpiece_frame_id = "wp_b22";
        in.pins.sensor_calibration_id = "calib_b22_v1";
        in.pins.payload_id = "payload_torch_std";
        in.pins.tcp_revision = 1ULL;
        in.pins.workpiece_frame_revision = 1ULL;
        in.pins.sensor_calib_revision = 7ULL;
        in.pins.workspace_zones_revision = 1ULL;
        in.pins.payload_revision = 1ULL;
        in.pins.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
        return in;
    }
};

TEST(TeachingPreviewIsolationR3, UnitEnumStringsContextBuildIntegrityTamperAndAllNegativeControls) {
    EXPECT_STREQ(ToString(TeachingPreviewStatus::OK), "OK");
    EXPECT_STREQ(ToString(TeachingPreviewStatus::PACKAGE_OR_SINGULARITY_INVALID), "PACKAGE_OR_SINGULARITY_INVALID");
    EXPECT_STREQ(ToString(static_cast<TeachingPreviewStatus>(255u)), "UNKNOWN");
    EXPECT_STREQ(ToString(RestrictedIrStatus::OK), "OK");
    EXPECT_STREQ(ToString(RestrictedIrStatus::FORBIDDEN_BLOCK_KIND), "FORBIDDEN_BLOCK_KIND");
    EXPECT_STREQ(ToString(static_cast<RestrictedIrStatus>(255u)), "UNKNOWN");
    EXPECT_STREQ(ToString(SimulationMarkerKind::ARC_START_MARKER), "ARC_START_MARKER");
    EXPECT_STREQ(ToString(SimulationMarkerKind::ARC_END_MARKER), "ARC_END_MARKER");
    EXPECT_STREQ(ToString(static_cast<SimulationMarkerKind>(255u)), "UNKNOWN");

    IsolatedRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // 1. Positive build + inactive tail 1e-12 normalization + -0.0 cleanup + integrity verification
    auto in = rig.MakeValidContextInput();
    in.start_q11[6] = 1.0e-12;
    in.tool.tcp_xyz_mm[0] = -0.0;
    TeachingPreviewContextHandle ctx;
    std::string det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in, ctx, &det), TeachingPreviewStatus::OK) << det;
    ASSERT_NE(ctx, nullptr);
    EXPECT_TRUE(ctx->is_t1_mode);
    EXPECT_TRUE(ctx->require_verified_world);
    EXPECT_TRUE(ctx->hardware_isolated);
    EXPECT_TRUE(ctx->payload_verified);
    EXPECT_DOUBLE_EQ(ctx->start_q11[6], 0.0);
    EXPECT_FALSE(std::signbit(ctx->tool.tcp_xyz_mm[0]));
    EXPECT_EQ(ctx->context_integrity_sha256.size(), 64u);
    EXPECT_TRUE(VerifyTeachingPreviewContextIntegrity(*ctx, &det)) << det;

    // 2. Post-build tamper detection on immutable seal (including full RobotPackage, seams, recipes, captured_ns)
    {
        TeachingPreviewContext tampered = *ctx;
        tampered.is_t1_mode = false;
        EXPECT_FALSE(VerifyTeachingPreviewContextIntegrity(tampered, &det));
        EXPECT_EQ(det, "preview_context_policy_flags_tampered");
    }
    {
        TeachingPreviewContext tampered = *ctx;
        tampered.pins.execution_backend = "HARDWARE";
        EXPECT_FALSE(VerifyTeachingPreviewContextIntegrity(tampered, &det));
        EXPECT_EQ(det, "preview_context_backend_tampered");
    }
    auto expect_seal_tamper = [&](auto mutator, const char* label) {
        TeachingPreviewContext tampered = *ctx;
        mutator(tampered);
        EXPECT_FALSE(VerifyTeachingPreviewContextIntegrity(tampered, &det)) << label;
        EXPECT_EQ(det, "preview_context_seal_mismatch") << label;
    };
    expect_seal_tamper([](auto& t) { t.package.safety.workspace_x_max += 500.0; }, "safety_workspace");
    expect_seal_tamper([](auto& t) { t.payload_velocity_scale = 0.5; }, "payload_vel");
    expect_seal_tamper([](auto& t) { t.package.safety.dh[0].d_mm += 1.0; }, "safety_dh");
    expect_seal_tamper([](auto& t) { t.package.safety.wire_feed_max_mm_min += 100.0; }, "safety_wire_feed");
    expect_seal_tamper([](auto& t) { t.package.safety.work_normal[2] = 0.5; }, "safety_work_normal");
    expect_seal_tamper([](auto& t) { t.package.kinematics.dh_table.params[0].a += 1.0; }, "kin_dh_table");
    expect_seal_tamper([](auto& t) { t.package.kinematics.joints[0].max_velocity += 1.0; }, "kin_joint_vel");
    expect_seal_tamper([](auto& t) { t.package.motion.all_max_jerk_rad_s3[0] += 1.0; }, "motion_jerk");
    expect_seal_tamper([](auto& t) { t.package.ndof_urdf.configured = (t.package.ndof_urdf.configured == 0u) ? 1u : 0u; }, "ndof_urdf_cfg");
    expect_seal_tamper([](auto& t) { t.package.ndof_urdf.joints[0].origin_xyz_mm[2] += 1.0; }, "ndof_urdf_joint_origin");
    expect_seal_tamper([](auto& t) {
        auto mw = std::make_shared<TeachingWorldSnapshot>(*t.world);
        mw->captured_ns += 1ULL;
        t.world = mw;
    }, "world_captured_ns");
    {
        // Mutating seams / recipes in-memory while preserving 64-hex hashes MUST be caught by BOTH seal & ValidateTeachingRestrictedIr
        TeachingPreviewContext t_world = *ctx;
        auto mw = std::make_shared<TeachingWorldSnapshot>(*t_world.world);
        mw->seams[0].approved_recipe_ids.push_back("rogue_recipe");
        t_world.world = mw;
        EXPECT_FALSE(VerifyTeachingPreviewContextIntegrity(t_world, &det));
        EXPECT_EQ(det, "preview_context_seal_mismatch");
        RestrictedIrReport rr{};
        EXPECT_EQ(ValidateTeachingRestrictedIr(rig.lowered.burst_ir, t_world, nullptr, rr),
                  RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH);
    }
    {
        TeachingPreviewContext t_assets = *ctx;
        auto ma = std::make_shared<TeachingApprovedAssets>(*t_assets.assets);
        ma->recipes[0].recipe.wire_feed_mm_min += 50.0;
        t_assets.assets = ma;
        EXPECT_FALSE(VerifyTeachingPreviewContextIntegrity(t_assets, &det));
        EXPECT_EQ(det, "preview_context_seal_mismatch");
        RestrictedIrReport rr{};
        EXPECT_EQ(ValidateTeachingRestrictedIr(rig.lowered.burst_ir, t_assets, nullptr, rr),
                  RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH);
    }
    // Positive build with valid REQUEST_ROB_STOP + SET_CONST submit rules
    {
        auto in_sub = rig.MakeValidContextInput();
        SubmitIoRule stop_r{}; stop_r.rule_id = "stop_1"; stop_r.op = SubmitRuleOp::REQUEST_ROB_STOP;
        stop_r.in_a = 1u; stop_r.in_b = 0u; stop_r.target_out_pin = 0u; stop_r.stop_mode = SubmitStopMode::RAMP_DOWN;
        SubmitIoRule const_r{}; const_r.rule_id = "const_1"; const_r.op = SubmitRuleOp::SET_CONST;
        const_r.in_a = 0u; const_r.in_b = 0u; const_r.target_out_pin = 4u; const_r.const_val = true;
        in_sub.submit_rules = {stop_r, const_r};
        TeachingPreviewContextHandle ctx_sub;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in_sub, ctx_sub, &det), TeachingPreviewStatus::OK) << det;
        ASSERT_NE(ctx_sub, nullptr);
        EXPECT_TRUE(VerifyTeachingPreviewContextIntegrity(*ctx_sub, &det)) << det;
    }

    // 3. Exhaustive fail-closed context build rejections
    auto expect_fail = [&](auto mutator, TeachingPreviewStatus exp_st, const char* label) {
        auto bad = rig.MakeValidContextInput();
        mutator(bad);
        TeachingPreviewContextHandle out;
        std::string err;
        EXPECT_EQ(BuildVerifiedTeachingPreviewContext(bad, out, &err), exp_st) << label << " err=" << err;
        EXPECT_EQ(out, nullptr) << label;
        EXPECT_FALSE(err.empty()) << label;
    };

    expect_fail([](auto& x) { x.world.reset(); }, TeachingPreviewStatus::WORLD_INVALID, "null_world");
    expect_fail([](auto& x) { x.catalog.reset(); }, TeachingPreviewStatus::CATALOG_OR_ASSETS_INVALID, "null_catalog");
    expect_fail([](auto& x) { x.assets.reset(); }, TeachingPreviewStatus::CATALOG_OR_ASSETS_INVALID, "null_assets");
    expect_fail([](auto& x) { x.pins.require_sim_phase1 = false; }, TeachingPreviewStatus::POLICY_VIOLATION, "sim_phase1_false");
    expect_fail([](auto& x) { x.pins.execution_backend = "REAL_ROBOT"; }, TeachingPreviewStatus::POLICY_VIOLATION, "bad_backend");
    expect_fail([](auto& x) { x.payload_verified = false; }, TeachingPreviewStatus::POLICY_VIOLATION, "unverified_payload");
    expect_fail([](auto& x) { x.payload_velocity_scale = 0.20; }, TeachingPreviewStatus::INVALID_CONTEXT, "low_vel_scale");
    expect_fail([](auto& x) { x.payload_accel_jerk_scale = 1.05; }, TeachingPreviewStatus::INVALID_CONTEXT, "high_acc_scale");
    expect_fail([](auto& x) { x.package.safety.check_singularity = false; }, TeachingPreviewStatus::PACKAGE_OR_SINGULARITY_INVALID, "singularity_off");
    expect_fail([](auto& x) { x.package.safety.sigma_min_threshold = 0.0; }, TeachingPreviewStatus::PACKAGE_OR_SINGULARITY_INVALID, "sigma_zero");
    expect_fail([](auto& x) { x.package.external_axes.push_back({}); }, TeachingPreviewStatus::POLICY_VIOLATION, "external_axis_present");
    expect_fail([](auto& x) { x.package.safety.num_external_axes = 1; }, TeachingPreviewStatus::POLICY_VIOLATION, "safety_num_external_axes");
    expect_fail([](auto& x) { x.package.positioner_frame.configured = true; }, TeachingPreviewStatus::POLICY_VIOLATION, "positioner_configured");
    expect_fail([](auto& x) { x.package.ndof_urdf.ext_dof = 1u; }, TeachingPreviewStatus::POLICY_VIOLATION, "ndof_ext_dof");
    expect_fail([](auto& x) { x.pins.robot_model_id = "other_robot"; }, TeachingPreviewStatus::INVALID_CONTEXT, "robot_model_mismatch");
    expect_fail([](auto& x) { x.tool.tcp_id = "other_tcp"; }, TeachingPreviewStatus::INVALID_CONTEXT, "tool_pin_mismatch");
    expect_fail([](auto& x) { x.tool.frame_id = "flange"; }, TeachingPreviewStatus::INVALID_CONTEXT, "tool_non_base_frame");
    expect_fail([](auto& x) { x.tool.tcp_xyz_mm = {4000.0, 4000.0, 0.0}; }, TeachingPreviewStatus::INVALID_CONTEXT, "tool_norm_gt_5000");
    expect_fail([](auto& x) { x.tool.tcp_rpy_rad = {13.0, 0.0, 0.0}; }, TeachingPreviewStatus::INVALID_CONTEXT, "tool_rpy_gt_4pi");
    expect_fail([](auto& x) { x.start_q11[0] = x.package.safety.q_max[0] + 0.05; }, TeachingPreviewStatus::INVALID_CONTEXT, "start_q_oob");
    expect_fail([](auto& x) { x.package.safety.q_min[0] = std::numeric_limits<double>::quiet_NaN(); }, TeachingPreviewStatus::INVALID_CONTEXT, "nan_q_min");
    expect_fail([](auto& x) { x.start_q11[6] = 0.01; }, TeachingPreviewStatus::INVALID_CONTEXT, "inactive_tail_nonzero");
    expect_fail([](auto& x) { x.nominal_T_base_workpiece[0] = 2.0; }, TeachingPreviewStatus::INVALID_CONTEXT, "non_rigid_wp_tf");
    expect_fail([](auto& x) { x.nominal_T_base_workpiece[3] += 1.0; }, TeachingPreviewStatus::WORLD_INVALID, "wp_tf_world_mismatch");
    expect_fail([](auto& x) { x.pins.workpiece_frame_id = "base"; }, TeachingPreviewStatus::INVALID_CONTEXT, "wp_frame_base");
    expect_fail([](auto& x) { x.pins.workpiece_frame_id = "missing_wp"; }, TeachingPreviewStatus::WORLD_INVALID, "wp_frame_missing");
    expect_fail([](auto& x) { x.pins.sensor_calib_revision = 99ULL; }, TeachingPreviewStatus::WORLD_INVALID, "sensor_calib_rev_mismatch");
    expect_fail([](auto& x) { x.collision_policy.safety_margin_mm = -0.1; }, TeachingPreviewStatus::INVALID_CONTEXT, "neg_col_margin");
    expect_fail([](auto& x) { x.collision_policy.substeps_per_segment = 0u; }, TeachingPreviewStatus::INVALID_CONTEXT, "zero_substeps");
    expect_fail([](auto& x) { x.zones.cartesian_count = 1u; x.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP; x.zones.cartesian[0].min_xyz_mm = {50, 0, 0}; x.zones.cartesian[0].max_xyz_mm = {-50, 0, 0}; },
                TeachingPreviewStatus::INVALID_CONTEXT, "invalid_zone_bounds_enabled");
    expect_fail([](auto& x) { x.zones.cartesian_count = 1u; x.zones.cartesian[0].mode = robotcore::safety::ZoneMode::DISABLED; x.zones.cartesian[0].min_xyz_mm = {50, 0, 0}; x.zones.cartesian[0].max_xyz_mm = {-50, 0, 0}; },
                TeachingPreviewStatus::INVALID_CONTEXT, "invalid_zone_bounds_disabled");
    expect_fail([](auto& x) { x.zones.axis_count = 1u; x.zones.axis[0].mode = robotcore::safety::ZoneMode::DISABLED; x.zones.axis[0].min_rad[8] = std::numeric_limits<double>::quiet_NaN(); },
                TeachingPreviewStatus::INVALID_CONTEXT, "disabled_axis_zone_nan_tail");
    expect_fail([](auto& x) { x.envelope.dx_max_mm = 151.0; }, TeachingPreviewStatus::INVALID_CONTEXT, "envelope_trans_oob");
    expect_fail([](auto& x) { x.envelope.dyaw_max_deg = 31.0; }, TeachingPreviewStatus::INVALID_CONTEXT, "envelope_rot_oob");
    expect_fail([](auto& x) { x.pins.tcp_revision = 0ULL; }, TeachingPreviewStatus::INVALID_CONTEXT, "zero_tcp_rev");
    expect_fail([](auto& x) { x.pins.payload_id = "CON"; }, TeachingPreviewStatus::INVALID_CONTEXT, "dos_device_pin");
    expect_fail([](auto& x) { x.pins.policy_version = "../escape"; }, TeachingPreviewStatus::INVALID_CONTEXT, "bad_policy_version");
    expect_fail([](auto& x) { SubmitIoRule r{}; r.rule_id = "r1"; r.target_out_pin = 65u; x.submit_rules.push_back(r); },
                TeachingPreviewStatus::INVALID_CONTEXT, "bad_submit_pin");
    expect_fail([](auto& x) { SubmitIoRule r{}; r.rule_id = "r1"; r.op = static_cast<SubmitRuleOp>(99u); x.submit_rules.push_back(r); },
                TeachingPreviewStatus::INVALID_CONTEXT, "bad_submit_op_enum");
    expect_fail([](auto& x) { SubmitIoRule r1{}; r1.rule_id = "dup"; r1.target_out_pin = 1u; SubmitIoRule r2 = r1; r2.target_out_pin = 2u; x.submit_rules = {r1, r2}; },
                TeachingPreviewStatus::INVALID_CONTEXT, "dup_submit_rule_id");
    expect_fail([](auto& x) { SubmitIoRule r{}; r.rule_id = "r1"; r.raw_statement = "PTP HOME"; x.submit_rules.push_back(r); },
                TeachingPreviewStatus::INVALID_CONTEXT, "forbidden_submit_motion_stmt");

    // Non-sim static/CAD/MONOTONIC world MUST be rejected fail-closed in Phase 1 (sim-only)
    {
        auto static_j = rig.world_json;
        static_j["world_kind"] = "static";
        static_j["provenance"] = {{"source", "CAD"}, {"clock_domain", "MONOTONIC"}, {"source_id", "cad_cell_v1"}};
        TeachingWorldHandle sw;
        TeachingWorldValidationPolicy wp{}; wp.require_sim_phase1 = false;
        ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(static_j.dump(), kCapNs, wp, sw, &det), TeachingWorldStatus::OK) << det;
        expect_fail([&](auto& x) { x.world = sw; x.now_monotonic_ns = kCapNs + 1000000ULL; x.max_world_age_ns = 1000000000ULL; },
                    TeachingPreviewStatus::WORLD_INVALID, "non_sim_static_world_rejected_phase1");
    }
}

TEST(TeachingPreviewIsolationR3, UnitRestrictedIrValidatorRejectsEveryForbiddenConstructAndAllowsPhase1) {
    IsolatedRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    TeachingPreviewContextHandle ctx;
    std::string det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;

    // 1. Positive validation WITH and WITHOUT explicit source map
    RestrictedIrReport rep{};
    ASSERT_EQ(ValidateTeachingRestrictedIr(rig.lowered.burst_ir, *ctx, &rig.lowered.source_map, rep), RestrictedIrStatus::OK) << rep.detail;
    EXPECT_EQ(rep.motion_burst_count, 3u);
    EXPECT_GE(rep.lin_segment_count, 4u);
    EXPECT_EQ(rep.weld_barrier_count, 2u);
    EXPECT_EQ(rep.arc_pair_count, 1u);
    ASSERT_EQ(rep.simulation_markers.size(), 2u);
    EXPECT_EQ(rep.simulation_markers[0].kind, SimulationMarkerKind::ARC_START_MARKER);
    EXPECT_EQ(rep.simulation_markers[0].recipe_id, "mig_steel");
    EXPECT_EQ(rep.simulation_markers[0].semantic_node_id, "s3");
    EXPECT_EQ(rep.simulation_markers[1].kind, SimulationMarkerKind::ARC_END_MARKER);
    EXPECT_EQ(rep.simulation_markers[1].semantic_node_id, "s3");
    ASSERT_EQ(rep.resolved_recipe_ids.size(), 1u);
    EXPECT_EQ(rep.resolved_recipe_ids[0], "mig_steel");

    RestrictedIrReport rep_nosm{};
    ASSERT_EQ(ValidateTeachingRestrictedIr(rig.lowered.burst_ir, *ctx, nullptr, rep_nosm), RestrictedIrStatus::OK) << rep_nosm.detail;
    EXPECT_EQ(rep_nosm.simulation_markers.size(), 2u);

    auto expect_ir_fail = [&](auto mutator, RestrictedIrStatus exp_st, const std::vector<SemanticSourceMapEntry>* sm, const char* label) {
        BurstProgramIr bad = rig.lowered.burst_ir;
        mutator(bad);
        RestrictedIrReport r{};
        EXPECT_EQ(ValidateTeachingRestrictedIr(bad, *ctx, sm, r), exp_st) << label << " code=" << r.diagnostic_code << " det=" << r.detail;
        EXPECT_TRUE(r.simulation_markers.empty()) << label;
        EXPECT_TRUE(r.resolved_recipe_ids.empty()) << label;
    };

    // 2. Header, ISR, Budget rejections
    expect_ir_fail([](auto& b) { b.schema_version = "burst-ir/2.0"; }, RestrictedIrStatus::INVALID_HEADER_OR_EMPTY, nullptr, "bad_schema");
    expect_ir_fail([](auto& b) { b.blocks.clear(); }, RestrictedIrStatus::INVALID_HEADER_OR_EMPTY, nullptr, "empty_blocks");
    expect_ir_fail([](auto& b) { b.isr_subroutines.push_back({}); }, RestrictedIrStatus::FORBIDDEN_ISR_SUBROUTINE, nullptr, "isr_present");
    expect_ir_fail([](auto& b) { while (b.blocks.size() <= kMaxRestrictedIrBlocks) b.blocks.push_back(b.blocks.front()); },
                   RestrictedIrStatus::BUDGET_EXCEEDED, nullptr, "too_many_blocks");
    expect_ir_fail([](auto& b) {
        auto seg = b.blocks[0].motion_segments[0];
        b.blocks[0].motion_segments.assign(kMaxRestrictedLinSegments + 1u, seg);
    }, RestrictedIrStatus::BUDGET_EXCEEDED, nullptr, "too_many_segments");

    // 3. Every forbidden IrBlockKind
    for (IrBlockKind fk : {IrBlockKind::FLOW_BRANCH, IrBlockKind::IO_SYNC_BARRIER, IrBlockKind::PERCEPTION_CALL,
                           IrBlockKind::INTERRUPT_CONTROL, static_cast<IrBlockKind>(99u)}) {
        expect_ir_fail([fk](auto& b) { IrBlock blk{}; blk.kind = fk; b.blocks.push_back(blk); },
                       RestrictedIrStatus::FORBIDDEN_BLOCK_KIND, nullptr, "forbidden_block_kind");
    }

    // 4. Every forbidden MotionPrimitiveKind
    for (MotionPrimitiveKind fp : {MotionPrimitiveKind::PTP, MotionPrimitiveKind::PTP_REL, MotionPrimitiveKind::LIN_REL,
                                   MotionPrimitiveKind::CIRC, MotionPrimitiveKind::PTP_SPLINE, MotionPrimitiveKind::SLIN,
                                   MotionPrimitiveKind::ARC_SWITCH, static_cast<MotionPrimitiveKind>(99u)}) {
        expect_ir_fail([fp](auto& b) { b.blocks[0].motion_segments[0].kind = fp; },
                       RestrictedIrStatus::FORBIDDEN_MOTION_PRIMITIVE, nullptr, "forbidden_primitive");
    }

    // 5. Forbidden motion attributes
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].space = TargetSpaceKind::JOINT_RAD; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "joint_space");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].c_dis_mm = 2.0; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "nonzero_cdis");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].has_weave = true; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "has_weave");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].weave.pattern = welding::WeavePattern::SINUSOIDAL; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "residual_weave_pattern");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].weave.amplitude_mm = 1.5; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "residual_weave_amp");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].use_rtcp = true; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "use_rtcp");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].has_ext_axes = true; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "has_ext_axes");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].ex_ax_ignore_mask = 1u; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "ext_ignore_mask");
    expect_ir_fail([](auto& b) { TriggerActionIr tr{}; tr.out_pin = 1u; b.blocks[0].motion_segments[0].triggers.push_back(tr); },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "io_triggers");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].recipe_id = "mig_steel"; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "segment_recipe_id");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].speed_mm_s = 250.01; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "speed_gt_t1");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].speed_mm_s = 0.2; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "speed_lt_min");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].target_q_rad[0] = 0.01; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "nonzero_target_q");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].aux_xyz_rpy_mm_rad[0] = 1.0; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "nonzero_aux");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].span.flags |= kSpanFlagRelativeMotion; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "relative_flag");
    // Unconditional kSpanFlagInsideSeam spoofing / unknown flag / non-SKILL_FLOW dialect / unterminated node_id (even with source_map==nullptr)
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].span.flags = kSpanFlagInsideSeam; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "spoofed_inside_seam_approach_no_sm");
    expect_ir_fail([](auto& b) { b.blocks[4].motion_segments[0].span.flags = kSpanFlagInsideSeam; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "spoofed_inside_seam_retract_no_sm");
    expect_ir_fail([](auto& b) { b.blocks[2].motion_segments[0].span.flags = 0u; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "missing_inside_seam_no_sm");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].span.flags = 0x80u; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "unknown_flag_bit_no_sm");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].span.dialect = SourceDialect::KRL_SRC; },
                   RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, nullptr, "wrong_dialect_no_sm");
    expect_ir_fail([](auto& b) { std::fill(std::begin(b.blocks[0].motion_segments[0].span.node_id), std::end(b.blocks[0].motion_segments[0].span.node_id), 'a'); },
                   RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, nullptr, "unterminated_node_id_no_sm");
    expect_ir_fail([](auto& b) { b.blocks[1].motion_segments.push_back(b.blocks[0].motion_segments[0]); },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "weld_barrier_with_motion_segments");
    expect_ir_fail([](auto& b) { b.blocks[0].weld.recipe_id = "mig_steel"; },
                   RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, nullptr, "motion_burst_with_weld_payload");

    // 6. Weld barrier, recipe, multi-seam budget, sequence & source-map rejections
    expect_ir_fail([](auto& b) { b.blocks[1].weld.has_inline_recipe = true; },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "inline_recipe");
    expect_ir_fail([](auto& b) { b.blocks[1].weld.recipe_id = "unapproved_recipe"; },
                   RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, nullptr, "unapproved_recipe");
    expect_ir_fail([](auto& b) { b.blocks.erase(b.blocks.begin()); },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "unapproached_arc_start");
    expect_ir_fail([](auto& b) { b.blocks.pop_back(); },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "missing_retract_after_arc_end");
    expect_ir_fail([](auto& b) { b.blocks.resize(3u); },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "unclosed_arc");
    expect_ir_fail([](auto& b) { b.blocks.erase(b.blocks.begin() + 3); },
                   RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, nullptr, "retract_without_arc_end_flag_mismatch");
    expect_ir_fail([](auto& b) { b.blocks.insert(b.blocks.begin() + 2, b.blocks[1]); },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "nested_arc_start");
    expect_ir_fail([](auto& b) { b.blocks.erase(b.blocks.begin() + 2); },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "empty_arc_no_motion");
    expect_ir_fail([](auto& b) { b.blocks[3].weld.recipe_id = "mig_steel_alt"; },
                   RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, nullptr, "mismatched_arc_end_recipe");
    expect_ir_fail([](auto& b) {
        const auto app = b.blocks[0], as = b.blocks[1], seam = b.blocks[2], ae = b.blocks[3], ret = b.blocks[4];
        b.blocks.clear(); b.blocks.push_back(app);
        for (int k = 0; k < 9; ++k) { b.blocks.push_back(as); b.blocks.push_back(seam); b.blocks.push_back(ae); b.blocks.push_back(ret); }
    }, RestrictedIrStatus::BUDGET_EXCEEDED, nullptr, "exceeds_8_arc_pairs");
    expect_ir_fail([](auto& b) { b.blocks[0].motion_segments[0].span.dialect = SourceDialect::KRL_SRC; },
                   RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, &rig.lowered.source_map, "wrong_dialect");
    {
        auto truncated_sm = rig.lowered.source_map;
        truncated_sm.pop_back();
        expect_ir_fail([](auto&) {}, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, &truncated_sm, "truncated_source_map");
    }
    {
        auto dup_sm = rig.lowered.source_map;
        BurstProgramIr dup_ir = rig.lowered.burst_ir;
        ASSERT_GE(dup_sm.size(), 2u);
        dup_sm[1].native_node_id = dup_sm[0].native_node_id;
        dup_ir.blocks[1].span = dup_ir.blocks[0].span; dup_ir.blocks[1].span.flags = kSpanFlagInsideSeam;
        dup_ir.blocks[1].weld.span = dup_ir.blocks[1].span;
        RestrictedIrReport rr{};
        EXPECT_EQ(ValidateTeachingRestrictedIr(dup_ir, *ctx, &dup_sm, rr), RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH);
    }
    // Valid multi-seam (2 pairs) accepted with 4 simulation markers
    {
        BurstProgramIr multi = rig.lowered.burst_ir;
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[1]);
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[2]);
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[3]);
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[4]);
        RestrictedIrReport mrep{};
        ASSERT_EQ(ValidateTeachingRestrictedIr(multi, *ctx, nullptr, mrep), RestrictedIrStatus::OK) << mrep.detail;
        EXPECT_EQ(mrep.arc_pair_count, 2u);
        EXPECT_EQ(mrep.simulation_markers.size(), 4u);
    }
    // Process travel_speed_max_mm_s tighter than T1 250 mm/s is enforced
    {
        auto slow_in = rig.MakeValidContextInput();
        slow_in.package.safety.travel_speed_max_mm_s = 50.0;
        TeachingPreviewContextHandle slow_ctx;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(slow_in, slow_ctx, &det), TeachingPreviewStatus::OK) << det;
        RestrictedIrReport sr{};
        EXPECT_EQ(ValidateTeachingRestrictedIr(rig.lowered.burst_ir, *slow_ctx, nullptr, sr), RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE);
    }
    // Tampered context rejected inside ValidateTeachingRestrictedIr
    {
        TeachingPreviewContext tampered = *ctx;
        tampered.hardware_isolated = false;
        RestrictedIrReport r{};
        EXPECT_EQ(ValidateTeachingRestrictedIr(rig.lowered.burst_ir, tampered, &rig.lowered.source_map, r),
                  RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH);
    }
}

TEST(TeachingPreviewIsolationR3, UnitLiveIsolatedPreviewPreflightClearPassCollisionRejectAndSimulationMarkers) {
    IsolatedRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    auto make_diag_input = [&]() {
        TeachingDiagnosticBuildInput din{};
        din.operation_id = "op_cf06_0001"; din.world_id = rig.world->world_id; din.world_revision = rig.world->revision;
        din.draft_sha256 = rig.lowered.draft_sha256; din.preview_hash = kPreviewSha; din.visual_trace_ref = "trace_cf06_0001";
        din.source_map = &rig.lowered.source_map;
        din.envelope = {true, 64u, -1, true};
        din.immutable_context_pins_match = true;
        din.audience = DiagnosticAudience::MACHINE_HMI;
        return din;
    };

    // 1. Live multi-burst PASS (zero MotionSimRunner, zero IWeldProcessPort)
    {
        TeachingPreviewContextHandle ctx;
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;
        IsolatedPreviewBurstOutcome out{};
        BurstPreflightResult pf{};
        std::string diag_json;
        TeachingDiagnosticSummary sum{};
        const auto din = make_diag_input();
        ASSERT_EQ(RunIsolatedPreviewPreflight(ctx, rig.lowered.burst_ir, &rig.lowered.source_map, out, &pf, &din, &diag_json, &sum),
                  TeachingPreviewStatus::OK) << out.diagnostic_code << ":" << out.detail;
        EXPECT_EQ(out.bursts_executed, 3u);
        EXPECT_GT(out.total_samples, 3u);
        ASSERT_EQ(out.simulation_markers.size(), 2u);
        EXPECT_GT(out.simulation_markers[0].sample_index, 0ULL);
        EXPECT_LT(out.simulation_markers[0].sample_index, out.simulation_markers[1].sample_index);
        EXPECT_LT(out.simulation_markers[1].sample_index, out.total_samples);
        EXPECT_EQ(out.simulation_markers[0].kind, SimulationMarkerKind::ARC_START_MARKER);
        EXPECT_EQ(out.simulation_markers[1].kind, SimulationMarkerKind::ARC_END_MARKER);
        EXPECT_EQ(pf.status, BurstPreflightStatus::OK);
        EXPECT_FALSE(pf.samples.empty());
        EXPECT_EQ(pf.samples.size(), out.total_samples);
        EXPECT_EQ(sum.result, "PASS");
        const auto doc = nlohmann::json::parse(diag_json);
        EXPECT_EQ(doc["result"], "PASS");
        EXPECT_EQ(doc["collision"]["clearance_scope"], "FULL_TRAJECTORY");
        EXPECT_EQ(doc["preview_hash"], kPreviewSha);
    }

    // 2. Live multi-burst OBB collision in seam (burst 1 -> global sample_index > 0, zero executable samples, zero markers)
    {
        auto hit_j = rig.world_json;
        hit_j["snapshot"]["obstacles"][2]["center_mm"] = {rig.xyz_home[0], rig.xyz_home[1] + 55.0, rig.xyz_home[2]};
        hit_j["snapshot"]["obstacles"][2]["half_extents_mm"] = {6.0, 6.0, 10.0};
        TeachingWorldHandle hit_w;
        TeachingWorldValidationPolicy wp{}; wp.require_sim_phase1 = true;
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(hit_j.dump(), kCapNs, wp, hit_w, &det), TeachingWorldStatus::OK) << det;
        TeachingPreviewContextHandle ctx;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(hit_w), ctx, &det), TeachingPreviewStatus::OK) << det;

        IsolatedPreviewBurstOutcome out{};
        BurstPreflightResult pf{};
        std::string diag_json;
        TeachingDiagnosticSummary sum{};
        const auto din = make_diag_input();
        ASSERT_EQ(RunIsolatedPreviewPreflight(ctx, rig.lowered.burst_ir, &rig.lowered.source_map, out, &pf, &din, &diag_json, &sum),
                  TeachingPreviewStatus::PREFLIGHT_REJECTED);
        EXPECT_EQ(out.bursts_executed, 0u);
        EXPECT_EQ(out.total_samples, 0u);
        EXPECT_TRUE(out.simulation_markers.empty());
        EXPECT_TRUE(pf.samples.empty());
        EXPECT_EQ(pf.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(sum.result, "REJECTED");
        EXPECT_EQ(sum.semantic_node_id, "s3");
        EXPECT_EQ(sum.native_node_id, "s3_001");
        EXPECT_TRUE(sum.has_sample_index);
        EXPECT_GT(sum.sample_index, 0ULL);
        const auto doc = nlohmann::json::parse(diag_json);
        EXPECT_EQ(doc["collision"]["verdict"], "OBB_COLLISION");
        EXPECT_EQ(doc["collision"]["obstacle_id"], "obb_clamp_C");
        EXPECT_TRUE(doc["preview_hash"].is_null());
    }

    // 3. Live P5 workspace zone rejection inside isolated preview
    {
        auto in = rig.MakeValidContextInput();
        in.zones.cartesian_count = 1u;
        in.zones.cartesian[0].id = 7u;
        in.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
        in.zones.cartesian[0].min_xyz_mm = {rig.xyz_home[0] - 10.0, rig.xyz_home[1] + 42.0, rig.xyz_home[2] - 10.0};
        in.zones.cartesian[0].max_xyz_mm = {rig.xyz_home[0] + 10.0, rig.xyz_home[1] + 48.0, rig.xyz_home[2] + 10.0};
        TeachingPreviewContextHandle ctx;
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in, ctx, &det), TeachingPreviewStatus::OK) << det;

        IsolatedPreviewBurstOutcome out{};
        BurstPreflightResult pf{};
        std::string diag_json;
        const auto din = make_diag_input();
        ASSERT_EQ(RunIsolatedPreviewPreflight(ctx, rig.lowered.burst_ir, &rig.lowered.source_map, out, &pf, &din, &diag_json, nullptr),
                  TeachingPreviewStatus::PREFLIGHT_REJECTED);
        EXPECT_TRUE(pf.samples.empty());
        EXPECT_EQ(out.total_samples, 0u);
        EXPECT_TRUE(out.simulation_markers.empty());
        const auto doc = nlohmann::json::parse(diag_json);
        EXPECT_EQ(doc["failed_stage"], "P5_WORKSPACE_ZONES");
        EXPECT_EQ(doc["workspace_zone"]["zone_id"], 7);
        // Burst 2 (retract) never ran -> MUST NOT falsely assert collision FULL_TRAJECTORY CLEAR
        EXPECT_EQ(doc["collision"]["clearance_scope"], "NOT_COMPUTED");
        EXPECT_EQ(doc["checks"]["collision"], "NOT_RUN");
        EXPECT_GT(pf.evidence.total_samples_checked, 0ULL);
        EXPECT_GT(pf.evidence.zone.violating_step, 0u);
    }

    // 4. Diagnostic envelope / pin failure MUST fail-closed with zero executable samples & non-OK preflight status (§4.8.1)
    {
        TeachingPreviewContextHandle ctx;
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;
        IsolatedPreviewBurstOutcome out{};
        BurstPreflightResult pf{};
        std::string diag_json;
        TeachingDiagnosticSummary sum{};
        auto bad_din = make_diag_input();
        bad_din.envelope = {true, 64u, 12, false};
        ASSERT_EQ(RunIsolatedPreviewPreflight(ctx, rig.lowered.burst_ir, &rig.lowered.source_map, out, &pf, &bad_din, &diag_json, &sum),
                  TeachingPreviewStatus::PREFLIGHT_REJECTED);
        EXPECT_EQ(out.bursts_executed, 0u);
        EXPECT_EQ(out.total_samples, 0u);
        EXPECT_TRUE(out.simulation_markers.empty());
        EXPECT_TRUE(pf.samples.empty());
        EXPECT_NE(pf.status, BurstPreflightStatus::OK);
        EXPECT_EQ(sum.result, "REJECTED");
        const auto doc = nlohmann::json::parse(diag_json);
        EXPECT_EQ(doc["result"], "REJECTED");
        EXPECT_TRUE(doc["preview_hash"].is_null());
    }

    // 5. Diagnostic world_id / world_revision mismatch rejected fail-closed BEFORE preflight
    {
        TeachingPreviewContextHandle ctx;
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;
        IsolatedPreviewBurstOutcome out{};
        BurstPreflightResult pf{};
        auto bad_din = make_diag_input();
        bad_din.world_revision = 999ULL;
        ASSERT_EQ(RunIsolatedPreviewPreflight(ctx, rig.lowered.burst_ir, &rig.lowered.source_map, out, &pf, &bad_din),
                  TeachingPreviewStatus::INVALID_CONTEXT);
        EXPECT_EQ(out.diagnostic_code, "DIAGNOSTIC_WORLD_PIN_MISMATCH");
        EXPECT_TRUE(pf.samples.empty());
    }

    // 6. Live multi-seam (2 arc pairs) preview yields 4 strictly ordered simulation markers
    {
        TeachingPreviewContextHandle ctx;
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;
        BurstProgramIr multi = rig.lowered.burst_ir;
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[1]);
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[2]);
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[3]);
        multi.blocks.push_back(rig.lowered.burst_ir.blocks[4]);
        IsolatedPreviewBurstOutcome out{};
        BurstPreflightResult pf{};
        ASSERT_EQ(RunIsolatedPreviewPreflight(ctx, multi, nullptr, out, &pf), TeachingPreviewStatus::OK) << out.diagnostic_code << ":" << out.detail;
        EXPECT_EQ(out.bursts_executed, 5u);
        ASSERT_EQ(out.simulation_markers.size(), 4u);
        EXPECT_GT(out.simulation_markers[0].sample_index, 0ULL);
        EXPECT_LT(out.simulation_markers[0].sample_index, out.simulation_markers[1].sample_index);
        EXPECT_LT(out.simulation_markers[1].sample_index, out.simulation_markers[2].sample_index);
        EXPECT_LT(out.simulation_markers[2].sample_index, out.simulation_markers[3].sample_index);
        EXPECT_LT(out.simulation_markers[3].sample_index, out.total_samples);
    }

    // 7. Forbidden IR block rejected BEFORE preflight execution
    {
        TeachingPreviewContextHandle ctx;
        std::string det;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;
        BurstProgramIr bad_ir = rig.lowered.burst_ir;
        IrBlock io_blk{}; io_blk.kind = IrBlockKind::IO_SYNC_BARRIER; io_blk.io_sync.op = IoSyncOpKind::SET_OUT;
        bad_ir.blocks.push_back(io_blk);
        IsolatedPreviewBurstOutcome out{};
        BurstPreflightResult pf{};
        ASSERT_EQ(RunIsolatedPreviewPreflight(ctx, bad_ir, nullptr, out, &pf), TeachingPreviewStatus::IR_VALIDATION_FAILED);
        EXPECT_EQ(out.diagnostic_code, "FORBIDDEN_IR_BLOCK_KIND");
        EXPECT_EQ(out.total_samples, 0u);
        EXPECT_TRUE(pf.samples.empty());
    }
}

TEST(TeachingPreviewIsolationR3, PropertyContextAndRestrictedIrMatrixMatchesIndependentOracle) {
    IsolatedRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // A. 2^7 = 128 context build combinations
    int ctx_checked = 0, ctx_pass = 0;
    for (int sim_ok = 0; sim_ok < 2; ++sim_ok)
    for (int pay_ok = 0; pay_ok < 2; ++pay_ok)
    for (int sing_ok = 0; sing_ok < 2; ++sing_ok)
    for (int no_ext = 0; no_ext < 2; ++no_ext)
    for (int world_ok = 0; world_ok < 2; ++world_ok)
    for (int tf_ok = 0; tf_ok < 2; ++tf_ok)
    for (int env_ok = 0; env_ok < 2; ++env_ok) {
        auto in = rig.MakeValidContextInput();
        if (!sim_ok) in.pins.execution_backend = "REAL_ROBOT";
        if (!pay_ok) in.payload_verified = false;
        if (!sing_ok) in.package.safety.check_singularity = false;
        if (!no_ext) in.package.external_axes.push_back({});
        if (!world_ok) in.world.reset();
        if (!tf_ok) in.nominal_T_base_workpiece[3] += 5.0;
        if (!env_ok) in.envelope.dz_max_mm = 200.0;
        TeachingPreviewContextHandle h;
        const auto st = BuildVerifiedTeachingPreviewContext(in, h);
        const bool exp = (sim_ok && pay_ok && sing_ok && no_ext && world_ok && tf_ok && env_ok);
        EXPECT_EQ(st == TeachingPreviewStatus::OK, exp);
        EXPECT_EQ(h != nullptr, exp);
        if (exp) ++ctx_pass;
        ++ctx_checked;
    }
    EXPECT_EQ(ctx_checked, 128);
    EXPECT_EQ(ctx_pass, 1);

    // B. 2^8 = 256 restricted IR combinations
    TeachingPreviewContextHandle ctx;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx), TeachingPreviewStatus::OK);
    int ir_checked = 0, ir_pass = 0;
    for (int no_isr = 0; no_isr < 2; ++no_isr)
    for (int ok_blk = 0; ok_blk < 2; ++ok_blk)
    for (int ok_lin = 0; ok_lin < 2; ++ok_lin)
    for (int ok_attr = 0; ok_attr < 2; ++ok_attr)
    for (int no_trig = 0; no_trig < 2; ++no_trig)
    for (int ok_t1 = 0; ok_t1 < 2; ++ok_t1)
    for (int ok_rec = 0; ok_rec < 2; ++ok_rec)
    for (int ok_pair = 0; ok_pair < 2; ++ok_pair) {
        BurstProgramIr ir = rig.lowered.burst_ir;
        if (!no_isr) ir.isr_subroutines.push_back({});
        if (!ok_blk) { IrBlock b{}; b.kind = IrBlockKind::PERCEPTION_CALL; ir.blocks.push_back(b); }
        if (!ok_lin) ir.blocks[0].motion_segments[0].kind = MotionPrimitiveKind::PTP;
        if (!ok_attr) ir.blocks[0].motion_segments[0].use_rtcp = true;
        if (!no_trig) { TriggerActionIr t{}; t.out_pin = 1u; ir.blocks[0].motion_segments[0].triggers.push_back(t); }
        if (!ok_t1) ir.blocks[0].motion_segments[0].speed_mm_s = 251.0;
        if (!ok_rec) ir.blocks[1].weld.recipe_id = "bogus_recipe";
        if (!ok_pair) ir.blocks.erase(ir.blocks.begin() + 3);
        RestrictedIrReport rep{};
        const auto st = ValidateTeachingRestrictedIr(ir, *ctx, nullptr, rep);
        const bool exp = (no_isr && ok_blk && ok_lin && ok_attr && no_trig && ok_t1 && ok_rec && ok_pair);
        EXPECT_EQ(st == RestrictedIrStatus::OK, exp);
        if (exp) ++ir_pass;
        ++ir_checked;
    }
    EXPECT_EQ(ir_checked, 256);
    EXPECT_EQ(ir_pass, 1);
}

TEST(TeachingPreviewIsolationR3, FuzzTenThousandDeterministicMutationsZeroCrashZeroBypass) {
    IsolatedRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    TeachingPreviewContextHandle valid_ctx;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), valid_ctx), TeachingPreviewStatus::OK);

    uint64_t rng = 0xCF06CAFE12345678ULL;
    auto next_u64 = [&]() noexcept { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng; };

    std::array<int, 16> mode_hits{};
    int ctx_rejected = 0, ir_rejected = 0;
    for (int iter = 0; iter < 10000; ++iter) {
        const int mode = static_cast<int>(next_u64() % 16ULL);
        ++mode_hits[static_cast<std::size_t>(mode)];
        if (mode < 8) {
            auto in = rig.MakeValidContextInput();
            switch (mode) {
                case 0: in.start_q11[next_u64() % 6ULL] = (next_u64() & 1ULL) ? std::numeric_limits<double>::quiet_NaN() : 99.0; break;
                case 1: in.payload_velocity_scale = (next_u64() & 1ULL) ? 0.0 : std::numeric_limits<double>::infinity(); break;
                case 2: in.package.safety.check_singularity = false; break;
                case 3: in.package.external_axes.push_back({}); break;
                case 4: in.nominal_T_base_workpiece[next_u64() % 16ULL] += 0.5; break;
                case 5: in.envelope.dx_max_mm = (next_u64() & 1ULL) ? -1.0 : 500.0; break;
                case 6: in.pins.execution_backend = (next_u64() & 1ULL) ? "" : "LIVE_HW"; break;
                case 7: in.zones.cartesian_count = static_cast<uint8_t>(1u + (next_u64() % 4u));
                        in.zones.cartesian[0].mode = (next_u64() & 1ULL) ? robotcore::safety::ZoneMode::INSIDE_STOP : robotcore::safety::ZoneMode::DISABLED;
                        in.zones.cartesian[0].min_xyz_mm[0] = 100.0; in.zones.cartesian[0].max_xyz_mm[0] = -100.0; break;
            }
            TeachingPreviewContextHandle out;
            const auto st = BuildVerifiedTeachingPreviewContext(in, out);
            EXPECT_NE(st, TeachingPreviewStatus::OK) << "mode=" << mode;
            EXPECT_EQ(out, nullptr);
            ++ctx_rejected;
        } else {
            BurstProgramIr ir = rig.lowered.burst_ir;
            switch (mode) {
                case 8: {
                    IrBlock b{};
                    static constexpr std::array<IrBlockKind, 4> kBad = {
                        IrBlockKind::FLOW_BRANCH, IrBlockKind::IO_SYNC_BARRIER, IrBlockKind::PERCEPTION_CALL, IrBlockKind::INTERRUPT_CONTROL
                    };
                    b.kind = kBad[next_u64() % 4ULL];
                    ir.blocks.push_back(b);
                    break;
                }
                case 9: {
                    static constexpr std::array<MotionPrimitiveKind, 7> kBadP = {
                        MotionPrimitiveKind::PTP, MotionPrimitiveKind::PTP_REL, MotionPrimitiveKind::LIN_REL,
                        MotionPrimitiveKind::CIRC, MotionPrimitiveKind::PTP_SPLINE, MotionPrimitiveKind::SLIN, MotionPrimitiveKind::ARC_SWITCH
                    };
                    ir.blocks[0].motion_segments[0].kind = kBadP[next_u64() % 7ULL];
                    break;
                }
                case 10: ir.blocks[0].motion_segments[0].speed_mm_s = (next_u64() & 1ULL) ? 250.5 : std::numeric_limits<double>::quiet_NaN(); break;
                case 11: ir.blocks[0].motion_segments[0].has_weave = true; break;
                case 12: ir.blocks[0].motion_segments[0].triggers.push_back({}); break;
                case 13: ir.blocks[1].weld.has_inline_recipe = true; break;
                case 14: ir.isr_subroutines.push_back({}); break;
                case 15: ir.blocks[0].motion_segments[0].target_q_rad[next_u64() % 11ULL] = 1.0e-3; break;
            }
            RestrictedIrReport rep{};
            const auto st = ValidateTeachingRestrictedIr(ir, *valid_ctx, nullptr, rep);
            EXPECT_NE(st, RestrictedIrStatus::OK) << "mode=" << mode;
            EXPECT_TRUE(rep.simulation_markers.empty());
            ++ir_rejected;
        }
    }
    for (int m = 0; m < 16; ++m) EXPECT_GT(mode_hits[static_cast<std::size_t>(m)], 450) << "mode=" << m;
    EXPECT_GT(ctx_rejected, 4500);
    EXPECT_GT(ir_rejected, 4500);
}

TEST(TeachingPreviewIsolationR3, TimingContextIntegrityAndRestrictedIrValidationBoundedLatency) {
    IsolatedRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    TeachingPreviewContextHandle ctx;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeValidContextInput(), ctx), TeachingPreviewStatus::OK);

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
        std::printf("[CF06_TIMING] %-32s p50=%6.2f us  p99=%6.2f us  (n=%d)\n", label, p50, p99, n);
        EXPECT_LT(p50, p50_lim_us) << label;
        EXPECT_LT(p99, p99_lim_us) << label;
    };

    RestrictedIrReport rep{};
    measure("validate_restricted_ir_valid", 10000, 25.0, 150.0, [&]() {
        ASSERT_EQ(ValidateTeachingRestrictedIr(rig.lowered.burst_ir, *ctx, &rig.lowered.source_map, rep), RestrictedIrStatus::OK);
    });

    BurstProgramIr bad_ir = rig.lowered.burst_ir;
    IrBlock bad_blk{}; bad_blk.kind = IrBlockKind::IO_SYNC_BARRIER;
    bad_ir.blocks.insert(bad_ir.blocks.begin(), bad_blk);
    measure("validate_restricted_ir_reject", 10000, 25.0, 150.0, [&]() {
        ASSERT_EQ(ValidateTeachingRestrictedIr(bad_ir, *ctx, nullptr, rep), RestrictedIrStatus::FORBIDDEN_BLOCK_KIND);
    });

    measure("verify_context_integrity_ok", 10000, 25.0, 150.0, [&]() {
        ASSERT_TRUE(VerifyTeachingPreviewContextIntegrity(*ctx));
    });
}

}  // namespace
}  // namespace robotcontroller::exec
